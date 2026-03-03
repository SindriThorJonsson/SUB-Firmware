#include "network.h"
#include <errno.h>
#include <string.h>
#include "esp_log.h"
#include "esp_eth.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "mdns.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "lwip/sockets.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"

static const char *TAG = "NETWORK";

// =============================================================================
// Event Handling
// =============================================================================
#define ETH_CONNECTED_BIT BIT0
static EventGroupHandle_t eth_event_group;

// =============================================================================
// UDP State
// =============================================================================
static int udp_sock_bot = -1;
static int udp_sock_top = -1;
static struct sockaddr_in dest_addr_bot;
static struct sockaddr_in dest_addr_top;
static uint32_t bot_tx_count = 0;
static uint32_t top_tx_count = 0;

// =============================================================================
// Target IP (runtime-configurable, persisted to NVS)
// =============================================================================
static char target_ip[16] = UDP_TARGET_IP;

static void load_target_ip(void)
{
    nvs_handle_t nvs;
    if (nvs_open("network", NVS_READONLY, &nvs) == ESP_OK) {
        size_t len = sizeof(target_ip);
        if (nvs_get_str(nvs, "target_ip", target_ip, &len) == ESP_OK) {
            ESP_LOGI(TAG, "Loaded target IP from NVS: %s", target_ip);
        } else {
            ESP_LOGI(TAG, "No target IP in NVS, using default: %s", target_ip);
        }
        nvs_close(nvs);
    } else {
        ESP_LOGI(TAG, "NVS open failed, using default IP: %s", target_ip);
    }
}

static bool update_target_ip(const char *ip)
{
    // Validate IP address
    uint32_t addr = inet_addr(ip);
    if (addr == INADDR_NONE) {
        ESP_LOGW(TAG, "Invalid IP address: %s", ip);
        return false;
    }

    // Update destination addresses
    dest_addr_bot.sin_addr.s_addr = addr;
    dest_addr_top.sin_addr.s_addr = addr;

    // Update local buffer
    strncpy(target_ip, ip, sizeof(target_ip) - 1);
    target_ip[sizeof(target_ip) - 1] = '\0';

    // Persist to NVS
    nvs_handle_t nvs;
    if (nvs_open("network", NVS_READWRITE, &nvs) == ESP_OK) {
        nvs_set_str(nvs, "target_ip", target_ip);
        nvs_commit(nvs);
        nvs_close(nvs);
    }

    ESP_LOGI(TAG, "Target IP updated to %s", target_ip);
    return true;
}

// Packet buffer - sized for max expected packet
// Format: max_mag(4) + input_vpp(4) + fsr_voltage(4) + gain(4) + leak(1)
//       + block_scales(ceil(num_bins/FFT_PACKET_BLOCK_BINS)*2) + bins_q8(num_bins)
#define MAX_PACKET_SIZE 2048
static uint8_t udp_packet_bot[MAX_PACKET_SIZE];
static uint8_t udp_packet_top[MAX_PACKET_SIZE];

// =============================================================================
// Private Functions
// =============================================================================

static void eth_event_handler(void *arg, esp_event_base_t event_base,
                              int32_t event_id, void *event_data)
{
    if (event_base == ETH_EVENT) {
        if (event_id == ETHERNET_EVENT_CONNECTED) {
            ESP_LOGI(TAG, "Ethernet connected");
        } else if (event_id == ETHERNET_EVENT_DISCONNECTED) {
            ESP_LOGI(TAG, "Ethernet disconnected");
            xEventGroupClearBits(eth_event_group, ETH_CONNECTED_BIT);
        }
    } else if (event_base == IP_EVENT) {
        if (event_id == IP_EVENT_ETH_GOT_IP) {
            ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
            ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
            xEventGroupSetBits(eth_event_group, ETH_CONNECTED_BIT);
        }
    }
}

static void send_fft_packet(int udp_sock,
                            uint8_t *udp_packet,
                            const struct sockaddr_in *dest_addr,
                            const char *channel,
                            uint32_t *tx_count,
                            const float *magnitudes,
                            int num_bins,
                            float max_mag,
                            float vpp,
                            float fsr_voltage,
                            float gain,
                            bool leak_detected)
{
    if (udp_sock < 0 || udp_packet == NULL || magnitudes == NULL || num_bins <= 0) {
        return;
    }

    int block_count = (num_bins + FFT_PACKET_BLOCK_BINS - 1) / FFT_PACKET_BLOCK_BINS;
    int packet_size = 17 + (block_count * 2) + num_bins;
    if (packet_size > MAX_PACKET_SIZE) {
        ESP_LOGE(TAG, "%s packet too large (%d bytes)", channel, packet_size);
        return;
    }

    float max_to_u16_scale = (max_mag > 0.0f) ? (65535.0f / max_mag) : 0.0f;
    float u16_to_max_scale = (max_mag > 0.0f) ? (max_mag / 65535.0f) : 0.0f;

    // Build UDP packet
    uint8_t *ptr = udp_packet;

    // Max magnitude (float, little-endian)
    memcpy(ptr, &max_mag, sizeof(float));
    ptr += sizeof(float);

    // Input-referred peak-to-peak voltage (float, little-endian)
    memcpy(ptr, &vpp, sizeof(float));
    ptr += sizeof(float);

    // ADC full-scale (float, little-endian)
    memcpy(ptr, &fsr_voltage, sizeof(float));
    ptr += sizeof(float);

    // PGA gain (float, little-endian)
    memcpy(ptr, &gain, sizeof(float));
    ptr += sizeof(float);

    // Leak sensor status (1 byte)
    *ptr = leak_detected ? 1 : 0;
    ptr += 1;

    uint8_t *block_scale_base = ptr;
    uint8_t *block_scale_ptr = block_scale_base;
    uint8_t *bins_ptr = block_scale_base + (block_count * 2);

    // Write per-block maxima as u16 fractions of max_mag.
    for (int block = 0; block < block_count; block++) {
        int start = block * FFT_PACKET_BLOCK_BINS;
        int end = start + FFT_PACKET_BLOCK_BINS;
        if (end > num_bins) {
            end = num_bins;
        }

        float block_max = 0.0f;
        for (int i = start; i < end; i++) {
            if (magnitudes[i] > block_max) {
                block_max = magnitudes[i];
            }
        }

        float scaled = block_max * max_to_u16_scale;
        if (scaled < 0.0f) {
            scaled = 0.0f;
        } else if (scaled > 65535.0f) {
            scaled = 65535.0f;
        }

        uint16_t block_scale = (uint16_t)(scaled + 0.5f);
        block_scale_ptr[0] = block_scale & 0xFF;
        block_scale_ptr[1] = (block_scale >> 8) & 0xFF;
        block_scale_ptr += 2;
    }

    // Quantize bins to u8 within each block using the quantized block maxima.
    for (int block = 0; block < block_count; block++) {
        int start = block * FFT_PACKET_BLOCK_BINS;
        int end = start + FFT_PACKET_BLOCK_BINS;
        if (end > num_bins) {
            end = num_bins;
        }

        uint16_t block_scale = (uint16_t)(block_scale_base[block * 2] | (block_scale_base[block * 2 + 1] << 8));
        float block_max = (float)block_scale * u16_to_max_scale;
        float block_to_u8_scale = (block_max > 0.0f) ? (255.0f / block_max) : 0.0f;

        for (int i = start; i < end; i++) {
            float scaled = magnitudes[i] * block_to_u8_scale;
            if (scaled < 0.0f) {
                scaled = 0.0f;
            } else if (scaled > 255.0f) {
                scaled = 255.0f;
            }
            *bins_ptr++ = (uint8_t)(scaled + 0.5f);
        }
    }

    // Send UDP packet
    int err = sendto(udp_sock, udp_packet, packet_size, 0,
                     (const struct sockaddr *)dest_addr, sizeof(*dest_addr));
    if (err < 0) {
        ESP_LOGE(TAG, "%s UDP send failed: errno %d", channel, errno);
    } else if (err != packet_size) {
        ESP_LOGW(TAG, "%s UDP short send: %d/%d bytes", channel, err, packet_size);
    } else if (tx_count != NULL) {
        (*tx_count)++;
        if (((*tx_count) & 0xFFU) == 0U) {
            ESP_LOGI(TAG, "%s UDP tx count=%lu", channel, (unsigned long)(*tx_count));
        }
    }
}

// =============================================================================
// Public API Implementation
// =============================================================================

void network_init(void)
{
    eth_event_group = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    esp_netif_config_t netif_cfg = ESP_NETIF_DEFAULT_ETH();
    esp_netif_t *eth_netif = esp_netif_new(&netif_cfg);

    eth_mac_config_t mac_config = ETH_MAC_DEFAULT_CONFIG();
    eth_phy_config_t phy_config = ETH_PHY_DEFAULT_CONFIG();

    // ESP32-P4 internal Ethernet MAC
    eth_esp32_emac_config_t esp32_emac_config = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    esp_eth_mac_t *mac = esp_eth_mac_new_esp32(&esp32_emac_config, &mac_config);

    // IP101 PHY
    esp_eth_phy_t *phy = esp_eth_phy_new_ip101(&phy_config);

    esp_eth_config_t eth_config = ETH_DEFAULT_CONFIG(mac, phy);
    esp_eth_handle_t eth_handle = NULL;
    ESP_ERROR_CHECK(esp_eth_driver_install(&eth_config, &eth_handle));
    ESP_ERROR_CHECK(esp_netif_attach(eth_netif, esp_eth_new_netif_glue(eth_handle)));

    ESP_ERROR_CHECK(esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, &eth_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, &eth_event_handler, NULL));

    ESP_ERROR_CHECK(esp_eth_start(eth_handle));

    ESP_LOGI(TAG, "Waiting for Ethernet connection...");
    xEventGroupWaitBits(eth_event_group, ETH_CONNECTED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);
}

bool network_is_connected(void)
{
    return (xEventGroupGetBits(eth_event_group) & ETH_CONNECTED_BIT) != 0;
}

void network_udp_init(void)
{
    load_target_ip();

    memset(&dest_addr_bot, 0, sizeof(dest_addr_bot));
    memset(&dest_addr_top, 0, sizeof(dest_addr_top));

    dest_addr_bot.sin_addr.s_addr = inet_addr(target_ip);
    dest_addr_bot.sin_family = AF_INET;
    dest_addr_bot.sin_port = htons(UDP_TARGET_PORT_BOT);

    dest_addr_top.sin_addr.s_addr = inet_addr(target_ip);
    dest_addr_top.sin_family = AF_INET;
    dest_addr_top.sin_port = htons(UDP_TARGET_PORT_TOP);

    udp_sock_bot = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (udp_sock_bot < 0) {
        ESP_LOGE(TAG, "Failed to create BOT UDP socket");
        return;
    }

    udp_sock_top = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (udp_sock_top < 0) {
        ESP_LOGE(TAG, "Failed to create TOP UDP socket");
        close(udp_sock_bot);
        udp_sock_bot = -1;
        return;
    }

    ESP_LOGI(TAG, "UDP sockets created, target %s (BOT:%d TOP:%d)",
             target_ip, UDP_TARGET_PORT_BOT, UDP_TARGET_PORT_TOP);
}

// =============================================================================
// Heartbeat Listener
// =============================================================================
static volatile TickType_t last_heartbeat_tick = 0;

static void heartbeat_task(void *arg)
{
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0) {
        ESP_LOGE(TAG, "Heartbeat socket creation failed: errno %d", errno);
        vTaskDelete(NULL);
        return;
    }

    struct sockaddr_in bind_addr = {
        .sin_family = AF_INET,
        .sin_port = htons(UDP_HEARTBEAT_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(sock, (struct sockaddr *)&bind_addr, sizeof(bind_addr)) < 0) {
        ESP_LOGE(TAG, "Heartbeat bind failed: errno %d", errno);
        close(sock);
        vTaskDelete(NULL);
        return;
    }

    // Set receive timeout so the task doesn't block forever
    struct timeval tv = { .tv_sec = 1, .tv_usec = 0 };
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    ESP_LOGI(TAG, "Heartbeat listener on port %d", UDP_HEARTBEAT_PORT);

    uint8_t buf[4];
    while (true) {
        int len = recvfrom(sock, buf, sizeof(buf), 0, NULL, NULL);
        if (len > 0) {
            last_heartbeat_tick = xTaskGetTickCount();
        }
    }
}

void network_start_heartbeat_listener(void)
{
    xTaskCreatePinnedToCore(heartbeat_task, "heartbeat", 2048, NULL, 1, NULL, 0);
}

uint32_t network_get_last_heartbeat_tick(void)
{
    return (uint32_t)last_heartbeat_tick;
}

// =============================================================================
// HTTP Server
// =============================================================================

static esp_err_t http_get_handler(httpd_req_t *req)
{
    char html[512];
    snprintf(html, sizeof(html),
        "<!DOCTYPE html><html><body>"
        "<h2>ESP32 UDP Target</h2>"
        "<p>Current target IP: <b>%s</b></p>"
        "<form method=\"POST\" action=\"/ip\">"
        "<label>New IP: <input name=\"ip\" value=\"%s\" size=\"15\"></label> "
        "<button type=\"submit\">Set</button>"
        "</form>"
        "</body></html>",
        target_ip, target_ip);
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t http_post_ip_handler(httpd_req_t *req)
{
    char buf[64];
    int len = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (len <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Empty body");
        return ESP_FAIL;
    }
    buf[len] = '\0';

    // Parse "ip=x.x.x.x" form data
    char *ip_value = NULL;
    if (strncmp(buf, "ip=", 3) == 0) {
        ip_value = buf + 3;
    }

    if (ip_value == NULL || !update_target_ip(ip_value)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid IP address");
        return ESP_FAIL;
    }

    // Redirect back to root page
    httpd_resp_set_status(req, "303 See Other");
    httpd_resp_set_hdr(req, "Location", "/");
    return httpd_resp_send(req, NULL, 0);
}

void network_start_http_server(void)
{
    // Start mDNS so the device is reachable at http://cablefinder.local/
    if (mdns_init() == ESP_OK) {
        mdns_hostname_set("cablefinder");
        mdns_instance_name_set("CableFinder");
        mdns_service_add(NULL, "_http", "_tcp", 80, NULL, 0);
        ESP_LOGI(TAG, "mDNS hostname: cablefinder.local");
    } else {
        ESP_LOGW(TAG, "mDNS init failed");
    }

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    httpd_handle_t server = NULL;

    if (httpd_start(&server, &config) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start HTTP server");
        return;
    }

    httpd_uri_t get_root = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = http_get_handler,
    };
    httpd_register_uri_handler(server, &get_root);

    httpd_uri_t post_ip = {
        .uri = "/ip",
        .method = HTTP_POST,
        .handler = http_post_ip_handler,
    };
    httpd_register_uri_handler(server, &post_ip);

    ESP_LOGI(TAG, "HTTP server started on port %d", config.server_port);
}

// =============================================================================
// FFT Packet Transmission
// =============================================================================
void network_send_fft_bot(const float *magnitudes, int num_bins,
                          float max_mag, float vpp,
                          float fsr_voltage, float gain,
                          bool leak_detected)
{
    send_fft_packet(udp_sock_bot, udp_packet_bot, &dest_addr_bot, "BOT", &bot_tx_count,
                    magnitudes, num_bins,
                    max_mag, vpp, fsr_voltage, gain, leak_detected);
}

void network_send_fft_top(const float *magnitudes, int num_bins,
                          float max_mag, float vpp,
                          float fsr_voltage, float gain,
                          bool leak_detected)
{
    send_fft_packet(udp_sock_top, udp_packet_top, &dest_addr_top, "TOP", &top_tx_count,
                    magnitudes, num_bins,
                    max_mag, vpp, fsr_voltage, gain, leak_detected);
}
