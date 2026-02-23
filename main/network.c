#include "network.h"
#include <string.h>
#include "esp_log.h"
#include "esp_eth.h"
#include "esp_netif.h"
#include "esp_event.h"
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
static int udp_sock = -1;
static struct sockaddr_in dest_addr;

// Packet buffer - sized for max expected packet
// Format: sync(4) + max_mag(4) + vpp1(4) + vpp2(4) + fsr1(4) + fsr2(4) + leak(1)
//       + magnitudes(NUM_BINS*2) + gain1(4) + gain2(4)
#define MAX_PACKET_SIZE 2048
static uint8_t udp_packet[MAX_PACKET_SIZE];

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

void network_udp_init(void)
{
    dest_addr.sin_addr.s_addr = inet_addr(UDP_TARGET_IP);
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_port = htons(UDP_TARGET_PORT);

    udp_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (udp_sock < 0) {
        ESP_LOGE(TAG, "Failed to create UDP socket");
        return;
    }
    ESP_LOGI(TAG, "UDP socket created, target %s:%d", UDP_TARGET_IP, UDP_TARGET_PORT);
}

void network_send_fft(const float *magnitudes, int num_bins,
                      float max_mag, float vpp, float vpp2,
                      float fsr_voltage_top, float fsr_voltage_bot,
                      float gain_top, float gain_bot,
                      bool leak_detected)
{
    if (udp_sock < 0) {
        return;
    }

    // Calculate scale factor (avoid division by zero)
    float scale = (max_mag > 0.0f) ? (65535.0f / max_mag) : 1.0f;

    // Build UDP packet
    uint8_t *ptr = udp_packet;

    // Sync marker (4 bytes of 0xFF)
    ptr[0] = 0xFF;
    ptr[1] = 0xFF;
    ptr[2] = 0xFF;
    ptr[3] = 0xFF;
    ptr += 4;

    // Max magnitude (float, little-endian)
    memcpy(ptr, &max_mag, sizeof(float));
    ptr += sizeof(float);

    // Peak-to-peak voltage ADC1 (float, little-endian)
    memcpy(ptr, &vpp, sizeof(float));
    ptr += sizeof(float);

    // Peak-to-peak voltage ADC2 (float, little-endian)
    memcpy(ptr, &vpp2, sizeof(float));
    ptr += sizeof(float);

    // ADC full-scale (top channel, float, little-endian)
    memcpy(ptr, &fsr_voltage_top, sizeof(float));
    ptr += sizeof(float);

    // ADC full-scale (bottom channel, float, little-endian)
    memcpy(ptr, &fsr_voltage_bot, sizeof(float));
    ptr += sizeof(float);

    // Leak sensor status (1 byte)
    *ptr = leak_detected ? 1 : 0;
    ptr += 1;

    // Scaled magnitudes (uint16, little-endian)
    for (int i = 0; i < num_bins; i++) {
        uint16_t val = (uint16_t)(magnitudes[i] * scale);
        ptr[0] = val & 0xFF;
        ptr[1] = (val >> 8) & 0xFF;
        ptr += 2;
    }

    // Gain top (float, little-endian)
    memcpy(ptr, &gain_top, sizeof(float));
    ptr += sizeof(float);

    // Gain bottom (float, little-endian)
    memcpy(ptr, &gain_bot, sizeof(float));
    ptr += sizeof(float);

    // sync + max_mag + vpp1 + vpp2 + fsr1 + fsr2 + leak + magnitudes + gain1 + gain2
    int packet_size = 4 + 4 + 4 + 4 + 4 + 4 + 1 + (num_bins * 2) + 4 + 4;

    // Send UDP packet
    int err = sendto(udp_sock, udp_packet, packet_size, 0,
                     (struct sockaddr *)&dest_addr, sizeof(dest_addr));
    if (err < 0) {
        ESP_LOGE(TAG, "UDP send failed: errno %d", errno);
    }
}
