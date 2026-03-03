#ifndef NETWORK_H
#define NETWORK_H

#include <stdint.h>
#include <stdbool.h>

// =============================================================================
// Configuration
// =============================================================================
#define UDP_TARGET_IP       "192.168.1.100"
#define UDP_TARGET_PORT_BOT 15005
#define UDP_TARGET_PORT_TOP 15006
#define FFT_PACKET_BLOCK_BINS 24
#define UDP_HEARTBEAT_PORT    15007

// =============================================================================
// Public API
// =============================================================================

/**
 * Initialize Ethernet interface and wait for connection
 * Blocks until IP address is obtained
 */
void network_init(void);

/**
 * Initialize UDP socket for FFT data transmission
 */
void network_udp_init(void);

/**
 * Send bottom-antenna FFT magnitude data via UDP
 *
 * Packet payload layout (little-endian):
 *   float max_mag
 *   float input_vpp
 *   float fsr_voltage
 *   float pga_gain
 *   uint8 leak_detected
 *   uint16 block_scale[ceil(num_bins/FFT_PACKET_BLOCK_BINS)]
 *   uint8 bins_q8[num_bins]
 *
 * Bins are quantized per block to preserve low-level detail.
 * block_scale is each block's max, normalized to max_mag (0..65535).
 * bins_q8 are normalized to each block max (0..255).
 *
 * @param magnitudes Array of FFT magnitude values (Vpk)
 * @param num_bins Number of FFT bins to send
 * @param max_mag Maximum magnitude value in this FFT frame
 * @param vpp Input-referred peak-to-peak voltage (bottom channel)
 * @param fsr_voltage ADC full-scale (±V) for bottom channel
 * @param gain Current PGA gain for bottom channel
 * @param leak_detected True if leak sensor is triggered
 */
void network_send_fft_bot(const float *magnitudes, int num_bins,
                          float max_mag, float vpp,
                          float fsr_voltage, float gain,
                          bool leak_detected);

/**
 * Send top-antenna FFT magnitude data via UDP
 *
 * Packet format matches network_send_fft_bot().
 */
void network_send_fft_top(const float *magnitudes, int num_bins,
                          float max_mag, float vpp,
                          float fsr_voltage, float gain,
                          bool leak_detected);

/**
 * Check if Ethernet link is up and IP address is obtained.
 */
bool network_is_connected(void);

/**
 * Start HTTP server for runtime configuration (port 80).
 * Provides GET / (status page) and POST /ip (set target IP).
 * Must be called after network_udp_init().
 */
void network_start_http_server(void);

/**
 * Start the heartbeat listener task (non-blocking UDP on UDP_HEARTBEAT_PORT).
 * Must be called after network_udp_init().
 */
void network_start_heartbeat_listener(void);

/**
 * Get the tick count of the last received heartbeat packet.
 * Returns 0 if no heartbeat has ever been received.
 */
uint32_t network_get_last_heartbeat_tick(void);

#endif // NETWORK_H
