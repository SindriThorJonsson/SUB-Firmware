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
 * @param magnitudes Array of FFT magnitude values (Vpk)
 * @param num_bins Number of FFT bins to send
 * @param max_mag Maximum magnitude value (for scaling)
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

#endif // NETWORK_H
