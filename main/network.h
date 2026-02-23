#ifndef NETWORK_H
#define NETWORK_H

#include <stdint.h>
#include <stdbool.h>

// =============================================================================
// Configuration
// =============================================================================
#define UDP_TARGET_IP   "192.168.1.100"
#define UDP_TARGET_PORT 5005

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
 * Send FFT magnitude data via UDP
 *
 * @param magnitudes Array of FFT magnitude values (Vpk)
 * @param num_bins Number of FFT bins to send
 * @param max_mag Maximum magnitude value (for scaling)
 * @param vpp Peak-to-peak voltage measurement (ADC1)
 * @param vpp2 Peak-to-peak voltage measurement (ADC2)
 * @param fsr_voltage_top ADC full-scale (±V) for top channel
 * @param fsr_voltage_bot ADC full-scale (±V) for bottom channel
 * @param gain_top Current PGA gain for top channel
 * @param gain_bot Current PGA gain for bottom channel
 * @param leak_detected True if leak sensor is triggered
 */
void network_send_fft(const float *magnitudes, int num_bins,
                      float max_mag, float vpp, float vpp2,
                      float fsr_voltage_top, float fsr_voltage_bot,
                      float gain_top, float gain_bot,
                      bool leak_detected);

#endif // NETWORK_H
