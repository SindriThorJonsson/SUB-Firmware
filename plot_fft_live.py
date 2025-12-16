import serial
import matplotlib.pyplot as plt
import numpy as np
import sys

# Configuration
COM_PORT = 'COM21'  # Change this to your port
BAUD_RATE = 115200
NUM_BINS = 819  # Number of bins for 0-10kHz
MAX_FREQ = 10000

def main():
    port = sys.argv[1] if len(sys.argv) > 1 else COM_PORT

    print(f"Connecting to {port} at {BAUD_RATE} baud...")
    ser = serial.Serial(port, BAUD_RATE, timeout=1)

    # Generate frequency axis (constant)
    freq_data = np.linspace(0, MAX_FREQ, NUM_BINS)

    # Set up live plot
    plt.ion()
    fig, ax = plt.subplots(figsize=(12, 6))
    line, = ax.plot(freq_data, np.zeros(NUM_BINS), linewidth=0.5)
    ax.set_xlabel('Frequency (Hz)')
    ax.set_ylabel('Magnitude')
    ax.set_title('FFT Spectrum (0-10 kHz) - Live')
    ax.set_xlim(0, MAX_FREQ)
    ax.set_ylim(0, 1)
    ax.grid(True, alpha=0.3)

    print("Waiting for data...")
    frame_count = 0

    try:
        while True:
            line_bytes = ser.readline()
            if not line_bytes:
                continue

            try:
                line_str = line_bytes.decode('utf-8').strip()
            except UnicodeDecodeError:
                continue

            # Look for frame starting with #
            if not line_str.startswith('#'):
                continue

            # Parse: #max_mag,mag0,mag1,mag2,...
            try:
                parts = line_str[1:].split(',')  # Skip the # and split
                if len(parts) < NUM_BINS:
                    print(f"Short frame: {len(parts)} values")
                    continue

                max_mag = float(parts[0])
                raw_mags = [int(p) for p in parts[1:NUM_BINS+1]]

                # Scale back to original magnitudes
                scale = max_mag / 65535.0 if max_mag > 0 else 1.0
                magnitudes = [val * scale for val in raw_mags]

                # Update plot
                line.set_ydata(magnitudes)
                ax.set_ylim(0, max_mag * 1.1 if max_mag > 0 else 1)
                fig.canvas.draw()
                fig.canvas.flush_events()

                frame_count += 1
                print(f"Frame {frame_count}: {len(magnitudes)} bins, max = {max_mag:.1f}")

            except (ValueError, IndexError) as e:
                print(f"Parse error: {e}")
                continue

    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        ser.close()
        plt.ioff()
        plt.show()

if __name__ == "__main__":
    main()
