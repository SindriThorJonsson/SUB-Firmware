import matplotlib.pyplot as plt
import numpy as np
import csv

col1 = []
col2 = []

with open('dump.csv', 'r') as f:
    reader = csv.reader(f)
    for row in reader:
        col1.append(int(row[0]))
        col2.append(int(row[1]))

col1 = np.array(col1)
col2 = np.array(col2)

# Sampling parameters
dt = 20e-6  # 20 microseconds
fs = 1 / dt  # Sampling frequency (50 kHz)
n = len(col1)

# Compute FFT
fft1 = np.fft.fft(col1)
fft3 = np.fft.fft(col2)

# Frequency axis (only positive frequencies)
freqs = np.fft.fftfreq(n, dt)[:n//2]

# Magnitude (only positive frequencies)
mag1 = np.abs(fft1)[:n//2] * 2 / n
mag3 = np.abs(fft3)[:n//2] * 2 / n

# Find dominant frequencies (top 5 peaks, excluding DC)
num_peaks = 5

# Skip index 0 (DC component)
mag1_no_dc = mag1[1:]
mag3_no_dc = mag3[1:]
freqs_no_dc = freqs[1:]

# Column 1 dominant frequencies
indices1 = np.argsort(mag1_no_dc)[::-1][:num_peaks]
print("Column 1 dominant frequencies:")
for i in indices1:
    print(f"  {freqs_no_dc[i]:.2f} Hz ({freqs_no_dc[i]/1000:.3f} kHz) - Magnitude: {mag1_no_dc[i]:.2f}")

# Column 3 dominant frequencies
indices3 = np.argsort(mag3_no_dc)[::-1][:num_peaks]
print("\nColumn 3 dominant frequencies:")
for i in indices3:
    print(f"  {freqs_no_dc[i]:.2f} Hz ({freqs_no_dc[i]/1000:.3f} kHz) - Magnitude: {mag3_no_dc[i]:.2f}")

# Time domain plot
plt.figure()
samples = range(len(col1))
plt.plot(samples, col1, label='Column 1')
plt.plot(samples, col2, label='Column 3')
plt.xlabel('Sample Number')
plt.ylabel('Value')
plt.legend()
plt.title('Raw Data')

# FFT plot
plt.figure()
plt.plot(freqs_no_dc / 1000, mag1_no_dc, label='Column 1')
plt.plot(freqs_no_dc / 1000, mag3_no_dc, label='Column 3')
plt.xlabel('Frequency (kHz)')
plt.ylabel('Magnitude')
plt.legend()
plt.title('FFT of Data')

plt.show()