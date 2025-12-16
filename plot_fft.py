import pandas as pd
import matplotlib.pyplot as plt

df = pd.read_csv('bins.csv')

plt.figure(figsize=(12, 6))
plt.plot(df['freq_hz'], df['magnitude'], linewidth=0.5)
plt.xlabel('Frequency (Hz)')
plt.ylabel('Magnitude')
plt.title('FFT Spectrum (0-10 kHz)')
plt.grid(True, alpha=0.3)
plt.xlim(0, 10000)
plt.tight_layout()
plt.show()
