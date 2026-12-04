import numpy as np
import matplotlib.pyplot as plt
from scipy.io import wavfile

taxa_amostragem, dados = wavfile.read("SinalRuidoso.wav")

# Se o áudio for estéreo, converte para mono
if dados.ndim > 1:
    dados = dados.mean(axis=1)

# fft
n = len(dados)
fft_valores = np.fft.rfft(dados)
frequencias = np.fft.rfftfreq(n, d=1/taxa_amostragem)
magnitudes = np.abs(fft_valores)

magnitudes_db = 20 * np.log10(magnitudes)

# plota espectro de frequências
plt.figure(figsize=(10, 4))
plt.plot(frequencias, magnitudes_db)
plt.title("Espectro de Frequências")
plt.xlabel("Frequência (Hz)")
plt.ylabel("Magnitude")
plt.grid(True)
plt.tight_layout()
plt.show()