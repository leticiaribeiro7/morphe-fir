import numpy as np
import scipy.signal as signal
import os

# passo do platform designer: 2 memorias on chip - rams de entrada e saída pras 1024 amostras. 2 pios de controle pro handshake hps <-> fpga - start e done 



# Especificações do Filtro FIR (exemplo, vai ser mais que isso)
M = 31                  # Número de taps (coeficientes)
fs = 44100              # Taxa de amostragem (Hz)
fc = 4000               # Frequência de corte (Hz)
ESCALA_Q1516 = 1 << 16

janelas = {
    "retangular": "boxcar",
    "hamming": "hamming",
    "hanning": "hann",
    "blackman": "blackman"
}

# Se o script for executado da raiz do repositório, salva em 'Quartus/'
# Caso já esteja dentro da pasta Quartus/, salva no diretório atual '.'
if os.path.exists("Quartus") and os.path.isdir("Quartus"):
    out_dir = "Quartus"
else:
    out_dir = "."

for nome, win_type in janelas.items():
    h_float = signal.firwin(M, cutoff=fc, fs=fs, window=win_type) # ponto flutuante
    h_q1516 = np.round(h_float * ESCALA_Q1516).astype(np.int64) # ponto fixo que a placa vai usar
    
    filepath = os.path.join(out_dir, f"coef_{nome}.hex")
    with open(filepath, "w") as f:
        for val in h_q1516:
            val_hex = f"{int(val & 0xFFFFFFFF):08X}"
            f.write(f"{val_hex}\n")
    print(f"Gerado: {filepath}")