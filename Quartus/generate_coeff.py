import numpy as np
import scipy.signal as signal
import os

# Especificações do Filtro FIR Passa-Baixas (todas em Hz)
fs = 44100.0            # Taxa de amostragem (Hz)
fp = 3000.0             # Frequência de fim da banda de passagem (Hz)
f_stop = 3500.0         # Frequência de início da banda de rejeição (Hz)
ESCALA_Q1516 = 1 << 16  # Escala ponto fixo Q15.16

delta_f = f_stop - fp           # Largura da faixa de transição (Hz)
fc = (fp + f_stop) / 2.0        # Frequência de corte ideal no centro da transição (Hz)

# Para cada janela: (nome da janela no scipy.signal, fator A da tabela de Oppenheim).
# A tabela dá Δω = A·π/M; como Δω = 2π·Δf/fs, em Hz fica Δf = A·fs/(2M),
# ou seja, M = A·fs / (2·Δf).
janelas = {
    "retangular": ("boxcar",   1.81),
    "hanning":    ("hann",     5.01),
    "hamming":    ("hamming",  6.27),
    "blackman":   ("blackman", 9.19),
}

# Diretório de saída
out_dir = "Quartus" if os.path.isdir("Quartus") else "."

print(f"fp = {fp:.1f} Hz | f_stop = {f_stop:.1f} Hz | Δf = {delta_f:.1f} Hz | fc = {fc:.1f} Hz\n")

# 1. Calcula o M de cada janela e projeta o filtro com a janela pronta do scipy
resultados = {}
for nome, (win_type, A) in janelas.items():
    M = int(np.ceil(A * fs / (2.0 * delta_f)))
    # Garante M par para filtro FIR Tipo I (simétrico, atraso inteiro M/2)
    if M % 2 != 0:
        M += 1

    # firwin: sinc ideal com corte fc, deslocado de M/2, multiplicado pela janela
    # de M+1 pontos e normalizado para ganho unitário em DC
    h_float = signal.firwin(M + 1, cutoff=fc, fs=fs, window=win_type)
    resultados[nome] = (M, h_float)

MAX_TAPS = max(len(h) for _, h in resultados.values())
print(f"Configure no Verilog (ghrd_top.v): localparam FIR_NUM_TAPS = {MAX_TAPS};\n")

# 2. Aplica zero-padding até MAX_TAPS e salva os arquivos .hex em Q15.16
for nome, (M, h_float) in resultados.items():
    num_taps_reais = M + 1
    h_padded = np.pad(h_float, (0, MAX_TAPS - num_taps_reais), mode="constant")
    h_q1516 = np.round(h_padded * ESCALA_Q1516).astype(np.int64)

    filepath = os.path.join(out_dir, f"coef_{nome}.hex")
    with open(filepath, "w") as f:
        for val in h_q1516:
            val_hex = f"{int(val & 0xFFFFFFFF):08X}"
            f.write(f"{val_hex}\n")

    print(f"Janela {nome:<10} -> M = {M:<3} | Taps reais = {num_taps_reais:<3} | Padded = {MAX_TAPS} | Arquivo: {filepath}")
