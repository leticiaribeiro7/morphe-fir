import numpy as np
import os

# Especificações do Filtro FIR Passa-Baixas
fs = 44100.0            # Taxa de amostragem (Hz)
fp = 2500.0             # Frequência de fim da banda de passagem (Hz)
f_stop = 4500.0         # Frequência de início da banda de rejeição (Hz)
ESCALA_Q1516 = 1 << 16  # Escala ponto fixo Q15.16

# Frequências angulares normalizadas (rad/amostra)
wp = 2 * np.pi * fp / fs
ws = 2 * np.pi * f_stop / fs
delta_w = ws - wp                   # Eq: Δω = ωs - ωp
wc = (wp + ws) / 2.0                # Frequência de corte ideal no centro da transição

# Fatores de largura de transição (última coluna da tabela de Oppenheim)
fatores_transicao = {
    "retangular": 1.81 * np.pi,
    "hanning":    5.01 * np.pi,
    "hamming":    6.27 * np.pi,
    "blackman":   9.19 * np.pi
}

def calcular_janela(nome, M):
    n = np.arange(0, M + 1)
    if nome == "retangular":
        # Eq. (7.60a)
        return np.ones(M + 1)
    elif nome == "hanning":
        # Eq. (7.60c)
        return 0.5 - 0.5 * np.cos(2 * np.pi * n / M)
    elif nome == "hamming":
        # Eq. (7.60d)
        return 0.54 - 0.46 * np.cos(2 * np.pi * n / M)
    elif nome == "blackman":
        # Eq. (7.60e)
        return 0.42 - 0.5 * np.cos(2 * np.pi * n / M) + 0.08 * np.cos(4 * np.pi * n / M)
    else:
        raise ValueError(f"Janela desconhecida: {nome}")

def resposta_impulso_ideal(wc, M):
    n = np.arange(0, M + 1)
    alpha = M / 2.0
    m = n - alpha
    # Evita divisão por zero em n = M/2
    hd = np.where(m == 0, wc / np.pi, np.sin(wc * m) / (np.pi * m))
    return hd

# Diretório de saída
out_dir = "Quartus" if os.path.isdir("Quartus") else "."

print(f"Δω = {delta_w:.4f} rad/amostra | fc = {(fp + f_stop)/2:.1f} Hz\n")

# 1. Calcula todas as janelas primeiro para descobrir o maior número de taps (Blackman)
resultados = {}
for nome, num_pi in fatores_transicao.items():
    M = int(np.ceil(num_pi / delta_w))
    # Garante M par para filtro FIR Tipo I (simétrico, atraso inteiro M/2)
    if M % 2 != 0:
        M += 1
        
    hd = resposta_impulso_ideal(wc, M)
    w = calcular_janela(nome, M)
    
    h_float = hd * w
    h_float = h_float / np.sum(h_float)  # Normaliza ganho unitário em DC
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