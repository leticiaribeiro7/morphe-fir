import os
import sys
import socket
import struct
import numpy as np
from scipy.io import wavfile

# Parâmetros alinhados com o hardware (ghrd_top.v) e protocolo Morphe
BLOCK_SIZE   = 1024
ESCALA_Q1516 = 1 << 16  # 65536
INT32_MIN    = -(1 << 31)
INT32_MAX    = (1 << 31) - 1

OP_FIR       = 10
DTYPE_INT32  = 1
MAGIC_REQ    = 0x4D52504D  # 'MRPM'
VERSION      = 1


def carregar_sinal(caminho_arquivo: str) -> tuple[np.ndarray, int]:
    """Lê o sinal ruidoso (.wav) e normaliza para float64 em [-1.0, 1.0]."""
    if not os.path.exists(caminho_arquivo):
        raise FileNotFoundError(f"Arquivo não encontrado: {caminho_arquivo}")

    fs, dados = wavfile.read(caminho_arquivo)
    if dados.ndim > 1:
        dados = dados[:, 0]

    if dados.dtype == np.int16:
        sinal_float = dados.astype(np.float64) / 32768.0
    elif dados.dtype == np.int32:
        sinal_float = dados.astype(np.float64) / 2147483648.0
    elif dados.dtype == np.uint8:
        sinal_float = (dados.astype(np.float64) - 128.0) / 128.0
    else:
        sinal_float = dados.astype(np.float64)

    return sinal_float, int(fs)


def float_para_q1516(x: np.ndarray) -> np.ndarray:
    """Converte vetor float64 para int32 em ponto fixo Q15.16 com saturação."""
    escalado = np.round(x * ESCALA_Q1516)
    saturado = np.clip(escalado, INT32_MIN, INT32_MAX)
    return saturado.astype(np.int32)


def fatiar_em_blocos(sinal_q1516: np.ndarray, tamanho_bloco: int = BLOCK_SIZE) -> list[np.ndarray]:
    """Divide o vetor Q15.16 em blocos de 1024 amostras com zero-padding no último."""
    total_amostras = sinal_q1516.size
    num_blocos = int(np.ceil(total_amostras / tamanho_bloco))
    blocos = []

    for i in range(num_blocos):
        inicio = i * tamanho_bloco
        fim = inicio + tamanho_bloco
        fatia = sinal_q1516[inicio:fim]

        if fatia.size < tamanho_bloco:
            fatia = np.pad(fatia, (0, tamanho_bloco - fatia.size), mode="constant")

        blocos.append(fatia)

    return blocos


def enviar_bloco_tcp(sock: socket.socket, bloco_q1516: np.ndarray) -> np.ndarray:
    """Envia 1 bloco de 1024 amostras para o servidor C na placa e recebe o bloco filtrado."""
    n = bloco_q1516.size
    hdr = struct.pack(">IHHHHII", MAGIC_REQ, VERSION, OP_FIR, DTYPE_INT32, 0, n, 0)
    payload = bloco_q1516.astype(">i4").tobytes()
    sock.sendall(hdr + payload)

    resp_hdr = b""
    while len(resp_hdr) < 20:
        chunk = sock.recv(20 - len(resp_hdr))
        if not chunk:
            raise ConnectionError("Conexão encerrada pelo servidor ao ler cabeçalho")
        resp_hdr += chunk

    magic, ver, op, dtype, status, n_out, extra = struct.unpack(">IHHHHII", resp_hdr)
    if status != 0:
        err_msg = sock.recv(n_out).decode("utf-8", errors="replace")
        raise RuntimeError(f"Erro retornado pela FPGA (status {status}): {err_msg}")

    expected_bytes = n_out * 4
    resp_data = b""
    while len(resp_data) < expected_bytes:
        chunk = sock.recv(expected_bytes - len(resp_data))
        if not chunk:
            raise ConnectionError("Conexão encerrada pelo servidor ao ler amostras")
        resp_data += chunk

    return np.frombuffer(resp_data, dtype=">i4")


if __name__ == "__main__":
    # Uso: python3 processa_pendrive_fir.py <NomeJanela> <IP_da_Placa>
    nome_janela = sys.argv[1] if len(sys.argv) > 1 else "Retangular"
    ip_placa    = sys.argv[2] if len(sys.argv) > 2 else "127.0.0.1"
    porta_placa = 5000

    PASTA_PROJETO   = "/home/alunopds/Documentos/Alana_Leticia/morphe-fir-modulo-teste"
    arquivo_entrada = os.path.join(PASTA_PROJETO, "SinalRuidoso.wav")
    arquivo_saida   = os.path.join(PASTA_PROJETO, f"SinalFiltrado_{nome_janela}.wav")

    # 1. Lê e fatia o sinal ruidoso
    sinal_float, fs = carregar_sinal(arquivo_entrada)
    total_amostras  = sinal_float.size
    sinal_q1516     = float_para_q1516(sinal_float)
    blocos          = fatiar_em_blocos(sinal_q1516, BLOCK_SIZE)

    print(f"[{nome_janela}] Enviando {len(blocos)} blocos para {ip_placa}:{porta_placa}...")

    # 2. Envia cada bloco para a FPGA via servidor C e recolhe a saída filtrada
    blocos_filtrados = []
    for bloco in blocos:
        with socket.create_connection((ip_placa, porta_placa), timeout=5.0) as s:
            y_bloco = enviar_bloco_tcp(s, bloco)
            blocos_filtrados.append(y_bloco)

    # 3. Reconstrói o sinal, corta os zeros do padding e salva o .wav limpo no disco
    saida_completa  = np.concatenate(blocos_filtrados)[:total_amostras]
    sinal_out_float = np.clip(saida_completa.astype(np.float64) / ESCALA_Q1516, -1.0, 1.0)
    sinal_out_int16 = np.round(sinal_out_float * 32767.0).astype(np.int16)

    wavfile.write(arquivo_saida, fs, sinal_out_int16)
    print(f"[{nome_janela}] Concluído! Áudio limpo salvo em: {arquivo_saida}")