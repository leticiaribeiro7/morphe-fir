#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <string.h>

// Bases das pontes HPS-to-FPGA na Cyclone V (DE1-SoC)
#define LW_BRIDGE_BASE      0xFF200000
#define LW_BRIDGE_SPAN      0x00005000

#define H2F_BRIDGE_BASE     0xC0000000
#define H2F_BRIDGE_SPAN     0x00100000  // Cobre até 0x0005_0FFF (fir_out)

// Offsets exatos do soc_system.qsys
#define FIR_DONE_OFFSET     0x00000000
#define FIR_START_OFFSET    0x00000130
#define FIR_IN_OFFSET       0x00040000
#define FIR_OUT_OFFSET      0x00050000

#define BLOCK_SIZE          1024

int main(int argc, char *argv[]) {
    const char *arquivo_in  = "/tmp/blocos_entrada_q1516.bin";
    const char *arquivo_out = "/tmp/blocos_saida_q1516.bin";

    if (argc >= 3) {
        arquivo_in  = argv[1];
        arquivo_out = argv[2];
    }

    // 1. Abre /dev/mem para acesso físico à FPGA
    int fd_mem = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd_mem < 0) {
        perror("Erro ao abrir /dev/mem (execute com sudo)");
        return 1;
    }

    // 2. Mapeia Ponte Lightweight (PIOs de controle: start e done)
    void *lw_virtual = mmap(NULL, LW_BRIDGE_SPAN, PROT_READ | PROT_WRITE, MAP_SHARED, fd_mem, LW_BRIDGE_BASE);
    if (lw_virtual == MAP_FAILED) {
        perror("Erro no mmap da ponte Lightweight");
        close(fd_mem);
        return 1;
    }

    // 3. Mapeia Ponte H2F Full (Memórias fir_in e fir_out)
    void *h2f_virtual = mmap(NULL, H2F_BRIDGE_SPAN, PROT_READ | PROT_WRITE, MAP_SHARED, fd_mem, H2F_BRIDGE_BASE);
    if (h2f_virtual == MAP_FAILED) {
        perror("Erro no mmap da ponte H2F");
        munmap(lw_virtual, LW_BRIDGE_SPAN);
        close(fd_mem);
        return 1;
    }

    volatile uint32_t *fir_done  = (volatile uint32_t *)((uint8_t *)lw_virtual + FIR_DONE_OFFSET);
    volatile uint32_t *fir_start = (volatile uint32_t *)((uint8_t *)lw_virtual + FIR_START_OFFSET);
    volatile int32_t  *fir_in    = (volatile int32_t  *)((uint8_t *)h2f_virtual + FIR_IN_OFFSET);
    volatile int32_t  *fir_out   = (volatile int32_t  *)((uint8_t *)h2f_virtual + FIR_OUT_OFFSET);

    // Garante start em 0 antes de iniciar
    *fir_start = 0;

    // 4. Abre arquivos binários de entrada e saída
    FILE *fin = fopen(arquivo_in, "rb");
    if (!fin) {
        perror("Erro ao abrir arquivo binário de entrada");
        goto cleanup;
    }

    FILE *fout = fopen(arquivo_out, "wb");
    if (!fout) {
        perror("Erro ao criar arquivo binário de saída");
        fclose(fin);
        goto cleanup;
    }

    int32_t buffer_in[BLOCK_SIZE];
    int32_t buffer_out[BLOCK_SIZE];
    size_t bloco_idx = 0;

    printf("Iniciando processamento FIR na FPGA...\n");

    // 5. Loop bloco a bloco (345 blocos de 1024 amostras)
    while (fread(buffer_in, sizeof(int32_t), BLOCK_SIZE, fin) == BLOCK_SIZE) {
        // A. Envia 1024 amostras para a RAM fir_in da FPGA
        for (int i = 0; i < BLOCK_SIZE; i++) {
            fir_in[i] = buffer_in[i];
        }

        // B. Pulsa fir_start (borda de subida detectada no fir.v)
        *fir_start = 1;

        // C. Aguarda a máquina de estados da FPGA sinalizar fir_done == 1
        while ((*fir_done & 0x1) == 0) {
            // Busy-wait curto (1024 amostras a 50 MHz levam ~120 microssegundos)
        }

        // D. Lê as 1024 amostras filtradas da RAM fir_out
        for (int i = 0; i < BLOCK_SIZE; i++) {
            buffer_out[i] = fir_out[i];
        }

        // E. Retorna fir_start para 0 para a FSM voltar a S_IDLE
        *fir_start = 0;
        while ((*fir_done & 0x1) != 0) {
            // Aguarda done baixar antes do próximo bloco
        }

        // F. Grava o bloco filtrado no arquivo de saída
        fwrite(buffer_out, sizeof(int32_t), BLOCK_SIZE, fout);
        bloco_idx++;
    }

    printf("Concluido! Total de blocos processados na FPGA: %zu (%zu amostras)\n",
           bloco_idx, bloco_idx * BLOCK_SIZE);

    fclose(fin);
    fclose(fout);

cleanup:
    munmap(h2f_virtual, H2F_BRIDGE_SPAN);
    munmap(lw_virtual, LW_BRIDGE_SPAN);
    close(fd_mem);
    return 0;
}