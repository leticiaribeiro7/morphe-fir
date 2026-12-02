/* processa_fir_hps.c -- filtra um .wav do pendrive no FIR da FPGA, todo no HPS.
 *
 * Fluxo (Problema 03, requisitos 1 a 4):
 *   1. Lendo:       le o .wav (mono; PCM 16/32 bits ou float 32 bits) do pendrive
 *                   montado no Linux do HPS e converte cada amostra para Q15.16.
 *   2. Processando: manda blocos de 1024 amostras para a RAM fir_in, sobe o
 *                   fir_start, espera o fir_done e le o bloco filtrado da fir_out
 *                   (o mesmo aperto de mao do handle_fft / handle_fir do servidor).
 *   3. Gravando:    grava saida_filtrada.wav no pendrive, float de 32 bits mono,
 *                   com o valor real de cada amostra que a FPGA calculou
 *                   (Q15.16 / 65536, exato para audio em [-1, 1)).
 *
 * A janela e o liga/desliga do filtro vem das chaves da placa (SW[2:1] e SW[0]).
 *
 * E o mesmo fluxo do opcode FIR_PENDRIVE do morphe_server (o botao do
 * aplicativo), pela linha de comando: a leitura, o laco de blocos e a gravacao
 * estao no fir_pendrive.h, compartilhado pelos dois.
 *
 * Compilar na placa (na pasta com os .h do Morphe):
 *     make processa_fir_hps
 * Usar (como root, com o bitstream do Morphe com FIR gravado; o pendrive e
 * montado sozinho em /mnt/pendrive se ainda nao estiver):
 *     ./processa_fir_hps [/mnt/pendrive/SinalRuidoso.wav] [/mnt/pendrive/saida_filtrada.wav]
 *     umount /mnt/pendrive      (antes de tirar o pendrive)
 *
 * Os enderecos saem do hps_0.h (gerado), nunca escritos a mao. Antes de tocar
 * a FPGA o programa confere, como o morphe_server, a assinatura MRPH (ou a
 * marca do morphe-up.sh) e o timestamp do sysid: acessar um endereco sem
 * componente trava o barramento da placa. */

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "address_map_arm.h"
#include "hps_0.h"
#include "morphe_config.h"
#include "fir_pendrive.h"

#if !defined(FIR_IN_BASE) || !defined(FIR_OUT_BASE) || !defined(FIR_START_BASE) || \
    !defined(FIR_DONE_BASE) || !defined(FIR_FASE_BASE) || !defined(SYSID_QSYS_BASE) || !defined(SYSID_QSYS_TIMESTAMP)
#error "hps_0.h sem o FIR: gere o soc_system e rode gen_hps_header.py"
#endif

#define BLOCO          MORPHE_FIR_N_MAX      /* 1024 amostras por bloco */
#define TIMEOUT_MS     1000                  /* um bloco leva ~8,5 ms (MAC sequencial, 407 taps) */

#define PAGINA         0x1000U
#define ARRED_PAG(x)   (((x) + PAGINA - 1U) & ~(PAGINA - 1U))
#define H2F_SPAN       ARRED_PAG(FIR_OUT_BASE + FIR_OUT_SPAN)
_Static_assert(H2F_SPAN <= FPGA_ONCHIP_SPAN + 1, "fir_out fora da janela h2f");
_Static_assert(FIR_IN_SPAN  >= BLOCO * 4, "fir_in menor que um bloco");
_Static_assert(FIR_OUT_SPAN >= BLOCO * 4, "fir_out menor que um bloco");
_Static_assert(FIR_START_BASE + 16 <= LW_BRIDGE_SPAN, "fir_start fora da janela lw");
_Static_assert(FIR_DONE_BASE  + 16 <= LW_BRIDGE_SPAN, "fir_done fora da janela lw");
_Static_assert(FIR_FASE_BASE  + 16 <= LW_BRIDGE_SPAN, "fir_fase fora da janela lw");

/* Os mesmos do morphe_server.c */
#define FPGAMGR_BASE       0xFF706000U
#define FPGAMGR_GPI        0x14U
#define MORPHE_ASSINATURA  0x4D525048U   /* "MRPH" */
#define MORPHE_MARCA_FPGA  "/var/run/morphe-fpga-preparada"

/* =======================================================================
 * FPGA
 * ======================================================================= */

static int                g_fd = -1;
static void              *g_h2f, *g_lw, *g_mgr, *g_sys;
static volatile int32_t  *g_fir_in, *g_fir_out;
static volatile uint32_t *g_start, *g_done;

/* Etapa nos displays de 7 segmentos (PIO fir_fase) */
static volatile uint32_t *g_fase;
static void fir_fase(uint32_t fase) {
    if (g_fase) *g_fase = fase;
}

static void fpga_fechar(void) {   /* o display fica com a ultima etapa (apagado ou erro) */
    if (g_h2f && g_h2f != MAP_FAILED) munmap(g_h2f, H2F_SPAN);
    if (g_lw  && g_lw  != MAP_FAILED) munmap(g_lw, LW_BRIDGE_SPAN);
    if (g_mgr && g_mgr != MAP_FAILED) munmap(g_mgr, PAGINA);
    if (g_sys && g_sys != MAP_FAILED) munmap(g_sys, PAGINA);
    if (g_fd >= 0) close(g_fd);
}

static int fpga_abrir(void) {
    g_fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (g_fd < 0) { perror("Erro ao abrir /dev/mem (rode como root)"); return -1; }

    /* A FPGA tem o bitstream do Morphe? */
    g_mgr = mmap(NULL, PAGINA, PROT_READ, MAP_SHARED, g_fd, FPGAMGR_BASE);
    struct stat st;
    int assinatura = g_mgr != MAP_FAILED &&
                     ((volatile uint32_t *) g_mgr)[FPGAMGR_GPI / 4] == MORPHE_ASSINATURA;
    if (!assinatura && stat(MORPHE_MARCA_FPGA, &st) != 0) {
        fprintf(stderr, "Erro: FPGA sem o bitstream do Morphe -- rode ./morphe-up.sh nesta placa\n");
        return -1;
    }

    g_sys = mmap(NULL, PAGINA, PROT_READ, MAP_SHARED, g_fd, LW_BRIDGE_BASE + SYSID_QSYS_BASE);
    if (g_sys == MAP_FAILED) { perror("Erro no mmap do sysid"); return -1; }
    uint32_t ts = ((volatile uint32_t *) g_sys)[1];
    if (ts != SYSID_QSYS_TIMESTAMP) {
        fprintf(stderr, "Erro: o bitstream na FPGA (sysid %u) nao e o deste programa (%u) -- "
                        "grave o .sof com o FIR\n", ts, SYSID_QSYS_TIMESTAMP);
        return -1;
    }

    /* mapeia as RAMs e os PIOs do FIR */
    g_h2f = mmap(NULL, H2F_SPAN, PROT_READ | PROT_WRITE, MAP_SHARED, g_fd, FPGA_ONCHIP_BASE);
    g_lw  = mmap(NULL, LW_BRIDGE_SPAN, PROT_READ | PROT_WRITE, MAP_SHARED, g_fd, LW_BRIDGE_BASE);
    if (g_h2f == MAP_FAILED || g_lw == MAP_FAILED) { perror("Erro no mmap das pontes"); return -1; }

    g_fir_in  = (volatile int32_t  *)((char *) g_h2f + FIR_IN_BASE);
    g_fir_out = (volatile int32_t  *)((char *) g_h2f + FIR_OUT_BASE);
    g_start   = (volatile uint32_t *)((char *) g_lw + FIR_START_BASE);
    g_done    = (volatile uint32_t *)((char *) g_lw + FIR_DONE_BASE);
    g_fase    = (volatile uint32_t *)((char *) g_lw + FIR_FASE_BASE);
    *g_start = 0;
    return 0;
}

static int esperar_done(int timeout_ms) {
    struct timespec t0, t;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    while ((*g_done & 0x1) == 0) {
        clock_gettime(CLOCK_MONOTONIC, &t);
        long ms = (t.tv_sec - t0.tv_sec) * 1000L + (t.tv_nsec - t0.tv_nsec) / 1000000L;
        if (ms >= timeout_ms) return -1;
        usleep(20);
    }
    return 0;
}

/* Um bloco de 1024 amostras pela FPGA: o mesmo aperto de mao do servidor
 * (start por borda; o done fica alto ate o start baixar). */
static int fir_bloco(const int32_t *x, int32_t *y) {
    for (int i = 0; i < BLOCO; i++) g_fir_in[i] = x[i];

    *g_start = 0;
    usleep(1);
    *g_start = 1;
    if (esperar_done(TIMEOUT_MS) < 0) {
        *g_start = 0;
        fprintf(stderr, "Erro: timeout esperando o fir_done\n");
        return -1;
    }
    for (int i = 0; i < BLOCO; i++) y[i] = g_fir_out[i];
    *g_start = 0;

    /* O fir.v baixa o done quando ve o start em 0: espera isso antes do
     * proximo bloco, para nao ler de novo a saida deste. */
    struct timespec t0, t;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    while (*g_done & 0x1) {
        clock_gettime(CLOCK_MONOTONIC, &t);
        if ((t.tv_sec - t0.tv_sec) * 1000L + (t.tv_nsec - t0.tv_nsec) / 1000000L >= TIMEOUT_MS) {
            fprintf(stderr, "Erro: o fir_done nao baixou depois do start = 0\n");
            return -1;
        }
        usleep(1);
    }
    return 0;
}

/* =======================================================================
 * main
 * ======================================================================= */

int main(int argc, char **argv) {
    const char *entrada = argc > 1 ? argv[1] : MORPHE_PENDRIVE_DIR "/SinalRuidoso.wav";
    const char *saida   = argc > 2 ? argv[2] : MORPHE_PENDRIVE_DIR "/" MORPHE_PENDRIVE_SAIDA;
    int ret = 1;
    int32_t *x = NULL, *y = NULL;
    char msg[256];

    if (fpga_abrir() < 0) goto erro;

    printf("[Lendo] %s\n", entrada);
    fir_fase(FIR_FASE_LENDO);

    /* Os caminhos padrao ficam no pendrive: monta se ainda nao estiver */
    if (argc <= 1 && fpd_montar(MORPHE_PENDRIVE_DIR, msg, sizeof msg) < 0) {
        fprintf(stderr, "Erro: %s\n", msg);
        goto erro;
    }
    fpd_info info;
    x = fpd_ler_wav(entrada, &info, msg, sizeof msg);
    if (!x) { fprintf(stderr, "Erro: %s\n", msg); goto erro; }
    printf("  %u amostras, %u Hz, %s %u bits\n", info.n, info.fs,
           info.formato == 3 ? "float" : "PCM", info.bits);

    y = malloc((size_t) info.n * sizeof *y);
    if (!y) { fprintf(stderr, "Erro: sem memoria\n"); goto erro; }

    printf("[Processando] %u blocos de %d amostras na FPGA\n",
           (info.n + BLOCO - 1) / BLOCO, BLOCO);
    fir_fase(FIR_FASE_PROCESSANDO);
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    if (fpd_processar(x, info.n, y, fir_bloco) < 0) goto erro;
    clock_gettime(CLOCK_MONOTONIC, &t1);
    printf("  %u amostras filtradas em %.1f ms\n", info.n,
           (t1.tv_sec - t0.tv_sec) * 1e3 + (t1.tv_nsec - t0.tv_nsec) / 1e6);

    printf("[Gravando] %s (float 32 bits, Q15.16 / 65536)\n", saida);
    fir_fase(FIR_FASE_GRAVANDO);
    if (fpd_gravar_wav(saida, y, info.n, info.fs, msg, sizeof msg) < 0) {
        fprintf(stderr, "Erro: %s\n", msg);
        goto erro;
    }

    printf("Concluido.\n");
    fir_fase(FIR_FASE_PARADO);
    ret = 0;
    goto fim;

erro:
    fprintf(stderr, "[Erro] processamento interrompido\n");
    fir_fase(FIR_FASE_ERRO);
fim:
    fpga_fechar();
    free(x);
    free(y);
    return ret;
}
