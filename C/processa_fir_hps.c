/* processa_fir_hps.c -- filtra um .wav do pendrive no FIR da FPGA, todo no HPS.
 *
 * Fluxo (Problema 03, requisitos 1 a 4):
 *   1. Lendo:       le o .wav (mono; PCM 16/32 bits ou float 32 bits) do pendrive
 *                   montado no Linux do HPS e converte cada amostra para Q15.16.
 *   2. Processando: manda blocos de 1024 amostras para a RAM fir_in, sobe o
 *                   fir_start, espera o fir_done e le o bloco filtrado da fir_out
 *                   (o mesmo aperto de mao do handle_fft / handle_fir do servidor).
 *   3. Gravando:    grava saida_filtrada.wav no pendrive, PCM de 32 bits mono, com
 *                   cada amostra no formato Q15.16 exatamente como a FPGA calculou
 *                   (valor real = amostra / 65536).
 *
 * A janela e o liga/desliga do filtro vem das chaves da placa (SW[2:1] e SW[0]).
 *
 * Compilar na placa (na pasta com os .h do Morphe):
 *     make processa_fir_hps
 * Usar (como root, com o bitstream do Morphe com FIR gravado):
 *     mount /dev/sda1 /mnt/pendrive
 *     ./processa_fir_hps [/mnt/pendrive/SinalRuidoso.wav] [/mnt/pendrive/saida_filtrada.wav]
 *     umount /mnt/pendrive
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

#if !defined(FIR_IN_BASE) || !defined(FIR_OUT_BASE) || !defined(FIR_START_BASE) || \
    !defined(FIR_DONE_BASE) || !defined(SYSID_QSYS_BASE) || !defined(SYSID_QSYS_TIMESTAMP)
#error "hps_0.h sem o FIR: gere o soc_system e rode gen_hps_header.py"
#endif

#define BLOCO          MORPHE_FIR_N_MAX      /* 1024 amostras por bloco */
#define ESCALA_Q1516   65536.0
#define TIMEOUT_MS     1000                  /* um bloco leva ~0,2 ms */

#define PAGINA         0x1000U
#define ARRED_PAG(x)   (((x) + PAGINA - 1U) & ~(PAGINA - 1U))
#define H2F_SPAN       ARRED_PAG(FIR_OUT_BASE + FIR_OUT_SPAN)
_Static_assert(H2F_SPAN <= FPGA_ONCHIP_SPAN + 1, "fir_out fora da janela h2f");
_Static_assert(FIR_IN_SPAN  >= BLOCO * 4, "fir_in menor que um bloco");
_Static_assert(FIR_OUT_SPAN >= BLOCO * 4, "fir_out menor que um bloco");
_Static_assert(FIR_START_BASE + 16 <= LW_BRIDGE_SPAN, "fir_start fora da janela lw");
_Static_assert(FIR_DONE_BASE  + 16 <= LW_BRIDGE_SPAN, "fir_done fora da janela lw");

/* Os mesmos do morphe_server.c */
#define FPGAMGR_BASE       0xFF706000U
#define FPGAMGR_GPI        0x14U
#define MORPHE_ASSINATURA  0x4D525048U   /* "MRPH" */
#define MORPHE_MARCA_FPGA  "/var/run/morphe-fpga-preparada"

/* =======================================================================
 * WAV
 * ======================================================================= */

static uint16_t le16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void put16(uint8_t *p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
static void put32(uint8_t *p, uint32_t v) {
    p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF; p[2] = (v >> 16) & 0xFF; p[3] = v >> 24;
}

/* Converte um valor real para Q15.16 com saturacao. llrint arredonda para o
 * par mais proximo, igual ao np.round do Python, para a referencia bater. */
static int32_t para_q1516(double x) {
    double v = x * ESCALA_Q1516;
    if (v >=  2147483647.0) return INT32_MAX;
    if (v <= -2147483648.0) return INT32_MIN;
    return (int32_t) llrint(v);
}

/* Le o .wav inteiro e devolve as amostras ja em Q15.16 (malloc).
 * Inteiros sao normalizados para [-1, 1) e float e usado como esta, como no
 * processamento de referencia em Python. Devolve NULL em erro. */
static int32_t *ler_wav_q1516(const char *caminho, uint32_t *n_out, uint32_t *fs_out) {
    FILE *f = fopen(caminho, "rb");
    if (!f) { fprintf(stderr, "Erro: nao abriu %s: %s\n", caminho, strerror(errno)); return NULL; }

    uint8_t riff[12];
    if (fread(riff, 1, 12, f) != 12 || memcmp(riff, "RIFF", 4) || memcmp(riff + 8, "WAVE", 4)) {
        fprintf(stderr, "Erro: %s nao e um arquivo WAV\n", caminho);
        fclose(f); return NULL;
    }

    uint16_t formato = 0, canais = 0, bits = 0;
    uint32_t fs = 0, data_bytes = 0;
    int tem_fmt = 0, tem_data = 0;
    uint8_t ch[8];

    while (!tem_data && fread(ch, 1, 8, f) == 8) {
        uint32_t tam = le32(ch + 4);
        if (!memcmp(ch, "fmt ", 4)) {
            uint8_t fmt[40] = {0};
            uint32_t ler = tam < sizeof fmt ? tam : sizeof fmt;
            if (tam < 16 || fread(fmt, 1, ler, f) != ler) break;
            if (tam > ler) fseek(f, (long)(tam - ler), SEEK_CUR);
            formato = le16(fmt + 0);
            canais  = le16(fmt + 2);
            fs      = le32(fmt + 4);
            bits    = le16(fmt + 14);
            if (formato == 0xFFFE && tam >= 26) formato = le16(fmt + 24);   /* WAVE_FORMAT_EXTENSIBLE */
            tem_fmt = 1;
        } else if (!memcmp(ch, "data", 4)) {
            data_bytes = tam;
            tem_data = 1;
        } else {
            fseek(f, (long)(tam + (tam & 1)), SEEK_CUR);   /* chunk desconhecido (+ byte de alinhamento) */
        }
    }

    if (!tem_fmt || !tem_data) {
        fprintf(stderr, "Erro: %s sem os blocos 'fmt ' e 'data'\n", caminho);
        fclose(f); return NULL;
    }
    if (canais != 1) {
        fprintf(stderr, "Erro: o WAV tem %u canais; o filtro espera mono\n", canais);
        fclose(f); return NULL;
    }
    if (!((formato == 1 && (bits == 16 || bits == 32)) || (formato == 3 && bits == 32))) {
        fprintf(stderr, "Erro: formato WAV nao suportado (formato %u, %u bits). "
                        "Use PCM 16/32 bits ou float 32 bits\n", formato, bits);
        fclose(f); return NULL;
    }

    uint32_t bps = bits / 8;
    uint32_t n = data_bytes / bps;
    uint8_t *bruto = malloc(data_bytes ? data_bytes : 1);
    int32_t *q = malloc((size_t)(n ? n : 1) * sizeof *q);
    if (!bruto || !q) { fprintf(stderr, "Erro: sem memoria\n"); free(bruto); free(q); fclose(f); return NULL; }

    size_t lidos = fread(bruto, 1, data_bytes, f);
    fclose(f);
    if (lidos < data_bytes) {
        n = (uint32_t)(lidos / bps);
        fprintf(stderr, "Aviso: arquivo truncado, usando %u amostras\n", n);
    }

    for (uint32_t i = 0; i < n; i++) {
        const uint8_t *p = bruto + (size_t)i * bps;
        double x;
        if (formato == 3) {
            uint32_t b = le32(p); float v; memcpy(&v, &b, 4); x = v;
        } else if (bits == 16) {
            x = (int16_t) le16(p) / 32768.0;
        } else {
            x = (int32_t) le32(p) / 2147483648.0;
        }
        q[i] = para_q1516(x);
    }
    free(bruto);

    printf("  %s: %u amostras, %u Hz, %s %u bits\n", caminho, n, fs,
           formato == 3 ? "float" : "PCM", bits);
    *n_out = n;
    *fs_out = fs;
    return q;
}

/* Grava PCM de 32 bits mono com as amostras Q15.16 como inteiros. */
static int gravar_wav_q1516(const char *caminho, const int32_t *y, uint32_t n, uint32_t fs) {
    FILE *f = fopen(caminho, "wb");
    if (!f) { fprintf(stderr, "Erro: nao criou %s: %s\n", caminho, strerror(errno)); return -1; }

    uint32_t data_bytes = n * 4;
    uint8_t h[44];
    memcpy(h, "RIFF", 4);      put32(h + 4, 36 + data_bytes);
    memcpy(h + 8, "WAVE", 4);
    memcpy(h + 12, "fmt ", 4); put32(h + 16, 16);
    put16(h + 20, 1);          /* PCM */
    put16(h + 22, 1);          /* mono */
    put32(h + 24, fs);
    put32(h + 28, fs * 4);     /* bytes por segundo */
    put16(h + 32, 4);          /* bytes por amostra */
    put16(h + 34, 32);         /* bits por amostra */
    memcpy(h + 36, "data", 4); put32(h + 40, data_bytes);

    int ok = fwrite(h, 1, sizeof h, f) == sizeof h;
    uint8_t buf[4 * BLOCO];
    for (uint32_t i = 0; ok && i < n; i += BLOCO) {
        uint32_t k = (n - i < BLOCO) ? n - i : BLOCO;
        for (uint32_t j = 0; j < k; j++) put32(buf + 4 * j, (uint32_t) y[i + j]);
        ok = fwrite(buf, 4, k, f) == k;
    }
    /* No pendrive o dado so esta seguro depois do fsync */
    ok = ok && fflush(f) == 0 && fsync(fileno(f)) == 0;
    if (fclose(f) != 0) ok = 0;
    if (!ok) fprintf(stderr, "Erro: falha ao gravar %s: %s\n", caminho, strerror(errno));
    return ok ? 0 : -1;
}

/* =======================================================================
 * FPGA
 * ======================================================================= */

static int                g_fd = -1;
static void              *g_h2f, *g_lw, *g_mgr, *g_sys;
static volatile int32_t  *g_fir_in, *g_fir_out;
static volatile uint32_t *g_start, *g_done;

static void fpga_fechar(void) {
    if (g_start) *g_start = 0;
    if (g_h2f && g_h2f != MAP_FAILED) munmap(g_h2f, H2F_SPAN);
    if (g_lw  && g_lw  != MAP_FAILED) munmap(g_lw, LW_BRIDGE_SPAN);
    if (g_mgr && g_mgr != MAP_FAILED) munmap(g_mgr, PAGINA);
    if (g_sys && g_sys != MAP_FAILED) munmap(g_sys, PAGINA);
    if (g_fd >= 0) close(g_fd);
}

static int fpga_abrir(void) {
    g_fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (g_fd < 0) { perror("Erro ao abrir /dev/mem (rode como root)"); return -1; }

    /* 1. A FPGA tem o bitstream do Morphe? O GPI do FPGA manager e do HPS:
     *    le-lo e seguro com qualquer bitstream. */
    g_mgr = mmap(NULL, PAGINA, PROT_READ, MAP_SHARED, g_fd, FPGAMGR_BASE);
    struct stat st;
    int assinatura = g_mgr != MAP_FAILED &&
                     ((volatile uint32_t *) g_mgr)[FPGAMGR_GPI / 4] == MORPHE_ASSINATURA;
    if (!assinatura && stat(MORPHE_MARCA_FPGA, &st) != 0) {
        fprintf(stderr, "Erro: FPGA sem o bitstream do Morphe -- rode ./morphe-up.sh nesta placa\n");
        return -1;
    }

    /* 2. E o bitstream deste hps_0.h (o que tem o FIR)? */
    g_sys = mmap(NULL, PAGINA, PROT_READ, MAP_SHARED, g_fd, LW_BRIDGE_BASE + SYSID_QSYS_BASE);
    if (g_sys == MAP_FAILED) { perror("Erro no mmap do sysid"); return -1; }
    uint32_t ts = ((volatile uint32_t *) g_sys)[1];
    if (ts != SYSID_QSYS_TIMESTAMP) {
        fprintf(stderr, "Erro: o bitstream na FPGA (sysid %u) nao e o deste programa (%u) -- "
                        "grave o .sof com o FIR\n", ts, SYSID_QSYS_TIMESTAMP);
        return -1;
    }

    /* 3. So agora mapeia as RAMs e os PIOs do FIR */
    g_h2f = mmap(NULL, H2F_SPAN, PROT_READ | PROT_WRITE, MAP_SHARED, g_fd, FPGA_ONCHIP_BASE);
    g_lw  = mmap(NULL, LW_BRIDGE_SPAN, PROT_READ | PROT_WRITE, MAP_SHARED, g_fd, LW_BRIDGE_BASE);
    if (g_h2f == MAP_FAILED || g_lw == MAP_FAILED) { perror("Erro no mmap das pontes"); return -1; }

    g_fir_in  = (volatile int32_t  *)((char *) g_h2f + FIR_IN_BASE);
    g_fir_out = (volatile int32_t  *)((char *) g_h2f + FIR_OUT_BASE);
    g_start   = (volatile uint32_t *)((char *) g_lw + FIR_START_BASE);
    g_done    = (volatile uint32_t *)((char *) g_lw + FIR_DONE_BASE);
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
    return 0;
}

/* =======================================================================
 * main
 * ======================================================================= */

int main(int argc, char **argv) {
    const char *entrada = argc > 1 ? argv[1] : "/mnt/pendrive/SinalRuidoso.wav";
    const char *saida   = argc > 2 ? argv[2] : "/mnt/pendrive/saida_filtrada.wav";
    int ret = 1;
    int32_t *x = NULL, *y = NULL;

    printf("[Lendo] %s\n", entrada);
    uint32_t n = 0, fs = 0;
    x = ler_wav_q1516(entrada, &n, &fs);
    if (!x) goto erro;
    if (n == 0) { fprintf(stderr, "Erro: WAV sem amostras\n"); goto erro; }

    y = malloc((size_t) n * sizeof *y);
    if (!y) { fprintf(stderr, "Erro: sem memoria\n"); goto erro; }

    if (fpga_abrir() < 0) goto erro;

    uint32_t n_blocos = (n + BLOCO - 1) / BLOCO;
    printf("[Processando] %u blocos de %d amostras na FPGA\n", n_blocos, BLOCO);

    static int32_t bx[BLOCO], by[BLOCO];
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);

    /* O registrador de deslocamento do FIR so zera no reset e guarda o fim da
     * rodada anterior. Um bloco de zeros (1024 > numero de taps) o esvazia, e a
     * saida passa a valer y = h * x com condicao inicial nula (zeros na borda). */
    memset(bx, 0, sizeof bx);
    if (fir_bloco(bx, by) < 0) goto erro;

    for (uint32_t b = 0; b < n_blocos; b++) {
        uint32_t ini = b * BLOCO;
        uint32_t k = (n - ini < BLOCO) ? n - ini : BLOCO;
        memcpy(bx, x + ini, (size_t) k * sizeof *bx);
        if (k < BLOCO) memset(bx + k, 0, (size_t)(BLOCO - k) * sizeof *bx);   /* ultimo bloco */

        if (fir_bloco(bx, by) < 0) goto erro;
        memcpy(y + ini, by, (size_t) k * sizeof *y);
    }
    clock_gettime(CLOCK_MONOTONIC, &t1);
    printf("  %u amostras filtradas em %.1f ms\n", n,
           (t1.tv_sec - t0.tv_sec) * 1e3 + (t1.tv_nsec - t0.tv_nsec) / 1e6);

    printf("[Gravando] %s (PCM 32 bits, Q15.16)\n", saida);
    if (gravar_wav_q1516(saida, y, n, fs) < 0) goto erro;

    printf("Concluido.\n");
    ret = 0;
    goto fim;

erro:
    fprintf(stderr, "[Erro] processamento interrompido\n");
fim:
    fpga_fechar();
    free(x);
    free(y);
    return ret;
}
