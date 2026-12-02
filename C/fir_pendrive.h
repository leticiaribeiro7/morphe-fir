/* fir_pendrive.h -- o lado HPS do Problema 03: .wav do pendrive -> FIR -> .wav.
 *
 * Usado pelo morphe_server.c (opcode FIR_PENDRIVE, chamado pelo aplicativo) e
 * pelo processa_fir_hps.c (o mesmo fluxo pela linha de comando). As duas
 * pontas so diferem em COMO um bloco de 1024 amostras passa pela FPGA: cada
 * uma entrega a sua funcao fpd_bloco_fn.
 *
 *   fpd_montar()    garante o pendrive montado em MORPHE_PENDRIVE_DIR
 *   fpd_ler_wav()   le o .wav (mono; PCM 16/32 bits ou float 32) e converte
 *                   cada amostra para Q15.16 com saturacao
 *   fpd_processar() um bloco de zeros (esvazia o FIR) e depois os blocos do sinal
 *   fpd_gravar_wav() grava float 32 bits mono com o valor real de cada amostra
 *                   (Q15.16 / 65536, exato) e forca a ida ao pendrive
 *
 * Tudo static: o cabecalho e incluido por um unico .c em cada programa. */

#ifndef FIR_PENDRIVE_H
#define FIR_PENDRIVE_H

#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "morphe_config.h"

#define FPD_BLOCO      MORPHE_FIR_N_MAX        /* 1024 amostras por bloco */
#define FPD_ESCALA     65536.0                 /* Q15.16 */

/* Etapa do FIR mostrada nos displays de 7 segmentos: o HPS escreve no PIO
 * fir_fase (3 bits). Decodificada no ghrd_top.v. */
#define FIR_FASE_PARADO      0U   /* displays apagados */
#define FIR_FASE_LENDO       1U
#define FIR_FASE_PROCESSANDO 2U
#define FIR_FASE_GRAVANDO    3U
#define FIR_FASE_ERRO        4U

typedef int (*fpd_bloco_fn)(const int32_t *x, int32_t *y);   /* 0 ok, -1 erro */

typedef struct {
    uint32_t n;          /* amostras */
    uint32_t fs;         /* Hz */
    uint16_t formato;    /* 1 = PCM, 3 = float */
    uint16_t bits;
} fpd_info;

static void fpd_msg(char *msg, size_t tam, const char *fmt, ...) {
    if (!msg || !tam) return;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, tam, fmt, ap);
    va_end(ap);
}

static uint16_t fpd_le16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t fpd_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void fpd_put16(uint8_t *p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
static void fpd_put32(uint8_t *p, uint32_t v) {
    p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF; p[2] = (v >> 16) & 0xFF; p[3] = v >> 24;
}

/* Valor real -> Q15.16 com saturacao. llrint arredonda para o par mais
 * proximo, igual ao np.round do Python, para a referencia bater. */
static int32_t fpd_para_q1516(double x) {
    double v = x * FPD_ESCALA;
    if (v >=  2147483647.0) return INT32_MAX;
    if (v <= -2147483648.0) return INT32_MIN;
    return (int32_t) llrint(v);
}

/* ------------------------------------------------------------------------ */

static int fpd_e_ponto_de_montagem(const char *dir) {
    struct stat a, b;
    char pai[PATH_MAX];
    snprintf(pai, sizeof pai, "%s/..", dir);
    if (stat(dir, &a) != 0 || stat(pai, &b) != 0) return 0;
    return a.st_dev != b.st_dev;
}

/* Garante o pendrive montado em dir: se ainda nao estiver, cria a pasta e
 * tenta montar /dev/sda1 (e /dev/sda, pendrive sem particao). */
static int fpd_montar(const char *dir, char *msg, size_t tam) {
    if (fpd_e_ponto_de_montagem(dir)) return 0;
    mkdir(dir, 0755);
    static const char *dispositivos[] = { "/dev/sda1", "/dev/sda" };
    for (size_t i = 0; i < sizeof dispositivos / sizeof dispositivos[0]; i++) {
        struct stat st;
        if (stat(dispositivos[i], &st) != 0) continue;
        char cmd[PATH_MAX + 64];
        snprintf(cmd, sizeof cmd, "mount %s '%s' 2>/dev/null", dispositivos[i], dir);
        if (system(cmd) == 0 && fpd_e_ponto_de_montagem(dir)) return 0;
    }
    fpd_msg(msg, tam, "pendrive nao encontrado: espete-o na placa (USB) ou monte-o em %s", dir);
    return -1;
}

/* Le o .wav inteiro e devolve as amostras ja em Q15.16 (malloc; NULL em erro).
 * Inteiros sao normalizados para [-1, 1); float e usado como esta. */
static int32_t *fpd_ler_wav(const char *caminho, fpd_info *info, char *msg, size_t tam) {
    FILE *f = fopen(caminho, "rb");
    if (!f) { fpd_msg(msg, tam, "nao abriu %s: %s", caminho, strerror(errno)); return NULL; }

    uint8_t riff[12];
    if (fread(riff, 1, 12, f) != 12 || memcmp(riff, "RIFF", 4) || memcmp(riff + 8, "WAVE", 4)) {
        fpd_msg(msg, tam, "%s nao e um arquivo WAV", caminho);
        fclose(f); return NULL;
    }

    uint16_t formato = 0, canais = 0, bits = 0;
    uint32_t fs = 0, data_bytes = 0;
    int tem_fmt = 0, tem_data = 0;
    uint8_t ch[8];

    while (!tem_data && fread(ch, 1, 8, f) == 8) {
        uint32_t t = fpd_le32(ch + 4);
        if (!memcmp(ch, "fmt ", 4)) {
            uint8_t fmt[40] = {0};
            uint32_t ler = t < sizeof fmt ? t : sizeof fmt;
            if (t < 16 || fread(fmt, 1, ler, f) != ler) break;
            if (t > ler) fseek(f, (long)(t - ler), SEEK_CUR);
            formato = fpd_le16(fmt + 0);
            canais  = fpd_le16(fmt + 2);
            fs      = fpd_le32(fmt + 4);
            bits    = fpd_le16(fmt + 14);
            if (formato == 0xFFFE && t >= 26) formato = fpd_le16(fmt + 24);   /* WAVE_FORMAT_EXTENSIBLE */
            tem_fmt = 1;
        } else if (!memcmp(ch, "data", 4)) {
            data_bytes = t;
            tem_data = 1;
        } else {
            fseek(f, (long)(t + (t & 1)), SEEK_CUR);   /* bloco desconhecido (+ byte de alinhamento) */
        }
    }

    if (!tem_fmt || !tem_data) {
        fpd_msg(msg, tam, "%s sem os blocos 'fmt ' e 'data'", caminho);
        fclose(f); return NULL;
    }
    if (canais != 1) {
        fpd_msg(msg, tam, "o WAV tem %u canais; o filtro espera mono", canais);
        fclose(f); return NULL;
    }
    if (!((formato == 1 && (bits == 16 || bits == 32)) || (formato == 3 && bits == 32))) {
        fpd_msg(msg, tam, "formato WAV nao suportado (formato %u, %u bits): "
                          "use PCM 16/32 bits ou float 32 bits", formato, bits);
        fclose(f); return NULL;
    }

    uint32_t bps = bits / 8;
    uint32_t n = data_bytes / bps;
    if (n == 0) {
        fpd_msg(msg, tam, "o WAV nao tem amostras");
        fclose(f); return NULL;
    }

    uint8_t *bruto = malloc(data_bytes);
    int32_t *q = malloc((size_t) n * sizeof *q);
    if (!bruto || !q) {
        fpd_msg(msg, tam, "sem memoria para %u amostras", n);
        free(bruto); free(q); fclose(f); return NULL;
    }

    size_t lidos = fread(bruto, 1, data_bytes, f);
    fclose(f);
    if (lidos < data_bytes) n = (uint32_t)(lidos / bps);   /* arquivo truncado: usa o que veio */

    for (uint32_t i = 0; i < n; i++) {
        const uint8_t *p = bruto + (size_t) i * bps;
        double x;
        if (formato == 3) {
            uint32_t b = fpd_le32(p); float v; memcpy(&v, &b, 4); x = v;
        } else if (bits == 16) {
            x = (int16_t) fpd_le16(p) / 32768.0;
        } else {
            x = (int32_t) fpd_le32(p) / 2147483648.0;
        }
        q[i] = fpd_para_q1516(x);
    }
    free(bruto);

    info->n = n;
    info->fs = fs;
    info->formato = formato;
    info->bits = bits;
    return q;
}

/* Um bloco de zeros (1024 > numero de taps) esvazia o historico do FIR, que
 * so zera no reset: a saida passa a valer y = h * x com condicao inicial nula
 * (zeros na borda). Depois, os blocos do sinal; o ultimo e completado com zeros. */
static int fpd_processar(const int32_t *x, uint32_t n, int32_t *y, fpd_bloco_fn bloco) {
    static int32_t bx[FPD_BLOCO], by[FPD_BLOCO];

    memset(bx, 0, sizeof bx);
    if (bloco(bx, by) < 0) return -1;

    for (uint32_t ini = 0; ini < n; ini += FPD_BLOCO) {
        uint32_t k = (n - ini < FPD_BLOCO) ? n - ini : FPD_BLOCO;
        memcpy(bx, x + ini, (size_t) k * sizeof *bx);
        if (k < FPD_BLOCO) memset(bx + k, 0, (size_t)(FPD_BLOCO - k) * sizeof *bx);
        if (bloco(bx, by) < 0) return -1;
        memcpy(y + ini, by, (size_t) k * sizeof *y);
    }
    return 0;
}

/* Float 32 bits mono (WAVE_FORMAT_IEEE_FLOAT, o mesmo formato do SinalRuidoso.wav),
 * cada amostra o valor real do Q15.16 que a FPGA calculou: y / 65536.
 *
 * Por que nao PCM 32 com o inteiro Q15.16 cru: o player le PCM 32 com 1,0 = 2^31,
 * e no Q15.16 1,0 = 2^16 -- o audio saia 2^15 vezes (~90 dB) mais baixo.
 * A conversao e exata para |valor| < 256: 8 bits inteiros + 16 fracionarios
 * cabem nos 24 bits de mantissa do float. Audio normalizado fica em [-1, 1),
 * entao nada se perde (os inteiros Q15.16 exatos continuam indo pelo TCP). */
static int fpd_gravar_wav(const char *caminho, const int32_t *y, uint32_t n, uint32_t fs,
                          char *msg, size_t tam) {
    FILE *f = fopen(caminho, "wb");
    if (!f) { fpd_msg(msg, tam, "nao criou %s: %s", caminho, strerror(errno)); return -1; }

    uint32_t data_bytes = n * 4;
    uint8_t h[44];
    memcpy(h, "RIFF", 4);      fpd_put32(h + 4, 36 + data_bytes);
    memcpy(h + 8, "WAVE", 4);
    memcpy(h + 12, "fmt ", 4); fpd_put32(h + 16, 16);
    fpd_put16(h + 20, 3);      /* IEEE float */
    fpd_put16(h + 22, 1);      /* mono */
    fpd_put32(h + 24, fs);
    fpd_put32(h + 28, fs * 4); /* bytes por segundo */
    fpd_put16(h + 32, 4);      /* bytes por amostra */
    fpd_put16(h + 34, 32);     /* bits por amostra */
    memcpy(h + 36, "data", 4); fpd_put32(h + 40, data_bytes);

    int ok = fwrite(h, 1, sizeof h, f) == sizeof h;
    uint8_t buf[4 * FPD_BLOCO];
    for (uint32_t i = 0; ok && i < n; i += FPD_BLOCO) {
        uint32_t k = (n - i < FPD_BLOCO) ? n - i : FPD_BLOCO;
        for (uint32_t j = 0; j < k; j++) {
            float v = (float) (y[i + j] / FPD_ESCALA);
            uint32_t bits;
            memcpy(&bits, &v, sizeof bits);     /* IEEE 754, gravado little-endian */
            fpd_put32(buf + 4 * j, bits);
        }
        ok = fwrite(buf, 4, k, f) == k;
    }
    /* No pendrive o dado so esta seguro depois do fsync (e do sync, para a FAT) */
    ok = ok && fflush(f) == 0 && fsync(fileno(f)) == 0;
    if (fclose(f) != 0) ok = 0;
    sync();
    if (!ok) { fpd_msg(msg, tam, "falha ao gravar %s: %s", caminho, strerror(errno)); return -1; }
    return 0;
}

#endif /* FIR_PENDRIVE_H */
