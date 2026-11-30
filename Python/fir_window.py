"""
fir_window.py -- janela do FIR (Problema 03): filtra um .wav do pendrive na FPGA.

O processamento é todo na placa, como pede o problema: o aplicativo só manda
o NOME do arquivo (opcode FIR_PENDRIVE). O servidor em C, no HPS, lê o .wav do
pendrive, passa os blocos de 1024 amostras pelo FIR da FPGA e grava
saida_filtrada.wav de volta no pendrive. A resposta traz a entrada e a saída
em Q15.16, e esta janela faz a verificação numérica (requisito 7):

  - modelo em ponto fixo (a mesma conta do fir_core.v, com os coef_*.hex
    gravados na FPGA): a saída da placa tem de ser igual BIT A BIT;
  - referência em ponto flutuante (scipy.signal.firwin + np.convolve): a
    diferença é o erro de quantização do Q15.16, no tempo e na frequência.

A janela e o liga/desliga vêm das chaves da placa (SW[2:1] e SW[0]). O HPS
ainda não lê as chaves: escolha aqui as mesmas, para a referência ser a certa.
"""
from __future__ import annotations

import os
import threading
import time
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
from typing import Optional

import numpy as np

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

import dsp_core as dsp
import morphe_theme as theme
from morphe_config import (FIR_FS_HZ, FIR_FP_HZ, FIR_FSTOP_HZ, FIR_NUM_TAPS,
                           PENDRIVE_DIR, PENDRIVE_SAIDA)
from morphe_protocol import build_fir_pendrive_request, decode_fir_pendrive_response
from plot_toolbar import PlotToolbar

# Q15.16: o inteiro de 32 bits guardado é o valor vezes 2^16.
Q1516_ESCALA = 1 << 16
Q1516_MIN = -(1 << 31)
Q1516_MAX = (1 << 31) - 1

# Ordem das chaves SW[2:1] no fir_core.v: (rótulo, nome do .hex, janela do scipy, A de Oppenheim)
JANELAS = [
    ("Retangular  (SW[2:1] = 00)", "retangular", "boxcar",   1.81),
    ("Hamming     (SW[2:1] = 01)", "hamming",    "hamming",  6.27),
    ("Hanning     (SW[2:1] = 10)", "hanning",    "hann",     5.01),
    ("Blackman    (SW[2:1] = 11)", "blackman",   "blackman", 9.19),
]

PASTA_QUARTUS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "Quartus")


def de_q1516(q: np.ndarray) -> np.ndarray:
    return np.asarray(q, dtype=np.float64) / Q1516_ESCALA


def ordem_m(A: float) -> int:
    """M = A·fs/(2Δf), par (FIR tipo I) -- a mesma conta do generate_coeff.py."""
    m = int(np.ceil(A * FIR_FS_HZ / (2.0 * (FIR_FSTOP_HZ - FIR_FP_HZ))))
    return m + (m % 2)


def coef_float(janela: str, A: float) -> np.ndarray:
    from scipy.signal import firwin
    fc = (FIR_FP_HZ + FIR_FSTOP_HZ) / 2.0
    return firwin(ordem_m(A) + 1, cutoff=fc, fs=FIR_FS_HZ, window=janela)


def coef_hex(nome: str) -> Optional[np.ndarray]:
    """Os coeficientes Q15.16 que estão na FPGA (Quartus/coef_<nome>.hex)."""
    caminho = os.path.join(PASTA_QUARTUS, f"coef_{nome}.hex")
    if not os.path.exists(caminho):
        return None
    with open(caminho) as f:
        h = np.array([int(l, 16) for l in f if l.strip()], dtype=np.int64)
    h[h >= 1 << 31] -= 1 << 32
    return h


def fir_ponto_fixo(x_q: np.ndarray, h_q: np.ndarray) -> np.ndarray:
    """A conta do fir_core.v, com x[n<0] = 0:

        y[n] = sat32( ( Σ x[n-i]·h[i]  +  2^15 ) >> 16 )

    x e h em Q15.16, cada produto em Q30.32; a soma é feita inteira e volta a
    Q15.16 uma vez só, arredondando ao mais próximo (soma meio LSB e desloca).
    O acumulador em int64 basta aqui: com |h| < 1 cada produto fica abaixo de
    2^47 (o fir_core usa 72 bits para valer em qualquer caso)."""
    x_q = np.asarray(x_q, dtype=np.int64)
    acc = np.zeros(x_q.size, dtype=np.int64)
    for i, h in enumerate(h_q):
        if h == 0 or i >= x_q.size:
            continue
        acc[i:] += x_q[:x_q.size - i] * int(h)
    return np.clip((acc + (1 << 15)) >> 16, Q1516_MIN, Q1516_MAX)


def espectro_db(x: np.ndarray, fs: float):
    X = np.fft.rfft(x)
    f = np.fft.rfftfreq(x.size, d=1.0 / fs)
    mag = np.abs(X) / max(x.size, 1)
    return f, 20 * np.log10(np.maximum(mag, 1e-12))


class FirWindow(tk.Toplevel):
    def __init__(self, master):
        super().__init__(master)
        self.title("Morphe – FIR por janelamento (pendrive → FPGA → pendrive)")
        self.geometry("1280x860")
        self.configure(bg=theme.COLORS["bg"])
        theme.setup_styles(self)

        self.res: Optional[dict] = None

        self.status = tk.StringVar(
            value=f"Espete o pendrive na placa, ajuste as chaves e clique em Filtrar na FPGA.")
        theme.make_status_bar(self, self.status).pack(side="bottom", fill="x")

        root = ttk.Frame(self, style="Main.TFrame", padding=12)
        root.pack(fill="both", expand=True)
        lado = ttk.Frame(root, style="Main.TFrame")
        lado.pack(side="left", fill="y", padx=(0, 12))
        self._build_sidebar(lado)
        area = ttk.Frame(root, style="Main.TFrame")
        area.pack(side="right", fill="both", expand=True)
        self._build_plots(area)
        self._redraw()

    # ------------------------------------------------------------------
    def _build_sidebar(self, parent):
        arq = ttk.LabelFrame(parent, text=" Arquivo no pendrive ", style="Card.TLabelframe",
                             padding=(14, 12, 14, 14))
        arq.pack(fill="x")
        ttk.Label(arq, style="SectionHint.TLabel", wraplength=300, justify="left",
                  text=f"Nome do .wav (mono, PCM 16/32 bits ou float 32) na raiz do pendrive. "
                       f"Na placa ele fica em {PENDRIVE_DIR}; a saída volta como "
                       f"{PENDRIVE_SAIDA}, em float 32 bits (Q15.16 / 65536).").pack(anchor="w", pady=(0, 8))
        self.var_nome = tk.StringVar(value="SinalRuidoso.wav")
        ttk.Entry(arq, textvariable=self.var_nome).pack(fill="x")

        ch = ttk.LabelFrame(parent, text=" Chaves da placa ", style="Card.TLabelframe",
                            padding=(14, 12, 14, 14))
        ch.pack(fill="x", pady=(12, 0))
        ttk.Label(ch, style="SectionHint.TLabel", wraplength=300, justify="left",
                  text="Quem escolhe a janela é a placa (LEDR[9:8] e LEDR[7] mostram as chaves). "
                       "Marque aqui as mesmas: é com elas que a referência é calculada.").pack(
            anchor="w", pady=(0, 8))
        self.var_janela = tk.StringVar(value=JANELAS[0][0])
        ttk.Combobox(ch, textvariable=self.var_janela, state="readonly",
                     values=[j[0] for j in JANELAS]).pack(fill="x")
        self.var_ligado = tk.BooleanVar(value=True)
        ttk.Checkbutton(ch, text="Filtro ligado  (SW[0] = 1)",
                        variable=self.var_ligado,
                        command=self._recalcular).pack(anchor="w", pady=(8, 0))
        self.var_janela.trace_add("write", lambda *_: self._recalcular())

        op = ttk.LabelFrame(parent, text=" Operação ", style="Card.TLabelframe",
                            padding=(14, 12, 14, 14))
        op.pack(fill="x", pady=(12, 0))
        self.btn = ttk.Button(op, text="Filtrar na FPGA", style="Primary.TButton",
                              command=self._on_filtrar)
        self.btn.pack(fill="x")
        self.btn_salvar = ttk.Button(op, text="Salvar no computador…",
                                     command=self._on_salvar, state="disabled")
        self.btn_salvar.pack(fill="x", pady=(6, 0))

        res = ttk.LabelFrame(parent, text=" Verificação ", style="Card.TLabelframe",
                             padding=(14, 12, 14, 14))
        res.pack(fill="x", pady=(12, 0))
        self.var_res = tk.StringVar(value="—")
        ttk.Label(res, textvariable=self.var_res, style="SectionHint.TLabel",
                  wraplength=300, justify="left", font=("TkFixedFont", 9)).pack(anchor="w")

    def _build_plots(self, parent):
        self.fig = Figure(figsize=(7, 8), dpi=100)
        self.fig.patch.set_facecolor(theme.COLORS["bg"])
        self.ax_t = self.fig.add_subplot(311)
        self.ax_e = self.fig.add_subplot(312)
        self.ax_f = self.fig.add_subplot(313)
        self.canvas = FigureCanvasTkAgg(self.fig, master=parent)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)
        self.toolbar = PlotToolbar(self.canvas)

    # ------------------------------------------------------------------
    def _janela_escolhida(self):
        for j in JANELAS:
            if j[0] == self.var_janela.get():
                return j
        return JANELAS[0]

    def _referencias(self, x_q: np.ndarray):
        """(modelo Q15.16 ou None, referência float, texto da configuração)."""
        x = de_q1516(x_q)
        if not self.var_ligado.get():
            return np.asarray(x_q, dtype=np.int64), x, "bypass (SW[0] = 0)"
        rotulo, nome, win, A = self._janela_escolhida()
        h_f = coef_float(win, A)
        h_q = coef_hex(nome)
        if h_q is not None:
            esperado = np.round(np.pad(h_f, (0, max(0, h_q.size - h_f.size))) * Q1516_ESCALA)
            if h_q.size != FIR_NUM_TAPS or not np.array_equal(esperado.astype(np.int64), h_q):
                messagebox.showwarning(
                    "Coeficientes",
                    f"coef_{nome}.hex não bate com a especificação do morphe_config.py "
                    "(fs, fp, f_stop): rode o generate_coeff.py ou ajuste o morphe_config.py.")
        y_mod = fir_ponto_fixo(x_q, h_q) if h_q is not None else None
        y_ref = np.convolve(x, h_f)[:x.size]
        return y_mod, y_ref, f"{nome}, M = {ordem_m(A)}"

    def _recalcular(self):
        if self.res is None:
            return
        r = self.res
        y_mod, y_ref, cfg = self._referencias(r["x_q"])
        y = de_q1516(r["y_q"])
        e = y - y_ref
        p_ref = float(np.mean(y_ref ** 2))
        p_e = float(np.mean(e ** 2))
        snr = 10 * np.log10(p_ref / p_e) if p_e > 0 else float("inf")
        n = r["y_q"].size
        if y_mod is None:
            bit = "sem coef_*.hex no computador"
            ok = None
        else:
            iguais = int(np.sum(r["y_q"] == y_mod))
            ok = iguais == n
            bit = "iguais, bit a bit" if ok else f"{iguais} de {n} iguais"
        r.update(y_ref=y_ref, e=e, cfg=cfg)
        self.var_res.set(
            f"configuração : {cfg}\n"
            f"amostras     : {n}  ({n / r['fs']:.2f} s a {r['fs']} Hz)\n"
            f"modelo Q15.16: {bit}\n"
            f"erro vs float: máx {np.max(np.abs(e)):.3e}\n"
            f"               rms {np.sqrt(p_e):.3e}\n"
            f"SNR (quant.) : {snr:.1f} dB\n"
            f"tempo (placa): {r['dt']:.2f} s")
        if ok is False:
            self.status.set("ATENÇÃO: a saída da FPGA difere do modelo em ponto fixo "
                            "(confira se as chaves da placa são as marcadas aqui).")
        else:
            self.status.set(f"OK: {PENDRIVE_SAIDA} gravado no pendrive da placa.")
        self._redraw()

    def _redraw(self):
        for ax in (self.ax_t, self.ax_e, self.ax_f):
            ax.clear()
        if self.res is None or "y_ref" not in self.res:
            theme.draw_empty_axes(self.ax_t, "x[n] e y[n] (FPGA × referência)")
            theme.draw_empty_axes(self.ax_e, "erro y_FPGA − y_float")
            theme.draw_empty_axes(self.ax_f, "espectro (dB)")
        else:
            r = self.res
            fs = float(r["fs"])
            t = np.arange(r["x_q"].size) / fs
            self.ax_t.plot(t, de_q1516(r["x_q"]), color=dsp.COLOR_X, lw=0.6, alpha=0.5,
                           label="x (entrada)")
            self.ax_t.plot(t, de_q1516(r["y_q"]), color=dsp.COLOR_Y, lw=0.8, label="y FPGA")
            self.ax_t.plot(t, r["y_ref"], color="tab:orange", lw=0.8, ls="--",
                           label="y float (NumPy)")
            # picos raros (o SinalRuidoso.wav chega a ±185) achatariam o resto:
            # a escala segue o percentil 99,9 (a ferramenta de zoom mostra os picos)
            lim = 1.3 * max(np.percentile(np.abs(de_q1516(r["x_q"])), 99.9),
                            np.percentile(np.abs(de_q1516(r["y_q"])), 99.9), 1e-6)
            self.ax_t.set_ylim(-lim, lim)
            self.ax_t.set_title(f"Domínio do tempo — {r['cfg']}", fontsize=9)
            self.ax_t.set_xlabel("t (s)")
            self.ax_t.legend(fontsize=8, loc="upper right")

            self.ax_e.plot(t, r["e"], color="tab:red", lw=0.6)
            self.ax_e.set_title("Erro de quantização: y_FPGA − y_float", fontsize=9)
            self.ax_e.set_xlabel("t (s)")

            for v, cor, rot, lw in ((de_q1516(r["x_q"]), dsp.COLOR_X, "X (entrada)", 0.6),
                                    (de_q1516(r["y_q"]), dsp.COLOR_Y, "Y FPGA", 0.8),
                                    (r["y_ref"], "tab:orange", "Y float", 0.8)):
                f, db = espectro_db(v, fs)
                self.ax_f.plot(f, db, color=cor, lw=lw, label=rot,
                               alpha=0.5 if rot.startswith("X") else 1.0)
            for fr, rot in ((FIR_FP_HZ, "fp"), (FIR_FSTOP_HZ, "f_stop")):
                self.ax_f.axvline(fr, color=theme.COLORS["axis"], lw=0.8, ls=":")
                self.ax_f.text(fr, self.ax_f.get_ylim()[1], f" {rot}", fontsize=7,
                               va="top", color=theme.COLORS["text_muted"])
            self.ax_f.set_title("Domínio da frequência (|X(f)| em dB)", fontsize=9)
            self.ax_f.set_xlabel("f (Hz)")
            self.ax_f.set_xlim(0, fs / 2)
            self.ax_f.legend(fontsize=8, loc="upper right")
            for ax in (self.ax_t, self.ax_e, self.ax_f):
                theme.style_plot_axes(ax)
        self.fig.tight_layout()
        self.canvas.draw_idle()

    # ------------------------------------------------------------------
    def _on_filtrar(self):
        try:
            pedido = build_fir_pendrive_request(self.var_nome.get())
            client = self.master.tcp_panel.make_client()
        except Exception as e:
            messagebox.showerror("Configuração", str(e))
            return
        # ler, filtrar e gravar o arquivo leva alguns segundos na placa
        client.timeout = max(client.timeout, 120.0)

        self.btn.config(state="disabled")
        self.status.set(f"A placa está lendo {self.var_nome.get()} do pendrive, "
                        "filtrando na FPGA e gravando a saída…")

        def worker():
            try:
                t0 = time.monotonic()
                resp = client.request(pedido)
                x_q, y_q, fs = decode_fir_pendrive_response(resp)
                dt = time.monotonic() - t0
                self.after(0, lambda: self._on_resultado(x_q, y_q, fs, dt))
            except Exception as e:
                self.after(0, lambda err=e: self._on_erro(err))

        threading.Thread(target=worker, daemon=True).start()

    def _on_resultado(self, x_q, y_q, fs, dt):
        self.btn.config(state="normal")
        self.btn_salvar.config(state="normal")
        if abs(fs - FIR_FS_HZ) > 0.5:
            messagebox.showwarning(
                "Taxa de amostragem",
                f"O arquivo tem fs = {fs} Hz, mas os coeficientes foram projetados para "
                f"{FIR_FS_HZ:.0f} Hz: as frequências de corte ficam escaladas.")
        self.res = dict(x_q=x_q, y_q=y_q, fs=fs, dt=dt)
        self._recalcular()

    def _on_erro(self, err: Exception):
        self.btn.config(state="normal")
        self.status.set("Erro — ver mensagem.")
        messagebox.showerror("Erro no FIR", str(err))

    def _on_salvar(self):
        if self.res is None:
            return
        caminho = filedialog.asksaveasfilename(
            parent=self, defaultextension=".wav", initialfile="saida_filtrada.wav",
            filetypes=[("WAV", "*.wav")])
        if not caminho:
            return
        from scipy.io import wavfile
        r = self.res
        base, _ = os.path.splitext(caminho)
        # a saída da placa em float32 (Q15.16 / 65536, como o HPS grava no
        # pendrive): em int32 cru o player tomaria 1,0 = 2^31 e tocaria ~90 dB baixo
        wavfile.write(caminho, int(r["fs"]), (r["y_q"] / 65536.0).astype(np.float32))
        wavfile.write(base + "_referencia_float.wav", int(r["fs"]),
                      r["y_ref"].astype(np.float32))
        self.status.set(f"Salvo: {caminho} (float32) e {os.path.basename(base)}"
                        "_referencia_float.wav (float32).")
