"""
NIR Tomógrafo - GUI de Control y Reconstrucción
================================================
Controla el ESP32 vía Serial y reconstruye 4 cortes axiales
usando Filtered Backprojection (FBP) con filtro Ram-Lak.

Canales:
  Canal 0: LED1 -> PD1
  Canal 1: LED2 -> PD2
  Canal 2: LED3 -> PD3
  Canal 3: LED4 -> PD4

Protocolo Serial (921600 baud, COM8):
  TX -> "CAL\n"   : inicia calibración 5s
  RX <- "CAL_START", "CAL_DATA,a1,a2,a3,a4", "CAL_END"
  TX -> "SCAN\n"  : inicia escaneo completo
  RX <- "SCAN_START", "D,proj,linPos,a1,a2,a3,a4", "SCAN_END"
"""

import sys
import time
import threading
import numpy as np
import serial
import serial.tools.list_ports

import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.widgets import Button as MplButton
import matplotlib.patches as mpatches
from scipy.fft import fft, ifft, fftfreq

import tkinter as tk
from tkinter import ttk, messagebox

# ──────────────────────────────────────────────
# PARÁMETROS (deben coincidir con el firmware)
# ──────────────────────────────────────────────
COM_PORT        = "COM8"
BAUD_RATE       = 921600
NUM_PROJECTIONS = 200        # proyecciones angulares
LINEAR_STEPS    = 34000      # pasos totales del motor lineal
NUM_CHANNELS    = 4          # pares LED-PD

# Ángulo total barrido (grados). ANGULAR_STEP=8 pasos de 1/16 microstep
# con NEMA17 (200 pasos/rev completo = 3200 microsteps/rev)
# 8 microsteps = 8/3200 rev = 0.9°
ANGLE_PER_PROJ  = 0.9        # grados por proyección
TOTAL_ANGLE_DEG = NUM_PROJECTIONS * ANGLE_PER_PROJ  # 180°

# ──────────────────────────────────────────────
# PALETA DE COLORES
# ──────────────────────────────────────────────
BG_DARK    = "#0d1117"
BG_PANEL   = "#161b22"
BG_CARD    = "#1c2330"
ACCENT     = "#58a6ff"
ACCENT2    = "#3fb950"
ACCENT3    = "#f78166"
TEXT_MAIN  = "#e6edf3"
TEXT_DIM   = "#8b949e"
BORDER     = "#30363d"

# ──────────────────────────────────────────────
# FILTRO RAM-LAK (FBP)
# ──────────────────────────────────────────────
def ram_lak_filter(n_samples):
    """Devuelve el filtro Ram-Lak en el dominio de la frecuencia."""
    freqs = fftfreq(n_samples)
    filt  = 2.0 * np.abs(freqs)
    return filt


def filter_sinogram(sinogram):
    """
    Aplica filtro Ram-Lak a cada proyección del sinograma.
    sinogram: shape (n_proj, n_samples)
    Devuelve sinograma filtrado.
    """
    n_proj, n_s = sinogram.shape
    filt        = ram_lak_filter(n_s)
    filtered    = np.zeros_like(sinogram, dtype=float)
    for i in range(n_proj):
        row_fft      = fft(sinogram[i].astype(float))
        filtered[i]  = np.real(ifft(row_fft * filt))
    return filtered


def backproject(filtered_sino, angles_rad, output_size):
    """
    Retroproyección simple para FBP.
    filtered_sino : (n_proj, n_samples)
    angles_rad    : (n_proj,)
    output_size   : int - píxeles de lado de la imagen cuadrada
    """
    n_s = filtered_sino.shape[1]
    cx  = (n_s - 1) / 2.0

    # Coordenadas del espacio imagen
    x = np.linspace(-1, 1, output_size)
    y = np.linspace(-1, 1, output_size)
    xx, yy = np.meshgrid(x, y)

    recon = np.zeros((output_size, output_size), dtype=float)

    for i, theta in enumerate(angles_rad):
        # Proyección de cada píxel sobre el eje del detector
        t = xx * np.cos(theta) + yy * np.sin(theta)
        # Convertir t (−1…1) a índices del detector
        t_idx = (t + 1) / 2 * (n_s - 1)
        # Interpolación lineal
        t0 = np.floor(t_idx).astype(int)
        t1 = t0 + 1
        t0 = np.clip(t0, 0, n_s - 1)
        t1 = np.clip(t1, 0, n_s - 1)
        w  = t_idx - np.floor(t_idx)
        recon += (1 - w) * filtered_sino[i][t0] + w * filtered_sino[i][t1]

    recon *= np.pi / (2 * len(angles_rad))
    return recon


def reconstruct_channel(raw_sino):
    """
    Pipeline completo de reconstrucción para un canal.
    raw_sino: (n_proj, n_samples)  — ya con filas impares invertidas y
              convertido a atenuación −ln(I/I0)
    """
    if raw_sino.shape[0] < 2 or raw_sino.shape[1] < 2:
        return np.zeros((128, 128))

    filtered  = filter_sinogram(raw_sino)
    angles    = np.linspace(0, np.deg2rad(TOTAL_ANGLE_DEG), raw_sino.shape[0], endpoint=False)
    recon     = backproject(filtered, angles, output_size=128)

    # Normalizar al rango [0,1]
    mn, mx = recon.min(), recon.max()
    if mx > mn:
        recon = (recon - mn) / (mx - mn)
    return recon


# ──────────────────────────────────────────────
# CLASE PRINCIPAL: GUI
# ──────────────────────────────────────────────
class NIRTomoGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("NIR Tomógrafo — Control y Reconstrucción")
        self.root.configure(bg=BG_DARK)
        self.root.geometry("1400x860")
        self.root.minsize(1100, 720)

        # Estado
        self.ser          = None
        self.connected    = False
        self.state        = "idle"          # idle | calibrating | scanning | done
        self.i0           = np.ones(4)      # línea base de cada canal
        self.cal_buffer   = [[] for _ in range(4)]
        self.scan_rows    = [dict() for _ in range(4)]  # {proj: {col_idx: val}}
        self.sinograms    = [None] * 4
        self.recons       = [None] * 4
        self.total_proj   = 0
        self.avg_buffer   = [{} for _ in range(4)]  # [ch][proj] = [vals]
        self._sample_count = {}   # proj -> muestras acumuladas en grupo actual
        self._col_index    = {}   # proj -> índice de columna actual
        self.lock         = threading.Lock()

        self._build_ui()
        # Conectar en hilo para no congelar la ventana durante el sleep del bootloader
        self.root.after(200, lambda: threading.Thread(
            target=self._try_connect, daemon=True).start())

    # ─────────────────────────────────────────
    # CONSTRUCCIÓN DE LA UI
    # ─────────────────────────────────────────
    def _build_ui(self):
        # ── Barra superior ──
        top = tk.Frame(self.root, bg=BG_PANEL, height=60, pady=0)
        top.pack(fill="x", side="top")
        top.pack_propagate(False)

        title_lbl = tk.Label(
            top, text="NIR  TOMÓGRAFO", font=("Courier New", 16, "bold"),
            fg=ACCENT, bg=BG_PANEL, padx=20
        )
        title_lbl.pack(side="left", pady=12)

        sub_lbl = tk.Label(
            top, text="Control · Adquisición · FBP Reconstrucción",
            font=("Courier New", 9), fg=TEXT_DIM, bg=BG_PANEL
        )
        sub_lbl.pack(side="left", pady=16)

        self.conn_dot = tk.Label(
            top, text="●", font=("Arial", 14),
            fg="#f78166", bg=BG_PANEL, padx=12
        )
        self.conn_dot.pack(side="right", pady=12)
        self.conn_lbl = tk.Label(
            top, text=f"COM8  ·  921600", font=("Courier New", 9),
            fg=TEXT_DIM, bg=BG_PANEL, padx=4
        )
        self.conn_lbl.pack(side="right", pady=12)

        # ── Layout principal ──
        main = tk.Frame(self.root, bg=BG_DARK)
        main.pack(fill="both", expand=True, padx=0, pady=0)

        # Panel izquierdo (control)
        left = tk.Frame(main, bg=BG_PANEL, width=280)
        left.pack(side="left", fill="y", padx=0, pady=0)
        left.pack_propagate(False)
        self._build_left_panel(left)

        # Panel derecho (visualización)
        right = tk.Frame(main, bg=BG_DARK)
        right.pack(side="right", fill="both", expand=True)
        self._build_right_panel(right)

        # ── Barra de estado ──
        bot = tk.Frame(self.root, bg=BG_PANEL, height=28)
        bot.pack(fill="x", side="bottom")
        bot.pack_propagate(False)

        self.status_lbl = tk.Label(
            bot, text="Listo · Esperando comando",
            font=("Courier New", 9), fg=TEXT_DIM, bg=BG_PANEL, padx=14
        )
        self.status_lbl.pack(side="left", pady=4)

        self.progress_lbl = tk.Label(
            bot, text="",
            font=("Courier New", 9), fg=ACCENT2, bg=BG_PANEL, padx=14
        )
        self.progress_lbl.pack(side="right", pady=4)

    def _build_left_panel(self, parent):
        # Separador visual
        tk.Frame(parent, bg=BORDER, height=1).pack(fill="x")

        # Sección: Adquisición
        tk.Label(parent, text="ADQUISICIÓN", font=("Courier New", 8, "bold"),
                 fg=TEXT_DIM, bg=BG_PANEL, anchor="w").pack(fill="x", padx=18, pady=(18, 4))

        # Botón principal START
        self.start_btn = tk.Button(
            parent,
            text="▶  INICIAR ESCANEO",
            font=("Courier New", 11, "bold"),
            fg=BG_DARK, bg=ACCENT,
            activebackground="#79b8ff", activeforeground=BG_DARK,
            relief="flat", cursor="hand2",
            height=2,
            command=self._on_start
        )
        self.start_btn.pack(fill="x", padx=18, pady=(4, 6))

        # Botón solo calibrar
        self.cal_btn = tk.Button(
            parent,
            text="⟳  Solo Calibrar",
            font=("Courier New", 9),
            fg=ACCENT, bg=BG_CARD,
            activebackground=BG_PANEL, activeforeground=ACCENT,
            relief="flat", cursor="hand2",
            height=1,
            command=self._on_cal_only
        )
        self.cal_btn.pack(fill="x", padx=18, pady=(0, 2))

        # Botón reconectar
        self.recon_btn = tk.Button(
            parent,
            text="⟲  Reconectar COM8",
            font=("Courier New", 9),
            fg=ACCENT3, bg=BG_CARD,
            activebackground=BG_PANEL, activeforeground=ACCENT3,
            relief="flat", cursor="hand2",
            height=1,
            command=self._on_reconnect
        )
        self.recon_btn.pack(fill="x", padx=18, pady=(0, 6))

        tk.Frame(parent, bg=BORDER, height=1).pack(fill="x", pady=10)

        # Sección: Parámetros
        tk.Label(parent, text="PARÁMETROS", font=("Courier New", 8, "bold"),
                 fg=TEXT_DIM, bg=BG_PANEL, anchor="w").pack(fill="x", padx=18, pady=(6, 6))

        params = [
            ("Proyecciones",    str(NUM_PROJECTIONS)),
            ("Ángulo total",    f"{TOTAL_ANGLE_DEG:.1f}°"),
            ("Paso angular",    f"{ANGLE_PER_PROJ:.2f}°/proj"),
            ("Pasos lineales",  f"{LINEAR_STEPS:,}"),
            ("Canales",         "4  (LED-PD)"),
            ("Fs adquisición",  "250 Hz"),
        ]
        for k, v in params:
            row = tk.Frame(parent, bg=BG_PANEL)
            row.pack(fill="x", padx=18, pady=1)
            tk.Label(row, text=k, font=("Courier New", 8),
                     fg=TEXT_DIM, bg=BG_PANEL, anchor="w", width=16).pack(side="left")
            tk.Label(row, text=v, font=("Courier New", 8, "bold"),
                     fg=TEXT_MAIN, bg=BG_PANEL, anchor="e").pack(side="right")

        tk.Frame(parent, bg=BORDER, height=1).pack(fill="x", pady=10)

        # Sección: I0 calibrado
        tk.Label(parent, text="LÍNEA BASE  I₀", font=("Courier New", 8, "bold"),
                 fg=TEXT_DIM, bg=BG_PANEL, anchor="w").pack(fill="x", padx=18, pady=(6, 6))

        self.i0_labels = []
        chan_colors = [ACCENT, ACCENT2, "#d2a8ff", "#ffa657"]
        for ch in range(4):
            row = tk.Frame(parent, bg=BG_PANEL)
            row.pack(fill="x", padx=18, pady=1)
            tk.Label(row, text=f"CH{ch+1} (PD{ch+1})",
                     font=("Courier New", 8), fg=chan_colors[ch],
                     bg=BG_PANEL, anchor="w", width=12).pack(side="left")
            lbl = tk.Label(row, text="—",
                           font=("Courier New", 8, "bold"),
                           fg=TEXT_MAIN, bg=BG_PANEL, anchor="e")
            lbl.pack(side="right")
            self.i0_labels.append(lbl)

        tk.Frame(parent, bg=BORDER, height=1).pack(fill="x", pady=10)

        # Sección: Log serial
        tk.Label(parent, text="LOG SERIAL", font=("Courier New", 8, "bold"),
                 fg=TEXT_DIM, bg=BG_PANEL, anchor="w").pack(fill="x", padx=18, pady=(6, 4))

        log_frame = tk.Frame(parent, bg=BG_CARD, bd=0)
        log_frame.pack(fill="both", expand=True, padx=18, pady=(0, 14))

        self.log_text = tk.Text(
            log_frame,
            font=("Courier New", 7),
            fg=TEXT_DIM, bg=BG_CARD,
            relief="flat", wrap="char",
            state="disabled",
            cursor="arrow"
        )
        sb = tk.Scrollbar(log_frame, command=self.log_text.yview, bg=BG_CARD)
        self.log_text.config(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.log_text.pack(fill="both", expand=True, padx=4, pady=4)

    def _build_right_panel(self, parent):
        # Usamos matplotlib embebido
        self.fig = plt.Figure(figsize=(10, 7), facecolor=BG_DARK)
        self.fig.subplots_adjust(left=0.05, right=0.97, top=0.93, bottom=0.06,
                                 wspace=0.35, hspace=0.45)

        gs = gridspec.GridSpec(
            3, 4,
            figure=self.fig,
            height_ratios=[0.12, 1, 1],
            hspace=0.55, wspace=0.35
        )

        chan_colors = [ACCENT, ACCENT2, "#d2a8ff", "#ffa657"]
        chan_labels = ["CH1 · LED₁→PD₁", "CH2 · LED₂→PD₂",
                       "CH3 · LED₃→PD₃", "CH4 · LED₄→PD₄"]

        # ── Fila 0: barras de progreso por canal ──
        self.prog_axes = []
        self.prog_bars = []
        for ch in range(4):
            ax = self.fig.add_subplot(gs[0, ch])
            ax.set_facecolor(BG_CARD)
            ax.set_xlim(0, 1)
            ax.set_ylim(0, 1)
            ax.axis("off")
            bar = ax.barh(0.5, 0, height=0.5, color=chan_colors[ch],
                          left=0, align="center")[0]
            ax.barh(0.5, 1, height=0.5, color=BORDER,
                    left=0, align="center", zorder=0)
            ax.set_title(chan_labels[ch], fontsize=7, color=chan_colors[ch],
                         pad=3, fontfamily="monospace")
            self.prog_axes.append(ax)
            self.prog_bars.append(bar)

        # ── Fila 1: Sinogramas ──
        self.sino_axes = []
        self.sino_imgs = []
        for ch in range(4):
            ax = self.fig.add_subplot(gs[1, ch])
            ax.set_facecolor(BG_DARK)
            dummy = np.zeros((NUM_PROJECTIONS, 50))
            im = ax.imshow(dummy, aspect="auto", cmap="inferno",
                           origin="upper", interpolation="nearest")
            ax.set_title("Sinograma", fontsize=7.5, color=TEXT_DIM,
                         pad=3, fontfamily="monospace")
            ax.set_xlabel("Posición lineal", fontsize=6, color=TEXT_DIM, labelpad=2)
            ax.set_ylabel("Proyección", fontsize=6, color=TEXT_DIM, labelpad=2)
            ax.tick_params(colors=TEXT_DIM, labelsize=5)
            for spine in ax.spines.values():
                spine.set_edgecolor(BORDER)
            self.sino_axes.append(ax)
            self.sino_imgs.append(im)

        # ── Fila 2: Reconstrucciones FBP ──
        self.recon_axes = []
        self.recon_imgs = []
        for ch in range(4):
            ax = self.fig.add_subplot(gs[2, ch])
            ax.set_facecolor(BG_DARK)
            dummy = np.zeros((128, 128))
            im = ax.imshow(dummy, aspect="equal", cmap="bone",
                           origin="lower", vmin=0, vmax=1)
            ax.set_title("Corte axial · FBP", fontsize=7.5, color=TEXT_DIM,
                         pad=3, fontfamily="monospace")
            ax.axis("off")
            self.recon_axes.append(ax)
            self.recon_imgs.append(im)

        # ── Etiqueta de estado en la figura ──
        self.fig_status = self.fig.text(
            0.5, 0.98,
            "Esperando inicio del escaneo…",
            ha="center", va="top",
            fontsize=9, color=TEXT_DIM,
            fontfamily="monospace"
        )

        # Embebemos en tkinter
        self.canvas = FigureCanvasTkAgg(self.fig, master=parent)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)
        self.canvas.draw()

    # ─────────────────────────────────────────
    # CONEXIÓN SERIAL
    # ─────────────────────────────────────────
    def _try_connect(self):
        # Cierra cualquier conexión previa
        try:
            if self.ser and self.ser.is_open:
                self.ser.close()
        except Exception:
            pass
        self.ser = None
        self.connected = False

        try:
            self.ser = serial.Serial(
                port=COM_PORT,
                baudrate=BAUD_RATE,
                timeout=2,
                write_timeout=2,
            )
            time.sleep(2.0)
            self.ser.reset_input_buffer()
            self.connected = True
            self.root.after(0, lambda: self.conn_dot.config(fg=ACCENT2))
            self.root.after(0, lambda: self.conn_lbl.config(
                text=f"{COM_PORT}  ·  {BAUD_RATE}"))
            self._log(f"[OK] Conectado a {COM_PORT} @ {BAUD_RATE} baud")
        except serial.SerialException as e:
            self.connected = False
            self.root.after(0, lambda: self.conn_dot.config(fg=ACCENT3))
            self.root.after(0, lambda: self.conn_lbl.config(text=f"{COM_PORT}  ·  ERROR"))
            err_msg = str(e)
            self._log(f"[ERR] SerialException: {err_msg}")
            self.root.after(0, lambda: messagebox.showwarning(
                "Puerto no disponible",
                f"No se pudo abrir {COM_PORT}:\n\n{err_msg}\n\n"
                "Verifica:\n"
                "• La ESP32 está conectada al USB\n"
                "• El Arduino IDE / monitor serial están cerrados\n"
                "• El número de puerto es correcto\n\n"
                "Usa el botón 'Reconectar COM8' para reintentar."
            ))
        except Exception as e:
            self.connected = False
            self.root.after(0, lambda: self.conn_dot.config(fg=ACCENT3))
            err_msg = str(e)
            self._log(f"[ERR] {type(e).__name__}: {err_msg}")

    def _on_reconnect(self):
        if self.state in ("calibrating", "scanning"):
            messagebox.showinfo("Operación en curso",
                                "Espera a que termine el escaneo antes de reconectar.")
            return
        self._log("[INFO] Reintentando conexión…")
        threading.Thread(target=self._try_connect, daemon=True).start()

    def _send_cmd(self, cmd: str):
        if self.ser and self.ser.is_open:
            self.ser.write((cmd + "\n").encode())
            self._log(f"[TX] {cmd}")

    # ─────────────────────────────────────────
    # BOTONES
    # ─────────────────────────────────────────
    def _on_start(self):
        if not self.connected:
            messagebox.showerror("Sin conexión", "El puerto serial no está disponible.")
            return
        if self.state not in ("idle", "done"):
            return
        self._reset_buffers()
        self._set_buttons_enabled(False)
        threading.Thread(target=self._run_full_sequence, daemon=True).start()

    def _on_cal_only(self):
        if not self.connected:
            messagebox.showerror("Sin conexión", "El puerto serial no está disponible.")
            return
        if self.state not in ("idle", "done"):
            return
        self._reset_buffers()
        self._set_buttons_enabled(False)
        threading.Thread(target=self._run_calibration_only, daemon=True).start()

    def _set_buttons_enabled(self, enabled: bool):
        state = "normal" if enabled else "disabled"
        self.start_btn.config(state=state)
        self.cal_btn.config(state=state)
        self.recon_btn.config(state=state)

    # ─────────────────────────────────────────
    # RESET
    # ─────────────────────────────────────────
    def _reset_buffers(self):
        with self.lock:
            self.i0          = np.ones(4)
            self.cal_buffer  = [[] for _ in range(4)]
            self.scan_rows   = [dict() for _ in range(4)]
            self.sinograms   = [None] * 4
            self.recons      = [None] * 4
            self.total_proj  = 0
            self.avg_buffer    = [{} for _ in range(4)]
            self._sample_count = {}
            self._col_index    = {}
        for lbl in self.i0_labels:
            lbl.config(text="—")
        for bar in self.prog_bars:
            bar.set_width(0)
        for im in self.sino_imgs:
            im.set_data(np.zeros((NUM_PROJECTIONS, 50)))
        for im in self.recon_imgs:
            im.set_data(np.zeros((128, 128)))
        self.canvas.draw_idle()

    # ─────────────────────────────────────────
    # SECUENCIAS EN HILO
    # ─────────────────────────────────────────
    def _run_calibration_only(self):
        self.state = "calibrating"
        self._set_status("Calibrando… midiendo I₀ (5 s)")
        self._set_fig_status("Calibración en curso…")
        self._send_cmd("CAL")
        self._read_until("CAL_END", self._handle_cal_line)
        self._finalize_calibration()
        self.state = "idle"
        self._set_status("Calibración completa · I₀ actualizado")
        self._set_fig_status("Calibración completa — listo para escanear")
        self._set_buttons_enabled(True)

    def _run_full_sequence(self):
        # 1) Calibración
        self.state = "calibrating"
        self._set_status("Calibrando… midiendo I₀ (5 s)")
        self._set_fig_status("Calibración en curso…")
        self._send_cmd("CAL")
        self._read_until("CAL_END", self._handle_cal_line)
        self._finalize_calibration()
        self._set_status("Calibración OK · Iniciando escaneo…")

        # 2) Escaneo
        self.state = "scanning"
        self._set_fig_status("Adquisición en curso…")
        self._send_cmd("SCAN")
        self._read_until("SCAN_END", self._handle_scan_line)

        # 3) Reconstrucción
        self.state = "done"
        self._set_status("Reconstruyendo cortes FBP…")
        self._set_fig_status("Reconstruyendo con Filtered Backprojection…")
        self._reconstruct_all()
        self._set_status(f"Listo · {NUM_PROJECTIONS} proyecciones reconstruidas")
        self._set_fig_status("Reconstrucción FBP completada")
        self._set_buttons_enabled(True)

    # ─────────────────────────────────────────
    # LECTURA SERIAL — arquitectura productor/consumidor
    # ─────────────────────────────────────────
    def _read_until(self, stop_token: str, line_handler):
        import queue as _queue

        q        = _queue.Queue(maxsize=0)
        finished = threading.Event()

        def producer():
            while True:
                try:
                    raw = self.ser.readline()
                    if not raw:
                        continue
                    line = raw.decode("ascii", errors="ignore").strip()
                    if not line:
                        continue
                    q.put(line)
                    if line == stop_token:
                        break
                except Exception as e:
                    q.put(f"__ERR__{e}")
                    break
            finished.set()

        def consumer():
            while True:
                try:
                    line = q.get(timeout=5.0)
                except _queue.Empty:
                    if finished.is_set():
                        break
                    continue

                if line.startswith("__ERR__"):
                    self._log(f"[ERR serial] {line[7:]}")
                    break

                self._log(line)

                if line == stop_token:
                    break

                line_handler(line)

        prod_thread = threading.Thread(target=producer, daemon=True)
        cons_thread = threading.Thread(target=consumer, daemon=True)

        prod_thread.start()
        cons_thread.start()

        prod_thread.join()
        cons_thread.join(timeout=30)

    # ─────────────────────────────────────────
    # HANDLERS DE LÍNEA
    # ─────────────────────────────────────────
    def _handle_cal_line(self, line: str):
        if not line.startswith("CAL_DATA"):
            return
        try:
            parts = line.split(",")
            vals  = [int(p) for p in parts[1:5]]
            with self.lock:
                for ch in range(4):
                    self.cal_buffer[ch].append(vals[ch])
        except Exception:
            pass

    def _finalize_calibration(self):
        with self.lock:
            for ch in range(4):
                buf = self.cal_buffer[ch]
                if buf:
                    self.i0[ch] = float(np.mean(buf))
                else:
                    self.i0[ch] = 1.0
        for ch in range(4):
            val = self.i0[ch]
            self.root.after(0, lambda c=ch, v=val:
                self.i0_labels[c].config(text=f"{v:.1f}"))

    AVG_N = 1

    def _handle_scan_line(self, line: str):
        if not line.startswith("D,"):
            return
        try:
            parts   = line.split(",")
            proj    = int(parts[1])
            lin_pos = int(parts[2])
            adcs    = [int(parts[3 + ch]) for ch in range(4)]

            with self.lock:
                self.total_proj = max(self.total_proj, proj + 1)

                if proj not in self._sample_count:
                    self._sample_count[proj] = 0
                    self._col_index[proj]    = 0
                    for ch in range(4):
                        self.avg_buffer[ch][proj] = []

                for ch in range(4):
                    self.avg_buffer[ch][proj].append(adcs[ch])

                self._sample_count[proj] += 1

                if self._sample_count[proj] >= self.AVG_N:
                    col = self._col_index[proj]
                    for ch in range(4):
                        avg_val = float(np.mean(self.avg_buffer[ch][proj]))
                        if proj not in self.scan_rows[ch]:
                            self.scan_rows[ch][proj] = {}
                        self.scan_rows[ch][proj][col] = avg_val
                        self.avg_buffer[ch][proj] = []

                    self._sample_count[proj] = 0
                    self._col_index[proj]   += 1

            if proj % 10 == 0 and lin_pos == 0:
                self.root.after(0, self._update_progress, proj)
        except Exception:
            pass

    # ─────────────────────────────────────────
    # RECONSTRUCCIÓN
    # ─────────────────────────────────────────
    def _build_sinogram(self, ch: int) -> np.ndarray:
        with self.lock:
            rows_data = self.scan_rows[ch].copy()
            i0        = float(self.i0[ch])

        n_proj = max(rows_data.keys()) + 1 if rows_data else 0
        if n_proj == 0:
            return np.zeros((1, 1))

        if ch == 0:
            counts = [len(rows_data[p]) for p in sorted(rows_data.keys())]
            print(f"[DIAG] Columnas por proyección — min={min(counts)}  "
                  f"max={max(counts)}  media={np.mean(counts):.1f}  "
                  f"total_proj={n_proj}")

        # Longitudes reales de cada proyección
        row_lengths = {proj_i: len(row) for proj_i, row in rows_data.items()}
        if not row_lengths:
            return np.zeros((1, 1))

        # Usar la mediana como longitud objetivo
        target_n = int(np.median(list(row_lengths.values())))
        if target_n < 2:
            return np.zeros((1, 1))

        print(f"[SINO CH{ch+1}] longitudes fila — "
              f"min={min(row_lengths.values())}  max={max(row_lengths.values())}  "
              f"mediana={target_n}  →  interpolando a {target_n} columnas")

        # Construir sinograma interpolando cada fila a target_n columnas
        sino = np.zeros((n_proj, target_n))
        x_out = np.linspace(0, 1, target_n)

        for proj_i, row in rows_data.items():
            n_cols = len(row)
            if n_cols < 2:
                continue
            vals = np.array([row[c] for c in sorted(row.keys())], dtype=float)
            x_in = np.linspace(0, 1, n_cols)
            sino[proj_i] = np.interp(x_out, x_in, vals)

        # Invertir filas impares (scan bidirecional)
        for proj_i in range(n_proj):
            if proj_i % 2 == 1:
                sino[proj_i] = sino[proj_i, ::-1]

        # Convertir a atenuación: −ln(I/I₀)
        i0_safe = max(i0, 1.0)
        sino_clipped = np.clip(sino, 1, None)
        sino_atten   = -np.log(sino_clipped / i0_safe)
        sino_atten   = np.clip(sino_atten, 0, None)

        print(f"[SINO CH{ch+1}] shape={sino_atten.shape}  "
              f"min={sino_atten.min():.4f}  max={sino_atten.max():.4f}")

        return sino_atten

    def _reconstruct_all(self):
        results = []
        for ch in range(4):
            self._set_status(f"Reconstruyendo canal {ch+1}/4…")
            sino  = self._build_sinogram(ch)
            recon = reconstruct_channel(sino)
            with self.lock:
                self.sinograms[ch] = sino
                self.recons[ch]    = recon
            results.append((ch, sino, recon))

        def _update_all():
            for ch, sino, recon in results:
                self._refresh_channel(ch, sino, recon)
            self.canvas.draw()

        self.root.after(0, _update_all)

    def _refresh_channel(self, ch: int, sino: np.ndarray, recon: np.ndarray):
        im_sino = self.sino_imgs[ch]
        im_sino.set_data(sino)
        vmin_s = sino.min()
        vmax_s = sino.max() if sino.max() > sino.min() else sino.min() + 1e-6
        im_sino.set_clim(vmin_s, vmax_s)
        im_sino.set_extent([0, sino.shape[1], sino.shape[0], 0])
        self.sino_axes[ch].set_xlim(0, sino.shape[1])
        self.sino_axes[ch].set_ylim(sino.shape[0], 0)

        im_recon = self.recon_imgs[ch]
        im_recon.set_data(recon)
        vmin_r = recon.min()
        vmax_r = recon.max() if recon.max() > recon.min() else recon.min() + 1e-6
        im_recon.set_clim(vmin_r, vmax_r)

        self.sino_axes[ch].set_title(
            f"Sinograma  [{sino.shape[0]}×{sino.shape[1]}]",
            fontsize=7, color=TEXT_DIM, pad=2, fontfamily="monospace"
        )
        self.recon_axes[ch].set_title(
            f"Corte axial · FBP",
            fontsize=7, color=TEXT_DIM, pad=2, fontfamily="monospace"
        )

    # ─────────────────────────────────────────
    # ACTUALIZACIONES DE UI (PROGRESO)
    # ─────────────────────────────────────────
    def _update_progress(self, proj: int):
        pct = (proj + 1) / NUM_PROJECTIONS
        for ch in range(4):
            self.prog_bars[ch].set_width(pct)

        self.progress_lbl.config(
            text=f"Proyección {proj+1} / {NUM_PROJECTIONS}  ({pct*100:.0f}%)"
        )
        self.canvas.draw_idle()

    def _set_status(self, msg: str):
        self.root.after(0, lambda: self.status_lbl.config(text=msg))

    def _set_fig_status(self, msg: str):
        self.root.after(0, lambda: (
            self.fig_status.set_text(msg),
            self.canvas.draw_idle()
        ))

    # ─────────────────────────────────────────
    # LOG
    # ─────────────────────────────────────────
    def _log(self, msg: str):
        def _do():
            self.log_text.config(state="normal")
            self.log_text.insert("end", msg + "\n")
            self.log_text.see("end")
            self.log_text.config(state="disabled")
        self.root.after(0, _do)

    # ─────────────────────────────────────────
    # CIERRE
    # ─────────────────────────────────────────
    def on_close(self):
        if self.ser and self.ser.is_open:
            self.ser.close()
        self.root.destroy()


# ──────────────────────────────────────────────
# MAIN
# ──────────────────────────────────────────────
def main():
    root = tk.Tk()
    app  = NIRTomoGUI(root)
    root.protocol("WM_DELETE_WINDOW", app.on_close)
    root.mainloop()


if __name__ == "__main__":
    main()