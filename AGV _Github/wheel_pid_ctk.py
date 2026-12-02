"""
wheel_pid_ctk.py - Sintonia del PID de las ruedas + odometria de la base (modulo 3.1).

El PID corre en el ESP32 (sar_agv_ws.ino). Esta pestaña:
  * manda las ganancias (K,kp,ki,kd,kf) y la velocidad deseada de cada rueda en rad/s (U,wL,wR),
  * hace una PRUEBA ESCALON y calcula tiempo de subida, sobretiro, tiempo de asentamiento y error en regimen,
  * grafica velocidad deseada vs medida de cada rueda (telemetria D del ESP32),
  * calcula la odometria (x, y, theta) con las ecuaciones 3.1 usando los INCREMENTOS de cuentas.

    from wheel_pid_ctk import WheelPIDView
    pid = WheelPIDView(container5, link)          # link = AGVLink (con on_telemetry=pid.recibir_telemetria)

Parametros de la base: base_params.json (misma carpeta). Ganancias guardadas: pid_gains.json.
"""
import collections
import json
import os
import time

import numpy as np
import customtkinter as ctk
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

C_PANEL, C_DARK, C_EDGE = "#03122F", "#0B1F44", "#AE7DAC"
C_IDLE = "#413B61"
C_OK, C_WARN, C_BAD = "#5CDB95", "#F1916D", "#D9232D"

AQUI = os.path.dirname(os.path.abspath(__file__))
PARAMS_JSON = os.path.join(AQUI, "base_params.json")
GANANCIAS_JSON = os.path.join(AQUI, "pid_gains.json")
DEFAULT_PARAMS = {"cpr_izq": 1961.0, "cpr_der": 1935.7, "r_m": 0.0375, "L_m": 0.205}
DEFAULT_GAINS = {"kp": 3.0, "ki": 8.0, "kd": 0.0, "kf": 6.0}   # iguales a las del firmware

T_PRE, T_POST = 0.5, 1.0        # s en cero antes y despues del escalon
VENTANA_S = 10.0                # segundos que se ven en vivo
LIMITE_RAD_S = 30.0             # tope de seguridad para el escalon


def cargar_params():
    p = dict(DEFAULT_PARAMS)
    try:
        with open(PARAMS_JSON, encoding="utf-8") as f:
            p.update({k: v for k, v in json.load(f).items() if k in p})
    except Exception:
        pass
    return p


def cargar_ganancias():
    g = dict(DEFAULT_GAINS)
    try:
        with open(GANANCIAS_JSON, encoding="utf-8") as f:
            g.update({k: float(v) for k, v in json.load(f).items() if k in g})
    except Exception:
        pass
    return g


def metricas_escalon(t, sp, w):
    """Metricas de una respuesta a escalon de UNA rueda.
    t (s), sp = velocidad deseada, w = medida (rad/s). Devuelve dict o None si no hay escalon."""
    t, sp, w = map(np.asarray, (t, sp, w))
    idx = np.where(np.abs(sp) > 1e-6)[0]
    if len(idx) < 5:
        return None
    i0, i1 = idx[0], idx[-1]
    amp = float(np.median(sp[i0:i1 + 1]))
    if abs(amp) < 1e-6:
        return None
    ts, tt = t[i0], t[i0:i1 + 1]
    y = w[i0:i1 + 1] / amp                     # normalizada: el escalon vale 1
    n_fin = max(3, len(y) // 4)
    y_fin = float(np.mean(y[-n_fin:]))

    def primer(nivel):
        k = np.where(y >= nivel)[0]
        return tt[k[0]] - ts if len(k) else None
    t10, t90 = primer(0.1), primer(0.9)
    fuera = np.where(np.abs(y - 1.0) > 0.02)[0]
    if len(fuera) == 0:
        asent = 0.0
    elif fuera[-1] >= len(y) - 1:
        asent = None                            # no llego a asentarse dentro del escalon
    else:
        asent = tt[fuera[-1] + 1] - ts
    return {
        "amp": amp,
        "subida": (t90 - t10) if (t10 is not None and t90 is not None) else None,
        "sobretiro": max(0.0, (float(np.max(y)) - 1.0) * 100.0),
        "asentamiento": asent,
        "error_ss": amp * (1.0 - y_fin),        # rad/s
        "error_ss_pct": (1.0 - y_fin) * 100.0,
    }


def texto_metricas(nombre, m):
    if m is None:
        return f"{nombre}: --"
    f = lambda v, u: "n/a" if v is None else f"{v:.2f} {u}"
    return (f"{nombre}: rise {f(m['subida'], 's')} | overshoot {m['sobretiro']:.1f} % | "
            f"settle(2%) {f(m['asentamiento'], 's')} | e_ss {m['error_ss']:+.2f} rad/s ({m['error_ss_pct']:+.1f} %)")


class Odometria:
    """Ecuaciones 3.1 con incrementos de cuentas (no se acumula error si un paquete llega tarde)."""
    def __init__(self, r, L, cpr_l, cpr_r):
        self.r, self.L, self.cpr_l, self.cpr_r = r, L, cpr_l, cpr_r
        self.reiniciar()

    def reiniciar(self):
        self.x = self.y = self.th = 0.0
        self.prev = None
        self.camino = [(0.0, 0.0)]

    def actualizar(self, cl, cr):
        if self.prev is None:
            self.prev = (cl, cr)
            return
        dcl, dcr = cl - self.prev[0], cr - self.prev[1]
        self.prev = (cl, cr)
        if dcl == 0 and dcr == 0:
            return
        dpl, dpr = 2 * np.pi * dcl / self.cpr_l, 2 * np.pi * dcr / self.cpr_r      # rad de cada rueda
        ds = self.r / 2.0 * (dpr + dpl)                                            # v*dt
        dth = self.r / self.L * (dpr - dpl)                                        # omega*dt
        self.x += ds * np.cos(self.th + dth / 2.0)
        self.y += ds * np.sin(self.th + dth / 2.0)
        self.th += dth
        self.camino.append((self.x, self.y))


class WheelPIDView(ctk.CTkFrame):
    def __init__(self, master, link):
        super().__init__(master, fg_color="transparent")
        self.link = link
        self.p = cargar_params()
        self.odo = Odometria(self.p["r_m"], self.p["L_m"], self.p["cpr_izq"], self.p["cpr_der"])
        self.inbox = collections.deque()               # lo llena el hilo de red; solo se vacia en el hilo de la GUI
        self.t = collections.deque(maxlen=1500)        # historial en vivo (~75 s a 20 Hz)
        self.d = {k: collections.deque(maxlen=1500) for k in ("wl", "wr", "spl", "spr", "ul", "ur")}
        self.t_rel0 = None
        self.test = None                               # dict con el estado de la prueba escalon
        self.congelado = None                          # (t, sp, w...) del ultimo test, mientras se muestra
        self._ultimo_dibujo = 0.0
        self._armar()
        self._tick()

    # ------------------------------------------------------------------ construccion
    def _entry(self, parent, label, valor, row, width=70):
        ctk.CTkLabel(parent, text=label, anchor="e", width=60).grid(row=row, column=0, padx=(6, 4), pady=3)
        e = ctk.CTkEntry(parent, width=width, justify="center")
        e.insert(0, str(valor))
        e.grid(row=row, column=1, padx=(0, 6), pady=3)
        return e

    def _armar(self):
        self.grid_columnconfigure(0, weight=0)
        self.grid_columnconfigure(1, weight=1)
        self.grid_rowconfigure(0, weight=1)

        izq = ctk.CTkScrollableFrame(self, fg_color=C_PANEL, border_width=2, border_color=C_EDGE, width=330)
        izq.grid(row=0, column=0, sticky="nsew", padx=(0, 8))

        ctk.CTkLabel(izq, text=(f"Base: r = {self.p['r_m']*1000:.1f} mm · L = {self.p['L_m']*1000:.0f} mm · "
                                f"CPR {self.p['cpr_izq']:.0f}/{self.p['cpr_der']:.0f}"),
                     text_color="#93a1b8", font=("Arial", 11)).pack(pady=(8, 2))
        ctk.CTkLabel(izq, text="Wheels in the air for the first tests", text_color=C_WARN,
                     font=("Arial", 11, "bold")).pack(pady=(0, 4))

        # --- ganancias ---
        g = cargar_ganancias()
        cg = ctk.CTkFrame(izq, fg_color=C_DARK)
        cg.pack(fill="x", padx=8, pady=4)
        ctk.CTkLabel(cg, text="PID gains (output % per rad/s)", font=("Arial", 13, "bold")).grid(
            row=0, column=0, columnspan=2, pady=(6, 2))
        self.e_kp = self._entry(cg, "Kp", g["kp"], 1)
        self.e_ki = self._entry(cg, "Ki", g["ki"], 2)
        self.e_kd = self._entry(cg, "Kd", g["kd"], 3)
        self.e_kf = self._entry(cg, "Kf (ff)", g["kf"], 4)
        fb = ctk.CTkFrame(cg, fg_color="transparent")
        fb.grid(row=5, column=0, columnspan=2, pady=(4, 8))
        ctk.CTkButton(fb, text="APPLY", width=90, fg_color=C_IDLE, hover_color=C_EDGE,
                      command=self.aplicar_ganancias).pack(side="left", padx=4)
        ctk.CTkButton(fb, text="SAVE", width=90, fg_color=C_IDLE, hover_color=C_EDGE,
                      command=self.guardar_ganancias).pack(side="left", padx=4)

        # --- escalon ---
        ce = ctk.CTkFrame(izq, fg_color=C_DARK)
        ce.pack(fill="x", padx=8, pady=4)
        ctk.CTkLabel(ce, text="Step test", font=("Arial", 13, "bold")).grid(
            row=0, column=0, columnspan=2, pady=(6, 2))
        self.e_amp = self._entry(ce, "rad/s", 5.0, 1)
        self.e_dur = self._entry(ce, "dur (s)", 2.0, 2)
        ctk.CTkLabel(ce, text="Wheel", anchor="e", width=60).grid(row=3, column=0, padx=(6, 4), pady=3)
        self.opt_rueda = ctk.CTkOptionMenu(ce, values=["Both", "Left", "Right"], width=90,
                                           fg_color=C_IDLE, button_color=C_EDGE)
        self.opt_rueda.grid(row=3, column=1, padx=(0, 6), pady=3)
        fb2 = ctk.CTkFrame(ce, fg_color="transparent")
        fb2.grid(row=4, column=0, columnspan=2, pady=(4, 8))
        self.btn_run = ctk.CTkButton(fb2, text="RUN STEP", width=100, fg_color=C_OK, text_color="#03122F",
                                     hover_color="#7be8ad", command=self.iniciar_escalon)
        self.btn_run.pack(side="left", padx=4)
        ctk.CTkButton(fb2, text="STOP", width=80, fg_color=C_BAD, hover_color="#f0434c",
                      command=self.parar).pack(side="left", padx=4)
        ctk.CTkButton(ce, text="Back to live plot", width=190, fg_color=C_IDLE, hover_color=C_EDGE,
                      command=self.volver_en_vivo).grid(row=5, column=0, columnspan=2, pady=(0, 8))
        self.lbl_estado = ctk.CTkLabel(ce, text="Ready", text_color="#9FB0D0", wraplength=300)
        self.lbl_estado.grid(row=6, column=0, columnspan=2, pady=(0, 6))

        # --- metricas ---
        cm = ctk.CTkFrame(izq, fg_color=C_DARK)
        cm.pack(fill="x", padx=8, pady=4)
        ctk.CTkLabel(cm, text="Step response", font=("Arial", 13, "bold")).pack(pady=(6, 2))
        self.lbl_ml = ctk.CTkLabel(cm, text="Left: --", wraplength=300, justify="left", anchor="w")
        self.lbl_ml.pack(fill="x", padx=8, pady=2)
        self.lbl_mr = ctk.CTkLabel(cm, text="Right: --", wraplength=300, justify="left", anchor="w")
        self.lbl_mr.pack(fill="x", padx=8, pady=(2, 8))

        # --- odometria ---
        co = ctk.CTkFrame(izq, fg_color=C_DARK)
        co.pack(fill="x", padx=8, pady=(4, 8))
        ctk.CTkLabel(co, text="Odometry (eq. 3.1)", font=("Arial", 13, "bold")).pack(pady=(6, 2))
        self.sw_odo = ctk.CTkSwitch(co, text="Live odometry (10 Hz)", progress_color=C_EDGE,
                                    command=self._odo_toggled)
        self.sw_odo.pack(pady=4)
        self.lbl_odo = ctk.CTkLabel(co, text="x = 0.000 m   y = 0.000 m   θ = 0.0°", font=("Consolas", 13))
        self.lbl_odo.pack(pady=2)
        ctk.CTkButton(co, text="Reset odometry", width=190, fg_color=C_IDLE, hover_color=C_EDGE,
                      command=self.reiniciar_odometria).pack(pady=(4, 8))

        # --- graficas ---
        der = ctk.CTkFrame(self, fg_color=C_PANEL, border_width=2, border_color=C_EDGE)
        der.grid(row=0, column=1, sticky="nsew")
        self.fig = Figure(figsize=(7, 5), dpi=100, facecolor=C_PANEL)
        gs = self.fig.add_gridspec(2, 2, width_ratios=[1.5, 1], hspace=0.45, wspace=0.28,
                                   left=0.08, right=0.97, top=0.93, bottom=0.10)
        self.axl = self.fig.add_subplot(gs[0, 0])
        self.axr = self.fig.add_subplot(gs[1, 0])
        self.axp = self.fig.add_subplot(gs[:, 1])
        for ax, tit in ((self.axl, "Left wheel"), (self.axr, "Right wheel")):
            ax.set_title(tit, color="white", fontsize=10)
            ax.set_xlabel("t (s)", color="white", fontsize=8)
            ax.set_ylabel("rad/s", color="white", fontsize=8)
        self.axp.set_title("Odometry path", color="white", fontsize=10)
        self.axp.set_xlabel("x (m)", color="white", fontsize=8)
        self.axp.set_ylabel("y (m)", color="white", fontsize=8)
        self.axp.set_aspect("equal", adjustable="datalim")
        for ax in (self.axl, self.axr, self.axp):
            ax.set_facecolor(C_DARK)
            ax.tick_params(colors="white", labelsize=8)
            ax.grid(color="#24365f", lw=0.5)
            for s in ax.spines.values():
                s.set_color("#4a5a80")
        (self.l_spl,) = self.axl.plot([], [], "--", color="#F1916D", lw=1.5, label="setpoint")
        (self.l_wl,) = self.axl.plot([], [], color=C_OK, lw=1.5, label="measured")
        (self.l_spr,) = self.axr.plot([], [], "--", color="#F1916D", lw=1.5, label="setpoint")
        (self.l_wr,) = self.axr.plot([], [], color=C_OK, lw=1.5, label="measured")
        for ax in (self.axl, self.axr):
            ax.legend(loc="lower right", fontsize=7, facecolor=C_DARK, labelcolor="white", edgecolor="#4a5a80")
        (self.l_path,) = self.axp.plot([0], [0], color="#AE7DAC", lw=1.5)
        (self.l_pos,) = self.axp.plot([0], [0], "o", color=C_OK, ms=5)
        self.canvas = FigureCanvasTkAgg(self.fig, master=der)
        self.canvas.get_tk_widget().pack(fill="both", expand=True, padx=6, pady=6)

    # ------------------------------------------------------------------ ganancias
    def _leer_ganancias(self):
        try:
            return [float(e.get().replace(",", ".")) for e in (self.e_kp, self.e_ki, self.e_kd, self.e_kf)]
        except ValueError:
            return None

    def aplicar_ganancias(self):
        g = self._leer_ganancias()
        if g is None:
            self.lbl_estado.configure(text="Invalid gains", text_color=C_BAD)
            return False
        self.link.set_pid(*g)
        self.lbl_estado.configure(text=f"Gains sent: Kp {g[0]:g}  Ki {g[1]:g}  Kd {g[2]:g}  Kf {g[3]:g}",
                                  text_color="#9FB0D0")
        return True

    def guardar_ganancias(self):
        g = self._leer_ganancias()
        if g is None:
            return
        try:
            with open(GANANCIAS_JSON, "w", encoding="utf-8") as f:
                json.dump(dict(zip(("kp", "ki", "kd", "kf"), g)), f, indent=2)
            self.lbl_estado.configure(text="Gains saved to pid_gains.json (copy them to the firmware)",
                                      text_color=C_OK)
        except OSError as e:
            self.lbl_estado.configure(text=f"Could not save: {e}", text_color=C_BAD)

    # ------------------------------------------------------------------ prueba escalon
    def iniciar_escalon(self):
        if self.test is not None:
            return
        if not self.link.connected:
            self.lbl_estado.configure(text="Not connected to the robot", text_color=C_BAD)
            return
        try:
            amp = float(self.e_amp.get().replace(",", "."))
            dur = float(self.e_dur.get().replace(",", "."))
        except ValueError:
            self.lbl_estado.configure(text="Invalid amplitude or duration", text_color=C_BAD)
            return
        if abs(amp) > LIMITE_RAD_S or not (0.2 <= dur <= 10):
            self.lbl_estado.configure(text=f"Use |rad/s| <= {LIMITE_RAD_S:g} and 0.2 <= dur <= 10 s",
                                      text_color=C_BAD)
            return
        if not self.aplicar_ganancias():
            return
        which = self.opt_rueda.get()
        self.link.set_telemetry(20)
        self.congelado = None
        self.test = {"t0": time.time(), "amp": amp, "dur": dur, "which": which, "rec": []}
        self.btn_run.configure(state="disabled")
        self.lbl_estado.configure(text="Running...", text_color=C_WARN)
        self.lbl_ml.configure(text="Left: ...")
        self.lbl_mr.configure(text="Right: ...")

    def _cmd_test(self, el):
        tst = self.test
        a = tst["amp"] if T_PRE <= el < T_PRE + tst["dur"] else 0.0
        return (a if tst["which"] in ("Both", "Left") else 0.0,
                a if tst["which"] in ("Both", "Right") else 0.0)

    def _terminar_test(self, abortado=False):
        tst, self.test = self.test, None
        self.link.set_wheels_rads(0, 0, hold=0.4)         # frena con el PID y luego regresa al mando normal
        self.link.set_telemetry(10 if self.sw_odo.get() else 0)
        self.btn_run.configure(state="normal")
        rec = np.array(tst["rec"]) if tst["rec"] else np.zeros((0, 7))
        if abortado or len(rec) < 10:
            self.lbl_estado.configure(text="Test stopped" if abortado else "No telemetry received "
                                      "(is the new firmware loaded?)", text_color=C_BAD if not abortado else C_WARN)
            return
        t = rec[:, 0] - rec[0, 0]
        self.congelado = {"t": t, "wl": rec[:, 1], "wr": rec[:, 2], "spl": rec[:, 3], "spr": rec[:, 4]}
        ml = metricas_escalon(t, rec[:, 3], rec[:, 1]) if tst["which"] in ("Both", "Left") else None
        mr = metricas_escalon(t, rec[:, 4], rec[:, 2]) if tst["which"] in ("Both", "Right") else None
        self.lbl_ml.configure(text=texto_metricas("Left", ml))
        self.lbl_mr.configure(text=texto_metricas("Right", mr))
        self.lbl_estado.configure(text="Test finished", text_color=C_OK)
        self._dibujar(forzar=True)

    def parar(self):
        self.link.set_wheels_rads(0, 0, hold=0.4)
        self.link.set_wheels(0, 0)
        if self.test is not None:
            self._terminar_test(abortado=True)

    def volver_en_vivo(self):
        self.congelado = None
        self._dibujar(forzar=True)

    # ------------------------------------------------------------------ odometria
    def _odo_toggled(self):
        if self.test is None:
            self.link.set_telemetry(10 if self.sw_odo.get() else 0)

    def reiniciar_odometria(self):
        self.link.zero_encoders()
        self.odo.reiniciar()
        self._dibujar(forzar=True)

    # ------------------------------------------------------------------ telemetria
    def recibir_telemetria(self, v):
        """Lo llama el hilo de red: SOLO encola (nada de Tk aqui). v = [t_ms, cl, cr, wl, wr, spl, spr, ul, ur]."""
        self.inbox.append(v)

    def _procesar_inbox(self):
        n = 0
        while self.inbox and n < 400:
            v = self.inbox.popleft()
            n += 1
            t = v[0] / 1000.0
            if self.t_rel0 is None:
                self.t_rel0 = t
            ts = t - self.t_rel0
            self.t.append(ts)
            for k, val in zip(("wl", "wr", "spl", "spr", "ul", "ur"), v[3:9]):
                self.d[k].append(val)
            self.odo.actualizar(v[1], v[2])
            if self.test is not None:
                self.test["rec"].append((t, v[3], v[4], v[5], v[6], v[7], v[8]))

    # ------------------------------------------------------------------ bucle
    def _tick(self):
        try:
            self._procesar_inbox()
            if self.test is not None:
                el = time.time() - self.test["t0"]
                wl, wr = self._cmd_test(el)
                self.link.set_wheels_rads(wl, wr)
                if el >= T_PRE + self.test["dur"] + T_POST:
                    self._terminar_test()
                elif not self.link.connected:
                    self._terminar_test(abortado=True)
            if self.winfo_viewable():
                self._dibujar()
        except Exception as e:                      # un fallo de dibujo no debe parar el bucle
            print(f"[WheelPID] {e!r}")
        self.after(50, self._tick)

    def _dibujar(self, forzar=False):
        ahora = time.time()
        if not forzar and ahora - self._ultimo_dibujo < 0.2:       # 5 Hz
            return
        self._ultimo_dibujo = ahora
        if self.congelado is not None:
            c = self.congelado
            t, wl, wr, spl, spr = c["t"], c["wl"], c["wr"], c["spl"], c["spr"]
            x0, x1 = (t[0], t[-1]) if len(t) else (0, 1)
        else:
            t = np.array(self.t)
            wl, wr = np.array(self.d["wl"]), np.array(self.d["wr"])
            spl, spr = np.array(self.d["spl"]), np.array(self.d["spr"])
            x1 = t[-1] if len(t) else 1.0
            x0 = x1 - VENTANA_S
            if len(t):
                m = t >= x0
                t, wl, wr, spl, spr = t[m], wl[m], wr[m], spl[m], spr[m]
        self.l_spl.set_data(t, spl); self.l_wl.set_data(t, wl)
        self.l_spr.set_data(t, spr); self.l_wr.set_data(t, wr)
        for ax, a, b in ((self.axl, spl, wl), (self.axr, spr, wr)):
            ax.set_xlim(x0, x1 if x1 > x0 else x0 + 1)
            vals = np.concatenate([a, b]) if len(a) else np.array([0.0, 1.0])
            lo, hi = min(0.0, float(vals.min())), max(1.0, float(vals.max()))
            pad = 0.1 * (hi - lo)
            ax.set_ylim(lo - pad, hi + pad)
        xs, ys = zip(*self.odo.camino)
        self.l_path.set_data(xs, ys)
        self.l_pos.set_data([self.odo.x], [self.odo.y])
        m = max(0.3, max(abs(min(xs)), abs(max(xs)), abs(min(ys)), abs(max(ys))) * 1.2)
        self.axp.set_xlim(-m, m); self.axp.set_ylim(-m, m)
        self.lbl_odo.configure(text=f"x = {self.odo.x:6.3f} m   y = {self.odo.y:6.3f} m   "
                                    f"θ = {np.degrees(self.odo.th):6.1f}°")
        self.canvas.draw_idle()
