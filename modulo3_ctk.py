import time
import numpy as np
import customtkinter as ctk
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

from Cinematica_SAR import fk, ik, matriz_T, manipulabilidad, condicion
from Servos import q_a_servo, servo_a_q, HOME_SERVOS, SERVO_LIM
from ik_numerica import (newton_raphson, levenberg_marquardt, LIMITES_DEG,
                         dentro_de_limites)

# Paleta de la GUI
C_PANEL, C_DARK, C_EDGE = "#03122F", "#0B1F44", "#AE7DAC"
C_IDLE = "#413B61"
C_OK, C_WARN, C_BAD = "#5CDB95", "#F1916D", "#D9232D"
SLIDER_STYLE = dict(fg_color="#19305C", progress_color="#AE7DAC",
                    button_color="#413B61", button_hover_color="#AE7DAC")

KAPPA_ALERTA = 2000.0                       # a partir de aqui: cerca de una singularidad
HOME_DEG = list(np.degrees(servo_a_q(HOME_SERVOS)))
LIVE_MS = 150                               # periodo de lectura en modo "live"


def fmt_q(q):
    return "[" + ", ".join(f"{v:7.2f}" for v in np.degrees(q)) + "]°"


class Modulo3View(ctk.CTkFrame):
    def __init__(self, master, get_servos=None, is_connected=None):
        super().__init__(master, fg_color="transparent")
        self.get_servos = get_servos
        self.is_connected = is_connected
        self.q = np.radians(HOME_DEG).astype(float)
        self.sol = {"up": None, "down": None}
        self.sol_num = None
        self._last_live = None
        self._anim = None
        self._robot = None            # ultimo reporte de angulos de servo del ESP32
        self._t_robot = 0.0
        self._armar()
        self.actualizar_fk()
        self._live_tick()

    # ------------------------------------------------------------------
    #  construccion
    # ------------------------------------------------------------------
    def _panel(self, col, titulo):
        p = ctk.CTkFrame(self, fg_color=C_PANEL, corner_radius=10)
        p.grid(row=0, column=col, sticky="nsew", padx=6, pady=6)
        ctk.CTkLabel(p, text=titulo, font=("Arial", 17, "bold")).pack(pady=(14, 6))
        return p

    @staticmethod
    def _seccion(panel, fill_x=False, expand=True):
        """Seccion que se reparte el alto del panel; su contenido queda centrado en ella."""
        s = ctk.CTkFrame(panel, fg_color="transparent")
        s.pack(fill="both", expand=expand, padx=14, pady=2)
        inner = ctk.CTkFrame(s, fg_color="transparent")
        if fill_x:
            inner.pack(expand=True, fill="x")
        else:
            inner.pack(expand=True)
        return inner

    def _armar(self):
        self.grid_rowconfigure(0, weight=1)
        for c in range(3):
            self.grid_columnconfigure(c, weight=1, uniform="m3")
        FS = ("Courier New", 14)

        # ================= 1) CINEMATICA DIRECTA =================
        f1 = self._panel(0, "FORWARD KINEMATICS (FK)")
        sec = self._seccion(f1, fill_x=True)
        self.sliders, self.lbl_q = [], []
        for i, nombre in enumerate(["q1  Base", "q2  Shoulder", "q3  Elbow", "q4  Wrist"]):
            row = ctk.CTkFrame(sec, fg_color="transparent")
            row.pack(fill="x", pady=(4, 0))
            ctk.CTkLabel(row, text=nombre, anchor="w", font=("Arial", 14)).pack(side="left")
            lbl = ctk.CTkLabel(row, text="", width=70, anchor="e", font=("Courier New", 14, "bold"))
            lbl.pack(side="right")
            lo, hi = LIMITES_DEG[i]
            sc = ctk.CTkSlider(sec, from_=lo, to=hi, number_of_steps=max(1, int(round((hi - lo) * 2))),
                               command=lambda v, k=i: self._mover(k, v), **SLIDER_STYLE)
            sc.set(HOME_DEG[i])
            sc.pack(fill="x", pady=(0, 4))
            self.sliders.append(sc)
            self.lbl_q.append(lbl)

        sec = self._seccion(f1)
        ctk.CTkLabel(sec, text="Homogeneous transform  T⁰₄  (mm)", font=("Arial", 14)).pack()
        self.lbl_T = ctk.CTkLabel(sec, text="", font=("Courier New", 13), justify="center",
                                  fg_color=C_DARK, corner_radius=8)
        self.lbl_T.pack(pady=(6, 0), ipadx=10, ipady=6)

        sec = self._seccion(f1)
        self.lbl_pos = ctk.CTkLabel(sec, text="", font=("Courier New", 15, "bold"), text_color=C_EDGE)
        self.lbl_pos.pack()
        self.lbl_srv = ctk.CTkLabel(sec, text="", font=("Courier New", 13))
        self.lbl_srv.pack(pady=(2, 8))
        self.lbl_w = ctk.CTkLabel(sec, text="", font=("Arial", 14))
        self.lbl_w.pack()
        self.lbl_k = ctk.CTkLabel(sec, text="", font=("Arial", 14))
        self.lbl_k.pack()
        self.lbl_alerta = ctk.CTkLabel(sec, text="", text_color=C_BAD, font=("Arial", 14, "bold"))
        self.lbl_alerta.pack()

        sec = self._seccion(f1)
        self.sw_live = ctk.CTkSwitch(sec, text="Follow the physical robot", progress_color=C_EDGE,
                                     command=self._live_toggled)
        self.sw_live.select()
        self.sw_live.pack()
        ctk.CTkButton(sec, text="READ ROBOT", width=130, height=30, fg_color=C_IDLE,
                      hover_color=C_EDGE, command=self.leer_robot).pack(pady=(8, 4))
        self.lbl_status = ctk.CTkLabel(sec, text="", text_color=C_OK, wraplength=300, justify="center")
        self.lbl_status.pack()
        self._live_toggled()

        # ================= 2) IK ANALITICA =================
        f2 = self._panel(1, "ANALYTIC IK (elbow up / elbow down)")
        sec = self._seccion(f2)
        self.ent = {}
        for nombre, defecto in [("x (mm)", "150"), ("y (mm)", "0"),
                                ("z (mm)", "-215"), ("phi (deg)", "-90")]:
            row = ctk.CTkFrame(sec, fg_color="transparent")
            row.pack(pady=4)
            ctk.CTkLabel(row, text=nombre, anchor="w", width=100, font=("Arial", 14)).pack(side="left")
            e = ctk.CTkEntry(row, width=100, justify="center")
            e.insert(0, defecto)
            e.pack(side="left", padx=(8, 0))
            self.ent[nombre.split()[0]] = e
        ctk.CTkLabel(sec, text="z is measured from the shoulder axis (floor = -245)",
                     text_color="#93a1b8", wraplength=300, justify="center").pack(pady=(6, 0))

        sec = self._seccion(f2)
        ctk.CTkButton(sec, text="CALCULATE IK", width=200, height=34, fg_color=C_IDLE, hover_color=C_EDGE,
                      font=("Arial", 13, "bold"), command=self.calcular_ik).pack(pady=(0, 8))
        ctk.CTkButton(sec, text="TARGET = CURRENT TCP", width=200, height=30, fg_color=C_IDLE,
                      hover_color=C_EDGE, command=self.objetivo_actual).pack()

        sec = self._seccion(f2)
        self.lbl_up = ctk.CTkLabel(sec, text="Elbow up: -", font=("Courier New", 13), justify="center",
                                   wraplength=330)
        self.lbl_up.pack(pady=6)
        self.lbl_down = ctk.CTkLabel(sec, text="Elbow down: -", font=("Courier New", 13), justify="center",
                                     wraplength=330)
        self.lbl_down.pack(pady=6)

        sec = self._seccion(f2)
        bf = ctk.CTkFrame(sec, fg_color="transparent")
        bf.pack()
        ctk.CTkButton(bf, text="USE ELBOW UP", width=140, height=32, fg_color=C_IDLE, hover_color=C_EDGE,
                      command=lambda: self.usar("up")).pack(side="left", padx=5)
        ctk.CTkButton(bf, text="USE ELBOW DOWN", width=140, height=32, fg_color=C_IDLE,
                      hover_color=C_EDGE, command=lambda: self.usar("down")).pack(side="left", padx=5)

        # ================= 3) SOLVER NUMERICO =================
        f3 = self._panel(2, "NUMERICAL SOLVER MONITOR")
        sec = self._seccion(f3, expand=False)
        self.metodo = ctk.CTkOptionMenu(sec, values=["Levenberg-Marquardt", "Newton-Raphson"],
                                        width=210, fg_color=C_IDLE, button_color=C_IDLE,
                                        button_hover_color=C_EDGE)
        self.metodo.pack(pady=(0, 6))
        self.sw_lim = ctk.CTkSwitch(sec, text="Respect limits", progress_color=C_EDGE)
        self.sw_lim.select()
        self.sw_lim.pack(pady=(0, 6))
        bs = ctk.CTkFrame(sec, fg_color="transparent")
        bs.pack()
        ctk.CTkButton(bs, text="SOLVE (from current angles)", height=34, fg_color=C_IDLE,
                      hover_color=C_EDGE, font=("Arial", 13, "bold"),
                      command=self.resolver).pack(side="left", padx=4)
        ctk.CTkButton(bs, text="USE", width=64, height=34, fg_color=C_IDLE, hover_color=C_EDGE,
                      command=self.usar_numerica).pack(side="left", padx=4)
        sec = self._seccion(f3, expand=False)
        self.lbl_res = ctk.CTkLabel(sec, text="", font=("Courier New", 13), justify="center",
                                    wraplength=350)
        self.lbl_res.pack()

        self.fig = Figure(figsize=(3.6, 3.6), dpi=100, facecolor=C_PANEL)
        self.ax = self.fig.add_subplot(211)
        self.ax2 = self.fig.add_subplot(212)
        self._estilo_ejes()
        self.canvas = FigureCanvasTkAgg(self.fig, master=f3)
        self.canvas.get_tk_widget().configure(bg=C_PANEL, highlightthickness=0)
        self.canvas.get_tk_widget().pack(fill="both", expand=True, padx=10, pady=(4, 12))
        self.canvas.draw_idle()

    def _estilo_ejes(self):
        for ax, titulo, ylab in ((self.ax, "Residual error", "||e_k|| (mm)"),
                                 (self.ax2, "Jacobian condition number", "κ(J_k)")):
            ax.set_facecolor(C_DARK)
            ax.set_title(titulo, fontsize=9, color="white")
            ax.set_xlabel("iteration", color="white", fontsize=8)
            ax.set_ylabel(ylab, color="white", fontsize=8)
            ax.tick_params(colors="white", labelsize=8)
            for sp in ax.spines.values():
                sp.set_color("#666")
            ax.grid(True, color="#334", linewidth=0.6)

    # ------------------------------------------------------------------
    #  FK
    # ------------------------------------------------------------------
    def _mover(self, k, valor):
        self.q[k] = np.radians(float(valor))
        self.actualizar_fk()

    def poner_q(self, q):
        """Pone los angulos (rad) en los sliders y actualiza todo."""
        self.q = np.array(q, float)
        for i, sc in enumerate(self.sliders):
            lo, hi = LIMITES_DEG[i]
            sc.set(float(np.clip(np.degrees(self.q[i]), lo, hi)))
        self.actualizar_fk()

    def actualizar_fk(self):
        for i, lbl in enumerate(self.lbl_q):
            lbl.configure(text=f"{np.degrees(self.q[i]):6.1f}°")
        T = matriz_T(self.q)
        self.lbl_T.configure(text="\n".join(" ".join(f"{v:9.3f}" for v in fila) for fila in T))
        x, y, z, phi = fk(self.q)
        phi_deg = (np.degrees(phi) + 180.0) % 360.0 - 180.0
        self.lbl_pos.configure(text=f"x={x:6.1f} y={y:6.1f} z={z:6.1f} mm  φ={phi_deg:6.1f}°")
        self.lbl_srv.configure(text="Servos (°): " + "  ".join(f"{v:5.1f}" for v in q_a_servo(self.q)))
        w, k = manipulabilidad(self.q), condicion(self.q)
        self.lbl_w.configure(text=f"Manipulability  w(q) = {w:.4g}")
        self.lbl_k.configure(text=f"Condition number  κ(J) = {k:.4g}")
        self.lbl_alerta.configure(text="WARNING: pose close to a singularity" if k > KAPPA_ALERTA else "")

    # ------------------------------------------------------------------
    #  lectura del robot (solo lectura: este modulo NO mueve servos)
    # ------------------------------------------------------------------
    def leer_robot(self):
        if self.get_servos is None:
            return
        try:
            servos = [float(v) for v in self.get_servos()][:4]
        except Exception:
            self._estado("Could not read the Module 2 sliders.", C_WARN)
            return
        self.poner_q(servo_a_q(servos))
        self._estado("Angles read from Module 2.", C_OK)

    def _estado(self, texto, color):
        self.lbl_status.configure(text=texto, text_color=color)

    def recibir_servos(self, servos):
        """Llamado con los angulos de servo REALES que reporta el ESP32 (5 Hz)."""
        self._robot = [float(v) for v in servos[:4]]
        self._t_robot = time.time()

    def _live_toggled(self):
        """Con 'Follow the physical robot' los sliders son solo indicadores; apagado, se pueden mover a mano."""
        siguiendo = bool(self.sw_live.get())
        for sc in self.sliders:
            sc.configure(state="disabled" if siguiendo else "normal")
        self._last_live = None
        if siguiendo:
            self._estado("Following the robot...", C_OK)
        else:
            self._estado("Manual mode: move the sliders to explore.", C_WARN)

    def _live_tick(self):
        """Con el switch encendido, la FK sigue al brazo fisico.
        Fuente 1: angulos que reporta el ESP32 (siguen el movimiento real con rampa de velocidad).
        Fuente 2 (si el ESP32 no reporta): los sliders del Modulo 2 (lo comandado)."""
        try:
            if not self.winfo_viewable():        # pestaña oculta: no se actualiza nada
                self._last_live = None
            elif self.sw_live.get():
                if self._robot is not None and time.time() - self._t_robot < 1.5:
                    servos, fuente = self._robot, "ESP32 (real-time)"
                elif self.get_servos is not None:
                    servos, fuente = [float(v) for v in self.get_servos()[:4]], "Module 2 sliders (commanded)"
                else:
                    servos, fuente = None, ""
                if servos is not None:
                    servos = tuple(round(v, 1) for v in servos)
                    if servos != self._last_live:
                        self._last_live = servos
                        self.poner_q(servo_a_q(servos))
                    self._estado("Following: " + fuente, C_OK)
        except Exception:
            pass
        self.after(LIVE_MS, self._live_tick)

    # ------------------------------------------------------------------
    #  IK analitica
    # ------------------------------------------------------------------
    def _objetivo(self):
        try:
            return (float(self.ent["x"].get()), float(self.ent["y"].get()),
                    float(self.ent["z"].get()), np.radians(float(self.ent["phi"].get())))
        except ValueError:
            return None

    def calcular_ik(self):
        obj = self._objetivo()
        if obj is None:
            self.lbl_up.configure(text="Check the numbers: an entry is empty or has letters.")
            return
        for clave, arriba, lbl, nombre in (("up", True, self.lbl_up, "Elbow up  "),
                                           ("down", False, self.lbl_down, "Elbow down")):
            s = ik(*obj, elbow_up=arriba)
            self.sol[clave] = s
            if s is None:
                lbl.configure(text=f"{nombre}: out of reach", text_color=C_WARN)
            elif dentro_de_limites(s):
                lbl.configure(text=f"{nombre}: {fmt_q(s)}\n   within limits ✔", text_color=C_OK)
            else:
                lbl.configure(text=f"{nombre}: {fmt_q(s)}\n   OUT of limits ✘", text_color=C_WARN)

    def objetivo_actual(self):
        """Pone en x, y, z, phi la pose actual del TCP (FK de los angulos actuales)."""
        x, y, z, phi = fk(self.q)
        phi_deg = (np.degrees(phi) + 180.0) % 360.0 - 180.0
        for clave, val in (("x", x), ("y", y), ("z", z), ("phi", phi_deg)):
            self.ent[clave].delete(0, "end")
            self.ent[clave].insert(0, f"{val:.1f}")

    def usar(self, clave):
        if self.sol[clave] is not None:
            self.poner_q(self.sol[clave])

    # ------------------------------------------------------------------
    #  solver numerico
    # ------------------------------------------------------------------
    def resolver(self):
        obj = self._objetivo()
        if obj is None:
            self.lbl_res.configure(text="Check the target numbers (column 2).")
            return
        f = levenberg_marquardt if self.metodo.get().startswith("Lev") else newton_raphson
        qs = []
        q, ok, it, hist = f(self.q.copy(), obj, limites=bool(self.sw_lim.get()), q_hist=qs)
        self.sol_num = q
        # la grafica y el residuo se reproducen iteracion por iteracion (convergencia "en vivo")
        if self._anim is not None:
            self.after_cancel(self._anim)
        qs = (qs + [q])[:len(hist)]
        self._kap = [condicion(qi) for qi in qs]            # kappa(J_k) y w(q_k) de cada iteracion
        self._man = [manipulabilidad(qi) for qi in qs]
        self._res = (q, ok, it, list(hist))
        self._k = 0
        self._anim = None
        self._paso_solver()

    def _paso_solver(self):
        q, ok, it, hist = self._res
        k = self._k
        n = k + 1
        self.ax.clear()
        self.ax2.clear()
        self.ax.semilogy(range(n), np.maximum(hist[:n], 1e-12), "o-", ms=3, color=C_EDGE)
        self.ax.axhline(0.01, color=C_OK, ls="--", lw=0.8)
        self.ax2.semilogy(range(n), np.maximum(self._kap[:n], 1e-12), "s-", ms=3, color="#F5D547")
        self._estilo_ejes()
        for a in (self.ax, self.ax2):
            a.set_xlim(-0.5, max(len(hist) - 0.5, 1))
        self.fig.tight_layout()
        self.canvas.draw_idle()
        if k < len(hist) - 1:
            self.lbl_res.configure(
                text=(f"Iteration {k} / {len(hist) - 1}\n"
                      f"||e_k|| = {hist[k]:.4g} mm\n"
                      f"κ(J_k) = {self._kap[k]:.4g}   w(q_k) = {self._man[k]:.4g}"),
                text_color="white")
            self._k += 1
            self._anim = self.after(max(15, int(3000 / len(hist))), self._paso_solver)
        else:
            self._anim = None
            self.lbl_res.configure(
                text=(f"Converged: {'yes' if ok else 'NO'}   iterations: {it}\n"
                      f"Residual ||e_k|| = {hist[-1]:.4g} mm (last iteration)\n"
                      f"q = {fmt_q(q)}\n"
                      f"κ(J) = {self._kap[-1]:.4g}   w(q) = {self._man[-1]:.4g}"),
                text_color=C_OK if ok else C_WARN)

    def usar_numerica(self):
        if self.sol_num is not None:
            self.poner_q(self.sol_num)
