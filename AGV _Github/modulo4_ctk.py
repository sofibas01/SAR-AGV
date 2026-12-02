import csv
import os
import time
import tkinter as tk
from tkinter import filedialog

import numpy as np
import customtkinter as ctk
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

from Cinematica_SAR import fk, ik
from Servos import q_a_servo, servo_a_q, SERVO_LIM
from ik_numerica import dentro_de_limites
from Trayectorias import planear, error_contorneo

CARPETA = os.path.dirname(os.path.abspath(__file__))

# Paleta de la GUI
C_PANEL, C_DARK, C_EDGE = "#03122F", "#0B1F44", "#AE7DAC"
C_IDLE = "#413B61"
C_OK, C_WARN, C_BAD = "#5CDB95", "#F1916D", "#D9232D"
C_TXT = "#93a1b8"

APPROACH_SPEED = 30        # grados/s al ir al punto inicial de la trayectoria
APPROACH_TOL_DEG = 3.0     # llegada al punto inicial: todos los servos a menos de esto
APPROACH_TIMEOUT_S = 15.0
SEND_PERIOD_S = 0.04       # maximo 25 mensajes J por segundo


class Modulo4View(ctk.CTkFrame):
    ALCANCE_VISTA = 350     # mm que se ven desde el eje de la cintura hasta el borde

    def __init__(self, master, send_joints=None, set_speed=None, get_servos=None,
                 is_connected=None, sync_sliders=None, rest_speed=40):
        super().__init__(master, fg_color="transparent")
        self.send_joints = send_joints
        self.set_speed = set_speed
        self.get_servos = get_servos
        self.is_connected = is_connected
        self.sync_sliders = sync_sliders
        self.rest_speed = rest_speed

        self.waypoints = []
        self.tray = None
        self.medidos = None
        self.marca = None
        self.marca_real = None
        self._robot = None              # ultimo reporte de angulos de servo del ESP32
        self._t_robot = 0.0
        self._loop = None               # id del after del bucle de reproduccion
        self._fase = None               # None | "approach" | "follow"
        self._ultimo_servos = None      # ultimos servos enviados (para congelar con STOP)
        self._W, self._H = 460, 460
        self.px = self._W / (2 * self.ALCANCE_VISTA)
        self._armar()
        self.after(100, self.dibujar)

    # ------------------------------------------------------------------
    #  construccion
    # ------------------------------------------------------------------
    def _armar(self):
        self.grid_rowconfigure(0, weight=1)
        self.grid_columnconfigure(0, weight=1, uniform="m4")
        self.grid_columnconfigure(1, weight=1, uniform="m4")

        # ---------- izquierda: lienzo ----------
        izq = ctk.CTkFrame(self, fg_color=C_PANEL, corner_radius=10)
        izq.grid(row=0, column=0, sticky="nsew", padx=6, pady=6)
        ctk.CTkLabel(izq, text="TOP VIEW  (X forward, Y left)", font=("Arial", 17, "bold")).pack(pady=(14, 2))
        ctk.CTkLabel(izq, text="Left click adds a waypoint · right click removes the last one",
                     text_color=C_TXT).pack()
        self.cv = tk.Canvas(izq, bg=C_DARK, highlightthickness=1, highlightbackground="#334")
        self.cv.pack(fill="both", expand=True, padx=14, pady=14)
        self.cv.bind("<Button-1>", self.click)
        self.cv.bind("<Button-3>", self.quitar)
        self.cv.bind("<Button-2>", self.quitar)          # macOS
        self.cv.bind("<Configure>", self._redimensionar)

        # ---------- derecha: parametros, botones y graficas ----------
        der = ctk.CTkFrame(self, fg_color=C_PANEL, corner_radius=10)
        der.grid(row=0, column=1, sticky="nsew", padx=6, pady=6)
        ctk.CTkLabel(der, text="TRAJECTORY PARAMETERS", font=("Arial", 17, "bold")).pack(pady=(14, 6))

        p = ctk.CTkFrame(der, fg_color="transparent")
        p.pack()
        self.v = {}
        campos = [("z (mm)", "-70"), ("phi (deg)", "-60"), ("v max (mm/s)", "30"),
                  ("a max (mm/s²)", "60"), ("Follow speed (°/s)", "100")]
        for i, (n, d) in enumerate(campos):
            ctk.CTkLabel(p, text=n, anchor="w", width=130).grid(row=i // 2, column=2 * (i % 2), padx=(8, 4), pady=3)
            e = ctk.CTkEntry(p, width=80, justify="center")
            e.insert(0, d)
            e.grid(row=i // 2, column=2 * (i % 2) + 1, padx=(0, 8), pady=3)
            e.bind("<FocusOut>", lambda ev: self.dibujar())
            e.bind("<Return>", lambda ev: self.dibujar())
            self.v[n.split()[0]] = e
        self.perfil = ctk.CTkOptionMenu(p, values=["LSPB (straight lines)", "Quintic (in the servos)"], width=200,
                                        fg_color=C_IDLE, button_color=C_IDLE, button_hover_color=C_EDGE)
        self.perfil.grid(row=3, column=0, columnspan=2, padx=8, pady=6)
        self.sw_codo = ctk.CTkSwitch(p, text="Elbow up", progress_color=C_EDGE, command=self.dibujar)
        self.sw_codo.select()
        self.sw_codo.grid(row=3, column=2, columnspan=2, padx=8, pady=6)

        b = ctk.CTkFrame(der, fg_color="transparent")
        b.pack(pady=(6, 2))
        for txt, cmd in (("GENERATE", self.generar), ("PLAY", self.reproducir), ("CLEAR", self.limpiar)):
            ctk.CTkButton(b, text=txt, width=110, height=32, fg_color=C_IDLE, hover_color=C_EDGE,
                          font=("Arial", 12, "bold"), command=cmd).pack(side="left", padx=4)
        b2 = ctk.CTkFrame(der, fg_color="transparent")
        b2.pack(pady=2)
        for txt, cmd in (("LOAD MEASURED CSV", self.cargar_medida), ("SIMULATE MEASUREMENT", self.simular_medida),
                         ("EXPORT SETPOINTS", self.exportar)):
            ctk.CTkButton(b2, text=txt, height=28, fg_color=C_IDLE, hover_color=C_EDGE,
                          command=cmd).pack(side="left", padx=4)

        rob = ctk.CTkFrame(der, fg_color="transparent")
        rob.pack(pady=(10, 2))
        self.sw_enviar = ctk.CTkSwitch(rob, text="Send to robot", progress_color=C_BAD,
                                       command=self._al_cambiar_envio)
        self.sw_enviar.pack(side="left", padx=10)
        ctk.CTkButton(rob, text="STOP ARM", width=120, height=32, fg_color=C_BAD, hover_color="#8F1820",
                      font=("Arial", 12, "bold"), command=self.detener).pack(side="left", padx=10)

        self.lbl = ctk.CTkLabel(der, text="Add at least 2 waypoints.", justify="center", wraplength=420)
        self.lbl.pack(pady=6, padx=10)

        self.fig = Figure(figsize=(4.4, 3.6), dpi=100, facecolor=C_PANEL)
        self.ax1 = self.fig.add_subplot(211)
        self.ax2 = self.fig.add_subplot(212)
        self.canvas = FigureCanvasTkAgg(self.fig, master=der)
        self.canvas.get_tk_widget().configure(bg=C_PANEL, highlightthickness=0)
        self.canvas.get_tk_widget().pack(fill="both", expand=True, padx=10, pady=(0, 12))
        self._graficas()

    # ------------------------------------------------------------------
    #  utilidades
    # ------------------------------------------------------------------
    def _num(self, clave, defecto):
        try:
            return float(self.v[clave].get())
        except ValueError:
            return defecto

    def _redimensionar(self, ev):
        self._W, self._H = max(ev.width, 100), max(ev.height, 100)
        self.px = min(self._W, self._H) / (2 * self.ALCANCE_VISTA)
        self.dibujar()

    def a_pix(self, x, y):
        return self._W / 2 - y * self.px, self._H / 2 - x * self.px      # y a la izquierda, x hacia arriba

    def a_mm(self, px, py):
        return (self._H / 2 - py) / self.px, (self._W / 2 - px) / self.px

    def _estado(self, texto, color="white"):
        self.lbl.configure(text=texto, text_color=color)

    def recibir_servos(self, servos):
        """Llamado con los angulos de servo REALES que reporta el ESP32 (10 Hz)."""
        self._robot = [float(v) for v in servos[:4]]
        self._t_robot = time.time()
        if self.marca_real is not None or self.winfo_ismapped():
            self._dibujar_real()

    def _servos_reales(self):
        if self._robot is not None and time.time() - self._t_robot < 1.5:
            return self._robot
        return None

    # ------------------------------------------------------------------
    #  lienzo
    # ------------------------------------------------------------------
    def zona_alcanzable(self):
        """Radios (mm) a la altura z y con el phi elegido.
        Devuelve (rmin_lim, rmax_lim, rmax_geo): el rango donde TODOS los servos quedan
        dentro de sus limites, y el alcance geometrico (sin mirar los limites)."""
        z, phi = self._num("z", -70.0), np.radians(self._num("phi", -60.0))
        r = np.arange(0, 460, 2.0)
        sols = [ik(x, 0, z, phi, bool(self.sw_codo.get())) for x in r]
        geo = np.array([s is not None for s in sols])
        if not geo.any():
            return None
        lim = np.array([s is not None and dentro_de_limites(s) for s in sols])
        if lim.any():
            return r[lim].min(), r[lim].max(), r[geo].max()
        return None, None, r[geo].max()

    def dibujar(self):
        cv = self.cv
        cv.delete("all")
        cx, cy = self._W / 2, self._H / 2
        px = self.px
        zona = self.zona_alcanzable()
        for r in range(50, self.ALCANCE_VISTA + 1, 50):
            cv.create_oval(cx - r * px, cy - r * px, cx + r * px, cy + r * px, outline="#24365f")
            cv.create_text(cx + 4, cy - r * px, text=f"{r}", anchor="nw", fill="#4a5a80", font=("Arial", 8))
        if zona:
            rmin, rmax, rgeo = zona
            cv.create_arc(cx - rgeo * px, cy - rgeo * px, cx + rgeo * px, cy + rgeo * px,
                          start=0, extent=180, style="arc", outline="#7a869f", dash=(4, 3))
            if rmax is not None:
                cv.create_arc(cx - rmax * px, cy - rmax * px, cx + rmax * px, cy + rmax * px,
                              start=0, extent=180, fill="#16463a", outline=C_OK, width=2)
                if rmin > 1:
                    cv.create_arc(cx - rmin * px, cy - rmin * px, cx + rmin * px, cy + rmin * px,
                                  start=0, extent=180, fill=C_DARK, outline=C_OK, width=1)
                cv.create_text(8, 8, anchor="nw", fill=C_OK, font=("Arial", 10),
                               text=f"Green zone (servos within limits): {rmin:.0f} to {rmax:.0f} mm from the axis\n"
                                    f"Geometric reach (dashed line): {rgeo:.0f} mm")
            else:
                cv.create_text(8, 8, anchor="nw", fill=C_WARN, font=("Arial", 10),
                               text="With this z, phi and elbow no point fits within the servo limits")
        else:
            cv.create_text(8, 8, anchor="nw", fill=C_WARN, font=("Arial", 10),
                           text="With this z and phi no point is reachable")
        cv.create_oval(cx - 5, cy - 5, cx + 5, cy + 5, fill="#dde3f0")
        cv.create_text(cx + 8, cy + 4, text="waist axis", anchor="nw", font=("Arial", 8), fill=C_TXT)
        # trayectoria comandada (azul), medida (rojo), waypoints (naranja)
        if self.tray is not None and len(self.tray["puntos"]):
            pts = [self.a_pix(*p[:2]) for p in self.tray["puntos"]]
            if len(pts) > 1:
                cv.create_line(*[v for xy in pts for v in xy], fill="#4DA3FF", width=2)
        if self.medidos is not None and len(self.medidos) > 1:
            pts = [self.a_pix(*p[:2]) for p in self.medidos]
            cv.create_line(*[v for xy in pts for v in xy], fill=C_WARN, width=1)
        if len(self.waypoints) > 1 and self.tray is None:
            pts = [self.a_pix(*w[:2]) for w in self.waypoints]
            cv.create_line(*[v for xy in pts for v in xy], fill="#7a869f", dash=(4, 3))
        for i, w in enumerate(self.waypoints):
            x, y = self.a_pix(*w[:2])
            cv.create_oval(x - 6, y - 6, x + 6, y + 6, fill="#ff9800", outline="#222")
            cv.create_text(x + 9, y - 9, text=str(i + 1), font=("Arial", 10, "bold"), fill="white")
        self.marca = None
        self.marca_real = None
        self._dibujar_real()

    def _dibujar_real(self):
        """Punto verde: donde esta el TCP segun los angulos que reporta el ESP32."""
        s = self._servos_reales()
        if self.marca_real is not None:
            self.cv.delete(self.marca_real)
            self.marca_real = None
        if s is None:
            return
        x, y = fk(servo_a_q(s))[:2]
        px, py = self.a_pix(x, y)
        self.marca_real = self.cv.create_oval(px - 7, py - 7, px + 7, py + 7, outline=C_OK, width=3)

    def click(self, ev):
        x, y = self.a_mm(ev.x, ev.y)
        self.waypoints.append((x, y, self._num("z", -70.0)))
        self.tray = None
        self.dibujar()
        self._estado(f"{len(self.waypoints)} waypoints. Last: x={x:.0f}, y={y:.0f} mm")

    def quitar(self, ev=None):
        if self.waypoints:
            self.waypoints.pop()
            self.tray = None
            self.dibujar()

    def limpiar(self):
        self.detener(silencioso=True)
        self.waypoints, self.tray, self.medidos = [], None, None
        self.dibujar()
        self._graficas()
        self._estado("Add at least 2 waypoints.")

    # ------------------------------------------------------------------
    #  trayectoria
    # ------------------------------------------------------------------
    def generar(self):
        z = self._num("z", -70.0)
        self.waypoints = [(w[0], w[1], z) for w in self.waypoints]
        metodo = "lspb" if self.perfil.get().startswith("LSPB") else "quintica"
        self.tray = planear(self.waypoints, np.radians(self._num("phi", -60.0)), metodo,
                            self._num("v", 30.0), self._num("a", 60.0), elbow_up=bool(self.sw_codo.get()))
        self.medidos = None
        self.dibujar()
        if self.tray["ok"]:
            qd = np.degrees(np.abs(np.gradient(self.tray["q"], self.tray["t"], axis=0)).max(axis=0))
            self._estado(f"Trajectory ready: {self.tray['t'][-1]:.2f} s, {len(self.tray['t'])} setpoints.\n"
                         f"Peak speed per servo (deg/s): {np.round(qd, 1)}", C_OK)
        else:
            self._estado("Cannot run:\n" + "\n".join(self.tray["avisos"]) +
                         "\nUse waypoints inside the green zone: all servos are in range there.", C_WARN)
        self._graficas()

    def _graficas(self):
        for a in (self.ax1, self.ax2):
            a.clear()
            a.set_facecolor(C_DARK)
            a.tick_params(colors="white", labelsize=8)
            for sp in a.spines.values():
                sp.set_color("#666")
            a.grid(True, color="#334", linewidth=0.6)
        if self.tray is not None and len(self.tray["t"]):
            t = self.tray["t"]
            for i, n in enumerate(["q1", "q2", "q3", "q4"]):
                self.ax1.plot(t, np.degrees(self.tray["q"][:, i]), label=n)
            self.ax1.legend(fontsize=7, ncol=4, loc="best", facecolor=C_DARK, labelcolor="white")
        self.ax1.set_title("Commanded angles (deg)", fontsize=9, color="white")
        self.ax2.set_title("Contour error (mm)", fontsize=9, color="white")
        self.ax2.set_xlabel("measured sample", fontsize=8, color="white")
        if self.tray is not None and self.tray["ok"] and self.medidos is not None and len(self.medidos) > 1:
            err, emax, erms = error_contorneo(self.medidos, self.tray["puntos"])
            self.ax2.plot(err, color=C_WARN)
            self.ax2.set_title(f"Contour error: max {emax:.2f} mm, rms {erms:.2f} mm", fontsize=9, color="white")
        self.fig.tight_layout()
        self.canvas.draw_idle()

    # ------------------------------------------------------------------
    #  reproduccion y seguimiento
    # ------------------------------------------------------------------
    def _enviando(self):
        return bool(self.sw_enviar.get()) and self.send_joints is not None

    def _al_cambiar_envio(self):
        if self.sw_enviar.get():
            if self.is_connected is not None and not self.is_connected():
                self.sw_enviar.deselect()
                self._estado("The robot is not connected (Wi-Fi SAR_AGV). The switch stays off.", C_WARN)
                return
            self._estado("Connected. PLAY now moves the arm: check that it has room and nothing in its way.", C_WARN)
        else:
            self._estado("Send to robot is off: PLAY only animates the screen.")

    def _mandar(self, q):
        servos = q_a_servo(q)
        servos = [float(np.clip(s, SERVO_LIM[i][0], SERVO_LIM[i][1])) for i, s in enumerate(servos)]
        self._ultimo_servos = servos
        self.send_joints(servos)

    def reproducir(self):
        if self.tray is None or not self.tray["ok"] or not len(self.tray["t"]):
            self._estado("First generate a valid trajectory.", C_WARN)
            return
        self.detener(silencioso=True)
        self.medidos = None
        self._grabado = []
        if self._enviando():
            if self.is_connected is not None and not self.is_connected():
                self.sw_enviar.deselect()
                self._estado("The robot is not connected. Switch turned off: only the screen is animated.", C_WARN)
                self._iniciar()
                return
            self._fase = "approach"
            self._t_approach = time.time()
            if self.set_speed:
                self.set_speed(APPROACH_SPEED)
            self._mandar(self.tray["q"][0])
            self._estado("Going slowly to the start point...", C_WARN)
            self._esperar_inicio()
        else:
            self._iniciar()

    def _esperar_inicio(self):
        if self._fase != "approach":
            return
        meta = np.array(self._ultimo_servos[:4])
        real = self._servos_reales()
        llego = False
        if real is not None:
            llego = np.max(np.abs(np.array(real) - meta)) < APPROACH_TOL_DEG
        else:
            llego = time.time() - self._t_approach > 4.0          # sin reporte: espera fija
        if llego or time.time() - self._t_approach > APPROACH_TIMEOUT_S:
            if self.set_speed:
                self.set_speed(self._num("Follow", 100.0))
            self._iniciar()
        else:
            self._loop = self.after(100, self._esperar_inicio)

    def _iniciar(self):
        self._fase = "follow"
        self._t0 = time.time()
        self._k_ult = -1
        self._t_envio = 0.0
        self._grabado = []
        self._t_grab = 0.0
        self._estado("Following the trajectory..." if self._enviando() else "Animating (nothing is sent)...")
        self._bucle()

    def _bucle(self):
        if self._fase != "follow":
            return
        t, q, P = self.tray["t"], self.tray["q"], self.tray["puntos"]
        el = time.time() - self._t0
        k = int(np.clip(np.searchsorted(t, el, side="right") - 1, 0, len(t) - 1))
        ahora = time.time()
        if k != self._k_ult:
            self._k_ult = k
            if self._enviando() and ahora - self._t_envio >= SEND_PERIOD_S:
                self._t_envio = ahora
                self._mandar(q[k])
            if self.marca is not None:
                self.cv.delete(self.marca)
            x, y = self.a_pix(*P[k][:2])
            self.marca = self.cv.create_oval(x - 6, y - 6, x + 6, y + 6, fill=C_WARN, outline="")
        if self._enviando():
            real = self._servos_reales()
            if real is not None and self._t_robot != self._t_grab:     # un punto por cada reporte nuevo
                self._t_grab = self._t_robot                           # TCP estimado: FK de los angulos del ESP32
                self._grabado.append(fk(servo_a_q(real))[:3])
        if el >= t[-1] + 0.3:
            self._terminar()
            return
        self._loop = self.after(20, self._bucle)

    def _terminar(self):
        self._loop = None
        self._fase = None
        if self._enviando():
            self._mandar(self.tray["q"][-1])           # asegura el punto final
            if self.set_speed:
                self.set_speed(self.rest_speed)
            if self.sync_sliders and self._ultimo_servos:
                self.sync_sliders(self._ultimo_servos[:4])
            if len(self._grabado) > 2:
                self.medidos = np.array(self._grabado)
                self._tras_medida(real=True)
                return
        self._estado("Trajectory finished.", C_OK)

    def detener(self, silencioso=False):
        """Cancela la reproduccion y, si se estaba enviando, congela el brazo donde esta."""
        estaba = self._fase is not None
        if self._loop is not None:
            self.after_cancel(self._loop)
            self._loop = None
        self._fase = None
        if estaba and self._enviando():
            real = self._servos_reales()
            hold = real if real is not None else self._ultimo_servos
            if hold is not None:
                self.send_joints([float(v) for v in hold[:4]])
                if self.sync_sliders:
                    self.sync_sliders([float(v) for v in hold[:4]])
            if self.set_speed:
                self.set_speed(self.rest_speed)
        if not silencioso:
            self._estado("Arm stopped." if estaba else "Nothing was playing.", C_WARN if estaba else "white")

    # ------------------------------------------------------------------
    #  medicion y exportacion
    # ------------------------------------------------------------------
    def cargar_medida(self):
        ruta = filedialog.askopenfilename(initialdir=CARPETA, filetypes=[("CSV", "*.csv"), ("All", "*.*")])
        if not ruta:
            return
        try:
            with open(ruta, newline="") as f:
                filas = [r for r in csv.reader(f) if len(r) >= 2]
            self.medidos = np.array([[float(r[0]), float(r[1]), 0.0] for r in filas])
        except ValueError:
            self._estado("The CSV must contain only numbers: x,y in mm (no header).", C_WARN)
            return
        if self.tray is None or not self.tray["ok"]:
            self._estado("Generate a valid trajectory first, then load the measurement.", C_WARN)
            return
        self._tras_medida()

    def simular_medida(self):
        """Medicion SIMULADA (ruido de 1.5 mm y un sesgo lento) para probar el monitor."""
        if self.tray is None or not self.tray["ok"]:
            self._estado("First generate a valid trajectory.", C_WARN)
            return
        rng = np.random.default_rng(1)
        P = self.tray["puntos"].copy()
        sesgo = np.linspace(0, 4.0, len(P))[:, None] * np.array([[0.0, 1.0, 0.0]])
        self.medidos = P + rng.normal(0, 1.5, P.shape) + sesgo
        self._tras_medida(simulada=True)

    def _tras_medida(self, simulada=False, real=False):
        err, emax, erms = error_contorneo(self.medidos, self.tray["puntos"])
        prefijo = ("(SIMULATED MEASUREMENT) " if simulada else
                   "(TCP estimated from the angles the ESP32 reports; servos have no encoder) " if real else "")
        self._estado(prefijo + f"Contour error: max {emax:.2f} mm, rms {erms:.2f} mm")
        self.dibujar()
        self._graficas()

    def exportar(self):
        if self.tray is None or not self.tray["ok"]:
            self._estado("First generate a valid trajectory.", C_WARN)
            return
        ruta = filedialog.asksaveasfilename(initialdir=CARPETA, initialfile="setpoints.csv",
                                            defaultextension=".csv", filetypes=[("CSV", "*.csv")])
        if not ruta:
            return
        with open(ruta, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "x_mm", "y_mm", "z_mm", "q1_deg", "q2_deg", "q3_deg", "q4_deg",
                        "servo1", "servo2", "servo3", "servo4"])
            for t, p, q in zip(self.tray["t"], self.tray["puntos"], self.tray["q"]):
                w.writerow([f"{t:.4f}", *[f"{v:.3f}" for v in p], *[f"{v:.3f}" for v in np.degrees(q)],
                            *[f"{v:.2f}" for v in q_a_servo(q)]])
        self._estado(f"Setpoints saved to {ruta}", C_OK)
