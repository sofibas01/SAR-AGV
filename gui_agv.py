import time
import customtkinter
import customtkinter as ctk
import cv2
from PIL import Image

import tkinter


class SafeDoubleVar(ctk.DoubleVar):
    
    def __init__(self, *args, **kw):
        super().__init__(*args, **kw)
        self._last = float(kw.get("value", 0.0))

    def get(self):
        try:
            self._last = super().get()
        except (tkinter.TclError, ValueError):
            pass
        return self._last

    def set(self, value):
        super().set(value)
        try:
            self._last = float(value)
        except (TypeError, ValueError):
            pass


import numpy as np
from Cinematica_SAR import fk, ik
from Servos import q_a_servo, servo_a_q, SERVO_LIM
from ik_numerica import dentro_de_limites, LIMITES_DEG
from agv_link import AGVLink
from gamepad_view import GamepadView
from vision_module import VisionModule
from modulo3_ctk import Modulo3View
from modulo4_ctk import Modulo4View

#APPEARANCE SETUP
ctk.set_appearance_mode("dark")
ctk.set_default_color_theme("blue")

#WINDOW CONFIGURATION
app = customtkinter.CTk()
app.after(0, lambda: app.state('zoomed'))
app.title("GUI AVG")
app.configure(fg_color="#03122F")

#TAB CONFIGURATION
tabview = customtkinter.CTkTabview(master=app, segmented_button_fg_color="#19305C",
                                   segmented_button_selected_color="#03122F",
                                   segmented_button_unselected_color="#19305C",
                                   segmented_button_selected_hover_color="#03122F",
                                   segmented_button_unselected_hover_color="#03122F")
tabview.pack(fill="both", expand=True, padx=30, pady=30)

#TAB NAME
tab_1 = tabview.add("Real-Time Camera Stream & Target Detection Overlay")
tab_2 = tabview.add("Multi-Mode Remote Teleoperation")
tab_3 = tabview.add("Kinematics & Numerical Solver Diagnostics Monitor")
tab_4 = tabview.add("Interactive Path Tracing & Trajectory Following")

tabview.set("Multi-Mode Remote Teleoperation")  # set currently visible tab
tabview.configure(fg_color="#03122F")

# ---------- Batería del robot (visible desde cualquier pestaña) ----------
BAT_CELLS = 3            # celdas LiPo en serie del pack (3S = 11.1 V). CÁMBIALO si tu pack es otro
BAT_CURVE = [(3.30, 0), (3.60, 10), (3.70, 25), (3.80, 50), (3.90, 65), (4.00, 80), (4.10, 92), (4.20, 100)]
BAT_LOW, BAT_WARN = 20, 40          # % por debajo del cual se pone en rojo / naranja

def bat_percent(volts):
    """Porcentaje aproximado de un pack LiPo a partir del voltaje (curva en reposo, por celda)."""
    cell = volts / BAT_CELLS
    return float(np.interp(cell, [v for v, _ in BAT_CURVE], [p for _, p in BAT_CURVE]))

lbl_bat = ctk.CTkLabel(app, text="🔋 --", font=("Arial", 14, "bold"), text_color="#9FB0D0")
lbl_bat.place(relx=1.0, x=-45, y=4, anchor="ne")


#TAB_1 Real-Time Camera Stream & Target Detection Overlay
m1_title = ctk.CTkLabel(tab_1, text="MODULE 1: REAL-TIME CAMERA STREAM & TARGET DETECTION OVERLAY", font=("Arial", 24, "bold"),text_color="white")
m1_title.place(x=20, y=30)

container1 = ctk.CTkFrame(tab_1, fg_color="#19305C")
container1.pack(fill="both", expand=True, padx=20, pady=(90, 20))

vision = VisionModule(container1, app)


#TAB_2 Multi-Mode Remote Teleoperation
m2_title = ctk.CTkLabel(tab_2, text="MODULE 2: MULTI-MODE REMOTE TELEOPERATION", font=("Arial", 24, "bold"),text_color="white")
m2_title.place(x=20, y=30)

#CONTAINER (deja 90 px arriba para el título)
container2 = ctk.CTkFrame(tab_2, fg_color="#03122F")
container2.pack(fill="both", expand=True, padx=20, pady=(90, 20))

#LOS 3 MODOS, UNO AL LADO DEL OTRO
frame_a = ctk.CTkFrame(container2, fg_color = "#19305C")
frame_b = ctk.CTkFrame(container2, fg_color = "#19305C")
frame_c = ctk.CTkFrame(container2, fg_color = "#19305C")
# Tamaño fijo: 3 columnas iguales; el contenido no puede cambiar el tamaño de los frames
container2.grid_rowconfigure(0, weight=1)
for i, f in enumerate((frame_a, frame_b, frame_c)):
    container2.grid_columnconfigure(i, weight=1, uniform="modos")
    f.grid(row=0, column=i, sticky="nsew", padx=5)
    f.pack_propagate(False)
    f.grid_propagate(False)

#TITULOS
ctk.CTkLabel(frame_a, text="MODE A: JOINT JOGGING", font=("Arial", 20, "bold")).pack(pady=15)
ctk.CTkLabel(frame_b, text="MODE B: GAMEPAD (XBOX)", font=("Arial", 20, "bold")).pack(pady=15)
ctk.CTkLabel(frame_c, text="MODE C: CARTESIAN TCP", font=("Arial", 20, "bold")).pack(pady=15)

#MODE A
ctk.CTkLabel(frame_a, text="ARM JOINTS (°)", font=("Arial", 16, "bold")).pack(anchor="center", padx=20, pady=(6, 2))

btn_home = ctk.CTkButton(frame_a, text="HOME POSITION", font=("Arial", 12, "bold"),
                         fg_color="#413B61", hover_color="#AE7DAC", height=32)
btn_home.pack(pady=(2, 4))

# Estilo común de los sliders
SLIDER_STYLE = dict(fg_color="#03122F",            # riel (la parte sin llenar)
                    progress_color="#AE7DAC",      # parte llenada
                    button_color="#413B61",        # la perilla
                    button_hover_color="#AE7DAC")

def make_row(parent, text, var, lo, hi, steps):
    """Una fila compacta: etiqueta | slider | entry. Devuelve el slider."""
    row = ctk.CTkFrame(parent, fg_color="transparent")
    row.pack(fill="both", expand=True, padx=15, pady=2)   # expand: las filas se reparten todo el alto
    row.grid_columnconfigure(1, weight=1)
    row.grid_rowconfigure(0, weight=1)
    ctk.CTkLabel(row, text=text, width=125, anchor="w").grid(row=0, column=0, padx=(0, 8))
    sl = ctk.CTkSlider(row, from_=lo, to=hi, number_of_steps=steps, variable=var, **SLIDER_STYLE)
    sl.grid(row=0, column=1, sticky="ew")
    ctk.CTkEntry(row, textvariable=var, width=65, justify="center").grid(row=0, column=2, padx=(8, 0))
    return sl

# Los sliders son ángulo de servo (0..180°); arrancan en la posición inicial de cada servo
v1 = SafeDoubleVar(value=90)     # base
v2 = SafeDoubleVar(value=90)     # hombro
v3 = SafeDoubleVar(value=180)    # codo
v4 = SafeDoubleVar(value=2)      # muñeca (en 0° temblaba)
roll_var = SafeDoubleVar(value=90)       # θ5: roll de muñeca
grip_var = SafeDoubleVar(value=77)      # gripper: ángulo de servo directo (77° = abierto)

make_row(frame_a, "θ1 (Base)",      v1, 0, 180, 180)
make_row(frame_a, "θ2 (Shoulder)",  v2, 0, 180, 180)
make_row(frame_a, "θ3 (Elbow)",     v3, 0, 180, 180)
make_row(frame_a, "θ4 (Wrist)",     v4, 0, 180, 180)
make_row(frame_a, "θ5 (Wrist roll)", roll_var, 0, 180, 180)

ctk.CTkLabel(frame_a, text="GRIPPER (°)", font=("Arial", 16, "bold")).pack(anchor="center", padx=20, pady=(14, 2))
make_row(frame_a, "Gripper servo", grip_var, 0, 180, 180)   # SIN límites: ojo con el tope mecánico

# MANUAL WHEEL SPEED OVERRIDES (-100..100 %, arrancan en 0)
ctk.CTkLabel(frame_a, text="WHEEL SPEED OVERRIDES (%)", font=("Arial", 16, "bold")).pack(anchor="center", padx=20, pady=(14, 2))

v_R = SafeDoubleVar(value=0)
v_L = SafeDoubleVar(value=0)
WHEEL_MAX_PCT = 30      # tope de velocidad de las ruedas (sliders y joystick)
slider_L = make_row(frame_a, "v_L (Left)",  v_L, -WHEEL_MAX_PCT, WHEEL_MAX_PCT, 2 * WHEEL_MAX_PCT)
slider_R = make_row(frame_a, "v_R (Right)", v_R, -WHEEL_MAX_PCT, WHEEL_MAX_PCT, 2 * WHEEL_MAX_PCT)

btn_stop = ctk.CTkButton(frame_a, text="STOP WHEELS", font=("Arial", 12, "bold"),
                         fg_color="#D9232D", hover_color="#8F1820", height=35)
btn_stop.pack(pady=(0, 15))


#MODE B
gamepad = GamepadView(frame_b)
gamepad.pack(fill="both", expand=True, padx=10, pady=10)
lbl_extra = ctk.CTkLabel(frame_b, text="θ5 ROLL 90°    GRIPPER 77°",
                         font=("Consolas", 18, "bold"))
lbl_extra.pack(pady=(0, 12))

#MODE C
ctk.CTkLabel(frame_c, text="TCP POSITION", font=("Arial", 16, "bold")).pack(pady=(10, 15))

# X
ctk.CTkLabel(frame_c, text="X (mm)").place(relx=0.30, y=130, anchor="center")
entry_x = ctk.CTkEntry(frame_c, placeholder_text="Enter X", width=150, justify="center")
entry_x.place(relx=0.30, y=160, anchor="center")

# Y
ctk.CTkLabel(frame_c, text="Y (mm)").place(relx=0.70, y=130, anchor="center")
entry_y = ctk.CTkEntry(frame_c, placeholder_text="Enter Y", width=150, justify="center")
entry_y.place(relx=0.70, y=160, anchor="center")

# Z
ctk.CTkLabel(frame_c, text="Z (mm)").place(relx=0.30, y=230, anchor="center")
entry_z = ctk.CTkEntry(frame_c, placeholder_text="Enter Z", width=150, justify="center")
entry_z.place(relx=0.30, y=260, anchor="center")

# PHI
ctk.CTkLabel(frame_c, text="φ (°)").place(relx=0.70, y=230, anchor="center")
entry_phi = ctk.CTkEntry(frame_c, placeholder_text="Enter φ", width=150, justify="center")
entry_phi.place(relx=0.70, y=260, anchor="center")

ctk.CTkLabel(frame_c, text="Origin: shoulder axis (floor z = -245) · φ = -90° gripper pointing down",
             text_color="#93a1b8", font=("Arial", 11)).place(relx=0.5, y=292, anchor="center")
sw_autophi = ctk.CTkSwitch(frame_c, text="Auto φ (adjust it if the servos can't reach it)",
                           progress_color="#AE7DAC")
sw_autophi.select()
sw_autophi.place(relx=0.5, y=318, anchor="center")

#BUTTON
btn_clear = ctk.CTkButton(
    frame_c,
    text="CLEAR INPUTS",
    font=("Arial", 12, "bold"),
    fg_color="#413B61",
    hover_color="#AE7DAC",
    width=180,
    height=35
)
btn_clear.place(relx=0.5, y=360, anchor="center")

btn_execute = ctk.CTkButton(
    frame_c,
    text="EXECUTE MOVE",
    font=("Arial", 12, "bold"),
    fg_color="#F1916D",
    hover_color="#F3DADF",
    width=180,
    height=35
)
btn_execute.place(relx=0.5, y=413, anchor="center")

# TCP ACTUAL (FK en vivo desde el ESP32)
lbl_tcp = ctk.CTkLabel(frame_c, text="TCP: --")
lbl_tcp.place(relx=0.5, y=462, anchor="center")


# EXECUTION RESULTS
ctk.CTkLabel(
    frame_c,
    text="RESULTS",
    font=("Arial", 16, "bold")
).place(relx=0.5, y=500, anchor="center")

# IK METHOD
ctk.CTkLabel(frame_c, text="IK Calculation", font=("Arial", 13, "bold")).place(relx=0.25, y=550, anchor="center")
lbl_ik_status = ctk.CTkLabel(frame_c, text="Not calculated", text_color="#F1916D")
lbl_ik_status.place(relx=0.25, y=580, anchor="center")

# JOINT LIMITS
ctk.CTkLabel(frame_c, text="Joint Limits", font=("Arial", 13, "bold")).place(relx=0.75, y=550, anchor="center")
lbl_limits_status = ctk.CTkLabel(frame_c, text="Not verified", text_color="#F1916D")
lbl_limits_status.place(relx=0.75, y=580, anchor="center")

# INDICADOR DE ENLACE CON EL ESP32 (esquina superior derecha de la pestaña)
lbl_link = ctk.CTkLabel(tab_2, text="● DISCONNECTED", text_color="#F1916D",
                        font=("Arial", 14, "bold"))
lbl_link.place(relx=1.0, x=-30, y=35, anchor="ne")

#TAB_3 Kinematics & Numerical Solver Diagnostics Monitor
m3_title = ctk.CTkLabel(tab_3, text="MODULE 3: KINEMATICS & NUMERICAL SOLVER DIAGNOSTICS MONITOR", font=("Arial", 24, "bold"),text_color="white")
m3_title.place(x=20, y=30)

container3 = ctk.CTkFrame(tab_3, fg_color="#19305C")
container3.pack(fill="both", expand=True, padx=20, pady=(90, 20))

#TAB_4 Interactive Path Tracing & Trajectory Following
m4_title = ctk.CTkLabel(tab_4, text="MODULE 4: INTERACTIVE PATH TRACING & TRAJECTORY FOLLOWING", font=("Arial", 24, "bold"),text_color="white")
m4_title.place(x=20, y=30)

container4 = ctk.CTkFrame(tab_4, fg_color="#19305C")
container4.pack(fill="both", expand=True, padx=20, pady=(90, 20))


# =====================================================================
#  ENLACE WI-FI CON EL ESP32-S3  (Modos A, B y C)
#  La PC debe estar conectada a la red "AGV-SAR"
# =====================================================================
state = {"suppress": False, "pending": False}
joint_vars = [v1, v2, v3, v4]

def ui(fn):
    """Ejecuta fn en el hilo de la GUI (los callbacks llegan desde otro hilo)."""
    try:
        app.after(0, fn)
    except Exception:
        pass   # la ventana ya se cerró

# ---------- Callbacks desde el ESP32 ----------
def on_battery(volts):
    pct = bat_percent(volts)
    color = "#D9232D" if pct < BAT_LOW else ("#F1916D" if pct < BAT_WARN else "#5CDB95")
    txt = f"🔋 {volts:.1f} V · {pct:.0f}%" + ("  LOW BATTERY" if pct < BAT_LOW else "")
    ui(lambda: lbl_bat.configure(text=txt, text_color=color))

def on_status(ok):
    ui(lambda: lbl_link.configure(
        text="● CONNECTED" if ok else "● DISCONNECTED",
        text_color="#5CDB95" if ok else "#F1916D"))
    if not ok:
        ui(lambda: lbl_bat.configure(text="🔋 --", text_color="#9FB0D0"))

def on_pose(x, y, z, phi):
    ui(lambda: lbl_tcp.configure(
        text=f"TCP: X={x:.0f}  Y={y:.0f}  Z={z:.0f} mm   φ={phi:.0f}°"))

def on_result(ok, data):
    def upd():
        if ok:
            state["suppress"] = True     # evita reenviar J (cancelaría la trayectoria)
            for var, val in zip(joint_vars, data[:4]):
                var.set(round(val, 1))
            state["suppress"] = False
            lbl_ik_status.configure(text="Solved ✔", text_color="#5CDB95")
            lbl_limits_status.configure(text="Within limits ✔", text_color="#5CDB95")
        elif "alcance" in data:
            lbl_ik_status.configure(text="Unreachable (|D|>1)", text_color="#F1916D")
            lbl_limits_status.configure(text="Not verified", text_color="#F1916D")
        else:
            lbl_ik_status.configure(text="Solved ✔", text_color="#5CDB95")
            lbl_limits_status.configure(text="Out of limits ✘", text_color="#D9232D")
    ui(upd)

def on_joints(*servos):
    def upd():                                   # los Módulos 3 y 4 siguen los ángulos reales del brazo
        kin3.recibir_servos(servos)
        kin4.recibir_servos(servos)
        if lbl_tcp.winfo_viewable():             # solo si el Módulo 2 está a la vista
            x, y, z, phi = fk(servo_a_q(servos[:4]))
            txt = f"TCP: X={x:.0f}  Y={y:.0f}  Z={z:.0f} mm   φ={np.degrees(phi):.0f}°"
            if txt != lbl_tcp.cget("text"):
                lbl_tcp.configure(text=txt)
    ui(upd)

link = AGVLink(on_pose=on_pose, on_result=on_result, on_status=on_status, on_joints=on_joints,
               on_battery=on_battery)
link.start()

# ---------- Módulo 3: monitor de cinemática (FK / IK / solver). Solo lee, no mueve servos ----------
kin3 = Modulo3View(container3,
                   get_servos=lambda: [v.get() for v in joint_vars],
                   is_connected=lambda: link.connected)
kin3.pack(fill="both", expand=True, padx=10, pady=10)

# ---------- Módulo 4: trayectorias. Manda J al brazo y sube/baja la velocidad de los servos (V) ----------
SERVO_SPEED_REST = 40        # velocidad de reposo del brazo (grados/s)

def kin_sync_sliders(servos):
    """Al terminar o parar una trayectoria, los sliders del Módulo 2 quedan donde quedó el brazo
    (sin reenviar nada), para que un movimiento posterior no lo haga saltar."""
    state["suppress"] = True
    for var, val in zip(joint_vars, servos):
        var.set(round(float(val), 1))
    state["suppress"] = False

kin4 = Modulo4View(container4,
                   send_joints=lambda s: link.send_joints(*s),
                   set_speed=link.set_servo_speed,
                   get_servos=lambda: [v.get() for v in joint_vars],
                   is_connected=lambda: link.connected,
                   sync_sliders=kin_sync_sliders,
                   rest_speed=SERVO_SPEED_REST)
kin4.pack(fill="both", expand=True, padx=10, pady=10)

# ---------- Modo A: joints (sliders y entries), máx. 20 Hz ----------
def _send_joints_now():
    state["pending"] = False
    if time.time() < state.get("skip_until", 0):
        return
    try:
        link.send_joints(*[v.get() for v in joint_vars])
    except Exception:
        pass    # texto inválido en un entry

def on_joint_change(*_):
    if state["suppress"] or state["pending"]:
        return
    state["pending"] = True
    app.after(50, _send_joints_now)

for v in joint_vars:
    v.trace_add("write", on_joint_change)

# ---------- Modo A: roll de muñeca y gripper (mensaje E), máx. 20 Hz ----------
state["suppress_extra"] = False
state["pending_extra"] = False

def _send_extra_now():
    state["pending_extra"] = False
    if time.time() < state.get("skip_until", 0):
        return
    try:
        extra["roll"] = roll_var.get()
        extra["grip"] = grip_var.get()
        link.send_extra(extra["roll"], extra["grip"])
    except Exception:
        pass    # texto inválido en un entry

def on_extra_change(*_):
    if state["suppress_extra"]:
        return
    try:                                    # actualiza ya, para que el mando no pelee con el slider
        extra["roll"] = roll_var.get()
        extra["grip"] = grip_var.get()
    except Exception:
        return
    if state["pending_extra"]:
        return
    state["pending_extra"] = True
    app.after(50, _send_extra_now)

roll_var.trace_add("write", on_extra_change)
grip_var.trace_add("write", on_extra_change)

# ---------- Posición inicial (HOME), lenta: la controla el firmware ----------
HOME_JOINTS = [90, 90, 180, 2]     # base, hombro, codo, muñeca (ángulo de servo)
HOME_ROLL = 90

def go_home():
    state["suppress"] = state["suppress_extra"] = True     # no reenviar J/E mientras se acomodan los sliders
    for var, val in zip(joint_vars, HOME_JOINTS):
        var.set(val)
    roll_var.set(HOME_ROLL)
    extra["roll"] = HOME_ROLL
    extra_sent["v"] = (HOME_ROLL, round(extra["grip"]))    # que el mando no reenvíe E (cancelaría el home)
    state["suppress"] = state["suppress_extra"] = False
    state["pending"] = state["pending_extra"] = False
    state["skip_until"] = time.time() + 0.3                # descarta envíos J/E que ya estaban agendados
    link.send_home()

btn_home.configure(command=go_home)

# ---------- Ruedas ----------
def on_wheel_change(*_):
    try:
        link.set_wheels(v_L.get(), v_R.get())
    except Exception:
        link.set_wheels(0, 0)

def wheels_zero(event=None):
    v_L.set(0)
    v_R.set(0)
    link.set_wheels(0, 0)

v_L.trace_add("write", on_wheel_change)
v_R.trace_add("write", on_wheel_change)
slider_L.bind("<ButtonRelease-1>", wheels_zero)   # dead-man: al soltar vuelve a 0
slider_R.bind("<ButtonRelease-1>", wheels_zero)
btn_stop.configure(command=wheels_zero)

# ---------- Modo C ----------
def _en_limites(q, tol=0.5):
    """¿Todas las articulaciones dentro de sus límites? (tol en grados: el home queda justo en el límite)."""
    d = np.degrees(q)
    return all(LIMITES_DEG[i][0] - tol <= d[i] <= LIMITES_DEG[i][1] + tol for i in range(4))

def _ik_en_limites(x, y, z, phi_deg):
    """Primera solución (codo arriba, luego abajo) que cae dentro de los límites, o None.
    Devuelve (q, codo, fuera) donde fuera = (q, codo, 'q3, q4') si hay solución pero se sale."""
    fuera = None
    for arriba, nombre in ((True, "elbow up"), (False, "elbow down")):
        q = ik(x, y, z, np.radians(phi_deg), elbow_up=arriba)
        if q is None:
            continue
        if _en_limites(q):
            return q, nombre, None
        if fuera is None:
            qd = np.degrees(q)
            mal = [f"q{i + 1}" for i in range(4)
                   if qd[i] < LIMITES_DEG[i][0] - 0.5 or qd[i] > LIMITES_DEG[i][1] + 0.5]
            fuera = (q, nombre, ", ".join(mal))
    return None, "", fuera

def solve_tcp(x, y, z, phi_deg, auto_phi=True):
    """IK analítica (la de Cinematica_SAR) para una pose del TCP.
    Si con el φ pedido el punto no se alcanza o algún servo se sale de su límite, y auto_phi está activo,
    busca el φ más cercano (de 1° en 1°) con el que sí cabe. Devuelve (estado, q, servos, codo, detalle, phi_usado):
      estado = "ok" | "unreachable" | "limits"."""
    q, nombre, fuera = _ik_en_limites(x, y, z, phi_deg)
    phi_usado = phi_deg
    if q is None and auto_phi:
        for d in range(1, 181):
            for cand in (phi_deg + d, phi_deg - d):
                q2, n2, _ = _ik_en_limites(x, y, z, cand)
                if q2 is not None:
                    q, nombre, phi_usado = q2, n2, cand
                    break
            if q is not None:
                break
    if q is not None:
        servos = [float(np.clip(v, SERVO_LIM[i][0], SERVO_LIM[i][1])) for i, v in enumerate(q_a_servo(q))]
        return "ok", q, servos, nombre, "", phi_usado
    if fuera is None:
        return "unreachable", None, None, "", "", phi_deg
    return "limits", fuera[0], None, fuera[1], fuera[2], phi_deg

MOVE_STAGGER_MS = 400
MOVE_ORDER = (1, 2, 3, 0)          # índices de joint_vars: hombro, codo, muñeca, base

def execute_move():
    try:
        x = float(entry_x.get())
        y = float(entry_y.get())
        z = float(entry_z.get())
        phi = float(entry_phi.get())
    except ValueError:
        lbl_ik_status.configure(text="Invalid input", text_color="#F1916D")
        return
    estado, q, servos, codo, detalle, phi_usado = solve_tcp(x, y, z, phi, bool(sw_autophi.get()))
    if estado == "unreachable":
        lbl_ik_status.configure(text="Unreachable (out of reach)", text_color="#F1916D")
        lbl_limits_status.configure(text="Not verified", text_color="#F1916D")
        return
    if estado == "limits":
        lbl_ik_status.configure(text=f"Solved ✔ ({codo})", text_color="#5CDB95")
        lbl_limits_status.configure(text=f"Out of limits ✘ ({detalle})", text_color="#D9232D")
        return                                              # no se mueve el brazo
    if abs(phi_usado - phi) > 1e-9:                         # el φ pedido no cabía: se ajustó
        entry_phi.delete(0, "end")
        entry_phi.insert(0, f"{phi_usado:.0f}")
        lbl_ik_status.configure(text=f"Solved ✔ ({codo}, φ→{phi_usado:.0f}°)", text_color="#5CDB95")
    else:
        lbl_ik_status.configure(text=f"Solved ✔ ({codo})", text_color="#5CDB95")
    lbl_limits_status.configure(text="Within limits ✔", text_color="#5CDB95")
    # Se mueven escalonados (no los 4 a la vez) para no hundir la alimentación y que no se caiga el Wi-Fi.
    # Orden: hombro, codo, muñeca, base. Ajusta MOVE_STAGGER_MS si sigue fallando (más alto = más suave).
    for k, idx in enumerate(MOVE_ORDER):
        app.after(k * MOVE_STAGGER_MS, lambda i=idx, v=round(servos[idx], 1): joint_vars[i].set(v))

def clear_inputs():
    for e in (entry_x, entry_y, entry_z, entry_phi):
        e.delete(0, "end")
    lbl_ik_status.configure(text="Not calculated", text_color="#F1916D")
    lbl_limits_status.configure(text="Not verified", text_color="#F1916D")

btn_execute.configure(command=execute_move)
btn_clear.configure(command=clear_inputs)

# ---------- Modo B: mando -> ruedas ----------
GP_MAX_PCT = WHEEL_MAX_PCT          # velocidad máxima en %. Empieza bajo
GP_USE_DEADMAN = True   # True = hay que mantener RT (lo pide el manual). False = solo pruebas
GP_DEADMAN = 0.5
GP_HZ = 20
gp = {"driving": False}

def gamepad_drive():
    try:
        s = gamepad.get_state()
        if s.get("connected"):
            a = s["axes"]
            armed = (not GP_USE_DEADMAN) or a["rt"] > GP_DEADMAN
            v, w = a["ly"], -a["lx"]            # arriba = adelante, izquierda = giro izquierda
            if armed and (v != 0 or w != 0):
                left, right = v - w, v + w
                m = max(1.0, abs(left), abs(right))
                v_L.set(round(left / m * GP_MAX_PCT))     # mueve los sliders; el trace envía a las ruedas
                v_R.set(round(right / m * GP_MAX_PCT))
                gp["driving"] = True
            elif gp["driving"]:                 # soltó el stick o el dead-man
                wheels_zero()
                gp["driving"] = False
        elif gp["driving"]:                     # se desconectó el mando
            wheels_zero()
            gp["driving"] = False
    except Exception:
        pass
    app.after(int(1000 / GP_HZ), gamepad_drive)

gamepad_drive()

# ---------- Modo B: mando -> brazo (5 articulaciones + gripper) ----------
ARM_RATE_DEG_S = 30        # velocidad con el control a fondo, en grados por segundo
GRIP_RATE_DEG_S = 40       # velocidad del gripper con el botón apretado, en grados por segundo
GRIP_LIMITS = (0, 180)     # sin límites propios; el firmware tampoco los pone
ARM_HZ = 20
ARM_LIMITS = [(0, 180), (0, 180), (0, 180), (2, 180)]       # ángulo de servo; la muñeca no baja de 2°
ROLL_LIMITS = (0, 180)                                      # θ5: ángulo de servo
extra = {"roll": 90.0, "grip": 77.0}                         # gripper: ángulo de servo (abre al bajar, cierra al subir)
extra_sent = {"v": None}

def gamepad_arm():
    try:
        s = gamepad.get_state()
        if s.get("connected"):
            a, b = s["axes"], s["buttons"]
            armed = (not GP_USE_DEADMAN) or a["rt"] > GP_DEADMAN
            if armed:
                dt = 1.0 / ARM_HZ
                hx, hy = s["hat"]
                rates = [a["rx"],                                                # θ1 base
                         a["ry"],                                                # θ2 hombro
                         (1 if b.get("RB") else 0) - (1 if b.get("LB") else 0),  # θ3 codo
                         hy]                                                     # θ4 muñeca
                for var, (lo, hi), r in zip(joint_vars, ARM_LIMITS, rates):
                    if r:
                        var.set(round(max(lo, min(hi, var.get() + r * ARM_RATE_DEG_S * dt)), 1))
                if hx:                                                           # θ5 roll
                    extra["roll"] = max(ROLL_LIMITS[0], min(ROLL_LIMITS[1],
                                        extra["roll"] + hx * ARM_RATE_DEG_S * dt))
                g = (1 if b.get("A") else 0) - (1 if b.get("B") else 0)          # B abre (baja el ángulo), A cierra (lo sube)
                if g:
                    extra["grip"] = max(GRIP_LIMITS[0], min(GRIP_LIMITS[1], extra["grip"] + g * GRIP_RATE_DEG_S * dt))

                state["suppress_extra"] = True          # refleja el mando en los sliders del Modo A
                roll_var.set(round(extra["roll"], 1))
                grip_var.set(round(extra["grip"]))
                state["suppress_extra"] = False
                cur = (round(extra["roll"], 1), round(extra["grip"]))
                if cur != extra_sent["v"]:
                    link.send_extra(*cur)
                    extra_sent["v"] = cur
            lbl_extra.configure(text=f"θ5 ROLL {extra['roll']:.0f}°    GRIPPER "
                                     f"{extra['grip']:.0f}°")
    except Exception:
        pass
    app.after(int(1000 / ARM_HZ), gamepad_arm)

gamepad_arm()

# ---------- Cierre limpio ----------
def on_close():
    link.set_wheels(0, 0)
    link.stop()
    vision.stop()
    app.destroy()

app.protocol("WM_DELETE_WINDOW", on_close)

app.mainloop()