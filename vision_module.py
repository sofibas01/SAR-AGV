# vision_module.py
import threading, time
import tkinter as tk
import cv2
import numpy as np
import customtkinter as ctk
from PIL import Image, ImageTk

# =================== CONFIGURACIÓN (ajusta estos valores) ===================
CAM_INDEX = 0
FRAME_W, FRAME_H, FPS_REQ = 640, 480, 30
EXPOSURE, GAIN = -6, 90                  # mismos valores que usaste al calibrar

ARUCO_DICT = cv2.aruco.DICT_4X4_50
ROBOT_ID, OBJ_ID = 0, 1
# LADO REAL del cuadro negro de cada marcador, en metros (mídelos con regla)
SIZE_M = {ROBOT_ID: 0.050, OBJ_ID: 0.020}

# Calibración de la BRIO 100 a 640x480
CAM_MATRIX = np.array([[855.14, 0.0, 319.50],
                       [0.0, 853.98, 239.50],
                       [0.0, 0.0, 1.0]])
DIST = np.array([0.15279, -0.45353, 0.0, 0.0, 0.0])

# --- Medidas fijas (mídelas UNA vez con regla) ---
# Ejes del marcador del robot (se ven en pantalla): X rojo, Y verde, Z azul (sale del marcador).
# Origen de la base del brazo medido desde el CENTRO del marcador del robot, en mm, sobre esos ejes.
BASE_IN_MARKER_MM = np.array([0.0, 0.0, 0.0])
# Giro (en grados, alrededor de Z) de los ejes de la base respecto a los del marcador.
BASE_YAW_DEG = 0.0
# Punto a alcanzar, medido desde el centro del marcador del objeto, sobre los ejes del marcador.
# (0, 0, 0) = centro del marcador. (0, 0, -30) = centro de un cilindro de 60 mm con el marcador en la tapa.
GRASP_OFFSET_MM = np.array([0.0, 0.0, 0.0])

# --- Rendimiento ---
HUD_PERIOD = 0.2             # s entre actualizaciones de los números del HUD (el video va a todo FPS)
ALWAYS_DETECT = False        # True = detectar ArUco aunque la pestaña esté oculta (para la autonomía)
CAM_TIMEOUT_S = 2.0          # sin cuadros por este tiempo: se vuelve a abrir la cámara

# --- HUD ---
HUD_W = 400                  # ancho del panel de datos
HUD_REF_H = 780              # altura a la que las letras tienen su tamaño base
# tamaños base de letra (se escalan con la altura del panel)
F_TITLE, F_STATUS, F_HEAD, F_KEY, F_VAL, F_SMALL, F_DIST = 20, 17, 14, 17, 22, 20, 36

C_OK, C_WARN = "#5CDB95", "#F1916D"
C_CARD, C_MUTED = "#19305C", "#9FB0D0"
COL = {ROBOT_ID: (255, 200, 0), OBJ_ID: (0, 255, 255)}      # BGR para el overlay
NAME = {ROBOT_ID: "ROBOT", OBJ_ID: "OBJ"}
# ============================================================================


def _make_detector():
    d = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)
    if hasattr(cv2.aruco, "ArucoDetector"):                 # OpenCV >= 4.7
        det = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters())
        return lambda g: det.detectMarkers(g)
    p = cv2.aruco.DetectorParameters_create()               # OpenCV < 4.7
    return lambda g: cv2.aruco.detectMarkers(g, d, parameters=p)


def _obj_pts(side):
    h = side / 2
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float32)


def _rotz(deg):
    a = np.radians(deg)
    return np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])


def _pose(c, side):
    """Pose de un marcador y confianza (a partir del error de reproyección)."""
    pts = _obj_pts(side)
    ok, rvec, tvec = cv2.solvePnP(pts, c, CAM_MATRIX, DIST, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    proj, _ = cv2.projectPoints(pts, rvec, tvec, CAM_MATRIX, DIST)
    err = float(np.mean(np.linalg.norm(proj.reshape(-1, 2) - c, axis=1)))
    return rvec, tvec.reshape(3), max(0.0, 1.0 - err / 3.0)


def _label(img, text, org, color, scale=0.7, thick=2):
    """Texto con contorno negro para que se lea sobre cualquier fondo."""
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), thick + 3)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick)


class VisionModule:
    def __init__(self, parent, app):
        self.app = app
        self.lock = threading.Lock()
        self.latest = None
        self._target = None
        self.error = None
        self.running = True
        self.photo = None
        self.disp_size = (FRAME_W, FRAME_H)
        self._sm_pc = self._sm_pb = self._sm_d = None      # suavizado de lo que se muestra
        self._k = 1.0
        self.active = True                 # la pestaña de visión está visible
        self._last_d = None
        self._t_hud = 0.0

        # fuentes compartidas: se reescalan juntas al cambiar el tamaño del panel
        base = dict(title=F_TITLE, status=F_STATUS, head=F_HEAD, key=F_KEY,
                    val=F_VAL, small=F_SMALL, dist=F_DIST)
        self._base_sizes = base
        self.f = {n: ctk.CTkFont(family="Arial", size=s, weight="bold") for n, s in base.items()}
        for n in ("val", "dist", "small"):
            self.f[n] = ctk.CTkFont(family="Consolas", size=base[n], weight="bold")
        self.f["key"] = ctk.CTkFont(family="Arial", size=base["key"])

        # ---------- UI ----------
        hud = ctk.CTkFrame(parent, fg_color="#03122F", corner_radius=10, width=HUD_W)
        hud.pack(side="right", fill="y", padx=(0, 15), pady=15)
        hud.pack_propagate(False)
        hud.grid_propagate(False)
        hud.grid_columnconfigure(0, weight=1)
        hud.bind("<Configure>", self._on_hud_resize)

        ctk.CTkLabel(hud, text="COORDINATE HUD", font=self.f["title"]).grid(
            row=0, column=0, pady=(12, 0))
        self.lbl_status = ctk.CTkLabel(hud, text="● NO TARGET", text_color=C_WARN,
                                       font=self.f["status"])
        self.lbl_status.grid(row=1, column=0, pady=(2, 4))

        # tarjeta de estado: ROBOT / OBJ / FPS en tres columnas iguales
        info = self._card(hud, 2, "TRACKING", weight=2)
        info.grid_columnconfigure((0, 1, 2), weight=1, uniform="info")
        self.v_info = {}
        for i, k in enumerate(("ROBOT", "OBJ", "FPS")):
            ctk.CTkLabel(info, text=k, font=self.f["key"], text_color=C_MUTED).grid(
                row=1, column=i, sticky="s")
            v = ctk.CTkLabel(info, text="--", font=self.f["small"])
            v.grid(row=2, column=i, sticky="n")
            self.v_info[k] = v
        info.grid_rowconfigure((1, 2), weight=1)

        # tarjeta de distancia
        dc = self._card(hud, 3, "DISTANCE ROBOT - OBJECT", weight=2)
        dc.grid_columnconfigure(0, weight=1)
        dc.grid_rowconfigure(1, weight=1)
        dbox = ctk.CTkFrame(dc, fg_color="transparent")
        dbox.grid(row=1, column=0, columnspan=3)
        self.lbl_dist = ctk.CTkLabel(dbox, text="--", font=self.f["dist"], text_color="#FFD84D")
        self.lbl_dist.pack(side="left")
        ctk.CTkLabel(dbox, text=" mm", font=self.f["key"], text_color=C_MUTED).pack(
            side="left", pady=(10, 0))

        # tarjetas de coordenadas: nombre a la izquierda, valor a la derecha
        self.v_cam = self._coord_card(hud, 4, "TARGET IN CAMERA (mm)", ("Xc", "Yc", "Zc"))
        self.v_base = self._coord_card(hud, 5, "TARGET IN ARM BASE (mm)", ("Xb", "Yb", "Zb"))
        hud.grid_rowconfigure(6, minsize=6)

        holder = ctk.CTkFrame(parent, fg_color="transparent")
        holder.pack(side="left", fill="both", expand=True, padx=15, pady=15)
        self.cam_label = tk.Label(holder, bg="#19305C", bd=0)
        self.cam_label.place(relx=0.5, rely=0.5, anchor="center")
        holder.bind("<Configure>", self._on_holder_resize)

        # ---------- hilo de captura + detección ----------
        self.thread = threading.Thread(target=self._worker, daemon=True)
        self.thread.start()
        self._refresh()

    # ---------------- construcción del HUD ----------------
    def _card(self, hud, row, title, weight):
        card = ctk.CTkFrame(hud, fg_color=C_CARD, corner_radius=10)
        card.grid(row=row, column=0, sticky="nsew", padx=12, pady=5)
        hud.grid_rowconfigure(row, weight=weight, uniform="cards")
        card.grid_columnconfigure(0, weight=1)
        ctk.CTkLabel(card, text=title, font=self.f["head"], text_color=C_MUTED).grid(
            row=0, column=0, columnspan=3, pady=(8, 0))
        return card

    def _coord_card(self, hud, row, title, keys):
        card = self._card(hud, row, title, weight=3)
        card.grid_columnconfigure((0, 1), weight=1)
        vals = {}
        for i, k in enumerate(keys, start=1):
            card.grid_rowconfigure(i, weight=1)
            ctk.CTkLabel(card, text=k, font=self.f["key"], text_color=C_MUTED).grid(
                row=i, column=0, sticky="w", padx=(22, 0))
            v = ctk.CTkLabel(card, text="--", font=self.f["val"], anchor="e")
            v.grid(row=i, column=1, sticky="e", padx=(0, 22))
            vals[k] = v
        card.grid_rowconfigure(len(keys) + 1, minsize=6)
        return vals

    def _on_hud_resize(self, event):
        if event.height < 100:
            return
        k = max(0.6, min(1.5, event.height / HUD_REF_H))
        if abs(k - self._k) < 0.03:
            return
        self._k = k
        for name, size in self._base_sizes.items():
            self.f[name].configure(size=max(8, int(size * k)))

    def _on_holder_resize(self, event):
        if event.width < 50 or event.height < 50:
            return
        k = min(event.width / FRAME_W, event.height / FRAME_H)
        self.disp_size = (int(FRAME_W * k), int(FRAME_H * k))

    # ---------------- procesamiento ----------------
    @staticmethod
    def _smooth(prev, new, a=0.4):
        return new if prev is None else prev + a * (new - prev)

    def _process(self, frame, detect):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = detect(gray)
        data = {"robot": None, "obj": None, "pc": None, "pb": None, "dist": None}

        poses = {}
        if ids is not None and len(ids) > 0:
            ids = ids.flatten()
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            for c, mid in zip(corners, ids):
                mid = int(mid)
                if mid not in SIZE_M:
                    continue
                c = c.reshape(4, 2).astype(np.float32)
                p = _pose(c, SIZE_M[mid])
                if p is None:
                    continue
                poses[mid] = (c,) + p

        # overlay de cada marcador
        for mid, (c, rvec, tvec, conf) in poses.items():
            x, y, w, h = cv2.boundingRect(c.astype(np.int32))
            cv2.rectangle(frame, (x, y), (x + w, y + h), COL[mid], 2)
            _label(frame, f"{NAME[mid]} {conf*100:.0f}%", (x, max(20, y - 10)), COL[mid], 0.65, 2)
            cv2.drawFrameAxes(frame, CAM_MATRIX, DIST, rvec, tvec, SIZE_M[mid] * 0.75, 2)
            data["robot" if mid == ROBOT_ID else "obj"] = conf

        mid_pt = None
        # retícula en el centroide del objeto
        if OBJ_ID in poses:
            cx, cy = map(int, poses[OBJ_ID][0].mean(axis=0))
            cv2.line(frame, (cx - 15, cy), (cx + 15, cy), (255, 255, 255), 1)
            cv2.line(frame, (cx, cy - 15), (cx, cy + 15), (255, 255, 255), 1)
            cv2.circle(frame, (cx, cy), 6, (255, 255, 255), 1)

            # coordenadas del punto objetivo en espacio cámara (mm)
            _, r1, t1, _ = poses[OBJ_ID]
            R1, _ = cv2.Rodrigues(r1)
            tgt = t1 + R1 @ (GRASP_OFFSET_MM / 1000.0)
            data["pc"] = tgt * 1000.0

            # con los dos marcadores: distancia entre ellos y coordenadas en la base del brazo
            if ROBOT_ID in poses:
                _, r0, t0, _ = poses[ROBOT_ID]
                R0, _ = cv2.Rodrigues(r0)
                p_m = R0.T @ (tgt - t0) * 1000.0               # mm, ejes del marcador del robot
                data["pb"] = _rotz(BASE_YAW_DEG).T @ (p_m - BASE_IN_MARKER_MM)
                data["dist"] = np.array([float(np.linalg.norm(t1 - t0)) * 1000.0])  # centro a centro

                p0, _ = cv2.projectPoints(np.zeros((1, 3)), r0, t0, CAM_MATRIX, DIST)
                p1, _ = cv2.projectPoints(np.zeros((1, 3)), r1, t1, CAM_MATRIX, DIST)
                a, b = tuple(map(int, p0.ravel())), tuple(map(int, p1.ravel()))
                cv2.line(frame, a, b, (0, 255, 255), 2)
                mid_pt = ((a[0] + b[0]) // 2, (a[1] + b[1]) // 2)

        # suavizado ligero de lo que se muestra
        self._sm_pc = self._smooth(self._sm_pc, data["pc"]) if data["pc"] is not None else None
        self._sm_pb = self._smooth(self._sm_pb, data["pb"]) if data["pb"] is not None else None
        self._sm_d = self._smooth(self._sm_d, data["dist"]) if data["dist"] is not None else None
        data["pc"], data["pb"], data["dist"] = self._sm_pc, self._sm_pb, self._sm_d

        # distancia escrita sobre la línea que une los marcadores
        if data["dist"] is not None and mid_pt is not None:
            _label(frame, f"{data['dist'][0]:.0f} mm", (mid_pt[0] + 8, mid_pt[1] - 8),
                   (0, 255, 255), 0.8, 2)

        with self.lock:
            self._target = None if data["pb"] is None else {
                "base_mm": data["pb"].copy(), "cam_mm": data["pc"].copy(),
                "dist_mm": float(data["dist"][0])}
        return data

    def get_target(self):
        """Posición del objeto en la base del brazo (mm), o None si no se ven los dos marcadores."""
        with self.lock:
            return None if self._target is None else dict(self._target)

    def _open_cap(self):
        cap = cv2.VideoCapture(CAM_INDEX, cv2.CAP_DSHOW)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_W)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_H)
        cap.set(cv2.CAP_PROP_FPS, FPS_REQ)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)           # manual en DirectShow
        cap.set(cv2.CAP_PROP_EXPOSURE, EXPOSURE)
        cap.set(cv2.CAP_PROP_GAIN, GAIN)
        return cap

    def _worker(self):
        cap = self._open_cap()
        if not cap.isOpened():
            self.error = "No se pudo abrir la cámara"
        detect = _make_detector()
        t_prev, fps = time.time(), 0.0
        t_ok = time.time()
        while self.running:
            ok, frame = (cap.read() if cap.isOpened() else (False, None))
            if not ok:
                if time.time() - t_ok > CAM_TIMEOUT_S:      # cámara congelada o desconectada: reabrir
                    cap.release()
                    time.sleep(0.5)
                    cap = self._open_cap()
                    t_ok = time.time()
                    self.error = None if cap.isOpened() else "Cámara perdida, reintentando..."
                else:
                    time.sleep(0.01)
                continue
            t_ok = time.time()
            self.error = None
            if not self.active:                              # pestaña oculta: no se procesa nada
                time.sleep(0.03)
                continue
            data = self._process(frame, detect)

            now = time.time()
            inst = 1.0 / max(now - t_prev, 1e-6)
            fps = inst if fps == 0 else 0.9 * fps + 0.1 * inst
            t_prev = now
            data["fps"] = fps
            _label(frame, f"{fps:.0f} FPS", (10, 28), (0, 255, 0), 0.8, 2)

            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            size = self.disp_size
            if size != (FRAME_W, FRAME_H):
                rgb = cv2.resize(rgb, size, interpolation=cv2.INTER_LINEAR)
            with self.lock:
                self.latest = (rgb, data)
        cap.release()

    # ---------------- GUI (hilo principal) ----------------
    def _refresh(self):
        # pestaña oculta: no se dibuja nada (así no le quita tiempo a las otras pestañas)
        visible = bool(self.cam_label.winfo_viewable())
        self.active = visible or ALWAYS_DETECT
        if not visible:
            self.app.after(150, self._refresh)
            return
        if self.error:
            self.lbl_status.configure(text=f"● {self.error}", text_color=C_WARN)
        with self.lock:
            item, self.latest = self.latest, None
        if item:
            rgb, d = item
            self._last_d = d
            im = Image.fromarray(rgb)
            if (self.photo is None or self.photo.width() != im.width
                    or self.photo.height() != im.height):
                self.photo = ImageTk.PhotoImage(im)
                self.cam_label.configure(image=self.photo)
            else:
                self.photo.paste(im)

        now = time.time()
        d = self._last_d
        if d is not None and now - self._t_hud >= HUD_PERIOD:     # los números se actualizan a 5 Hz
            self._t_hud = now
            self.v_info["ROBOT"].configure(
                text=f"{d['robot']*100:.0f}%" if d["robot"] is not None else "--")
            self.v_info["OBJ"].configure(
                text=f"{d['obj']*100:.0f}%" if d["obj"] is not None else "--")
            self.v_info["FPS"].configure(text=f"{d['fps']:.0f}")

            if d["obj"] is not None and d["robot"] is not None:
                self.lbl_status.configure(text="● TARGET LOCKED", text_color=C_OK)
            elif d["obj"] is not None:
                self.lbl_status.configure(text="● OBJECT ONLY", text_color=C_WARN)
            elif d["robot"] is not None:
                self.lbl_status.configure(text="● ROBOT ONLY", text_color=C_WARN)
            else:
                self.lbl_status.configure(text="● NO TARGET", text_color=C_WARN)

            self.lbl_dist.configure(text=f"{d['dist'][0]:.0f}" if d["dist"] is not None else "--")

            for vals, arr in ((self.v_cam, d["pc"]), (self.v_base, d["pb"])):
                for i, key in enumerate(vals):
                    vals[key].configure(text=f"{arr[i]:+.1f}" if arr is not None else "--")
        self.app.after(15, self._refresh)

    def stop(self):
        self.running = False