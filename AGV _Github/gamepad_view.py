# gamepad_view.py
import os
os.environ.setdefault("SDL_VIDEODRIVER", "dummy")   # sin ventana SDL: pygame.event.pump() ya no
                                                   # despacha mensajes de Windows (los de Tk) con el GIL suelto
import time
import customtkinter as ctk
import pygame

# Mapeo típico de Xbox (verifícalo con el panel de debug)
AXES = {"lx": 0, "ly": 1, "rx": 2, "ry": 3, "lt": 4, "rt": 5}
BUTTONS = {0: "A", 1: "B", 2: "X", 3: "Y",
           4: "Back", 6: "Start", 7: "LS", 8: "RS",
           9: "LB", 10: "RB"}
# La cruceta de este control llega como botones
DPAD_BTN = {"up": 11, "down": 12, "left": 13, "right": 14}
DEADZONE = 0.10
DEADMAN_THRESHOLD = 0.5

# Paleta de la GUI
C_BG, C_BODY, C_EDGE = "#19305C", "#03122F", "#AE7DAC"
C_IDLE, C_ON = "#413B61", "#AE7DAC"
C_OK, C_WARN, C_PRESS = "#5CDB95", "#F1916D", "#F1916D"
FACE = {"Y": (360, 92, "#F5D547"), "A": (360, 152, "#5CDB95"),
        "X": (330, 122, "#4DA3FF"), "B": (390, 122, "#D9232D")}


class GamepadView(ctk.CTkFrame):
    W, H = 480, 310          # tamaño base del diseño (se escala a lo que haya disponible)

    def __init__(self, master, poll_ms=20):
        super().__init__(master, fg_color="transparent")
        self.poll_ms = poll_ms
        self.js = None
        self.state = {"axes": {}, "buttons": {}, "hat": (0, 0), "connected": False}
        self.s, self.ox, self.oy = 1.0, 0.0, 0.0
        self.drawn = False
        self._last_size = (0, 0)

        self._last_scan = 0.0
        pygame.init()
        pygame.joystick.init()
        self._connect()

        # --- cabecera de estado ---
        self.status = ctk.CTkLabel(self, text="● NO CONTROLLER", text_color=C_WARN,
                                   font=("Arial", 18, "bold"))
        self.status.pack(pady=(5, 0))
        self.name_lbl = ctk.CTkLabel(self, text="", text_color="#9FB0D0", font=("Arial", 12))
        self.name_lbl.pack()

        # --- dibujo (ocupa todo el espacio libre) ---
        self.cv = ctk.CTkCanvas(self, width=300, height=200, bg=C_BG, highlightthickness=0)
        self.cv.pack(fill="both", expand=True, pady=5)
        self.cv.bind("<Configure>", self._on_resize)

        # --- lecturas numéricas + dead-man ---
        info = ctk.CTkFrame(self, fg_color=C_BODY, corner_radius=10)
        info.pack(fill="x", padx=10, pady=(5, 5))
        self.deadman_lbl = ctk.CTkLabel(info, text="● DEAD-MAN: RELEASED", text_color=C_WARN,
                                        font=("Arial", 16, "bold"))
        self.deadman_lbl.pack(pady=(8, 2))
        self.vals_lbl = ctk.CTkLabel(info, text="v = +0.00     ω = +0.00",
                                     font=("Consolas", 16), text_color="white")
        self.vals_lbl.pack(pady=(0, 8))

        # --- debug opcional ---
        self.debug_on = ctk.BooleanVar(value=False)
        ctk.CTkSwitch(self, text="Debug (ejes / botones crudos)", variable=self.debug_on,
                      command=self._toggle_debug, progress_color=C_ON,
                      button_color=C_IDLE, font=("Arial", 11)).pack(pady=(2, 0))
        self.debug = ctk.CTkLabel(self, text="", font=("Consolas", 11), justify="left",
                                  text_color="#9FB0D0")

        self._poll()

    def _toggle_debug(self):
        if self.debug_on.get():
            self.debug.pack(pady=(2, 8))
        else:
            self.debug.pack_forget()

    # ---------------- escalado ----------------
    def _sc(self, *v):
        """Escala coordenadas base (x0, y0, x1, y1, ...) al tamaño actual del canvas."""
        return [v[i] * self.s + (self.ox if i % 2 == 0 else self.oy) for i in range(len(v))]

    def _f(self, size):
        return ("Arial", max(6, int(size * self.s)), "bold")

    def _on_resize(self, event):
        if (event.width, event.height) == self._last_size or event.width < 50:
            return
        self._last_size = (event.width, event.height)
        self.s = min(event.width / self.W, event.height / self.H)
        self.ox = (event.width - self.W * self.s) / 2
        self.oy = (event.height - self.H * self.s) / 2
        self.cv.delete("all")
        self._draw_static()
        self.drawn = True

    # ---------------- dibujo ----------------
    def _draw_static(self):
        c, sc, s = self.cv, self._sc, self.s
        lw = max(1, int(2 * s))

        # cuerpo del control
        body = [90, 62, 390, 62, 440, 92, 466, 190, 452, 278, 412, 292,
                372, 236, 108, 236, 68, 292, 28, 278, 14, 190, 40, 92]
        c.create_polygon(sc(*body), smooth=True, splinesteps=24,
                         fill=C_BODY, outline=C_EDGE, width=lw)
        # botón guía
        c.create_oval(*sc(226, 78, 254, 106), fill=C_BG, outline=C_EDGE, width=lw)
        c.create_text(*sc(240, 92), text="X", fill=C_EDGE, font=self._f(11))

        # gatillos (barras que se llenan)
        for x0 in (70, 310):
            c.create_rectangle(*sc(x0, 10, x0 + 100, 26), outline=C_EDGE, width=1, fill=C_BODY)
        self.lt_bar = c.create_rectangle(*sc(70, 10, 70, 26), fill=C_ON, outline="")
        self.rt_bar = c.create_rectangle(*sc(310, 10, 310, 26), fill=C_ON, outline="")
        c.create_text(*sc(120, 18), text="LT", fill="white", font=self._f(9))
        c.create_text(*sc(360, 18), text="RT", fill="white", font=self._f(9))

        # bumpers
        self.btn_items = {}
        self.btn_items["LB"] = c.create_rectangle(*sc(70, 34, 170, 52), fill=C_BODY,
                                                  outline=C_EDGE, width=lw)
        self.btn_items["RB"] = c.create_rectangle(*sc(310, 34, 410, 52), fill=C_BODY,
                                                  outline=C_EDGE, width=lw)
        c.create_text(*sc(120, 43), text="LB", fill="white", font=self._f(9))
        c.create_text(*sc(360, 43), text="RB", fill="white", font=self._f(9))

        # Back / Start
        for name, x in (("Back", 200), ("Start", 280)):
            self.btn_items[name] = c.create_oval(*sc(x - 12, 118, x + 12, 132), fill=C_BODY,
                                                 outline=C_EDGE, width=lw)

        # botones A B X Y
        self.face_colors = {}
        for name, (x, y, col) in FACE.items():
            self.btn_items[name] = c.create_oval(*sc(x - 15, y - 15, x + 15, y + 15),
                                                 fill=C_BODY, outline=col, width=lw)
            c.create_text(*sc(x, y), text=name, fill=col, font=self._f(11))
            self.face_colors[name] = col

        # sticks
        self.sticks = {}
        for key, cx, cy in (("L", 115, 120), ("R", 295, 190)):
            c.create_oval(*sc(cx - 40, cy - 40, cx + 40, cy + 40), fill="#0B1D42",
                          outline=C_IDLE, width=max(1, int(3 * s)))
            dot = c.create_oval(*sc(cx - 17, cy - 17, cx + 17, cy + 17), fill=C_IDLE,
                                outline=C_EDGE, width=lw)
            self.sticks[key] = (cx, cy, dot)

        # d-pad
        self.dpad = {}
        px, py = 185, 190
        for name, (dx, dy, w, h) in {"up": (0, -22, 14, 18), "down": (0, 22, 14, 18),
                                     "left": (-22, 0, 18, 14), "right": (22, 0, 18, 14)}.items():
            self.dpad[name] = c.create_rectangle(*sc(px + dx - w, py + dy - h, px + dx + w, py + dy + h),
                                                 fill=C_BODY, outline=C_EDGE, width=lw)

    # ---------------- lectura ----------------
    def _connect(self):
        try:
            if pygame.joystick.get_count() > 0:
                self.js = pygame.joystick.Joystick(0)
                self.js.init()
            else:
                self.js = None
        except pygame.error:
            self.js = None

    @staticmethod
    def _dz(v):
        return 0.0 if abs(v) < DEADZONE else v

    def _hat(self, js):
        if js.get_numhats():
            return js.get_hat(0)
        nb = js.get_numbuttons()
        gb = lambda k: DPAD_BTN[k] < nb and js.get_button(DPAD_BTN[k])
        return (int(bool(gb("right"))) - int(bool(gb("left"))),
                int(bool(gb("up"))) - int(bool(gb("down"))))

    def _read(self):
        pygame.event.pump()   # evita el KeyError de event.get() en pygame 2.6 + Bluetooth

        count = pygame.joystick.get_count()
        if self.js is None and count == 0 and time.time() - self._last_scan > 2.0:
            # sin ventana SDL no hay aviso de "mando conectado": se vuelve a buscar cada 2 s
            self._last_scan = time.time()
            pygame.joystick.quit()
            pygame.joystick.init()
            count = pygame.joystick.get_count()
        if self.js is None and count > 0:
            self._connect()
        elif self.js is not None and count == 0:
            self.js = None

        if not self.js:
            self.state["connected"] = False
            return
        try:
            js = self.js
            n = js.get_numaxes()
            ax = lambda i: js.get_axis(i) if i < n else 0.0
            self.state = {
                "connected": True,
                "axes": {
                    "lx": self._dz(ax(AXES["lx"])), "ly": self._dz(-ax(AXES["ly"])),
                    "rx": self._dz(ax(AXES["rx"])), "ry": self._dz(-ax(AXES["ry"])),
                    "lt": (ax(AXES["lt"]) + 1) / 2, "rt": (ax(AXES["rt"]) + 1) / 2,
                },
                "buttons": {BUTTONS[i]: bool(js.get_button(i))
                            for i in BUTTONS if i < js.get_numbuttons()},
                "hat": self._hat(js),
            }
        except pygame.error:
            self.js = None
            self.state["connected"] = False

    # ---------------- actualización ----------------
    def _poll(self):
        self._read()
        s, c, sc = self.state, self.cv, self._sc

        if s["connected"] and self.js:
            a, b = s["axes"], s["buttons"]
            self.status.configure(text="● CONNECTED", text_color=C_OK)
            try:
                self.name_lbl.configure(text=self.js.get_name())
            except pygame.error:
                pass

            if self.drawn:
                r = 22 * self.s          # recorrido del stick en píxeles
                rd = 17 * self.s         # radio de la perilla
                # sticks
                for key, name in (("L", "l"), ("R", "r")):
                    cx, cy, dot = self.sticks[key]
                    bx, by = sc(cx, cy)
                    px, py = bx + a[name + "x"] * r, by - a[name + "y"] * r
                    c.coords(dot, px - rd, py - rd, px + rd, py + rd)
                    pressed = b.get(key + "S", False)
                    moved = abs(a[name + "x"]) + abs(a[name + "y"]) > 0
                    c.itemconfig(dot, fill=C_PRESS if pressed else (C_ON if moved else C_IDLE))

                # gatillos
                c.coords(self.lt_bar, *sc(70, 10, 70 + 100 * a["lt"], 26))
                c.coords(self.rt_bar, *sc(310, 10, 310 + 100 * a["rt"], 26))
                c.itemconfig(self.rt_bar, fill=C_OK if a["rt"] > DEADMAN_THRESHOLD else C_ON)

                # botones
                for name, item in self.btn_items.items():
                    on = b.get(name, False)
                    if name in self.face_colors:
                        c.itemconfig(item, fill=self.face_colors[name] if on else C_BODY)
                    else:
                        c.itemconfig(item, fill=C_ON if on else C_BODY)

                # d-pad
                hx, hy = s["hat"]
                for name, on in (("left", hx < 0), ("right", hx > 0),
                                 ("up", hy > 0), ("down", hy < 0)):
                    c.itemconfig(self.dpad[name], fill=C_ON if on else C_BODY)

            # dead-man y valores
            armed = a["rt"] > DEADMAN_THRESHOLD
            self.deadman_lbl.configure(
                text="● DEAD-MAN: ACTIVE" if armed else "● DEAD-MAN: RELEASED",
                text_color=C_OK if armed else C_WARN)
            self.vals_lbl.configure(text=f"v = {a['ly']:+.2f}     ω = {-a['lx']:+.2f}")

            # debug
            if self.debug_on.get():
                try:
                    self.debug.configure(text=(
                        f"axes: {[round(self.js.get_axis(i), 2) for i in range(self.js.get_numaxes())]}\n"
                        f"botones: {[i for i in range(self.js.get_numbuttons()) if self.js.get_button(i)]}"))
                except pygame.error:
                    pass
        else:
            self.status.configure(text="● NO CONTROLLER", text_color=C_WARN)
            self.name_lbl.configure(text="Conéctalo por Bluetooth")
            self.deadman_lbl.configure(text="● DEAD-MAN: RELEASED", text_color=C_WARN)
            self.vals_lbl.configure(text="v = +0.00     ω = +0.00")

        self.after(self.poll_ms, self._poll)

    def get_state(self):
        """Para la versión 2: leer esto y enviarlo al robot."""
        return self.state