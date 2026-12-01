import queue
import threading
import time
import websocket  # websocket-client


class AGVLink:
    def __init__(self, host="192.168.4.1", port=81,
                 on_pose=None, on_result=None, on_status=None, on_joints=None, on_battery=None):
        self.url = f"ws://{host}:{port}/"
        self.on_pose = on_pose        # fn(x, y, z, phi)
        self.on_result = on_result    # fn(ok: bool, data: list[float] | str)
        self.on_status = on_status    # fn(conectado: bool)
        self.on_battery = on_battery  # fn(volts): bateria (2 Hz)
        self.on_joints = on_joints    # fn(s1, s2, s3, s4, s5): angulos de servo actuales (5 Hz)
        self.vL = 0
        self.vR = 0
        self._ws = None
        self._run = False
        self._lock = threading.Lock()
        self._q = queue.Queue(maxsize=64)   # cola de salida: ningun envio bloquea a la GUI

    # ---------- ciclo de vida ----------
    def start(self):
        if self._run:
            return
        self._run = True
        threading.Thread(target=self._rx_loop, daemon=True).start()
        threading.Thread(target=self._heartbeat, daemon=True).start()
        threading.Thread(target=self._tx_loop, daemon=True).start()

    def stop(self):
        """Detiene las ruedas y cierra el enlace."""
        self.vL = self.vR = 0
        self._send("W,0,0")
        time.sleep(0.15)                 # deja que el hilo de salida mande el paro
        self._run = False
        try:
            if self._ws:
                self._ws.close()
        except Exception:
            pass

    @property
    def connected(self):
        return self._ws is not None and self._ws.connected

    # ---------- comandos ----------
    def set_wheels(self, vL, vR):
        """Porcentaje -100..100. Se reenvia a 20 Hz (failsafe del ESP32: 500 ms)."""
        self.vL = int(max(-100, min(100, vL)))
        self.vR = int(max(-100, min(100, vR)))

    def send_joints(self, q1, q2, q3, q4):
        """Modo A / B: angulos de junta en grados."""
        self._send(f"J,{q1:.1f},{q2:.1f},{q3:.1f},{q4:.1f}")

    def send_extra(self, roll, grip):
        """Roll de muneca y gripper, ambos como angulo de servo en grados (0..180)."""
        self._send(f"E,{roll:.1f},{grip:.0f}")

    def set_servo_speed(self, deg_s):
        """Velocidad de los servos del brazo en grados/s (10..180). Reposo: 40."""
        self._send(f"V,{int(max(10, min(180, deg_s)))}")

    def send_home(self):
        """Brazo a su posicion inicial, lento (lo controla el firmware)."""
        self._send("H")

    def move_tcp(self, x, y, z, phi, mode=0):
        """Modo C: mm y grados. mode: 0 auto, 1 q3>=0, 2 q3<0."""
        self._send(f"C,{x:.1f},{y:.1f},{z:.1f},{phi:.1f},{mode}")

    # ---------- internos ----------
    def _send(self, msg):
        """Pone el mensaje en la cola de salida y regresa al instante (nunca bloquea la GUI).
        Si la cola se llena (red lenta), se descarta el mensaje mas viejo."""
        if not self.connected:
            return
        try:
            self._q.put_nowait(msg)
        except queue.Full:
            try:
                self._q.get_nowait()
                self._q.put_nowait(msg)
            except Exception:
                pass

    def _tx_loop(self):
        """Hilo de salida: el unico que escribe en el socket."""
        while self._run:
            try:
                msg = self._q.get(timeout=0.2)
            except queue.Empty:
                continue
            try:
                if self.connected:
                    with self._lock:
                        self._ws.send(msg)
            except Exception:
                pass

    def _heartbeat(self):
        while self._run:
            self._send(f"W,{self.vL},{self.vR}")
            time.sleep(0.05)

    def _notify_status(self, ok):
        if self.on_status:
            try:
                self.on_status(ok)
            except Exception:
                pass

    def _rx_loop(self):
        while self._run:
            try:
                self._ws = websocket.create_connection(self.url, timeout=3)
                self._ws.settimeout(1.0)
                self._notify_status(True)
                while self._run:
                    try:
                        msg = self._ws.recv()
                    except websocket.WebSocketTimeoutException:
                        continue
                    self._parse(msg)
            except Exception:
                pass
            finally:
                self._notify_status(False)
                self._ws = None
            if self._run:
                time.sleep(1.0)  # reintento de conexion

    def _parse(self, msg):
        p = msg.split(",")
        try:
            if p[0] == "B" and self.on_battery:
                self.on_battery(float(p[1]))
            elif p[0] == "S" and self.on_joints:
                self.on_joints(*map(float, p[1:6]))
            elif p[0] == "P" and self.on_pose:
                self.on_pose(*map(float, p[1:5]))
            elif p[0] == "R" and self.on_result:
                if p[1] == "1":
                    self.on_result(True, list(map(float, p[2:7])))  # q1..q4, T
                else:
                    self.on_result(False, ",".join(p[2:]))
        except (ValueError, IndexError):
            pass
