
import numpy as np
from Cinematica_SAR import fk, ik
from ik_numerica import dentro_de_limites


# ---------------- 1) Quintica en espacio articular ----------------
def quintica(q_ini, q_fin, T, n=101):
    """Devuelve t, q(t), qd(t), qdd(t). Velocidad y aceleracion = 0 al inicio y al final."""
    q_ini, q_fin = np.asarray(q_ini, float), np.asarray(q_fin, float)
    t = np.linspace(0, T, n)
    tau = t / T
    s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
    sd = (30 * tau**2 - 60 * tau**3 + 30 * tau**4) / T
    sdd = (60 * tau - 180 * tau**2 + 120 * tau**3) / T**2
    dq = q_fin - q_ini
    return t, q_ini + np.outer(s, dq), np.outer(sd, dq), np.outer(sdd, dq)


# ---------------- 2) LSPB en espacio cartesiano ----------------
def perfil_lspb(D, vmax, amax, n=101):
    """Perfil escalar de distancia recorrida s(t), de 0 a D.
    Si D es corta y no alcanza vmax, el perfil es triangular."""
    if D < vmax**2 / amax:                         # triangular
        vpico = np.sqrt(D * amax)
        tb = vpico / amax
        T = 2 * tb
    else:                                          # trapezoidal
        vpico = vmax
        tb = vmax / amax
        T = D / vmax + tb
    t = np.linspace(0, T, n)
    s = np.empty_like(t)
    for i, ti in enumerate(t):
        if ti < tb:
            s[i] = 0.5 * amax * ti**2
        elif ti <= T - tb:
            s[i] = 0.5 * amax * tb**2 + vpico * (ti - tb)
        else:
            s[i] = D - 0.5 * amax * (T - ti)**2
    return t, s, T


def lspb_cartesiana(p_ini, p_fin, phi, vmax=40.0, amax=80.0, n=101, elbow_up=True):
    """Linea recta del TCP de p_ini a p_fin (mm) con phi constante.
    vmax en mm/s y amax en mm/s^2. Resuelve la IK en cada punto.
    Devuelve t, puntos (n x 3), q (n x 4). Si algun punto es inalcanzable, avisa."""
    p_ini, p_fin = np.asarray(p_ini, float), np.asarray(p_fin, float)
    D = np.linalg.norm(p_fin - p_ini)
    t, s, T = perfil_lspb(D, vmax, amax, n)
    u = (p_fin - p_ini) / D
    puntos = p_ini + np.outer(s, u)
    q = np.zeros((n, 4))
    for i, p in enumerate(puntos):
        sol = ik(p[0], p[1], p[2], phi, elbow_up)
        if sol is None:
            raise ValueError(f"El punto {p.round(1)} (t = {t[i]:.2f} s) esta fuera del alcance")
        q[i] = sol
    return t, puntos, q


# ---------------- 3) Secuencia de waypoints (Modulo 4) ----------------
def tiempo_quintica(D, vmax, amax):
    """Duracion minima de una quintica que recorre ~D mm sin pasar vmax ni amax.
    La quintica tiene v_pico = 1.875 D/T y a_pico = 5.77 D/T^2 (aproximacion usando
    la distancia en linea recta entre los dos puntos)."""
    return max(1.875 * D / vmax, np.sqrt(5.7735 * D / amax), 0.2)


def planear(waypoints, phi, metodo="lspb", vmax=40.0, amax=80.0, n_tramo=60,
            elbow_up=True):
    """Trayectoria a traves de una lista de waypoints [(x, y, z), ...] en mm.
    metodo = "lspb" (rectas con perfil trapezoidal) o "quintica" (en los angulos de
    los servos). El robot se detiene un instante en cada waypoint.
    Devuelve un diccionario con t, puntos (TCP comandado), q, y avisos."""
    wp = [np.asarray(w, float) for w in waypoints]
    avisos = []
    ts, ps, qs = [], [], []
    t0 = 0.0
    for i in range(len(wp) - 1):
        D = np.linalg.norm(wp[i + 1] - wp[i])
        if D < 1e-6:
            continue
        try:
            if metodo == "lspb":
                t, p, q = lspb_cartesiana(wp[i], wp[i + 1], phi, vmax, amax, n_tramo, elbow_up)
            else:
                qa = ik(*wp[i], phi, elbow_up)
                qb = ik(*wp[i + 1], phi, elbow_up)
                if qa is None or qb is None:
                    raise ValueError(f"El waypoint {i + 1 if qa is None else i + 2} esta fuera del alcance")
                t, q, _, _ = quintica(qa, qb, tiempo_quintica(D, vmax, amax), n_tramo)
                p = np.array([fk(x)[:3] for x in q])
        except ValueError as e:
            avisos.append(f"Tramo {i + 1}-{i + 2}: {e}")
            return {"t": np.array([]), "puntos": np.zeros((0, 3)), "q": np.zeros((0, 4)),
                    "avisos": avisos, "ok": False}
        if not all(dentro_de_limites(x) for x in q):
            avisos.append(f"Tramo {i + 1}-{i + 2}: algun angulo sale del rango de los servos")
        if ts:                                   # no repetir el punto de union entre tramos
            t, p, q = t[1:], p[1:], q[1:]
            tt = t + t0
        else:
            tt = t + t0
        ts.append(tt)
        ps.append(p)
        qs.append(q)
        t0 = tt[-1]
    if not ts:
        return {"t": np.array([]), "puntos": np.zeros((0, 3)), "q": np.zeros((0, 4)),
                "avisos": ["Se necesitan al menos 2 waypoints distintos"], "ok": False}
    return {"t": np.concatenate(ts), "puntos": np.vstack(ps), "q": np.vstack(qs),
            "avisos": avisos, "ok": not avisos}


# ---------------- 4) Error de contorneo ----------------
def error_contorneo(medidos, comandados):
    """Distancia de cada punto medido a la trayectoria comandada (polilinea), en mm.
    Devuelve (errores, maximo, rms)."""
    medidos = np.asarray(medidos, float)
    C = np.asarray(comandados, float)
    a, b = C[:-1], C[1:]
    ab = b - a
    largo2 = np.maximum((ab ** 2).sum(axis=1), 1e-12)
    err = np.zeros(len(medidos))
    for i, p in enumerate(medidos):
        u = np.clip(((p - a) * ab).sum(axis=1) / largo2, 0.0, 1.0)
        cercano = a + ab * u[:, None]
        err[i] = np.linalg.norm(cercano - p, axis=1).min()
    return err, err.max(), float(np.sqrt((err ** 2).mean()))


if __name__ == "__main__":
    np.set_printoptions(precision=2, suppress=True)

    # ---- Prueba 1: quintica entre dos posturas ----
    qa = np.radians([0, 60, -60, 30])
    qb = np.radians([40, 100, -80, 50])
    t, q, qd, qdd = quintica(qa, qb, T=2.0)
    print("QUINTICA (2 s)")
    print("  velocidad inicial y final :", np.abs(qd[0]).max(), np.abs(qd[-1]).max())
    print("  aceleracion inicial y final:", np.abs(qdd[0]).max(), np.abs(qdd[-1]).max())
    print("  velocidad maxima por servo (grados/s):", np.degrees(np.abs(qd).max(axis=0)))
    print("  trayectoria dentro de los limites:", all(dentro_de_limites(x) for x in q))

    # ---- Prueba 2: LSPB, linea recta cartesiana con la pinza hacia abajo ----
    # z se mide desde el eje del hombro: el suelo esta en z = -245 mm, asi que
    # z = -215 es un punto a 30 mm del suelo.
    p0, pf = [150, 0, -215], [130, 70, -215]
    phi = -np.pi / 2
    t, puntos, q = lspb_cartesiana(p0, pf, phi, vmax=40, amax=80)
    print("\nLSPB (recta de", p0, "a", pf, ")")
    print("  duracion:", round(t[-1], 2), "s")
    err = max(np.abs(fk(q[i])[:3] - puntos[i]).max() for i in range(len(t)))
    print("  error maximo de seguimiento:", err, "mm")
    print("  angulos al inicio (grados):", np.degrees(q[0]))
    print("  angulos al final  (grados):", np.degrees(q[-1]))
    print("  velocidad maxima por servo (grados/s):",
          np.degrees(np.abs(np.gradient(q, t, axis=0)).max(axis=0)))
    print("  trayectoria dentro de los limites:", all(dentro_de_limites(x) for x in q))

    # ---- Prueba 3: un punto de la linea fuera del alcance ----
    try:
        lspb_cartesiana([150, 0, -215], [250, 0, -215], phi)
    except ValueError as e:
        print("\nPunto fuera de alcance ->", e)

    # ---- Prueba 4: secuencia de waypoints y error de contorneo ----
    wps = [(150, 0, -215), (150, 60, -215), (100, 100, -215)]
    for metodo in ("lspb", "quintica"):
        r = planear(wps, phi, metodo, vmax=40, amax=80)
        print(f"\nWaypoints con {metodo}: duracion {r['t'][-1]:.2f} s, ok={r['ok']}, avisos={r['avisos']}")
        medidos = r["puntos"] + np.random.default_rng(0).normal(0, 1.0, r["puntos"].shape)
        _, emax, erms = error_contorneo(medidos, r["puntos"])
        print(f"  error de contorneo con ruido simulado de 1 mm: max = {emax:.2f} mm, rms = {erms:.2f} mm")

    # ---- Grafica opcional (necesita matplotlib) ----
    try:
        import matplotlib.pyplot as plt
        t1, q1, qd1, _ = quintica(qa, qb, 2.0)
        fig, ax = plt.subplots(1, 2, figsize=(10, 4))
        ax[0].plot(t1, np.degrees(q1)); ax[0].set_title("Quintica: angulos (grados)")
        ax[1].plot(t, np.degrees(q)); ax[1].set_title("LSPB cartesiana: angulos (grados)")
        for a in ax: a.set_xlabel("t (s)"); a.grid(True)
        plt.tight_layout(); plt.show()
    except ImportError:
        print("\n(matplotlib no esta instalado: se omite la grafica)")