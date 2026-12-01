"""
Proyecto SAR AGV - L3 Cinematica y control
Cinematica directa (FK), inversa analitica (IK), Jacobiano, manipulabilidad y
numero de condicion del brazo.

Convenciones del modelo (las mismas del visualizador 3D del equipo):
  - Origen {0}: cruce de los ejes de J1 y J2 (no hay altura de cintura ni offset).
  - q1 = cintura (giro vertical, positivo hacia la izquierda).
  - q2 = hombro, medido desde la horizontal hacia adelante, positivo sube.
  - q3 = codo, relativo al brazo superior. Codo arriba = q3 negativo.
  - q4 = muneca. Con q2+q3+q4 = 0 la pinza apunta hacia abajo.
  - phi = angulo de la herramienta (manual): 0 horizontal, -90 hacia abajo.
        phi = q2 + q3 + q4 - 90 grados.
  - q5 (giro de pinza) no mueve el TCP, por eso no aparece aqui.
Todas las longitudes en mm y los angulos en radianes.
"""
import numpy as np

# ---------- Medidas reales del robot (hoja "Datos reales del robot L3") ----------
a2 = 120.0   # hombro -> codo
a3 = 100.0   # codo -> muneca
L = 225.0    # muneca -> centro de la pinza (TCP)


# ---------- Cinematica directa ----------
def fk(q):
    """q = [q1, q2, q3, q4] -> [x, y, z, phi] del TCP."""
    q1, q2, q3, q4 = q
    phi = q2 + q3 + q4 - np.pi / 2
    r = a2 * np.cos(q2) + a3 * np.cos(q2 + q3) + L * np.cos(phi)
    z = a2 * np.sin(q2) + a3 * np.sin(q2 + q3) + L * np.sin(phi)
    return np.array([r * np.cos(q1), r * np.sin(q1), z, phi])


# ---------- Cinematica inversa analitica ----------
def ik(x, y, z, phi, elbow_up=True):
    """Devuelve [q1, q2, q3, q4], o None si el punto esta fuera del alcance."""
    q1 = np.arctan2(y, x)
    rw = np.hypot(x, y) - L * np.cos(phi)   # centro de la muneca
    zw = z - L * np.sin(phi)
    D = (rw**2 + zw**2 - a2**2 - a3**2) / (2 * a2 * a3)
    if abs(D) > 1:
        return None
    q3 = np.arctan2((-1 if elbow_up else 1) * np.sqrt(1 - D**2), D)
    q2 = np.arctan2(zw, rw) - np.arctan2(a3 * np.sin(q3), a2 + a3 * np.cos(q3))
    q4 = phi + np.pi / 2 - q2 - q3
    return np.array([q1, q2, q3, q4])


# ---------- Jacobiano ----------
def jac(q):
    """J(q) de 4x4: [dx, dy, dz, dphi] = J @ [dq1, dq2, dq3, dq4]."""
    q1, q2, q3, q4 = q
    phi = q2 + q3 + q4 - np.pi / 2
    r = a2 * np.cos(q2) + a3 * np.cos(q2 + q3) + L * np.cos(phi)
    z = a2 * np.sin(q2) + a3 * np.sin(q2 + q3) + L * np.sin(phi)
    dr = np.array([-z, -a3 * np.sin(q2 + q3) - L * np.sin(phi), -L * np.sin(phi)])
    dz = np.array([r, a3 * np.cos(q2 + q3) + L * np.cos(phi), L * np.cos(phi)])
    c, s = np.cos(q1), np.sin(q1)
    return np.array([
        [-r * s, c * dr[0], c * dr[1], c * dr[2]],
        [r * c, s * dr[0], s * dr[1], s * dr[2]],
        [0.0, dz[0], dz[1], dz[2]],
        [0.0, 1.0, 1.0, 1.0],
    ])


def manipulabilidad(q):
    """Indice de Yoshikawa: w = sqrt(det(J J^T)). Vale 0 en una singularidad."""
    J = jac(q)
    return np.sqrt(np.linalg.det(J @ J.T))


def condicion(q):
    """Numero de condicion: kappa = sigma_max / sigma_min. Muy grande cerca de una singularidad."""
    s = np.linalg.svd(jac(q), compute_uv=False)
    return np.inf if s[-1] < 1e-12 else s[0] / s[-1]


# ---------- Matriz de transformacion homogenea T (DH clasico) ----------
# Tabla DH del brazo (la misma del modelo del equipo / visualizador 3D).
# Cada fila: (d, a, alpha). La variable de cada articulacion es theta = q_i.
#   J1 cintura   d=0    a=0    alpha=+90
#   J2 hombro    d=0    a=a2   alpha=0
#   J3 codo      d=0    a=a3   alpha=0
#   J4 muneca    d=0    a=0    alpha=+90
#   J5 giro      d=L    a=0    alpha=-90   (q5 = giro de la pinza; no mueve el TCP)
TABLA_DH = [(0.0, 0.0, np.pi / 2),
            (0.0, a2, 0.0),
            (0.0, a3, 0.0),
            (0.0, 0.0, np.pi / 2),
            (L, 0.0, -np.pi / 2)]


def A_dh(theta, d, a, alpha):
    """Transformacion de un eslabon (DH clasico)."""
    ct, st, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
    return np.array([[ct, -st * ca, st * sa, a * ct],
                     [st, ct * ca, -ct * sa, a * st],
                     [0.0, sa, ca, d],
                     [0.0, 0.0, 0.0, 1.0]])


def matriz_T(q, q5=0.0):
    """T^0_TCP de 4x4 (posicion en mm). q = [q1, q2, q3, q4] en radianes."""
    T = np.eye(4)
    for (d, a, alpha), th in zip(TABLA_DH, list(q) + [q5]):
        T = T @ A_dh(th, d, a, alpha)
    return T


# ---------- Pruebas ----------
def jac_numerico(q, h=1e-6):
    J = np.zeros((4, 4))
    for i in range(4):
        d = np.zeros(4)
        d[i] = h
        J[:, i] = (fk(q + d) - fk(q - d)) / (2 * h)
    return J


if __name__ == "__main__":
    np.set_printoptions(precision=3, suppress=True)
    rng = np.random.default_rng(0)

    # 1) Postura inicial del visualizador: debe dar x~100, y=0, z~-6.5, phi=-90
    q_home = np.radians([0, 90, -90, 0])
    p = fk(q_home)
    print("TCP en la postura inicial [x y z phi(grados)]:", p[:3], np.degrees(p[3]))

    # 2) Ida y vuelta de la IK, las dos soluciones de codo
    q = np.radians([30, 60, -70, 40])
    p = fk(q)
    for up in (True, False):
        s = ik(*p, elbow_up=up)
        print("codo", "arriba" if up else "abajo", np.degrees(s),
              "| error fk(ik(p)) - p:", np.abs(fk(s) - p).max())

    # 3) Punto inalcanzable
    print("Punto inalcanzable ->", ik(500, 0, 100, 0))

    # 4) Error maximo de la IK en 2000 posturas dentro de los rangos del manual
    peor = 0.0
    for _ in range(2000):
        q = np.radians([rng.uniform(-90, 90), rng.uniform(0, 135),
                        rng.uniform(-135, 45), rng.uniform(-90, 90)])
        p = fk(q)
        for up in (True, False):
            s = ik(*p, elbow_up=up)
            if s is not None:
                peor = max(peor, np.abs(fk(s) - p).max())
    print("Error maximo de la IK analitica:", peor)

    # 5) Jacobiano analitico contra derivada numerica
    peor = 0.0
    for _ in range(500):
        q = np.radians([rng.uniform(-90, 90), rng.uniform(0, 135),
                        rng.uniform(-135, 45), rng.uniform(-90, 90)])
        peor = max(peor, np.abs(jac(q) - jac_numerico(q)).max())
    print("Diferencia maxima Jacobiano analitico vs numerico:", peor)

    # 5b) La matriz T debe coincidir con la FK en posicion
    peor = 0.0
    for _ in range(500):
        q = np.radians([rng.uniform(-90, 90), rng.uniform(0, 135),
                        rng.uniform(-135, 45), rng.uniform(-90, 90)])
        peor = max(peor, np.abs(matriz_T(q)[:3, 3] - fk(q)[:3]).max())
    print("Diferencia maxima matriz T vs FK (posicion):", peor)
    print("T en la postura inicial:\n", matriz_T(np.radians([0, 90, -90, 0])))

    # 6) Manipulabilidad y condicion en dos posturas
    for nombre, qd in [("normal", [20, 60, -70, 30]), ("brazo estirado", [0, 0, 0, 90])]:
        q = np.radians(qd)
        print(f"{nombre}: w = {manipulabilidad(q):.1f}, kappa = {condicion(q):.3g}")