
import numpy as np
from Cinematica_SAR import fk, jac, manipulabilidad, condicion, ik
from Servos import limites_q_deg

TOL_MM = 0.01      # tolerancia del error de posicion (el manual pide < 2 mm)
TOL_PHI = 1e-4     # tolerancia del error de orientacion (rad)

# Limites de cada articulacion en grados, en el sistema q del modelo.
# Salen de servos.py (servo de 0 a 180 grados + la conversion de cada articulacion).
# Si algun servo cambia de sentido o de cero, se corrige en servos.py y los limites se
# actualizan solos.
LIMITES_DEG = limites_q_deg()[:4]
LIM = np.radians(LIMITES_DEG)


def recortar(q):
    """Lleva cada angulo al limite mas cercano si se sale de su rango."""
    return np.clip(q, LIM[:, 0], LIM[:, 1])


def dentro_de_limites(q):
    return bool(np.all(q >= LIM[:, 0] - 1e-9) and np.all(q <= LIM[:, 1] + 1e-9))


def error(q, objetivo):
    """objetivo - fk(q) = [ex, ey, ez, ephi]."""
    e = np.asarray(objetivo, float) - fk(q)
    e[3] = (e[3] + np.pi) % (2 * np.pi) - np.pi      # phi envuelto a [-pi, pi]
    return e


def _ok(e):
    return np.linalg.norm(e[:3]) < TOL_MM and abs(e[3]) < TOL_PHI


def newton_raphson(q0, objetivo, max_iter=50, limites=True, q_hist=None):
    """q <- q + J^-1 * e. Devuelve (q, convergio, iteraciones, historial de |e_pos|)."""
    q = recortar(np.array(q0, float)) if limites else np.array(q0, float)
    hist = []
    for k in range(max_iter):
        e = error(q, objetivo)
        hist.append(np.linalg.norm(e[:3]))
        if q_hist is not None:
            q_hist.append(q.copy())          # q de cada iteracion (para kappa y w en el monitor)
        if _ok(e):
            return q, True, k, hist
        try:
            dq = np.linalg.solve(jac(q), e)
        except np.linalg.LinAlgError:                 # J exactamente singular
            return q, False, k, hist
        q = q + dq
        if limites:
            q = recortar(q)
        if not np.all(np.isfinite(q)):
            return q, False, k, hist
    return q, _ok(error(q, objetivo)), max_iter, hist


def levenberg_marquardt(q0, objetivo, max_iter=200, lam=1.0, limites=True, q_hist=None):
    """dq = (J^T J + lam^2 I)^-1 J^T e, con lam que se ajusta solo:
    si el error baja se acepta el paso y lam disminuye; si sube se rechaza y lam aumenta."""
    q = recortar(np.array(q0, float)) if limites else np.array(q0, float)
    e = error(q, objetivo)
    hist = [np.linalg.norm(e[:3])]
    if q_hist is not None:
        q_hist.append(q.copy())
    for k in range(max_iter):
        if _ok(e):
            return q, True, k, hist
        J = jac(q)
        try:
            dq = np.linalg.solve(J.T @ J + lam**2 * np.eye(4), J.T @ e)
        except np.linalg.LinAlgError:                 # casi singular: se sube lam y se reintenta
            lam = min(max(lam, 1e-3) * 10.0, 1e6)
            continue
        q_nuevo = recortar(q + dq) if limites else q + dq
        e_nuevo = error(q_nuevo, objetivo)
        if np.linalg.norm(e_nuevo) < np.linalg.norm(e):
            q, e = q_nuevo, e_nuevo
            lam = max(lam * 0.5, 1e-4)
            hist.append(np.linalg.norm(e[:3]))
            if q_hist is not None:
                q_hist.append(q.copy())
        else:
            lam = min(lam * 2.0, 1e6)
    return q, _ok(e), max_iter, hist


def resumen(nombre, res):
    q, ok, it, hist = res
    print(f"  {nombre:<16} convergio={ok!s:<5} iteraciones={it:<3} "
          f"error final={hist[-1]:.4g} mm  q={np.degrees(q).round(1)}")


if __name__ == "__main__":
    np.set_printoptions(precision=3, suppress=True)
    q_real = np.radians([30, 60, -70, 40])
    objetivo = fk(q_real)

    print("1) Postura normal, partiendo de una estimacion inicial lejana")
    q0 = np.radians([0, 45, -45, 0])
    resumen("Newton-Raphson", newton_raphson(q0, objetivo))
    resumen("LM", levenberg_marquardt(q0, objetivo))

    print("2) Partiendo desde la singularidad (brazo totalmente estirado)")
    q0 = np.radians([0, 0, 0, 90])
    print(f"   w = {manipulabilidad(q0):.3g}, kappa = {condicion(q0):.3g}")
    resumen("Newton-Raphson", newton_raphson(q0, objetivo))
    resumen("LM", levenberg_marquardt(q0, objetivo))

    print("3) Objetivo fuera del alcance (r = 400 mm)")
    obj3 = [400, 0, 0, 0]
    print("   IK analitica:", ik(*obj3))
    q0 = np.radians([0, 45, -45, 0])
    resumen("Newton-Raphson", newton_raphson(q0, obj3))
    resumen("LM", levenberg_marquardt(q0, obj3))

    print("4) Objetivo que, con codo arriba, exige q3 = -120 grados (fuera del rango del servo: q3 va de -90 a 90)")
    q_fuera = np.radians([30, 60, -120, 40])
    obj4 = fk(q_fuera)
    q0 = np.radians([0, 45, -45, 0])
    for lim in (False, True):
        print(f"   limites={'si' if lim else 'no'}")
        resumen("Newton-Raphson", newton_raphson(q0, obj4, limites=lim))
        resumen("LM", levenberg_marquardt(q0, obj4, limites=lim))