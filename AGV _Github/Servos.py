"""
Proyecto SAR AGV - L3 Cinematica y control
Conversion entre los angulos del modelo (q, en grados o radianes) y los angulos
que recibe cada servo (0 a 180 grados).

    servo = SIGNO * q + OFFSET        (todo en grados)

La tabla CONFIG sale de la hoja "Datos reales del robot L3". Si algun servo gira
al reves o su cero esta en otro lado, SOLO se cambia su fila aqui; el resto del
programa (limites, IK, GUI) se ajusta solo.

  (izquierda / derecha / adelante / atras = vistos DESDE EL ROBOT)

  Articulacion   Servo en 0        Servo en 90        Servo en 180      (SIGNO, OFFSET)
  q1 cintura     derecha           al frente          izquierda         (+1,  90)
  q2 hombro      adelante          vertical           atras             (+1,   0)
  q3 codo        antebrazo atras   vertical           antebrazo adelante (-1,  90)
  q4 muneca      pinza abajo       alineada con el    pinza arriba      (+1,   0)
                 (en el home)      antebrazo
  q5 giro        izquierda         -                  derecha           (+1,  90)

HOME de la placa: servos [base 90, hombro 90, codo 180, muneca 2]
-> q = [0, 90, -90, 2] (casi igual al CAD, que tenia la muneca en 0): hombro vertical, antebrazo horizontal hacia adelante,
pinza hacia abajo. TCP = (100, 0, -6.5), phi = -90.

Si algun servo resulta girar al reves, SOLO se cambia el signo de su fila
(con signo -1 y rango 0-180, el offset pasa a 180 - offset anterior).
"""
import numpy as np

CONFIG = {
    "q1": (+1, 90.0),
    "q2": (+1, 0.0),
    "q3": (-1, 90.0),
    "q4": (+1, 0.0),
    "q5": (+1, 90.0),
}
_SIGNO = np.array([v[0] for v in CONFIG.values()], float)
_OFFSET = np.array([v[1] for v in CONFIG.values()], float)
# Limites de cada servo (grados). Los mismos que tiene el sketch de la ESP32
# (minDeg/maxDeg de cada articulacion); si ahi los cambian, se cambian aqui tambien.
SERVO_LIM = [(0.0, 180.0),    # J1 base
             (0.0, 180.0),    # J2 hombro
             (0.0, 180.0),    # J3 codo
             (2.0, 180.0),    # J4 muneca (en 0 temblaba, el sketch la limita a 2)
             (0.0, 180.0)]    # J5 giro de pinza
# Home de la placa (sketch del 28/11): base 90, hombro 90, codo 180, muneca 2
HOME_SERVOS = [90.0, 90.0, 180.0, 2.0]
ROLL_HOME = 90.0              # giro de pinza al encender

# Gripper (calibrado en el sketch: abre al BAJAR el angulo, cierra al SUBIR)
GRIP_MIN = 40.0               # lo mas abierto que permite el sketch
GRIP_ABIERTO = 45.0           # posicion inicial y SOLTAR
GRIP_AGARRAR = 55.0           # AGARRAR (el sketch no deja pasar de aqui)
GRIP_MAX = 55.0


def q_a_servo(q):
    """q en radianes (4 o 5 valores) -> angulos de servo en grados."""
    q = np.atleast_1d(np.asarray(q, float))
    n = len(q)
    return _SIGNO[:n] * np.degrees(q) + _OFFSET[:n]


def servo_a_q(servo_deg):
    """Angulos de servo en grados (4 o 5 valores) -> q en radianes."""
    s = np.atleast_1d(np.asarray(servo_deg, float))
    n = len(s)
    return np.radians((s - _OFFSET[:n]) / _SIGNO[:n])


def limites_q_deg():
    """Rango de q (grados) que corresponde a los limites de cada servo. Devuelve array (5, 2)."""
    lim = np.zeros((len(_SIGNO), 2))
    for i in range(len(_SIGNO)):
        a = (SERVO_LIM[i][0] - _OFFSET[i]) / _SIGNO[i]
        b = (SERVO_LIM[i][1] - _OFFSET[i]) / _SIGNO[i]
        lim[i] = sorted((a, b))
    return lim


if __name__ == "__main__":
    np.set_printoptions(precision=1, suppress=True)
    print("Limites de q (grados) a partir de los limites de cada servo:")
    for n, (lo, hi) in zip(CONFIG, limites_q_deg()):
        print(f"  {n}: {lo:7.1f} a {hi:7.1f}")
    q_home = servo_a_q(HOME_SERVOS)
    print("HOME servos", HOME_SERVOS, "-> q =", np.degrees(q_home))
    print("Ida y vuelta:", q_a_servo(q_home))