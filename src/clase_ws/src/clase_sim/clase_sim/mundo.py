"""Mundo 2D, modelo del robot diferencial y LiDAR simulado.

Este módulo no depende de ROS: se puede importar desde un script de Python
para hacer pruebas (ver tools/practica0.py en la raíz del workspace).

Unidades SI: metros, segundos, radianes.
"""
import math
import numpy as np

def wrap(a):
    """Normaliza un ángulo a (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))

# ---------------------------------------------------------------------------
# Mundo: lista de segmentos (x1, y1, x2, y2)
# ---------------------------------------------------------------------------
def _rect(x1, y1, x2, y2):
    return [(x1, y1, x2, y1), (x2, y1, x2, y2), (x2, y2, x1, y2), (x1, y2, x1, y1)]

def mundo_laboratorio():
    """Sala de 12 x 10 m con obstáculos.

    La zona x en [0, 5], y en [-0.5, 4.5] está libre para que funcionen los
    ejemplos del libro (go_to_pose de [1, 0] a [4, 4] y el «ocho» centrado en
    [1.1, 0.9]). Los obstáculos dan rasgos al scan matcher de slam_toolbox.
    """
    segs = []
    segs += _rect(-3.0, -3.0, 9.0, 7.0)          # paredes exteriores
    segs += [(3.0, -3.0, 3.0, -1.2)]             # tabique sur
    segs += _rect(5.5, 0.5, 7.0, 2.5)            # bloque central
    segs += [(-3.0, 4.6, 1.5, 4.6)]              # tabique norte-oeste
    segs += _rect(-2.2, -2.2, -1.2, -1.4)        # caja
    segs += _rect(6.5, 5.0, 7.2, 5.7)            # columna
    segs += [(4.5, 7.0, 4.5, 5.6)]               # tabique norte
    segs += [(8.0, -1.0, 9.0, -2.0)]             # esquina en diagonal
    return np.array(segs, dtype=float)


MUNDOS = {'laboratorio': mundo_laboratorio}


# ---------------------------------------------------------------------------
# LiDAR por trazado de rayos
# ---------------------------------------------------------------------------
def lidar(segs, x, y, phi, n_rayos=360, rango_min=0.12, rango_max=8.0,
          ruido=0.0, rng=None):
    """Distancias medidas por un LiDAR 2D en (x, y) orientado phi.

    Rayos de -pi a pi (excluido), en sentido antihorario, como un
    sensor_msgs/LaserScan con angle_min = -pi. Sin impacto -> inf.
    """
    ang = phi + (-math.pi + 2.0 * math.pi * np.arange(n_rayos) / n_rayos)
    dx, dy = np.cos(ang)[:, None], np.sin(ang)[:, None]          # (N, 1)
    x1, y1, x2, y2 = (segs[:, i][None, :] for i in range(4))      # (1, M)
    ex, ey = x2 - x1, y2 - y1
    den = dx * ey - dy * ex                                       # (N, M)
    with np.errstate(divide='ignore', invalid='ignore'):
        t = ((x1 - x) * ey - (y1 - y) * ex) / den    # distancia sobre el rayo
        u = ((x1 - x) * dy - (y1 - y) * dx) / den    # posición sobre el segmento
    ok = (np.abs(den) > 1e-12) & (t > 0.0) & (u >= 0.0) & (u <= 1.0)
    t = np.where(ok, t, np.inf).min(axis=1)
    if ruido > 0.0:
        rng = rng or np.random.default_rng()
        t = t + rng.normal(0.0, ruido, size=t.shape)
    t[(t < rango_min) | (t > rango_max)] = np.inf
    return t


def distancia_a_paredes(segs, x, y):
    """Distancia mínima del punto (x, y) a los segmentos del mundo."""
    x1, y1, x2, y2 = segs.T
    ex, ey = x2 - x1, y2 - y1
    u = np.clip(((x - x1) * ex + (y - y1) * ey) / (ex * ex + ey * ey), 0.0, 1.0)
    return float(np.min(np.hypot(x1 + u * ex - x, y1 + u * ey - y)))


# ---------------------------------------------------------------------------
# Robot diferencial
# ---------------------------------------------------------------------------
class RobotDiferencial:
    """Robot diferencial con lazo interior de primer orden y odometría con errores.

    - Movimiento real: integración exacta del arco (forma con sinc, cap. 2 ec. 2.7).
    - Lazo interior: v y w reales siguen a las consignas con una constante de
      tiempo tau (el «lazo de ruedas» de la cascada) y límites de aceleración.
    - Odometría: integra los desplazamientos de rueda medidos con la fórmula
      trapezoidal, usando un radio y una separación que pueden estar mal
      calibrados -> deriva, como en un robot real.
    """

    def __init__(self, x=0.0, y=0.0, phi=0.0, L=0.40, r=0.08, tau=0.1,
                 a_max=1.5, alpha_max=4.0, error_L=0.0, error_r=0.0,
                 ruido_odom=0.0, rng=None, segs=None, radio=0.22):
        self.segs, self.radio = segs, radio
        self.choque = False
        self.q = np.array([x, y, phi], dtype=float)      # pose real
        self.q_odom = self.q.copy()                       # pose según la odometría
        self.v = 0.0
        self.w = 0.0
        self.L, self.r = L, r
        self.tau, self.a_max, self.alpha_max = tau, a_max, alpha_max
        self.L_odom = L * (1.0 + error_L)                 # lo que cree la odometría
        self.r_odom = r * (1.0 + error_r)
        self.ruido_odom = ruido_odom
        self.rng = rng or np.random.default_rng()

    @staticmethod
    def paso_exacto(q, v, w, Ts):
        """Integra un periodo con v, w constantes (ZOH): arco exacto."""
        x, y, phi = q
        half = 0.5 * w * Ts
        sinc = 1.0 if abs(half) < 1e-9 else math.sin(half) / half
        ds = v * Ts * sinc                                 # longitud de la cuerda
        return np.array([x + ds * math.cos(phi + half),
                         y + ds * math.sin(phi + half),
                         wrap(phi + w * Ts)])

    def paso(self, v_cmd, w_cmd, Ts):
        # 1) Lazo interior de primer orden con límite de aceleración
        if self.tau > 0.0:
            dv = (v_cmd - self.v) * min(1.0, Ts / self.tau)
            dw = (w_cmd - self.w) * min(1.0, Ts / self.tau)
        else:
            dv, dw = v_cmd - self.v, w_cmd - self.w
        dv = max(-self.a_max * Ts, min(self.a_max * Ts, dv))
        dw = max(-self.alpha_max * Ts, min(self.alpha_max * Ts, dw))
        self.v += dv
        self.w += dw

        # 2) Movimiento real (si choca con una pared, no avanza: las ruedas patinan)
        q_nuevo = self.paso_exacto(self.q, self.v, self.w, Ts)
        self.choque = (self.segs is not None and
                       distancia_a_paredes(self.segs, q_nuevo[0], q_nuevo[1]) < self.radio)
        if self.choque:
            q_nuevo = np.array([self.q[0], self.q[1], q_nuevo[2]])
        self.q = q_nuevo

        # 3) Encoders: ángulo girado por cada rueda (lo que se mide de verdad)
        ds_R = (self.v + self.w * self.L / 2.0) * Ts
        ds_L = (self.v - self.w * self.L / 2.0) * Ts
        if self.ruido_odom > 0.0:
            ds_R *= 1.0 + self.rng.normal(0.0, self.ruido_odom)
            ds_L *= 1.0 + self.rng.normal(0.0, self.ruido_odom)
        th_R, th_L = ds_R / self.r, ds_L / self.r

        """
        Si w = 0, el robot avanza recto
        Si w > 0, el robot gira a la izquierda
        Si w < 0, el robot gira a la derecha
        """

        # 4) Odometría con los parámetros (quizá mal calibrados) del robot
        sR, sL = th_R * self.r_odom, th_L * self.r_odom
        ds = 0.5 * (sR + sL)
        dphi = (sR - sL) / self.L_odom
        x, y, phi = self.q_odom
        self.q_odom = np.array([x + ds * math.cos(phi + 0.5 * dphi),
                                y + ds * math.sin(phi + 0.5 * dphi),
                                wrap(phi + dphi)])
        # velocidades estimadas por la odometría (para el mensaje Odometry)
        return ds / Ts, dphi / Ts
