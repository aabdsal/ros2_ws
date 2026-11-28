"""Leyes de control del capítulo 3 de Wheeled Mobile Robotics (Klančar et al., 2017).

Funciones puras, sin ROS, para poder probarlas en un script o en un test.
Unidades SI. Convención: pose q = (x, y, phi).
"""
import math


def wrap(a):
    """Normaliza un ángulo a (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def yaw_de_cuaternion(q):
    """Ángulo de guiñada de un geometry_msgs/Quaternion (robot en el plano)."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def saturar(v, w, v_max, w_max):
    """Satura v y w con la MISMA escala: conserva la curvatura w/v del arco."""
    s = max(1.0, abs(v) / v_max, abs(w) / w_max)
    return v / s, w / s

# ---------------------------------------------------------------------------
# Control a una pose: punto intermedio (ej. 3.3, listado 3.2)
# ---------------------------------------------------------------------------
class PuntoIntermedio:
    """Ley de dos fases: ir al punto intermedio y luego a la referencia."""

    def __init__(self, k_v=0.8, k_w=5.0, r=0.5, tol=0.05, marcha_atras=False,
                 fase1='objetivo'):
        """fase1 = 'libro': en la fase 1 solo se corrige la orientación hacia phi_ref
        (listado 3.2). Con retardos y ruido el robot entra en la fase 1 algo
        desplazado de lado, pasa junto al objetivo a más de 'tol' y no se para nunca.
        fase1 = 'objetivo' (por defecto): en la fase 1 se apunta al objetivo con la
        ley mejorada (ec. 3.13): si se pasa, retrocede. Llega con un error de
        orientación pequeño, del orden de (desvío lateral) / r.
        """
        self.k_v, self.k_w, self.r, self.tol = k_v, k_w, r, tol
        self.marcha_atras = marcha_atras
        self.fase1 = fase1
        self.fase = 0

    def reiniciar(self):
        self.fase = 0

    def punto_intermedio(self, objetivo):
        xr, yr, pr = objetivo
        return xr - self.r * math.cos(pr), yr - self.r * math.sin(pr)

    def __call__(self, q, objetivo):
        """Devuelve (v, w, D, e_phi, llegado)."""
        x, y, phi = q
        xr, yr, pr = objetivo
        xt, yt = self.punto_intermedio(objetivo)
        D = math.hypot(xr - x, yr - y)
        if self.fase == 0 and math.hypot(xt - x, yt - y) < self.tol:
            self.fase = 1                                   # la fase solo avanza
        if D < self.tol:
            return 0.0, 0.0, D, wrap(pr - phi), True        # zona de parada
        mejorada = self.marcha_atras
        if self.fase == 0:
            e_phi = wrap(math.atan2(yt - y, xt - x) - phi)
        elif self.fase1 == 'libro':
            e_phi = wrap(pr - phi)
        else:
            e_phi = wrap(math.atan2(yr - y, xr - x) - phi)
            mejorada = True
        v = self.k_v * D
        if mejorada:                                        # ley mejorada (ec. 3.13)
            v *= math.copysign(1.0, math.cos(e_phi))
            e_phi = math.atan(math.tan(e_phi))
        return v, self.k_w * e_phi, D, e_phi, False


# ---------------------------------------------------------------------------
# Seguimiento de trayectoria (secc. 3.3)
# ---------------------------------------------------------------------------
def referencia_ocho(t, cx=1.1, cy=0.9, a=0.7, periodo=30.0):
    """Trayectoria de los ejemplos 3.7-3.10 y su feedforward por planitud.

    Devuelve (x, y, phi, v, w) de la referencia en el instante t.
    """
    f = 2.0 * math.pi / periodo
    x, y = cx + a * math.sin(f * t), cy + a * math.sin(2 * f * t)
    dx, dy = a * f * math.cos(f * t), 2 * a * f * math.cos(2 * f * t)
    ddx, ddy = -a * f * f * math.sin(f * t), -4 * a * f * f * math.sin(2 * f * t)
    v = math.hypot(dx, dy)                                  # ec. 3.22
    w = (dx * ddy - dy * ddx) / (dx * dx + dy * dy)         # ec. 3.23
    return x, y, math.atan2(dy, dx), v, w


def error_local(q, q_ref):
    """Error en el marco del robot (ec. 3.35): (e_x, e_y, e_phi)."""
    x, y, phi = q
    xr, yr, pr = q_ref
    c, s = math.cos(phi), math.sin(phi)
    return (c * (xr - x) + s * (yr - y),
            -s * (xr - x) + c * (yr - y),
            wrap(pr - phi))


def ley_seguimiento(e, v_ref, w_ref, modo='lyapunov', zeta=0.9, g=85.0):
    """Feedforward + realimentación (ec. 3.37).

    modo = 'lyapunov' (ec. 3.47), 'lineal' (ec. 3.40-3.42) o 'feedforward'
    (solo lazo abierto, para comparar).
    """
    ex, ey, ep = e
    if modo == 'feedforward':
        return v_ref, w_ref
    kx = kp = 2.0 * zeta * math.sqrt(w_ref * w_ref + g * v_ref * v_ref)
    v = v_ref * math.cos(ep) + kx * ex
    if modo == 'lineal':
        w = w_ref + g * v_ref * ey + kp * ep                    # k_y = g * v_ref
    elif modo == 'lyapunov':
        sinc = math.sin(ep) / ep if abs(ep) > 1e-6 else 1.0
        w = w_ref + g * v_ref * sinc * ey + kp * ep             # k_y = g constante
    else:
        raise ValueError(f'modo desconocido: {modo}')
    return v, w
