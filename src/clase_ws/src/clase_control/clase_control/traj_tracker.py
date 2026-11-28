"""Seguimiento de trayectoria con feedforward + realimentación (ej. 3.9 y 3.10).

modo = 'lyapunov' (ec. 3.47), 'lineal' (ec. 3.42) o 'feedforward' (lazo abierto).
La referencia es el «ocho» del libro; centro, amplitud y periodo son parámetros.

Publica:
  reference_path   nav_msgs/Path de la referencia completa (para RViz)
  ~/error          [e_x, e_y, e_phi, v_ref, w_ref, error_posicion]
"""
import math

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.qos import DurabilityPolicy, QoSProfile

from clase_control.base import ControladorBase, ejecutar
from clase_control.leyes import error_local, ley_seguimiento, referencia_ocho

class TrajTracker(ControladorBase):
    def __init__(self):
        super().__init__('traj_tracker')
        p = self.declare_parameter
        self.modo = p('modo', 'lyapunov').value
        self.zeta = p('zeta', 0.9).value
        self.g = p('g', 85.0).value
        self.cx = p('centro_x', 1.1).value
        self.cy = p('centro_y', 0.9).value
        self.a = p('amplitud', 0.7).value
        self.periodo = p('periodo', 30.0).value
        self.vueltas = p('vueltas', 2.0).value             # 0 = sin fin
        self.t0 = None
        self.fin = False

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_ref = self.create_publisher(Path, 'reference_path', latched)
        self.publicar_referencia()
        self.create_timer(self.Ts, self.step)
        self.get_logger().info(f'Modo {self.modo}, zeta = {self.zeta}, g = {self.g}, '
                               f'periodo {self.periodo} s')

    def ref(self, t):
        return referencia_ocho(t, self.cx, self.cy, self.a, self.periodo)

    def publicar_referencia(self):
        path = Path()
        path.header.frame_id = self.frame
        path.header.stamp = self.get_clock().now().to_msg()
        n = 300
        for i in range(n + 1):
            x, y, phi, _, _ = self.ref(self.periodo * i / n)
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = x, y
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(phi / 2), math.cos(phi / 2)
            path.poses.append(ps)
        self.pub_ref.publish(path)

    def step(self):
        if self.fin:
            return
        q = self.pose()
        if q is None:
            self.publicar(0.0, 0.0)
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = now                    # la referencia arranca con la primera pose
        t = now - self.t0
        if self.vueltas > 0 and t > self.vueltas * self.periodo:
            self.parar()
            self.fin = True
            self.get_logger().info('Trayectoria terminada')
            return
        xr, yr, pr, vr, wr = self.ref(t)
        e = error_local(q, (xr, yr, pr))
        v, w = ley_seguimiento(e, vr, wr, self.modo, self.zeta, self.g)
        self.publicar(v, w)
        self.publicar_error(*e, vr, wr, math.hypot(xr - q[0], yr - q[1]))


def main():
    ejecutar(TrajTracker)


if __name__ == '__main__':
    main()
