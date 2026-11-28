"""Control a una pose con punto intermedio (Wheeled Mobile Robotics, ej. 3.3).

El objetivo se da con el parámetro goal = [x, y, yaw_deg] o con la herramienta
«2D Goal Pose» de RViz (topic /goal_pose), en el mismo marco que la pose
(odom con pose_source:=odom, map con pose_source:=tf).

Publica en ~/error: [D, e_phi, fase].
"""
import math

from geometry_msgs.msg import PoseStamped

from clase_control.base import ControladorBase, ejecutar
from clase_control.leyes import PuntoIntermedio, yaw_de_cuaternion

class GoToPose(ControladorBase):
    def __init__(self):
        super().__init__('go_to_pose')
        p = self.declare_parameter
        gx, gy, gyaw = p('goal', [4.0, 4.0, 0.0]).value
        self.objetivo = (gx, gy, math.radians(gyaw))
        self.ley = PuntoIntermedio(
            k_v=p('k_v', 0.8).value, k_w=p('k_w', 5.0).value,
            r=p('r', 0.5).value, tol=p('tol', 0.05).value,
            marcha_atras=p('marcha_atras', False).value,
            fase1=p('fase1', 'objetivo').value)
        self.llegado = False
        self.create_subscription(PoseStamped, 'goal_pose', self.on_goal, 10)
        self.create_timer(self.Ts, self.step)
        k_ts = self.ley.k_w * self.Ts
        self.get_logger().info(
            f'Objetivo ({gx:.2f}, {gy:.2f}, {gyaw:.0f} deg); K_w*Ts = {k_ts:.2f}'
            + ('  <-- >= 1: el lazo discreto oscilará' if k_ts >= 1.0 else ''))

    def on_goal(self, m):
        if m.header.frame_id and m.header.frame_id != self.frame:
            self.get_logger().warn(
                f'Objetivo en el marco {m.header.frame_id}, pero controlo en {self.frame}: '
                'cambia el Fixed Frame de RViz')
            return
        p = m.pose
        self.objetivo = (p.position.x, p.position.y, yaw_de_cuaternion(p.orientation))
        self.ley.reiniciar()
        self.llegado = False
        self.get_logger().info(
            f'Nuevo objetivo ({self.objetivo[0]:.2f}, {self.objetivo[1]:.2f}, '
            f'{math.degrees(self.objetivo[2]):.0f} deg)')

    def step(self):
        q = self.pose()
        if q is None:
            self.publicar(0.0, 0.0)
            return
        v, w, D, e_phi, llegado = self.ley(q, self.objetivo)
        self.publicar(v, w)
        self.publicar_error(D, e_phi, self.ley.fase)
        if llegado and not self.llegado:
            self.get_logger().info(
                f'Objetivo alcanzado: pose ({q[0]:.3f}, {q[1]:.3f}, '
                f'{math.degrees(q[2]):.1f} deg), D = {D:.3f} m')
        self.llegado = llegado


def main():
    ejecutar(GoToPose)


if __name__ == '__main__':
    main()
