"""Esqueleto común de los dos controladores: de dónde sale la pose y adónde va (v, w).

- pose_source = 'odom': pose de /odom (suave, con deriva). Marco = odom.
- pose_source = 'tf':   pose de TF global_frame -> base_frame (p. ej. map -> base_link
                        cuando slam_toolbox está en marcha). Puede saltar al corregir.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Float64MultiArray
from tf2_ros import Buffer, TransformException, TransformListener

from clase_control.leyes import saturar, yaw_de_cuaternion

class ControladorBase(Node):
    def __init__(self, nombre):
        super().__init__(nombre)
        p = self.declare_parameter # Com si fora un namespace
        self.rate = p('rate', 50.0).value                  # 1/Ts del lazo digital
        self.pose_source = p('pose_source', 'odom').value  # 'odom' o 'tf'
        self.global_frame = p('global_frame', 'map').value
        self.base_frame = p('base_frame', 'base_link').value
        self.v_max = p('v_max', 0.5).value
        self.w_max = p('w_max', 1.5).value
        self.timeout_pose = p('timeout_pose', 0.3).value
        self.stamped = p('cmd_vel_stamped', True).value # aso es per si tens humble o jazy

        self._q = None
        self._t_q = None
        if self.pose_source == 'odom':
            self.create_subscription(Odometry, 'odom', self._on_odom, 10)
            self.frame = 'odom'
        elif self.pose_source == 'tf':
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.frame = self.global_frame
        else:
            raise ValueError("pose_source debe ser 'odom' o 'tf'")

        self.pub_cmd = self.create_publisher(
            TwistStamped if self.stamped else Twist, 'cmd_vel', 10)
        self.pub_err = self.create_publisher(Float64MultiArray, '~/error', 10)
        self.Ts = 1.0 / self.rate # Ts = timestamp
        self.get_logger().info(
            f'{nombre}: Ts = {self.Ts * 1000:.0f} ms, pose desde '
            f'{"/odom" if self.pose_source == "odom" else self.global_frame + " -> " + self.base_frame}')

    # ---------------------------------------------------------------- pose
    def _on_odom(self, m):
        p = m.pose.pose
        self._q = (p.position.x, p.position.y, yaw_de_cuaternion(p.orientation))
        self._t_q = self.get_clock().now()

    def pose(self):
        """Última pose (x, y, phi) o None si no hay o es demasiado vieja."""
        if self.pose_source == 'tf':
            try:
                t = self.tf_buffer.lookup_transform(
                    self.global_frame, self.base_frame, Time(),
                    timeout=Duration(seconds=0.0))
            except TransformException:
                return None
            tr = t.transform
            self._t_q = Time.from_msg(t.header.stamp, clock_type=self.get_clock().clock_type)
            self._q = (tr.translation.x, tr.translation.y, yaw_de_cuaternion(tr.rotation))
        if self._q is None:
            return None
        edad = (self.get_clock().now() - self._t_q).nanoseconds * 1e-9
        if edad > self.timeout_pose:
            self.get_logger().warn(f'Pose vieja ({edad:.2f} s): paro el robot',
                                   throttle_duration_sec=2.0)
            return None
        return self._q

    # ---------------------------------------------------------------- salida
    def publicar(self, v, w):
        v, w = saturar(v, w, self.v_max, self.w_max)
        if self.stamped:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.base_frame
            t = msg.twist
        else:
            msg = t = Twist()
        t.linear.x = float(v)
        t.angular.z = float(w)
        self.pub_cmd.publish(msg)
        return v, w

    def publicar_error(self, *valores):
        self.pub_err.publish(Float64MultiArray(data=[float(x) for x in valores]))

    def parar(self):
        for _ in range(3):
            self.publicar(0.0, 0.0)


def ejecutar(clase):
    rclpy.init()
    node = clase()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as e:
        # Un Ctrl+C que llega mientras rclpy recibe un mensaje (p. ej. de /tf) sale como
        # RuntimeError de pybind11 en lugar de KeyboardInterrupt: es el mismo cierre.
        if 'Unable to convert call argument' not in str(e):
            raise
    finally:
        try:
            if rclpy.ok():
                node.parar()
            node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:      # segundo Ctrl+C durante el cierre
            pass

