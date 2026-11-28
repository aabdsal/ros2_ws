"""Simulador cinemático de un robot diferencial con LiDAR para ROS 2.

Sustituye a Gazebo en las prácticas: no necesita GPU ni plugins.

Suscribe:
  cmd_vel        geometry_msgs/TwistStamped (o Twist si cmd_vel_stamped:=false)
Publica:
  odom           nav_msgs/Odometry, odom -> base_link (con deriva configurable)
  TF             odom -> base_link
  scan           sensor_msgs/LaserScan en el frame 'laser'
  ground_truth   nav_msgs/Odometry, pose real del robot
  ground_truth_path, odom_path   nav_msgs/Path para comparar en RViz

La pose real se expresa en el marco 'ground_truth_frame' (por defecto odom):
al arrancar, la odometría empieza en la pose real, así que odom y el mundo
coinciden en t = 0 y luego se separan por la deriva. Con SLAM conviene
usar ground_truth_frame:=map.
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster

from clase_sim.mundo import MUNDOS, RobotDiferencial, lidar

def quat_yaw(phi):
    return 0.0, 0.0, math.sin(phi / 2.0), math.cos(phi / 2.0)

class Simulador(Node):
    def __init__(self):
        super().__init__('simulador')
        p = self.declare_parameter
        self.rate = p('rate', 50.0).value
        self.scan_rate = p('scan_rate', 10.0).value
        x0 = p('x0', 0.0).value
        y0 = p('y0', 0.0).value
        yaw0 = math.radians(p('yaw0_deg', 0.0).value)
        mundo = p('mundo', 'laboratorio').value
        self.v_max = p('v_max', 1.0).value
        self.w_max = p('w_max', 3.0).value
        self.cmd_timeout = p('cmd_timeout', 0.5).value
        self.laser_x = p('laser_x', 0.10).value          # igual que en el URDF
        self.n_rayos = int(p('n_rayos', 360).value)
        self.rango_max = p('rango_max', 8.0).value
        self.ruido_scan = p('ruido_scan', 0.01).value
        self.odom_frame = p('odom_frame', 'odom').value
        self.base_frame = p('base_frame', 'base_link').value
        self.laser_frame = p('laser_frame', 'laser').value
        self.gt_frame = p('ground_truth_frame', 'odom').value
        stamped = p('cmd_vel_stamped', True).value

        self.segs = MUNDOS[mundo]()
        self.rng = np.random.default_rng(int(p('semilla', 1).value))
        self.robot = RobotDiferencial(
            x=x0, y=y0, phi=yaw0,
            L=p('wheel_separation', 0.40).value,
            r=p('wheel_radius', 0.08).value,
            tau=p('tau_motor', 0.1).value,
            a_max=p('a_max', 1.5).value,
            alpha_max=p('alpha_max', 4.0).value,
            error_L=p('error_wheel_separation', 0.0).value,
            error_r=p('error_wheel_radius', 0.0).value,
            ruido_odom=p('ruido_odom', 0.01).value,
            rng=self.rng, segs=self.segs)

        self.v_cmd = 0.0
        self.w_cmd = 0.0
        self.t_cmd = self.get_clock().now()
        if stamped:
            self.create_subscription(TwistStamped, 'cmd_vel',
                                     lambda m: self.on_cmd(m.twist), 10)
        else:
            self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)

        self.pub_odom = self.create_publisher(Odometry, 'odom', 10)
        self.pub_gt = self.create_publisher(Odometry, 'ground_truth', 10)
        self.pub_scan = self.create_publisher(LaserScan, 'scan', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_gt_path = self.create_publisher(Path, 'ground_truth_path', latched)
        self.pub_odom_path = self.create_publisher(Path, 'odom_path', latched)
        self.tf = TransformBroadcaster(self)
        self.gt_path = Path()
        self.odom_path = Path()
        self.k = 0
        self.scan_every = max(1, round(self.rate / self.scan_rate))
        self.create_timer(1.0 / self.rate, self.step)
        self.get_logger().info(
            f'Simulador listo: mundo={mundo}, pose inicial=({x0}, {y0}, '
            f'{math.degrees(yaw0):.0f} deg), cmd_vel {"TwistStamped" if stamped else "Twist"}')

    def on_cmd(self, t):
        self.v_cmd = max(-self.v_max, min(self.v_max, t.linear.x))
        self.w_cmd = max(-self.w_max, min(self.w_max, t.angular.z))
        self.t_cmd = self.get_clock().now()

    def step(self):
        now = self.get_clock().now()
        if (now - self.t_cmd).nanoseconds * 1e-9 > self.cmd_timeout:
            self.v_cmd = self.w_cmd = 0.0          # sin órdenes recientes: parar
        Ts = 1.0 / self.rate
        v_odom, w_odom = self.robot.paso(self.v_cmd, self.w_cmd, Ts)
        if self.robot.choque:
            self.get_logger().warn('¡Choque con una pared! (las ruedas patinan: la odometría '
                                   'sigue contando)', throttle_duration_sec=2.0)
        stamp = now.to_msg()

        # --- odometría + TF odom -> base_link
        xo, yo, po = self.robot.q_odom
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        self._fill_pose(odom.pose.pose, xo, yo, po)
        odom.twist.twist.linear.x = v_odom
        odom.twist.twist.angular.z = w_odom
        self.pub_odom.publish(odom)

        tf = TransformStamped()
        tf.header = odom.header
        tf.child_frame_id = self.base_frame
        tf.transform.translation.x, tf.transform.translation.y = xo, yo
        (tf.transform.rotation.x, tf.transform.rotation.y,
         tf.transform.rotation.z, tf.transform.rotation.w) = quat_yaw(po)
        self.tf.sendTransform(tf)

        # --- verdad
        x, y, phi = self.robot.q
        gt = Odometry()
        gt.header.stamp = stamp
        gt.header.frame_id = self.gt_frame
        gt.child_frame_id = 'ground_truth'
        self._fill_pose(gt.pose.pose, x, y, phi)
        gt.twist.twist.linear.x = self.robot.v
        gt.twist.twist.angular.z = self.robot.w
        self.pub_gt.publish(gt)

        # --- LiDAR (a scan_rate Hz)
        if self.k % self.scan_every == 0:
            lx = x + self.laser_x * math.cos(phi)
            ly = y + self.laser_x * math.sin(phi)
            r = lidar(self.segs, lx, ly, phi, self.n_rayos, 0.12, self.rango_max,
                      self.ruido_scan, self.rng)
            scan = LaserScan()
            scan.header.stamp = stamp
            scan.header.frame_id = self.laser_frame
            scan.angle_min = -math.pi
            scan.angle_increment = 2.0 * math.pi / self.n_rayos
            scan.angle_max = scan.angle_min + scan.angle_increment * (self.n_rayos - 1)
            scan.time_increment = 0.0
            scan.scan_time = 1.0 / self.scan_rate
            scan.range_min = 0.12
            scan.range_max = self.rango_max
            scan.ranges = r.astype(np.float32).tolist()
            self.pub_scan.publish(scan)

        # --- trayectorias para RViz (a 5 Hz)
        if self.k % max(1, round(self.rate / 5)) == 0:
            self._append(self.gt_path, self.gt_frame, stamp, x, y, phi, self.pub_gt_path)
            self._append(self.odom_path, self.odom_frame, stamp, xo, yo, po,
                         self.pub_odom_path)
        self.k += 1

    @staticmethod
    def _fill_pose(pose, x, y, phi):
        pose.position.x, pose.position.y = float(x), float(y)
        (pose.orientation.x, pose.orientation.y,
         pose.orientation.z, pose.orientation.w) = quat_yaw(phi)

    def _append(self, path, frame, stamp, x, y, phi, pub):
        ps = PoseStamped()
        ps.header.stamp = stamp
        ps.header.frame_id = frame
        self._fill_pose(ps.pose, x, y, phi)
        path.header.stamp = stamp
        path.header.frame_id = frame
        path.poses.append(ps)
        if len(path.poses) > 3000:
            del path.poses[:500]
        pub.publish(path)


def main():
    rclpy.init()
    node = Simulador()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:      # segundo Ctrl+C durante el cierre
            pass


if __name__ == '__main__':
    main()
