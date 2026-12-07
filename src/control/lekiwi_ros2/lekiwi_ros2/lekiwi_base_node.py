"""Drive the LeKiwi base from /cmd_vel and publish wheel joint states and odometry."""

import math
import time

import rclpy
from geometry_msgs.msg import Quaternion, TransformStamped, Twist
from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus, OperatingMode
from lerobot.robots.lekiwi import LeKiwi, LeKiwiConfig
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster

from lekiwi_ros2.encoder import ticks_to_rad, wrap_delta_ticks

WHEEL_NAMES = ("base_left_wheel", "base_back_wheel", "base_right_wheel")
_POSE_VAR_XY = 1e-3
_POSE_VAR_YAW = 1e-2
_POSE_VAR_UNUSED = 1e6
_WARN_PERIOD_S = 2.0


def _covariance() -> list[float]:
    cov = [0.0] * 36
    cov[0] = _POSE_VAR_XY
    cov[7] = _POSE_VAR_XY
    cov[14] = _POSE_VAR_UNUSED
    cov[21] = _POSE_VAR_UNUSED
    cov[28] = _POSE_VAR_UNUSED
    cov[35] = _POSE_VAR_YAW
    return cov


def _yaw_quaternion(yaw: float) -> Quaternion:
    return Quaternion(z=math.sin(yaw * 0.5), w=math.cos(yaw * 0.5))


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


class LekiwiBaseNode(Node):
    def __init__(self) -> None:
        super().__init__("lekiwi_base_node")
        self.port_name = self.declare_parameter("port_name", "/dev/ttyACM0").value
        self.left_wheel_id = int(self.declare_parameter("left_wheel_id", 7).value)
        self.back_wheel_id = int(self.declare_parameter("back_wheel_id", 8).value)
        self.right_wheel_id = int(self.declare_parameter("right_wheel_id", 9).value)
        self.wheel_radius = float(self.declare_parameter("wheel_radius", 0.05).value)
        self.base_radius = float(self.declare_parameter("base_radius", 0.125).value)
        self.max_wheel_raw = int(self.declare_parameter("max_wheel_raw", 3000).value)
        self.max_linear_mps = float(self.declare_parameter("max_linear_mps", 0.4).value)
        self.max_angular_radps = float(self.declare_parameter("max_angular_radps", 1.57).value)
        self.rate_hz = float(self.declare_parameter("rate_hz", 30.0).value)
        self.cmd_timeout_s = float(self.declare_parameter("cmd_timeout_s", 0.5).value)
        cmd_vel_topic = self.declare_parameter("cmd_vel_topic", "cmd_vel").value
        joint_states_topic = self.declare_parameter("joint_states_topic", "joint_states").value
        odom_topic = self.declare_parameter("odom_topic", "odom_raw").value
        self.odom_frame = self.declare_parameter("odom_frame", "odom").value
        self.base_frame = self.declare_parameter("base_frame", "base_footprint").value
        self.publish_tf = bool(self.declare_parameter("publish_tf", True).value)

        self.kinematics = LeKiwi(LeKiwiConfig(port=self.port_name, cameras={}))
        self.bus = FeetechMotorsBus(
            port=self.port_name,
            motors={
                "base_left_wheel": Motor(self.left_wheel_id, "sts3215", MotorNormMode.RANGE_M100_100),
                "base_back_wheel": Motor(self.back_wheel_id, "sts3215", MotorNormMode.RANGE_M100_100),
                "base_right_wheel": Motor(self.right_wheel_id, "sts3215", MotorNormMode.RANGE_M100_100),
            },
        )
        self._stopped = False
        self._cmd = None
        self._cmd_stamp = None
        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0
        self._prev_ticks = {name: 0 for name in WHEEL_NAMES}
        self._accum_ticks = {name: 0 for name in WHEEL_NAMES}
        self._last_warn = 0.0
        self._covariance = _covariance()

        try:
            self._configure_bus()
        except Exception:
            self.stop_and_disconnect()
            raise

        self.create_subscription(Twist, cmd_vel_topic, self._on_cmd_vel, 10)
        self._joint_pub = self.create_publisher(JointState, joint_states_topic, 10)
        self._odom_pub = self.create_publisher(Odometry, odom_topic, 10)
        self._tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None
        self._last_stamp = self.get_clock().now()
        self.create_timer(1.0 / self.rate_hz, self._tick)
        self.get_logger().info(
            f"port_name={self.port_name} "
            f"left={self.left_wheel_id} back={self.back_wheel_id} right={self.right_wheel_id}"
        )

    def _configure_bus(self) -> None:
        self.bus.connect()
        self.bus.disable_torque()
        for name in WHEEL_NAMES:
            self.bus.write("Operating_Mode", name, OperatingMode.VELOCITY.value)
            self.bus.write("Maximum_Acceleration", name, 254)
            self.bus.write("Acceleration", name, 254)
        self.bus.enable_torque()
        position = self.bus.sync_read("Present_Position", list(WHEEL_NAMES), normalize=False)
        self._prev_ticks = {name: int(position[name]) for name in WHEEL_NAMES}

    def _on_cmd_vel(self, msg: Twist) -> None:
        self._cmd = (
            float(msg.linear.x),
            float(msg.linear.y),
            float(msg.angular.z),
        )
        self._cmd_stamp = self.get_clock().now()

    def _tick(self) -> None:
        try:
            position = self.bus.sync_read(
                "Present_Position", list(WHEEL_NAMES), normalize=False, num_retry=2
            )
            velocity = self.bus.sync_read(
                "Present_Velocity", list(WHEEL_NAMES), normalize=False, num_retry=2
            )
        except Exception as exc:
            self._warn(f"read failed: {exc}")
            return

        stamp = self.get_clock().now()
        deltas = []
        for name in WHEEL_NAMES:
            current = int(position[name])
            delta = wrap_delta_ticks(self._prev_ticks[name], current)
            self._prev_ticks[name] = current
            self._accum_ticks[name] += delta
            deltas.append(delta)

        body = self.kinematics._wheel_raw_to_body(
            deltas[0],
            deltas[1],
            deltas[2],
            wheel_radius=self.wheel_radius,
            base_radius=self.base_radius,
        )
        dx = float(body["x.vel"])
        dy = float(body["y.vel"])
        dtheta = float(body["theta.vel"]) * math.pi / 180.0
        mid_yaw = self._yaw + 0.5 * dtheta
        self._x += dx * math.cos(mid_yaw) - dy * math.sin(mid_yaw)
        self._y += dx * math.sin(mid_yaw) + dy * math.cos(mid_yaw)
        self._yaw += dtheta

        dt = (stamp - self._last_stamp).nanoseconds * 1e-9
        self._last_stamp = stamp
        if dt > 0.0:
            vx, vy, wz = dx / dt, dy / dt, dtheta / dt
        else:
            vx, vy, wz = 0.0, 0.0, 0.0
        self._publish(stamp, velocity, vx, vy, wz)
        self._write_command(stamp)

    def _publish(self, stamp, velocity: dict, vx: float, vy: float, wz: float) -> None:
        joint = JointState()
        joint.header.stamp = stamp.to_msg()
        joint.header.frame_id = self.base_frame
        joint.name = list(WHEEL_NAMES)
        joint.position = [ticks_to_rad(self._accum_ticks[name]) for name in WHEEL_NAMES]
        joint.velocity = [ticks_to_rad(velocity[name]) for name in WHEEL_NAMES]
        self._joint_pub.publish(joint)

        odom = Odometry()
        odom.header.stamp = joint.header.stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self._x
        odom.pose.pose.position.y = self._y
        odom.pose.pose.orientation = _yaw_quaternion(self._yaw)
        odom.pose.covariance = self._covariance
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz
        odom.twist.covariance = self._covariance
        self._odom_pub.publish(odom)

        if self._tf_broadcaster is None:
            return
        transform = TransformStamped()
        transform.header.stamp = joint.header.stamp
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x = self._x
        transform.transform.translation.y = self._y
        transform.transform.rotation = odom.pose.pose.orientation
        self._tf_broadcaster.sendTransform(transform)

    def _write_command(self, stamp) -> None:
        timed_out = (
            self._cmd is None
            or self._cmd_stamp is None
            or (stamp - self._cmd_stamp).nanoseconds * 1e-9 > self.cmd_timeout_s
        )
        if timed_out:
            command = dict.fromkeys(WHEEL_NAMES, 0)
        else:
            vx, vy, wz = self._cmd
            command = self.kinematics._body_to_wheel_raw(
                _clamp(vx, self.max_linear_mps),
                _clamp(vy, self.max_linear_mps),
                _clamp(wz, self.max_angular_radps) * 180.0 / math.pi,
                wheel_radius=self.wheel_radius,
                base_radius=self.base_radius,
                max_raw=self.max_wheel_raw,
            )
        try:
            self.bus.sync_write("Goal_Velocity", command)
        except Exception as exc:
            self._warn(f"write failed: {exc}")

    def _warn(self, message: str) -> None:
        now = time.monotonic()
        if now - self._last_warn < _WARN_PERIOD_S:
            return
        self._last_warn = now
        self.get_logger().warning(message)

    def stop_and_disconnect(self) -> None:
        if self._stopped:
            return
        self._stopped = True
        bus = getattr(self, "bus", None)
        if bus is None or not bus.is_connected:
            return
        try:
            bus.sync_write("Goal_Velocity", dict.fromkeys(WHEEL_NAMES, 0), num_retry=5)
        finally:
            bus.disconnect(disable_torque=True)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = LekiwiBaseNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.stop_and_disconnect()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
