"""Isaac Sim stand-in for the LeKiwi robot.

Publishes the camera, IMU, and LD06-style /scan. /cmd_vel becomes three wheel
speeds; the base pose and /odom_raw come from those speeds. base_link,
base_footprint, base_laser, camera_link, and the wheel links come from
robot_state_publisher, which turns the wheels from /joint_states. This node
publishes the camera frames below camera_link on /tf_static.
"""

import argparse
import math
import os
import time
from pathlib import Path

os.environ.setdefault("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")

parser = argparse.ArgumentParser(description="Run the LeKiwi robot in Isaac Sim.")
parser.add_argument("--headless", action="store_true", help="Run without the Isaac Sim window.")
parser.add_argument("--test", action="store_true", help="Publish a few frames, then exit.")
args, _ = parser.parse_known_args()

from isaacsim import SimulationApp

simulation_app = SimulationApp({
    "renderer": "RayTracedLighting",
    "headless": args.headless,
    "enable_motion_bvh": True,
})

import numpy as np
import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.experimental.objects import DomeLight
from isaacsim.core.experimental.prims import RigidPrim
from isaacsim.sensors.experimental.physics import IMUSensor
from isaacsim.sensors.experimental.rtx import CameraSensor, LidarSensor, parse_generic_model_output_data
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics

import lekiwi_kinematics
import lekiwi_robot

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from builtin_interfaces.msg import Time
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from orbbec_camera_msgs.msg import Metadata
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan
from tf2_ros import StaticTransformBroadcaster

WIDTH = lekiwi_robot.WIDTH
HEIGHT = lekiwi_robot.HEIGHT
FPS = lekiwi_robot.FPS
ENVIRONMENT_USD = (
    Path(__file__).resolve().parent
    / "assets/enviroments/InteriorAgent/kujiale_0004/kujiale_0004.usda"
)
# Living room of kujiale_0004, clear of furniture. Z lifts the CAD origin so the tires rest on the floor.
ROBOT_POSITION = (5.0, -1.8, lekiwi_robot.WHEEL_GROUND_OFFSET)
WHEEL_JOINTS = ("base_left_wheel", "base_back_wheel", "base_right_wheel")
WHEEL_PRIMS = ("wheel_left", "wheel_back", "wheel_right")
_ODOM_COVARIANCE = [0.0] * 36
_ODOM_COVARIANCE[0] = 1e-3
_ODOM_COVARIANCE[7] = 1e-3
_ODOM_COVARIANCE[14] = 1e6
_ODOM_COVARIANCE[21] = 1e6
_ODOM_COVARIANCE[28] = 1e6
_ODOM_COVARIANCE[35] = 1e-2

MAX_LINEAR_MPS = 0.4
MAX_ANGULAR_RADPS = 1.57
CMD_TIMEOUT_S = 0.5
SCAN_COUNT = lekiwi_robot.SCAN_COUNT
SCAN_HZ = lekiwi_robot.SCAN_HZ
# LD06: angle_min = 0, angle_max = 2π, increment over (beam_size - 1).
SCAN_ANGLE_INCREMENT = (2.0 * math.pi) / (SCAN_COUNT - 1)
RANGE_MIN = lekiwi_robot.RANGE_MIN
RANGE_MAX = lekiwi_robot.RANGE_MAX
_DEFAULT_PHYSICS_HZ = 60.0

COLOR_K = lekiwi_robot.COLOR_K
COLOR_D = lekiwi_robot.COLOR_D
IR_FX = lekiwi_robot.IR_FX
IR_CX = lekiwi_robot.IR_CX
IR_CY = lekiwi_robot.IR_CY
IR_K = lekiwi_robot.IR_K

STREAMS = (
    ("/camera/color/image_raw", "/camera/color/camera_info", "camera_color_optical_frame", "rgb8"),
    ("/camera/depth/image_raw", "/camera/depth/camera_info", "camera_color_optical_frame", "16UC1"),
    ("/camera/left_ir/image_raw", "/camera/left_ir/camera_info", "camera_left_ir_optical_frame", "mono8"),
    ("/camera/right_ir/image_raw", "/camera/right_ir/camera_info", "camera_right_ir_optical_frame", "mono8"),
)


def _yaw_quaternion(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


# Independent viewport placement. Pitch is degrees above horizontal, so -30 looks down.
# Height does not change the angle, and the angle does not move the camera.
FOLLOW_BACK_M = 0.5
FOLLOW_UP_M = 1.0 * math.tan(math.radians(30.0))
FOLLOW_PITCH_DEG = -45.0


def _follow_pose(position, yaw):
    """Camera position from back/height, look target from the pitch."""
    forward_x = math.cos(yaw)
    forward_y = math.sin(yaw)
    pitch = math.radians(FOLLOW_PITCH_DEG)
    eye = Gf.Vec3d(
        position[0] - FOLLOW_BACK_M * forward_x,
        position[1] - FOLLOW_BACK_M * forward_y,
        position[2] + FOLLOW_UP_M,
    )
    horizontal = math.cos(pitch)
    if abs(horizontal) < 1.0e-4:
        reach = 1.0
    else:
        reach = FOLLOW_BACK_M / horizontal
    if abs(reach) < 1.0e-4:
        reach = 1.0
    target = Gf.Vec3d(
        eye[0] + reach * horizontal * forward_x,
        eye[1] + reach * horizontal * forward_y,
        eye[2] + reach * math.sin(pitch),
    )
    return eye, target


def _follow_camera(position, yaw):
    """Place the viewport from FOLLOW_BACK_M, FOLLOW_UP_M, and FOLLOW_PITCH_DEG.

    Yaw 0 faces world +X, matching OmniBase.
    """
    if args.headless or _follow_camera.failed:
        return
    try:
        import omni.kit.viewport.utility as viewport_utils
        from omni.kit.viewport.utility.camera_state import ViewportCameraState

        viewport = viewport_utils.get_active_viewport()
        if viewport is None:
            return
        camera = ViewportCameraState(viewport=viewport)
        prim = camera.usd_camera.GetPrim()
        coi = prim.GetAttribute("omni:kit:centerOfInterest")
        if not coi.IsValid() or not coi.HasAuthoredValue():
            coi = prim.CreateAttribute("omni:kit:centerOfInterest", Sdf.ValueTypeNames.Vector3d)
            coi.Set(Gf.Vec3d(0.0, 0.0, -5.0))
        eye, target = _follow_pose(position, yaw)
        if (camera.position_world - eye).GetLength() < 1.0e-4 and (
            camera.target_world - target
        ).GetLength() < 1.0e-4:
            return
        camera.set_target_world(target, True)
        camera.set_position_world(eye, True)
        _follow_camera.errors = 0
    except Exception as exc:
        _follow_camera.errors += 1
        if _follow_camera.errors in (1, 60):
            print(f"Viewport follow unavailable: {exc}", flush=True)
        if _follow_camera.errors >= 60:
            _follow_camera.failed = True


_follow_camera.failed = False
_follow_camera.errors = 0


def _is_closed_door(prim):
    """Door leaves and their handles. Sills, walls, and cabinet doors stay."""
    parent = prim.GetParent()
    return parent.IsValid() and parent.GetName() == "other" and prim.GetName().startswith("door_")


def _open_doorways(stage):
    """Hide the closed leaves so the chassis sweep, lidar, and cameras see the opening.

    Each leaf is about 2 m tall and shares one collider with its frame. The asset
    has no hinge, and the sill meshes have no collision.
    """
    opened = []
    for prim in stage.Traverse():
        if not _is_closed_door(prim):
            continue
        UsdGeom.Imageable(prim).MakeInvisible()
        for child in Usd.PrimRange(prim):
            if child.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI(child).CreateCollisionEnabledAttr(False)
        opened.append(prim.GetName())
    doors = [name for name in opened if not name.startswith("door_handle")]
    print(
        f"Opened {len(doors)} doorways and hid {len(opened) - len(doors)} handles.",
        flush=True,
    )


def _physics_hz(stage):
    """Read the existing PhysX step rate. Do not author the attribute."""
    for prim in stage.Traverse():
        if prim.GetTypeName() != "PhysicsScene" or not prim.HasAPI(PhysxSchema.PhysxSceneAPI):
            continue
        attribute = PhysxSchema.PhysxSceneAPI(prim).GetTimeStepsPerSecondAttr()
        if not attribute.IsValid():
            continue
        value = attribute.Get()
        if value:
            return float(value)
    return _DEFAULT_PHYSICS_HZ


def _enable_kinematic(prim):
    """Make base_link follow the OmniBase pose instead of the solver.

    PhysX drops an articulation root that is also kinematic, so the root API is
    removed on this stage instance before the kinematic flag is set.
    """
    if not prim.IsValid():
        raise RuntimeError("Missing articulation root for the kinematic base")
    if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
        prim.RemoveAPI(UsdPhysics.ArticulationRootAPI)
    if prim.HasAPI(PhysxSchema.PhysxArticulationAPI):
        prim.RemoveAPI(PhysxSchema.PhysxArticulationAPI)
    if prim.HasAPI(UsdPhysics.RigidBodyAPI):
        rigid = UsdPhysics.RigidBodyAPI(prim)
    else:
        rigid = UsdPhysics.RigidBodyAPI.Apply(prim)
    attribute = rigid.GetKinematicEnabledAttr()
    if not attribute.IsValid():
        attribute = rigid.CreateKinematicEnabledAttr()
    attribute.Set(True)
    print(f"Kinematic root: {prim.GetPath()}", flush=True)


def _hold_wheels(robot_prim):
    """Stop the hubs idling on the ground.

    Their drives target zero, but once the articulation root is removed the
    contact solver still turns the dynamic hubs. lekiwiSpin is the only motion,
    and it stays at zero until /cmd_vel arrives.
    """
    held = []
    for prim in Usd.PrimRange(robot_prim):
        if prim.GetName() not in WHEEL_PRIMS or not prim.HasAPI(UsdPhysics.RigidBodyAPI):
            continue
        rigid = UsdPhysics.RigidBodyAPI(prim)
        attribute = rigid.GetKinematicEnabledAttr()
        if not attribute.IsValid():
            attribute = rigid.CreateKinematicEnabledAttr()
        attribute.Set(True)
        held.append(prim.GetName())
    print(f"Kinematic wheels: {', '.join(held)}", flush=True)


def _time_msg(seconds):
    sec = int(math.floor(seconds))
    nanosec = int(round((seconds - sec) * 1e9))
    if nanosec >= 1000000000:
        sec += 1
        nanosec -= 1000000000
    elif nanosec < 0:
        sec -= 1
        nanosec += 1000000000
    stamp = Time()
    stamp.sec = sec
    stamp.nanosec = nanosec
    return stamp


def _build_scene():
    stage_utils.set_stage_units(meters_per_unit=1.0)
    if not ENVIRONMENT_USD.is_file():
        raise RuntimeError(f"Missing environment USD: {ENVIRONMENT_USD}")
    print(f"Loading environment: {ENVIRONMENT_USD}", flush=True)
    stage_utils.add_reference_to_stage(str(ENVIRONMENT_USD), "/background")
    for _ in range(5):
        simulation_app.update()
    _open_doorways(stage_utils.get_current_stage())

    light = DomeLight("/World/DomeLight")
    light.set_intensities(400)
    stage = stage_utils.get_current_stage()
    scenes = [str(prim.GetPath()) for prim in stage.Traverse() if prim.GetTypeName() == "PhysicsScene"]
    if not scenes:
        UsdPhysics.Scene.Define(stage, "/World/physicsScene")
        scenes = ["/World/physicsScene"]
    physics_hz = _physics_hz(stage)
    print(f"Physics scenes: {', '.join(scenes)} at {physics_hz:g} Hz", flush=True)

    # Links are siblings under the USD root, so the root has to move with base_footprint.
    robot = lekiwi_robot.load_robot(ROBOT_POSITION)
    _enable_kinematic(robot["articulation"])
    _hold_wheels(robot["robot"])
    simulation_app.update()
    return {
        "color": CameraSensor(
            robot["color"], resolution=(HEIGHT, WIDTH), annotators=["rgb", "distance_to_image_plane"]
        ),
        "left": CameraSensor(robot["left"], resolution=(HEIGHT, WIDTH), annotators=["rgb"]),
        "right": CameraSensor(robot["right"], resolution=(HEIGHT, WIDTH), annotators=["rgb"]),
        "lidar": LidarSensor(robot["lidar"], annotators=["generic-model-output"]),
        "robot": robot["robot"],
        "articulation": robot["articulation"],
        "imu_path": robot["imu_path"],
        "physics_hz": physics_hz,
        "physics_dt": 1.0 / physics_hz,
        "foot_translate": robot["translate"],
        "foot_orient": robot["orient"],
        "camera_transforms": robot["transforms"],
        "sweep": lekiwi_robot.ChassisSweep(str(robot["robot"].GetPath()), ROBOT_POSITION),
    }


def _camera_info(frame_id, stamp, distortion_model, d, k, p):
    message = CameraInfo()
    message.header.stamp = stamp
    message.header.frame_id = frame_id
    message.width = WIDTH
    message.height = HEIGHT
    message.distortion_model = distortion_model
    message.d = [float(value) for value in d]
    message.k = [float(value) for value in k]
    message.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    message.p = [float(value) for value in p]
    return message


def _infos(stamp):
    color_p = (
        COLOR_K[0], 0.0, COLOR_K[2], 0.0,
        0.0, COLOR_K[4], COLOR_K[5], 0.0,
        0.0, 0.0, 1.0, 0.0,
    )
    ir_p = (
        IR_FX, 0.0, IR_CX, 0.0,
        0.0, IR_FX, IR_CY, 0.0,
        0.0, 0.0, 1.0, 0.0,
    )
    right_p = (
        IR_FX, 0.0, IR_CX, -18.87910546875,
        0.0, IR_FX, IR_CY, 0.0,
        0.0, 0.0, 1.0, 0.0,
    )
    depth_d = (0.0, 0.0, 0.0, 0.0, 0.0)
    return {
        "/camera/color/camera_info": _camera_info(
            "camera_color_optical_frame", stamp, "rational_polynomial", COLOR_D, COLOR_K, color_p
        ),
        "/camera/depth/camera_info": _camera_info(
            "camera_color_optical_frame", stamp, "plumb_bob", depth_d, COLOR_K, color_p
        ),
        "/camera/left_ir/camera_info": _camera_info(
            "camera_left_ir_optical_frame", stamp, "plumb_bob", depth_d, IR_K, ir_p
        ),
        "/camera/right_ir/camera_info": _camera_info(
            "camera_right_ir_optical_frame", stamp, "plumb_bob", depth_d, IR_K, right_p
        ),
    }


def _image(frame_id, stamp, encoding, array):
    message = Image()
    message.header.stamp = stamp
    message.header.frame_id = frame_id
    message.height = int(array.shape[0])
    message.width = int(array.shape[1])
    message.encoding = encoding
    message.is_bigendian = 0
    message.step = int(array.strides[0])
    message.data = np.ascontiguousarray(array).tobytes()
    return message


def _to_numpy(data):
    array = data.numpy() if hasattr(data, "numpy") else np.asarray(data)
    return np.squeeze(np.asarray(array))


def _rgb(data):
    image = _to_numpy(data)
    if image.ndim != 3:
        return None
    if image.shape[-1] == 4:
        image = image[..., :3]
    if image.dtype != np.uint8:
        scale = 255.0 if float(np.nanmax(image)) <= 1.5 else 1.0
        image = np.clip(image.astype(np.float32) * scale, 0, 255).astype(np.uint8)
    return np.ascontiguousarray(image)


def _mono(rgb):
    pixels = rgb.astype(np.float32)
    mono = 0.299 * pixels[:, :, 0] + 0.587 * pixels[:, :, 1] + 0.114 * pixels[:, :, 2]
    return np.ascontiguousarray(mono.astype(np.uint8))


def _depth_mm(data):
    depth = _to_numpy(data).astype(np.float32)
    depth = np.nan_to_num(depth, nan=0.0, posinf=0.0, neginf=0.0)
    depth[depth < 0.0] = 0.0
    return np.ascontiguousarray(np.clip(np.rint(depth * 1000.0), 0, 65535).astype(np.uint16))


def _clamp(value, limit):
    return max(-limit, min(limit, value))


class OmniBase:
    """Turn /cmd_vel into wheel speeds, then move the base from the forward solution."""

    def __init__(self, foot_translate, foot_orient, sweep):
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.world_vx = 0.0
        self.world_vy = 0.0
        self.world_wz = 0.0
        self.cmd = (0.0, 0.0, 0.0)
        self.cmd_time = None
        self.last_time = None
        self.foot_translate = foot_translate
        self.foot_orient = foot_orient
        self.sweep = sweep
        self.wheel_angle = np.zeros(3)
        self.wheel_radps = np.zeros(3)

    def on_cmd(self, message):
        self.cmd = (float(message.linear.x), float(message.linear.y), float(message.angular.z))
        self.cmd_time = time.monotonic()

    def step(self, now, dt):
        if self.last_time is None:
            self.last_time = now
            self.world_vx = 0.0
            self.world_vy = 0.0
            self.world_wz = 0.0
            return
        self.last_time = now
        if dt <= 0.0:
            self.world_vx = 0.0
            self.world_vy = 0.0
            self.world_wz = 0.0
            return
        timed_out = self.cmd_time is None or now - self.cmd_time > CMD_TIMEOUT_S
        if timed_out:
            vx, vy, wz = 0.0, 0.0, 0.0
        else:
            vx = _clamp(self.cmd[0], MAX_LINEAR_MPS)
            vy = _clamp(self.cmd[1], MAX_LINEAR_MPS)
            wz = _clamp(self.cmd[2], MAX_ANGULAR_RADPS)
        wheel_radps = lekiwi_kinematics.body_to_wheel_radps(vx, vy, wz)
        vx, vy, wz = lekiwi_kinematics.wheel_radps_to_body(wheel_radps)
        dtheta = wz * dt
        mid_yaw = self.yaw + 0.5 * dtheta
        dx = (vx * dt) * math.cos(mid_yaw) - (vy * dt) * math.sin(mid_yaw)
        dy = (vx * dt) * math.sin(mid_yaw) + (vy * dt) * math.cos(mid_yaw)
        clamped_x, clamped_y = self.sweep.clamp(self.x, self.y, self.yaw, dx, dy)
        if clamped_x != dx or clamped_y != dy:
            cosine = math.cos(mid_yaw)
            sine = math.sin(mid_yaw)
            vx = (clamped_x * cosine + clamped_y * sine) / dt
            vy = (-clamped_x * sine + clamped_y * cosine) / dt
            wheel_radps = lekiwi_kinematics.body_to_wheel_radps(vx, vy, wz)
        self.x += clamped_x
        self.y += clamped_y
        self.yaw += dtheta
        self.vx, self.vy, self.wz = vx, vy, wz
        self.world_vx = clamped_x / dt
        self.world_vy = clamped_y / dt
        self.world_wz = dtheta / dt
        self.wheel_radps = wheel_radps
        self.wheel_angle += wheel_radps * dt
        self.foot_translate.Set(Gf.Vec3d(ROBOT_POSITION[0] + self.x, ROBOT_POSITION[1] + self.y, ROBOT_POSITION[2]))
        qx, qy, qz, qw = _yaw_quaternion(self.yaw)
        self.foot_orient.Set(Gf.Quatf(qw, qx, qy, qz))


def _fill_imu(message, stamp, frame_id, angular, linear):
    message.header.stamp = stamp
    message.header.frame_id = frame_id
    message.orientation.w = 1.0
    message.angular_velocity.x = float(angular[0])
    message.angular_velocity.y = float(angular[1])
    message.angular_velocity.z = float(angular[2])
    message.linear_acceleration.x = float(linear[0])
    message.linear_acceleration.y = float(linear[1])
    message.linear_acceleration.z = float(linear[2])


def _publish_imu(publishers, stamp, angular, linear):
    gyro = Imu()
    accel = Imu()
    merged = Imu()
    _fill_imu(gyro, stamp, "camera_gyro_optical_frame", angular, (0.0, 0.0, 0.0))
    _fill_imu(accel, stamp, "camera_accel_optical_frame", (0.0, 0.0, 0.0), linear)
    _fill_imu(merged, stamp, "camera_gyro_optical_frame", angular, linear)
    merged.orientation_covariance[0] = -1.0
    publishers["/camera/gyro/sample"].publish(gyro)
    publishers["/camera/accel/sample"].publish(accel)
    publishers["/camera/imu"].publish(merged)


def _read_imu(sensor):
    reading = sensor.get_sensor_reading(read_gravity=True)
    if not reading.is_valid:
        return None
    return (
        (
            float(reading.angular_velocity_x),
            float(reading.angular_velocity_y),
            float(reading.angular_velocity_z),
        ),
        (
            float(reading.linear_acceleration_x),
            float(reading.linear_acceleration_y),
            float(reading.linear_acceleration_z),
        ),
    )


def _gmo_is_ready(data):
    """Skip lidar frames whose buffer is not a GenericModelOutput yet.

    Parsing those frames prints a magic-number error from the sensor plugin.
    """
    if data is None:
        return False
    raw = data.numpy() if hasattr(data, "numpy") else np.asarray(data)
    blob = np.ascontiguousarray(raw).view(np.uint8).reshape(-1)
    if blob.size < 4:
        return False
    if _gmo_is_ready.magic is None:
        from isaacsim.sensors.experimental.rtx import generic_model_output

        _gmo_is_ready.magic = int(generic_model_output.getMagicNumberGMO())
    return int(np.frombuffer(blob[:4].tobytes(), dtype=np.uint32)[0]) == _gmo_is_ready.magic


_gmo_is_ready.magic = None


def _quiet_logs():
    """Keep PhysX and RTX from filling the terminal with known startup warnings."""
    import omni.log

    log = omni.log.get_log()
    for channel in (
        "omni.physx.plugin",
        "rtx.rtxsensor.plugin",
        "rtx.sensors.lidar.core.plugin",
        "omni.rtx",
        "omni.syntheticdata.plugin",
        "isaacsim.sensors.experimental.rtx.impl.utils",
    ):
        log.set_channel_level(channel, omni.log.Level.FATAL, omni.log.SettingBehavior.OVERRIDE)


def _scan_ranges(model):
    count = int(getattr(model, "numElements", 0) or 0)
    ranges = np.full(SCAN_COUNT, np.inf, dtype=np.float32)
    if count <= 0:
        return ranges, 0
    azimuth = np.mod(np.radians(np.asarray(model.x, dtype=np.float64).reshape(-1)[:count]), 2.0 * math.pi)
    distance = np.asarray(model.z, dtype=np.float64).reshape(-1)[:count]
    index = np.ceil(azimuth / SCAN_ANGLE_INCREMENT).astype(np.int64)
    index = np.clip(index, 0, SCAN_COUNT - 1)
    valid = np.isfinite(distance) & (distance >= RANGE_MIN) & (distance <= RANGE_MAX)
    if np.any(valid):
        np.minimum.at(ranges, index[valid], distance[valid].astype(np.float32))
    # Example_Rotary_2D spins clockwise, so azimuth falls as fire time rises.
    # Cartographer treats index 0 as the earliest ray, so publish from 2π down to 0.
    return ranges[::-1].copy(), int(np.count_nonzero(valid))


def _stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _stamp_before(stamp, seconds):
    total = _stamp_seconds(stamp) - seconds
    sec = int(math.floor(total))
    nanosec = int(round((total - sec) * 1e9))
    if nanosec >= 1000000000:
        sec += 1
        nanosec -= 1000000000
    elif nanosec < 0:
        sec -= 1
        nanosec += 1000000000
    earlier = type(stamp)()
    earlier.sec = sec
    earlier.nanosec = nanosec
    return earlier


def _publish_scan(publisher, stamp, lidar):
    """Publish one revolution.

    ``scan_time`` is the gap since the previous revolution completed. Cartographer
    treats ``header.stamp`` as the first ray and the last ray as that stamp plus
    ``scan_time``. The rays were fired during the gap that just ended, so the
    stamp is one ``scan_time`` before completion. Stamping completion makes
    Cartographer read the next gap's IMU.
    """
    data, _info = lidar.get_data("generic-model-output")
    if not _gmo_is_ready(data):
        return False
    model = parse_generic_model_output_data(data)
    frame_ns = int(getattr(model, "timestampNs", 0) or 0)
    if frame_ns == _publish_scan.frame_ns:
        return False
    _publish_scan.frame_ns = frame_ns
    ranges, hits = _scan_ranges(model)
    if hits == 0:
        return False
    completed = _stamp_seconds(stamp)
    previous = _publish_scan.previous
    _publish_scan.previous = completed
    if previous is None:
        return False
    scan_time = completed - previous
    if scan_time <= 0.0:
        return False
    message = LaserScan()
    message.header.stamp = _stamp_before(stamp, scan_time)
    message.header.frame_id = "base_laser"
    message.angle_min = 2.0 * math.pi
    message.angle_max = 0.0
    message.angle_increment = -SCAN_ANGLE_INCREMENT
    message.time_increment = scan_time / (SCAN_COUNT - 1)
    message.scan_time = scan_time
    message.range_min = RANGE_MIN
    message.range_max = RANGE_MAX
    message.ranges = ranges.tolist()
    publisher.publish(message)
    return True


_publish_scan.previous = None
_publish_scan.frame_ns = None


def _metadata(stamp, frame_id, sequence_index):
    message = Metadata()
    message.header.stamp = stamp
    message.header.frame_id = frame_id
    message.json_data = f'{{"hdr_sequence_index": {sequence_index}}}'
    return message


# These three edges are published by robot_state_publisher from the URDF.
_URDF_EDGES = {
    ("base_footprint", "base_link"),
    ("base_link", "base_laser"),
    ("base_link", "camera_link"),
}


def _publish_camera_frames(broadcaster, stamp, transforms):
    messages = []
    for parent, child, translation, quaternion in transforms:
        if (parent, child) in _URDF_EDGES:
            continue
        message = TransformStamped()
        message.header.stamp = stamp
        message.header.frame_id = parent
        message.child_frame_id = child
        message.transform.translation.x = float(translation[0])
        message.transform.translation.y = float(translation[1])
        message.transform.translation.z = float(translation[2])
        message.transform.rotation.x = float(quaternion[0])
        message.transform.rotation.y = float(quaternion[1])
        message.transform.rotation.z = float(quaternion[2])
        message.transform.rotation.w = float(quaternion[3])
        messages.append(message)
    broadcaster.sendTransform(messages)


def _wheel_model_axis(wheel_prim):
    """Unit Z of the wheel mesh, expressed in the wheel prim frame.

    The link prim itself is only translated, so its Z is vertical. The mesh
    orient on visuals/visual_0 is the axle.
    """
    visual = wheel_prim.GetChild("visuals")
    if visual.IsValid():
        visual = visual.GetChild("visual_0")
    if not visual.IsValid():
        return None
    for op in UsdGeom.Xformable(visual).GetOrderedXformOps():
        if op.GetOpType() != UsdGeom.XformOp.TypeOrient:
            continue
        quat = op.Get()
        imag = quat.GetImaginary()
        rotation = Gf.Rotation(
            Gf.Quatd(float(quat.GetReal()), float(imag[0]), float(imag[1]), float(imag[2]))
        )
        axis = rotation.TransformDir(Gf.Vec3d(0.0, 0.0, 1.0))
        length = axis.GetLength()
        if length < 1.0e-8:
            return None
        return axis / length
    return None


def _wheel_spin_ops(robot_prim):
    """Spin each wheel about its mesh Z. The USD file itself stays unchanged."""
    root = str(robot_prim.GetPath())
    stage = robot_prim.GetStage()
    found = {}
    for prim in Usd.PrimRange(robot_prim):
        name = prim.GetName()
        if name in WHEEL_PRIMS and name not in found:
            found[name] = prim
    spins = []
    missing = []
    for name in WHEEL_PRIMS:
        prim = found.get(name)
        direct = stage.GetPrimAtPath(f"{root}/{name}")
        if direct.IsValid():
            prim = direct
        if prim is None or not prim.IsValid():
            missing.append(name)
            spins.append(None)
            continue
        axis = _wheel_model_axis(prim)
        if axis is None:
            print(f"No wheel mesh axis on {prim.GetPath()}", flush=True)
            spins.append(None)
            continue
        try:
            op = UsdGeom.Xformable(prim).AddOrientOp(
                UsdGeom.XformOp.PrecisionDouble, "lekiwiSpin"
            )
        except Exception as exc:
            print(f"Cannot spin {prim.GetPath()}: {exc}", flush=True)
            spins.append(None)
            continue
        spins.append((op, axis))
    if missing:
        print(
            "Wheel prims missing, RViz still uses /joint_states: " + ", ".join(missing),
            flush=True,
        )
    return spins


def _spin_wheels(spins, angles):
    for spin, angle in zip(spins, angles):
        if spin is None:
            continue
        op, axis = spin
        # URDF axis is the mesh -Z. Positive joint angle rotates about that axis.
        half = -0.5 * float(angle)
        sine = math.sin(half)
        op.Set(Gf.Quatd(
            math.cos(half),
            float(axis[0]) * sine,
            float(axis[1]) * sine,
            float(axis[2]) * sine,
        ))


def _publish_motion(joint_pub, odom_pub, stamp, base):
    joint = JointState()
    joint.header.stamp = stamp
    joint.header.frame_id = "base_footprint"
    joint.name = list(WHEEL_JOINTS)
    joint.position = [float(angle) for angle in base.wheel_angle]
    joint.velocity = [float(speed) for speed in base.wheel_radps]
    joint_pub.publish(joint)

    odom = Odometry()
    odom.header.stamp = stamp
    odom.header.frame_id = "odom"
    odom.child_frame_id = "base_footprint"
    odom.pose.pose.position.x = base.x
    odom.pose.pose.position.y = base.y
    _, _, qz, qw = _yaw_quaternion(base.yaw)
    odom.pose.pose.orientation.z = qz
    odom.pose.pose.orientation.w = qw
    odom.pose.covariance = list(_ODOM_COVARIANCE)
    odom.twist.twist.linear.x = base.vx
    odom.twist.twist.linear.y = base.vy
    odom.twist.twist.angular.z = base.wz
    odom.twist.covariance = list(_ODOM_COVARIANCE)
    odom_pub.publish(odom)


def _publish_frame(publishers, stamp, color_sensor, left_sensor, right_sensor):
    color_data, _ = color_sensor.get_data("rgb")
    depth_data, _ = color_sensor.get_data("distance_to_image_plane")
    left_data, _ = left_sensor.get_data("rgb")
    right_data, _ = right_sensor.get_data("rgb")
    if color_data is None or depth_data is None or left_data is None or right_data is None:
        return False
    color = _rgb(color_data)
    left = _rgb(left_data)
    right = _rgb(right_data)
    if color is None or left is None or right is None:
        return False
    if color.shape[0] != HEIGHT or color.shape[1] != WIDTH:
        return False

    images = {
        "/camera/color/image_raw": _image("camera_color_optical_frame", stamp, "rgb8", color),
        "/camera/depth/image_raw": _image("camera_color_optical_frame", stamp, "16UC1", _depth_mm(depth_data)),
        "/camera/left_ir/image_raw": _image("camera_left_ir_optical_frame", stamp, "mono8", _mono(left)),
        "/camera/right_ir/image_raw": _image("camera_right_ir_optical_frame", stamp, "mono8", _mono(right)),
    }
    infos = _infos(stamp)
    for topic, message in images.items():
        publishers[topic].publish(message)
    for topic, message in infos.items():
        publishers[topic].publish(message)
    publishers["/camera/left_ir/metadata"].publish(
        _metadata(stamp, "camera_left_ir_optical_frame", 1)
    )
    publishers["/camera/depth/metadata"].publish(
        _metadata(stamp, "camera_color_optical_frame", 0)
    )
    return True


def main():
    _quiet_logs()
    scene = _build_scene()
    rclpy.init()
    node = rclpy.create_node("lekiwi_isaac")
    qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.RELIABLE)
    imu_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=200, reliability=ReliabilityPolicy.RELIABLE)
    clock_qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )
    publishers = {}
    for image_topic, info_topic, _, _ in STREAMS:
        publishers[image_topic] = node.create_publisher(Image, image_topic, qos)
        publishers[info_topic] = node.create_publisher(CameraInfo, info_topic, qos)
    for topic in ("/camera/gyro/sample", "/camera/accel/sample", "/camera/imu"):
        publishers[topic] = node.create_publisher(Imu, topic, imu_qos)
    publishers["/scan"] = node.create_publisher(LaserScan, "/scan", qos)
    publishers["/camera/left_ir/metadata"] = node.create_publisher(Metadata, "/camera/left_ir/metadata", qos)
    publishers["/camera/depth/metadata"] = node.create_publisher(Metadata, "/camera/depth/metadata", qos)
    joint_pub = node.create_publisher(JointState, "/joint_states", qos)
    odom_pub = node.create_publisher(Odometry, "/odom_raw", qos)
    clock_pub = node.create_publisher(Clock, "/clock", clock_qos)
    base = OmniBase(scene["foot_translate"], scene["foot_orient"], scene["sweep"])
    node.create_subscription(Twist, "/cmd_vel", base.on_cmd, qos)
    wheel_spins = _wheel_spin_ops(scene["robot"])
    camera_broadcaster = StaticTransformBroadcaster(node)
    _publish_camera_frames(camera_broadcaster, _time_msg(0.0), scene["camera_transforms"])

    print("Publishing LeKiwi sensor topics:", flush=True)
    for image_topic, info_topic, frame_id, encoding in STREAMS:
        print(f"  {image_topic} ({encoding}, {frame_id})", flush=True)
        print(f"  {info_topic}", flush=True)
    print(
        f"  /camera/gyro/sample, /camera/accel/sample, /camera/imu ({scene['physics_hz']:g} Hz)",
        flush=True,
    )
    print("  /clock", flush=True)
    print("  /scan (base_laser, 450 beams, stamp at first ray)", flush=True)
    print("  /camera/left_ir/metadata (hdr_sequence_index 1), /camera/depth/metadata (0)", flush=True)
    print("  /joint_states (base_left_wheel, base_back_wheel, base_right_wheel)", flush=True)
    print("  /odom_raw (odom -> base_footprint, no TF)", flush=True)
    print("Subscribing: /cmd_vel", flush=True)
    print(
        "TF: camera_link children on /tf_static. "
        "base_link, base_footprint, base_laser, camera_link, and wheels from robot_state_publisher.",
        flush=True,
    )
    print(
        "RViz: ros2 run rviz2 rviz2 -d "
        "lekiwi_nav_ws/src/slam/robot_slam_bringup/rviz2/vslam.rviz",
        flush=True,
    )

    app_utils.play()
    simulation_app.update()
    body = RigidPrim(str(scene["articulation"].GetPath()))
    if not body.is_physics_tensor_entity_valid():
        simulation_app.update()
    imu = IMUSensor(scene["imu_path"])
    published = 0
    scans = 0
    announced = False
    next_publish = 0.0
    next_pose = 0.0
    log_pose = os.environ.get("LEKIWI_LOG_POSE") == "1"
    period = 1.0 / FPS
    physics_dt = scene["physics_dt"]
    sim_time = 0.0
    scan_error = False
    imu_invalid = False
    try:
        while simulation_app.is_running() and (not args.test or published < 20):
            rclpy.spin_once(node, timeout_sec=0.0)
            now = time.monotonic()
            base.step(now, physics_dt)
            body.set_velocities(
                np.array([[base.world_vx, base.world_vy, 0.0]], dtype=np.float32),
                np.array([[0.0, 0.0, base.world_wz]], dtype=np.float32),
            )
            simulation_app.update()
            sim_time += physics_dt
            stamp = _time_msg(sim_time)
            clock = Clock()
            clock.clock = stamp
            clock_pub.publish(clock)
            sample = _read_imu(imu)
            if sample is None:
                if not imu_invalid:
                    print("IMU reading is not valid yet.", flush=True)
                    imu_invalid = True
            else:
                imu_invalid = False
                _publish_imu(publishers, stamp, sample[0], sample[1])
            _follow_camera(
                (ROBOT_POSITION[0] + base.x, ROBOT_POSITION[1] + base.y, ROBOT_POSITION[2]),
                base.yaw,
            )
            if log_pose and now >= next_pose:
                print(f"POSE x={base.x:.3f} y={base.y:.3f} yaw={base.yaw:.3f}", flush=True)
                next_pose = now + 1.0
            _spin_wheels(wheel_spins, base.wheel_angle)
            _publish_motion(joint_pub, odom_pub, stamp, base)
            try:
                if _publish_scan(publishers["/scan"], stamp, scene["lidar"]):
                    scans += 1
            except Exception as exc:
                if not scan_error:
                    print(f"Lidar read failed: {exc}", flush=True)
                    scan_error = True
            if now < next_publish:
                continue
            if _publish_frame(publishers, stamp, scene["color"], scene["left"], scene["right"]):
                next_publish = now + period
                published += 1
                if not announced:
                    print(f"PUBLISHING frames={published}", flush=True)
                    announced = True
    finally:
        if announced:
            print(f"Published {published} frame sets and {scans} scans.", flush=True)
        node.destroy_node()
        rclpy.shutdown()
        if args.test:
            os._exit(0 if published > 0 else 1)
        simulation_app.close()


if __name__ == "__main__":
    main()
