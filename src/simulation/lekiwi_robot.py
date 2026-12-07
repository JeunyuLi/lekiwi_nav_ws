"""LeKiwi nav asset shared by Isaac Sim scripts.

assets/robots/lekiwi_nav.usd is the whole robot: URDF geometry, wheel drives,
and the camera, IMU, and lidar prims. /tf_static is read back from those prims.
The CAD base_laser and camera_link meshes stay where the URDF put them.
"""

import math
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom

import isaacsim.core.experimental.utils.stage as stage_utils
import isaacsim.core.experimental.utils.transform as transform_utils
from isaacsim.sensors.experimental.rtx import Lidar, RtxCamera

ROBOT_USD = Path(__file__).resolve().parent / "assets" / "robots" / "usd" / "lekiwi_nav.usd"
# USD revolute prims. ROS /joint_states still uses the motor names.
WHEEL_DOF_NAMES = ("wheel_left_joint", "wheel_back_joint", "wheel_right_joint")
WHEEL_LINK_NAMES = ("wheel_left", "wheel_back", "wheel_right")
ROBOT_PRIM = "/World/lekiwi_nav"

WIDTH = 640
HEIGHT = 480
FPS = 30.0
SCAN_COUNT = 450
SCAN_HZ = 10.0
RANGE_MIN = 0.02
RANGE_MAX = 12.0

LASER_FROM_BASE = (0.08, 0.0, 0.16008)
IMU_FROM_DEPTH = (-0.016948, -0.000246, -0.000065)
CAMERA_FROM_BASE = (0.11370, 0.0, 0.11243)
COLOR_FROM_DEPTH = (0.001875, -0.013847, -0.000036)
COLOR_FROM_DEPTH_Q = (0.001001, -0.001091, -0.000443, 0.999999)
OPTICAL_Q = (-0.5, 0.5, -0.5, 0.5)
IDENTITY_Q = (0.0, 0.0, 0.0, 1.0)
RIGHT_BASELINE_Y = -18.87910546875 / 373.45098876953125

COLOR_K = (
    461.29290771484375,
    0.0,
    322.7225646972656,
    0.0,
    461.3477783203125,
    241.52566528320312,
    0.0,
    0.0,
    1.0,
)
COLOR_D = (
    0.006675636395812035,
    -0.048532020300626755,
    -0.0001342326431768015,
    -8.336392784258351e-05,
    0.03273707628250122,
    0.0,
    0.0,
    0.0,
)
IR_FX = 373.45098876953125
IR_CX = 318.5
IR_CY = 237.0
IR_K = (IR_FX, 0.0, IR_CX, 0.0, IR_FX, IR_CY, 0.0, 0.0, 1.0)

# Kept for the previous kinematic chassis. load_robot uses lekiwi:spawnZ from the USD.
WHEEL_GROUND_OFFSET = 0.03294
# Chassis box in the robot frame, from the imported collision meshes.
# Bottom stays above the floor so a horizontal sweep does not hit the ground.
CHASSIS_CENTER = (0.0, 0.0, 0.07)
CHASSIS_HALF = (0.13, 0.16, 0.035)
SWEEP_SKIN = 0.01
# Obstacles whose top is below this height are treated as ground the wheels can roll over.
STEP_HEIGHT = 0.03

STATIC_PAIRS = (
    ("base_footprint", "base_link"),
    ("base_link", "base_laser"),
    ("base_link", "camera_link"),
    ("camera_link", "camera_depth_frame"),
    ("camera_depth_frame", "camera_depth_optical_frame"),
    ("camera_depth_frame", "camera_left_ir_frame"),
    ("camera_left_ir_frame", "camera_left_ir_optical_frame"),
    ("camera_depth_frame", "camera_right_ir_frame"),
    ("camera_right_ir_frame", "camera_right_ir_optical_frame"),
    ("camera_depth_frame", "camera_color_frame"),
    ("camera_color_frame", "camera_color_optical_frame"),
    ("camera_depth_frame", "camera_gyro_frame"),
    ("camera_gyro_frame", "camera_gyro_optical_frame"),
    ("camera_depth_frame", "camera_accel_frame"),
    ("camera_accel_frame", "camera_accel_optical_frame"),
)


def _base_link(robot_path):
    return f"{robot_path}/base_link"


def frame_path(robot_path, frame):
    base = _base_link(robot_path)
    camera = f"{base}/sensor_rig/camera_link"
    if frame == "base_footprint":
        return f"{robot_path}/base_footprint"
    if frame == "base_link":
        return base
    if frame == "base_laser":
        return f"{base}/sensor_rig/base_laser"
    if frame == "camera_link":
        return camera
    nested = {
        "camera_depth_optical_frame": "camera_depth_frame/camera_depth_optical_frame",
        "camera_left_ir_frame": "camera_depth_frame/camera_left_ir_frame",
        "camera_left_ir_optical_frame": "camera_depth_frame/camera_left_ir_frame/camera_left_ir_optical_frame",
        "camera_right_ir_frame": "camera_depth_frame/camera_right_ir_frame",
        "camera_right_ir_optical_frame": "camera_depth_frame/camera_right_ir_frame/camera_right_ir_optical_frame",
        "camera_color_frame": "camera_depth_frame/camera_color_frame",
        "camera_color_optical_frame": "camera_depth_frame/camera_color_frame/camera_color_optical_frame",
        "camera_gyro_frame": "camera_depth_frame/camera_gyro_frame",
        "camera_gyro_optical_frame": "camera_depth_frame/camera_gyro_frame/camera_gyro_optical_frame",
        "camera_accel_frame": "camera_depth_frame/camera_accel_frame",
        "camera_accel_optical_frame": "camera_depth_frame/camera_accel_frame/camera_accel_optical_frame",
    }
    if frame == "camera_depth_frame":
        return f"{camera}/camera_depth_frame"
    return f"{camera}/{nested[frame]}"


def _define_xform(stage, path, translation, quaternion_xyzw=IDENTITY_Q):
    xform = UsdGeom.Xform.Define(stage, path)
    xform.AddTranslateOp().Set(Gf.Vec3d(*translation))
    x, y, z, w = quaternion_xyzw
    xform.AddOrientOp().Set(Gf.Quatf(w, x, y, z))
    return xform


def _look_quaternion():
    # USD cameras look down -Z. This matches the previous Isaac camera: +X forward, +Z up.
    quaternion = transform_utils.euler_angles_to_quaternion(np.array([90.0, 0.0, -90.0]), degrees=True)
    w, x, y, z = (float(value) for value in quaternion.numpy().reshape(-1))
    return (x, y, z, w)


def _pinhole_attributes(fx, fy, cx, cy, distortion):
    names = ("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6")
    attributes = {
        "omni:lensdistortion:opencvPinhole:fx": float(fx),
        "omni:lensdistortion:opencvPinhole:fy": float(fy),
        "omni:lensdistortion:opencvPinhole:cx": float(cx),
        "omni:lensdistortion:opencvPinhole:cy": float(cy),
        "omni:lensdistortion:opencvPinhole:imageSize": Gf.Vec2i(WIDTH, HEIGHT),
    }
    for name, value in zip(names, distortion):
        attributes[f"omni:lensdistortion:opencvPinhole:{name}"] = float(value)
    return attributes


def _make_camera(path, fx, fy, cx, cy, distortion):
    camera = RtxCamera(
        path,
        tick_rate=FPS,
        schemas=["OmniLensDistortionOpenCvPinholeAPI"],
        attributes=_pinhole_attributes(fx, fy, cx, cy, distortion),
        reset_xform_op_properties=False,
    )
    camera.prims[0].GetAttribute("omni:lensdistortion:model").Set("opencvPinhole")
    prim = UsdGeom.Camera(camera.prims[0])
    prim.CreateClippingRangeAttr(Gf.Vec2f(0.05, 20.0))
    prim.GetPrim().CreateAttribute("exposure:time", Sdf.ValueTypeNames.Float).Set(0.02)
    prim.GetPrim().CreateAttribute("exposure:responsivity", Sdf.ValueTypeNames.Float).Set(1.10267)
    prim.GetPrim().CreateAttribute("exposure:fStop", Sdf.ValueTypeNames.Float).Set(5.0)
    return camera


def _pose_from_matrix(matrix):
    translation = matrix.ExtractTranslation()
    quaternion = matrix.ExtractRotationQuat()
    imaginary = quaternion.GetImaginary()
    return (
        (float(translation[0]), float(translation[1]), float(translation[2])),
        (float(imaginary[0]), float(imaginary[1]), float(imaginary[2]), float(quaternion.GetReal())),
    )


def _relative_matrix(cache, parent, child):
    parent_world = cache.GetLocalToWorldTransform(parent)
    child_world = cache.GetLocalToWorldTransform(child)
    return child_world * parent_world.GetInverse()


def author_nav_sensors(stage, robot_prim):
    """Write the lidar, cameras, and IMU onto the URDF links.

    camera_link and base_laser stay at the URDF origins. Camera-to-camera
    extrinsics and intrinsics use the calibrated constants in this module.
    The stage must be the current Kit stage.
    """
    if stage_utils.get_current_stage() != stage:
        raise RuntimeError("author_nav_sensors requires the stage to be current.")
    robot_path = str(robot_prim.GetPath())
    laser = frame_path(robot_path, "base_laser")
    camera = frame_path(robot_path, "camera_link")
    if not stage.GetPrimAtPath(laser).IsValid() or not stage.GetPrimAtPath(camera).IsValid():
        raise RuntimeError("URDF links base_laser and camera_link are missing.")
    look = _look_quaternion()
    zeros = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    depth = frame_path(robot_path, "camera_depth_frame")
    _define_xform(stage, depth, (0.0, 0.0, 0.0))
    _define_xform(stage, frame_path(robot_path, "camera_depth_optical_frame"), (0.0, 0.0, 0.0), OPTICAL_Q)
    _define_xform(stage, frame_path(robot_path, "camera_left_ir_frame"), (0.0, 0.0, 0.0))
    _define_xform(stage, frame_path(robot_path, "camera_left_ir_optical_frame"), (0.0, 0.0, 0.0), OPTICAL_Q)
    _define_xform(stage, f"{frame_path(robot_path, 'camera_left_ir_frame')}/look", (0.0, 0.0, 0.0), look)
    _define_xform(stage, frame_path(robot_path, "camera_right_ir_frame"), (0.0, RIGHT_BASELINE_Y, 0.0))
    _define_xform(stage, frame_path(robot_path, "camera_right_ir_optical_frame"), (0.0, 0.0, 0.0), OPTICAL_Q)
    _define_xform(stage, f"{frame_path(robot_path, 'camera_right_ir_frame')}/look", (0.0, 0.0, 0.0), look)
    _define_xform(stage, frame_path(robot_path, "camera_color_frame"), COLOR_FROM_DEPTH, COLOR_FROM_DEPTH_Q)
    _define_xform(stage, frame_path(robot_path, "camera_color_optical_frame"), (0.0, 0.0, 0.0), OPTICAL_Q)
    _define_xform(stage, f"{frame_path(robot_path, 'camera_color_frame')}/look", (0.0, 0.0, 0.0), look)
    _define_xform(stage, frame_path(robot_path, "camera_gyro_frame"), IMU_FROM_DEPTH)
    _define_xform(stage, frame_path(robot_path, "camera_gyro_optical_frame"), (0.0, 0.0, 0.0), OPTICAL_Q)
    _define_xform(stage, frame_path(robot_path, "camera_accel_frame"), IMU_FROM_DEPTH)
    _define_xform(stage, frame_path(robot_path, "camera_accel_optical_frame"), (0.0, 0.0, 0.0), OPTICAL_Q)
    _make_camera(
        f"{frame_path(robot_path, 'camera_color_frame')}/look/camera",
        COLOR_K[0],
        COLOR_K[4],
        COLOR_K[2],
        COLOR_K[5],
        COLOR_D,
    )
    _make_camera(
        f"{frame_path(robot_path, 'camera_left_ir_frame')}/look/camera",
        IR_FX,
        IR_FX,
        IR_CX,
        IR_CY,
        zeros,
    )
    _make_camera(
        f"{frame_path(robot_path, 'camera_right_ir_frame')}/look/camera",
        IR_FX,
        IR_FX,
        IR_CX,
        IR_CY,
        zeros,
    )
    lidar = Lidar.create(
        path=f"{laser}/lidar",
        config="Example_Rotary_2D",
        tick_rate=SCAN_HZ,
        reset_xform_op_properties=False,
    )
    lidar_prim = lidar.prims[0]
    for name, value in (
        ("omni:sensor:Core:scanRateBaseHz", SCAN_HZ),
        ("omni:sensor:Core:nearRangeM", RANGE_MIN),
        ("omni:sensor:Core:farRangeM", RANGE_MAX),
        ("omni:sensor:Core:patternFiringRateHz", int(SCAN_HZ * SCAN_COUNT)),
    ):
        attribute = lidar_prim.GetAttribute(name)
        if attribute.IsValid():
            attribute.Set(value)
        else:
            print(f"Lidar has no {name}; keeping the Example_Rotary_2D default.", flush=True)
    from isaacsim.sensors.experimental.physics import IMU

    IMU.create(
        f"{frame_path(robot_path, 'camera_gyro_optical_frame')}/imu_sensor",
        translations=[[0.0, 0.0, 0.0]],
        orientations=[[1.0, 0.0, 0.0, 0.0]],
    )


def static_transforms(robot_prim):
    """Parent to child poses for /tf_static, taken from the sensor prims."""
    stage = robot_prim.GetStage()
    robot_path = str(robot_prim.GetPath())
    cache = UsdGeom.XformCache()
    transforms = []
    for parent, child in STATIC_PAIRS:
        parent_prim = stage.GetPrimAtPath(frame_path(robot_path, parent))
        child_prim = stage.GetPrimAtPath(frame_path(robot_path, child))
        if not parent_prim.IsValid() or not child_prim.IsValid():
            raise RuntimeError(f"Missing sensor frame {parent} -> {child}")
        translation, quaternion = _pose_from_matrix(_relative_matrix(cache, parent_prim, child_prim))
        transforms.append((parent, child, translation, quaternion))
    return transforms


def lever_arm(robot_prim):
    """Camera and IMU offsets in the base_link frame, read from the sensor prims."""
    stage = robot_prim.GetStage()
    robot_path = str(robot_prim.GetPath())
    cache = UsdGeom.XformCache()
    camera = _pose_from_matrix(
        _relative_matrix(
            cache,
            stage.GetPrimAtPath(frame_path(robot_path, "base_link")),
            stage.GetPrimAtPath(frame_path(robot_path, "camera_link")),
        )
    )[0]
    imu = _pose_from_matrix(
        _relative_matrix(
            cache,
            stage.GetPrimAtPath(frame_path(robot_path, "camera_depth_frame")),
            stage.GetPrimAtPath(frame_path(robot_path, "camera_gyro_frame")),
        )
    )[0]
    return (camera[0] + imu[0], camera[1] + imu[1])


def _sensor_handles(robot_path):
    depth = frame_path(robot_path, "camera_depth_frame")
    color = RtxCamera(f"{depth}/camera_color_frame/look/camera", tick_rate=None, reset_xform_op_properties=False)
    left = RtxCamera(f"{depth}/camera_left_ir_frame/look/camera", tick_rate=None, reset_xform_op_properties=False)
    right = RtxCamera(f"{depth}/camera_right_ir_frame/look/camera", tick_rate=None, reset_xform_op_properties=False)
    lidar = Lidar(
        f"{frame_path(robot_path, 'base_laser')}/lidar",
        accumulate_outputs=None,
        tick_rate=None,
        reset_xform_op_properties=False,
    )
    return color, left, right, lidar


def load_robot(position):
    """Reference lekiwi_nav.usd and return the root pose plus the RTX sensors."""
    if not ROBOT_USD.is_file():
        raise RuntimeError(f"Missing robot USD: {ROBOT_USD}")
    robot = stage_utils.add_reference_to_stage(usd_path=str(ROBOT_USD), path=ROBOT_PRIM)
    stage = stage_utils.get_current_stage()
    spawn = robot.GetAttribute("lekiwi:spawnZ").Get()
    z = float(spawn) if spawn is not None else float(position[2])
    xform = UsdGeom.Xformable(robot)
    translate = xform.AddTranslateOp()
    orient = xform.AddOrientOp()
    translate.Set(Gf.Vec3d(float(position[0]), float(position[1]), z))
    orient.Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    robot_path = str(robot.GetPath())
    articulation = stage.GetPrimAtPath(frame_path(robot_path, "base_footprint"))
    if not articulation.IsValid():
        raise RuntimeError(f"Missing articulation root at {frame_path(robot_path, 'base_footprint')}")
    color, left, right, lidar = _sensor_handles(robot_path)
    return {
        "robot": robot,
        "articulation": articulation,
        "translate": translate,
        "orient": orient,
        "color": color,
        "left": left,
        "right": right,
        "lidar": lidar,
        "transforms": static_transforms(robot),
        "lever_arm": lever_arm(robot),
        "imu_path": f"{frame_path(robot_path, 'camera_gyro_optical_frame')}/imu_sensor",
    }


def _yaw_quaternion_xyzw(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class ChassisSweep:
    """Stop a horizontal step at the first solid collider and slide along it."""

    def __init__(self, robot_path, origin):
        self.robot_path = robot_path
        self.origin = origin
        self._query = None
        self._warned = False
        self._bounds = None
        self._tops = {}

    def _interface(self):
        if self._query is None:
            import omni.physx

            self._query = omni.physx.get_physx_scene_query_interface()
        return self._query

    def _box_pose(self, x, y, yaw):
        import carb

        cosine = math.cos(yaw)
        sine = math.sin(yaw)
        center_x = self.origin[0] + x + cosine * CHASSIS_CENTER[0] - sine * CHASSIS_CENTER[1]
        center_y = self.origin[1] + y + sine * CHASSIS_CENTER[0] + cosine * CHASSIS_CENTER[1]
        center_z = self.origin[2] + CHASSIS_CENTER[2]
        qx, qy, qz, qw = _yaw_quaternion_xyzw(yaw)
        return (
            carb.Float3(CHASSIS_HALF[0], CHASSIS_HALF[1], CHASSIS_HALF[2]),
            carb.Float3(center_x, center_y, center_z),
            carb.Float4(qx, qy, qz, qw),
        )

    def _obstacle_top(self, path):
        cached = self._tops.get(path)
        if cached is not None:
            return cached
        top = 1.0e6
        try:
            stage = stage_utils.get_current_stage()
            prim = stage.GetPrimAtPath(path)
            if prim.IsValid():
                if self._bounds is None:
                    self._bounds = UsdGeom.BBoxCache(
                        Usd.TimeCode.Default(),
                        [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy],
                    )
                aligned = self._bounds.ComputeWorldBound(prim).ComputeAlignedBox()
                if not aligned.IsEmpty():
                    top = float(aligned.GetMax()[2])
        except Exception:
            top = 1.0e6
        self._tops[path] = top
        return top

    def _closest(self, x, y, yaw, direction_x, direction_y, distance):
        import carb

        half, center, rotation = self._box_pose(x, y, yaw)
        hits = []

        def report(hit):
            collision = hit.collision
            if not collision or collision.startswith(self.robot_path):
                return True
            normal = hit.normal
            if abs(float(normal[2])) > 0.9:
                return True
            if self._obstacle_top(collision) < STEP_HEIGHT:
                return True
            hits.append((float(hit.distance), (float(normal[0]), float(normal[1]), float(normal[2]))))
            return True

        self._interface().sweep_box_all(
            half,
            center,
            rotation,
            carb.Float3(direction_x, direction_y, 0.0),
            float(distance),
            report,
            False,
        )
        if not hits:
            return None
        return min(hits, key=lambda item: item[0])

    def clamp(self, x, y, yaw, dx, dy):
        travel = math.hypot(dx, dy)
        if travel < 1.0e-8:
            return dx, dy
        try:
            hit = self._closest(x, y, yaw, dx / travel, dy / travel, travel)
        except Exception as exc:
            if not self._warned:
                print(f"Chassis sweep unavailable: {exc}", flush=True)
                self._warned = True
            return dx, dy
        if hit is None:
            return dx, dy
        distance, normal = hit
        allowed = max(0.0, distance - SWEEP_SKIN)
        if allowed >= travel - 1.0e-6:
            return dx, dy
        moved_x = dx / travel * allowed
        moved_y = dy / travel * allowed
        remain_x = dx - moved_x
        remain_y = dy - moved_y
        normal_xy = math.hypot(normal[0], normal[1])
        if normal_xy < 0.2:
            return moved_x, moved_y
        nx = normal[0] / normal_xy
        ny = normal[1] / normal_xy
        dot = remain_x * nx + remain_y * ny
        slide_x = remain_x - dot * nx
        slide_y = remain_y - dot * ny
        slide = math.hypot(slide_x, slide_y)
        if slide < 1.0e-8:
            return moved_x, moved_y
        try:
            slide_hit = self._closest(
                x + moved_x,
                y + moved_y,
                yaw,
                slide_x / slide,
                slide_y / slide,
                slide,
            )
        except Exception:
            return moved_x, moved_y
        if slide_hit is None:
            return moved_x + slide_x, moved_y + slide_y
        slide_distance, _slide_normal = slide_hit
        scale = min(1.0, max(0.0, slide_distance - SWEEP_SKIN) / slide)
        return moved_x + slide_x * scale, moved_y + slide_y * scale
