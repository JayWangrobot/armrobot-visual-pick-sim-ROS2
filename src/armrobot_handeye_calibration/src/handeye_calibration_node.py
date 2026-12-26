#!/usr/bin/python3
"""离线求解 UR5 腕部相机的 eye-in-hand 外参。

全文件使用 T_A_B 表示从 B 坐标系到 A 坐标系的变换，即 p_A = T_A_B @ p_B。
相机坐标系采用 OpenCV 与 ROS 光学帧的约定，X 向右、Y 向下、Z 向前。
机械臂关节角使用弧度，三维坐标和平移均使用米。
"""

import json
from pathlib import Path
from xml.etree import ElementTree

import cv2
import numpy as np
import rclpy
import xacro
from ament_index_python.packages import get_package_share_path
from rclpy.node import Node


BASE_FRAME = "base_link"
FLANGE_FRAME = "flange"
CAMERA_FRAME = "wrist_depth_camera_optical_frame"
JOINT_NAMES = (
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
)

# 标定世界使用 8×6 个黑白方格，因此检测器查找 7 列、5 行内角点。
# 三维点按行排列，原点放在棋盘图案中心；XY 与 SDF 标定板的 XY 对齐。
BOARD_SIZE = (7, 5)
SQUARE_SIZE = 0.025

# 从同一仿真相机的 RGB /wrist_depth_camera/camera/camera_info 读取。
# 这些图像由 640×480 的原始流保存。内参与分辨率绑定，改变相机后须更新。
IMAGE_SIZE = (640, 480)
CAMERA_MATRIX = np.array([
    [554.254691191187, 0.0, 320.5],
    [0.0, 554.254691191187, 240.5],
    [0.0, 0.0, 1.0],
])
DISTORTION = np.zeros(5)


def transform(rotation, translation):
    """把 3×3 旋转与三维平移拼成 4×4 齐次矩阵。"""
    result = np.eye(4)
    result[:3, :3] = rotation
    result[:3, 3] = np.asarray(translation).reshape(3)
    return result


def inverse(matrix):
    """刚体变换的逆，交换源坐标系与目标坐标系。"""
    rotation = matrix[:3, :3].T
    return transform(rotation, -rotation @ matrix[:3, 3])


def rotation_angle(rotation):
    """求两个坐标系之间的最小旋转角，用于比较旋转和评估残差。"""
    return float(np.arccos(np.clip((np.trace(rotation) - 1) / 2, -1, 1)))


def joint_chain(model, start, end):
    """从 URDF 按子 link 向上寻找父关节，再反转为基座到末端的顺序。"""
    by_child = {joint.find("child").get("link"): joint for joint in model.findall("joint")}
    chain = []
    while end != start:
        joint = by_child[end]
        origin = joint.find("origin")
        xyz = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
        roll, pitch, yaw = np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")
        # URDF 的固定原点旋转为 Rz(yaw) @ Ry(pitch) @ Rx(roll)。
        rx = cv2.Rodrigues(np.array([roll, 0.0, 0.0]))[0]
        ry = cv2.Rodrigues(np.array([0.0, pitch, 0.0]))[0]
        rz = cv2.Rodrigues(np.array([0.0, 0.0, yaw]))[0]
        axis = joint.find("axis")
        chain.append((joint.get("name"), transform(rz @ ry @ rx, xyz),
                      np.fromstring(axis.get("xyz"), sep=" ") if axis is not None else None))
        end = joint.find("parent").get("link")
    return chain[::-1]


def forward_kinematics(chain, joint_angles):
    """依次乘各关节的固定 origin 和绕局部轴的旋转，得到末端位姿。"""
    result = np.eye(4)
    for name, origin, axis in chain:
        result = result @ origin
        if axis is not None:
            rotation = cv2.Rodrigues(axis * joint_angles[name])[0]
            result = result @ transform(rotation, np.zeros(3))
    return result


def estimate_board(image_path, object_points, expected_rotation):
    """检测亚像素内角点，用 PnP 计算 T_camera_board 并检查重投影误差。"""
    gray = cv2.imread(str(image_path), cv2.IMREAD_GRAYSCALE)
    if gray is None:
        raise ValueError("无法读取图像")
    if gray.shape[::-1] != IMAGE_SIZE:
        raise ValueError(f"图像尺寸 {gray.shape[::-1]} 与相机内参不匹配")

    found, corners = cv2.findChessboardCornersSB(
        gray, BOARD_SIZE, cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
    )
    if not found:
        raise ValueError("未检测到完整的 7×5 内角点")

    success, rvec, tvec = cv2.solvePnP(
        object_points, corners, CAMERA_MATRIX, DISTORTION, flags=cv2.SOLVEPNP_ITERATIVE
    )
    if not success:
        raise ValueError("PnP 求解失败")
    rotation = cv2.Rodrigues(rvec)[0]
    if np.any((object_points @ rotation.T + tvec.ravel())[:, 2] <= 0):
        raise ValueError("PnP 计算的角点落在相机后方")

    # 检测器的编号方向随视角变化，可能反向遍历行、列，或同时反向。
    # 平面点经过这些重新编号后，重投影误差相同。使用仿真板面朝向和
    # URDF 相机安装旋转选择编号，使各帧采用同一物理坐标系。
    # 原点位于棋盘中心；对 X/Y 取反时也调整 Z，保持右手坐标系。
    # 模型先验只用于选择编号，PnP 的平移和连续旋转仍来自图像。
    signs = ((1, 1), (-1, 1), (1, -1), (-1, -1))
    candidates = [rotation @ np.diag([x, y, x * y]) for x, y in signs]
    index = min(range(len(signs)), key=lambda i: rotation_angle(expected_rotation.T @ candidates[i]))
    x, y = signs[index]
    corners = corners.reshape(BOARD_SIZE[1], BOARD_SIZE[0], 2)[::y, ::x].reshape(-1, 1, 2)
    rotation = candidates[index]
    rvec = cv2.Rodrigues(rotation)[0]

    projected = cv2.projectPoints(object_points, rvec, tvec, CAMERA_MATRIX, DISTORTION)[0]
    error = float(np.sqrt(np.mean(np.sum((projected - corners) ** 2, axis=2))))
    if error > 2.0:
        raise ValueError(f"角点重投影 RMS 过大（{error:.3f} px）")
    return transform(rotation, tvec), corners.reshape(-1, 2), error


def solve_handeye(samples):
    """用 Park 方法解 AX=XB，返回相机光学帧到法兰的固定变换。"""
    arm = np.array([sample["T_base_link_flange"] for sample in samples])
    board = np.array([sample["T_camera_board"] for sample in samples])

    # 旋转至少需要两条不同的轴。检查相对于第一帧的旋转向量，
    # 避免只做平移或只绕一条轴转动时输出不可观测的解。
    relative = [cv2.Rodrigues(arm[0, :3, :3].T @ pose[:3, :3])[0].ravel()
                for pose in arm[1:]]
    if np.linalg.svd(relative, compute_uv=False)[1] < 0.02:
        raise ValueError("采样姿态的旋转变化不足，请增加绕不同轴倾斜的位姿")

    # OpenCV 参数依次是 gripper→base 和 target→camera。
    # 每帧 T_base_flange @ X @ T_camera_board 应得到同一个 T_base_board。
    rotation, translation = cv2.calibrateHandEye(
        list(arm[:, :3, :3]), list(arm[:, :3, 3]),
        list(board[:, :3, :3]), list(board[:, :3, 3]),
        method=cv2.CALIB_HAND_EYE_PARK,
    )
    result = transform(rotation, translation)
    if not np.all(np.isfinite(result)) or not np.isclose(np.linalg.det(rotation), 1.0):
        raise ValueError("手眼求解未得到有效的刚体变换")
    return result


def board_consistency(samples, flange_camera):
    """回算静止棋盘在基座下的位姿，计算相对各帧共识位姿的误差。"""
    poses = np.array([
        sample["T_base_link_flange"] @ flange_camera @ sample["T_camera_board"]
        for sample in samples
    ])
    center = np.median(poses[:, :3, 3], axis=0)
    distances = np.linalg.norm(poses[:, :3, 3] - center, axis=1)
    # 取与其他旋转的中位距离最小的一帧作为参考旋转，以降低离群帧影响。
    angles = np.array([
        [rotation_angle(a[:3, :3].T @ b[:3, :3]) for b in poses] for a in poses
    ])
    degrees = np.rad2deg(angles[np.argmin(np.median(angles, axis=1))])
    return poses, distances, degrees


class HandeyeCalibrationNode(Node):
    """启动后处理磁盘上的样本，写完结果即退出。"""

    def __init__(self):
        super().__init__("handeye_calibration")
        # 默认从工作区根目录运行。ROS 参数可传入另一个绝对数据路径。
        self.declare_parameter("data_dir", "src/armrobot_debug_ui/data")

    def run(self):
        data_dir = Path(self.get_parameter("data_dir").value).expanduser().resolve()
        joint_files = sorted((data_dir / "Joint_angle").glob("*.txt"))
        if not joint_files:
            raise ValueError(f"没有找到关节角 TXT：{data_dir / 'Joint_angle'}")

        # 展开与仿真启动相同的 UR5 描述，直接读取 URDF 的固定变换和关节轴。
        # 相机安装变换用于棋盘角点编号，以及求解后和仿真真值比对。
        model_path = get_package_share_path("armrobot_description") / "urdf/ur5_robotiq.urdf.xacro"
        model = ElementTree.fromstring(xacro.process_file(
            str(model_path), mappings={"ur_type": "ur5", "sim_gazebo": "true"}
        ).toxml())
        arm_chain = joint_chain(model, BASE_FRAME, FLANGE_FRAME)
        nominal_mount = forward_kinematics(joint_chain(model, FLANGE_FRAME, CAMERA_FRAME), {})

        # 仿真世界中标定板的 XY 轴和默认基座 XY 轴平行。
        # 使用中心对称的点集，第一行从板的负 Y 一侧开始。
        grid = np.mgrid[:BOARD_SIZE[0], :BOARD_SIZE[1]].T.reshape(-1, 2)
        object_points = np.zeros((len(grid), 3), dtype=np.float64)
        object_points[:, :2] = (grid - (np.array(BOARD_SIZE) - 1) / 2) * SQUARE_SIZE

        samples, rejected = [], []
        for path in joint_files:
            sample = {"joint_file": path.name}
            try:
                # 用 TXT 中的 image_file 字段配对，不能仅按文件列表的位置对应。
                fields = dict(line.split(": ", 1) for line in path.read_text().splitlines() if ": " in line)
                image_file = fields["image_file"]
                sample["image_file"] = image_file
                angles = {name: float(fields[name]) for name in JOINT_NAMES}
                if not np.all(np.isfinite(list(angles.values()))):
                    raise ValueError("关节角包含非有限数")
                base_flange = forward_kinematics(arm_chain, angles)
                sample["T_base_link_flange"] = base_flange
                camera_board, corners, error = estimate_board(
                    data_dir / "image" / image_file, object_points,
                    (base_flange @ nominal_mount)[:3, :3].T,
                )
                samples.append({
                    **sample, "T_camera_board": camera_board,
                    "corners_px": corners, "reprojection_rms_px": error,
                })
            except (KeyError, OSError, ValueError, cv2.error) as error:
                # 角点检测失败时仍保留该位置已算出的法兰位姿。
                rejected.append({**sample, "reason": str(error)})
                self.get_logger().warning(f"跳过 {path.name}：{error}")
        if len(samples) < 4:
            raise ValueError(f"只有 {len(samples)} 组有效样本，至少需要 4 组")

        # 从所有通过 PnP 检查的帧求初值，再用固定棋盘的闭环一致性找离群值。
        # 单帧的图像重投影很准时，图像和关节角采集时刻仍可能不同。
        flange_camera = solve_handeye(samples)
        _, distances, degrees = board_consistency(samples, flange_camera)
        limits = []
        for residuals, floor in ((distances, 0.005), (degrees, 1.0)):
            median = np.median(residuals)
            mad = np.median(np.abs(residuals - median))
            limits.append(median + max(floor, 4.0 * 1.4826 * mad))
        inliers = (distances <= limits[0]) & (degrees <= limits[1])
        # 保留每帧的检测和位姿数据，便于追查离群原因。
        for sample, used in zip(samples, inliers):
            sample["used_for_handeye"] = bool(used)
        if not np.all(inliers):
            selected = [sample for sample in samples if sample["used_for_handeye"]]
            if len(selected) < 4:
                raise ValueError("剔除位姿不一致的样本后，有效样本不足")
            flange_camera = solve_handeye(selected)
        else:
            selected = samples

        poses, distances, degrees = board_consistency(selected, flange_camera)
        for sample, pose, distance, angle in zip(selected, poses, distances, degrees):
            sample["T_base_link_board"] = pose
            sample["board_position_error_m"] = float(distance)
            sample["board_orientation_error_deg"] = float(angle)
        difference = inverse(nominal_mount) @ flange_camera
        report = {
            "convention": "T_A_B maps a point from B to A; translations in metres",
            "camera_frame": CAMERA_FRAME, "method": "Park",
            "image_size": IMAGE_SIZE, "camera_matrix": CAMERA_MATRIX,
            "distortion": DISTORTION, "board_inner_corners": BOARD_SIZE,
            "square_size_m": SQUARE_SIZE,
            "T_flange_camera": flange_camera,
            "T_camera_flange": inverse(flange_camera),
            "T_flange_camera_urdf": nominal_mount,
            "urdf_translation_error_m": float(np.linalg.norm(difference[:3, 3])),
            "urdf_rotation_error_deg": float(np.rad2deg(rotation_angle(difference[:3, :3]))),
            "board_position_rms_m": float(np.sqrt(np.mean(distances ** 2))),
            "board_orientation_rms_deg": float(np.sqrt(np.mean(degrees ** 2))),
            "used_samples": len(selected),
            "samples": samples, "rejected": rejected,
        }
        output = data_dir / "handeye_calibration_result.json"
        pending = output.with_suffix(".json.tmp")
        pending.write_text(json.dumps(report, ensure_ascii=False, indent=2,
                                      default=lambda array: array.tolist()), encoding="utf-8")
        pending.replace(output)
        self.get_logger().info(
            f"使用 {len(selected)}/{len(joint_files)} 组样本。固定棋盘闭环 RMS "
            f"{report['board_position_rms_m'] * 1000:.2f} mm、"
            f"{report['board_orientation_rms_deg']:.3f}°。结果：{output}"
        )


def main():
    rclpy.init()
    node = HandeyeCalibrationNode()
    try:
        node.run()
        return 0
    except (ValueError, KeyError, OSError, cv2.error, xacro.XacroException) as error:
        node.get_logger().error(f"手眼标定失败：{error}")
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
