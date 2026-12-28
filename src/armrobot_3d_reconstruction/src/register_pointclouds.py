#!/usr/bin/env python3
"""通过 UR5 正运动学和手眼外参把腕部点云配准到 base_link。"""

import argparse
import json
from pathlib import Path
from xml.etree import ElementTree

import numpy as np
import xacro
from scipy.spatial.transform import Rotation

PACKAGE = Path(__file__).resolve().parents[1]
SOURCE = PACKAGE.parent
BASE_FRAME = "base_link"
CAMERA_FRAME = "wrist_depth_camera_optical_frame"
PLY_FIELDS = {
    "float": "<f4", "float32": "<f4", "double": "<f8", "uchar": "u1", "uint8": "u1"
}
COLOR_FIELDS = ("red", "green", "blue")


def read_ply(path):
    """读取采集工具的二进制 PLY，保留 XYZ 和可选 RGB。"""
    with path.open("rb") as stream:
        if stream.readline().strip() != b"ply":
            raise ValueError(f"{path.name} 不是 PLY")
        if stream.readline().split() != [b"format", b"binary_little_endian", b"1.0"]:
            raise ValueError(f"{path.name} 需要小端二进制 PLY")
        fields = []
        count = None
        for line in stream:
            tokens = line.decode("ascii").split()
            if not tokens or tokens[0] == "comment":
                continue
            if tokens[0] == "end_header":
                break
            if tokens[:2] == ["element", "vertex"]:
                count = int(tokens[2])
            elif tokens[0] == "property" and len(tokens) == 3 and count is not None:
                fields.append((tokens[2], PLY_FIELDS[tokens[1]]))
            else:
                raise ValueError(f"{path.name} 包含不支持的 PLY 字段：{line!r}")
        if count is None or not {"x", "y", "z"}.issubset(name for name, _ in fields):
            raise ValueError(f"{path.name} 缺少点数或 XYZ 字段")
        vertices = np.fromfile(stream, dtype=np.dtype(fields), count=count)
    if len(vertices) != count:
        raise ValueError(f"{path.name} 的点数据不完整")
    xyz = np.column_stack([vertices[axis] for axis in ("x", "y", "z")])
    rgb = None
    if set(COLOR_FIELDS).issubset(vertices.dtype.names):
        rgb = np.column_stack([vertices[channel] for channel in COLOR_FIELDS])
    return xyz, rgb


def urdf_chain():
    """展开与仿真相同的 Xacro，取出 base_link 到 flange 的关节链。"""
    file = SOURCE / "armrobot_description" / "urdf" / "ur5_robotiq.urdf.xacro"
    model = ElementTree.fromstring(xacro.process_file(
        str(file), mappings={"ur_type": "ur5", "sim_gazebo": "true"}
    ).toxml())
    by_child = {joint.find("child").get("link"): joint for joint in model.findall("joint")}
    link = "flange"
    chain = []
    while link != BASE_FRAME:
        joint = by_child[link]
        origin = joint.find("origin")
        fixed = np.eye(4)
        if origin is not None:
            rpy = np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")
            fixed[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
            fixed[:3, 3] = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
        axis = None
        if joint.get("type") in ("revolute", "continuous"):
            axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
            axis /= np.linalg.norm(axis)
        elif joint.get("type") != "fixed":
            raise ValueError(f"不支持的关节类型：{joint.get('type')}")
        chain.append((joint.get("name"), fixed, axis))
        link = joint.find("parent").get("link")
    return chain[::-1]


def flange_pose(chain, sample):
    """按关节顺序累乘固定原点和绕局部轴的旋转。"""
    pose = np.eye(4)
    for name, fixed, axis in chain:
        pose = pose @ fixed
        if axis is not None:
            angle = float(sample[name])
            if not np.isfinite(angle):
                raise ValueError(f"{name} 不是有限角度")
            pose[:3, :3] = pose[:3, :3] @ Rotation.from_rotvec(axis * angle).as_matrix()
    return pose


def voxel_average(xyz, rgb, size):
    """将重叠点按体素归并，用质心和平均颜色表示每个体素。"""
    keys = np.floor(xyz / size).astype(np.int64)
    _, index, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)

    def average(values):
        return np.column_stack([
            np.bincount(index, weights=column) / counts for column in values.T
        ])

    return average(xyz), None if rgb is None else np.rint(average(rgb)).astype(np.uint8)


def write_ply(path, xyz, rgb):
    axes = ("x", "y", "z")
    channels = COLOR_FIELDS if rgb is not None else ()
    vertices = np.empty(len(xyz), dtype=[(a, "<f4") for a in axes] + [(c, "u1") for c in channels])
    for index, axis in enumerate(axes):
        vertices[axis] = xyz[:, index]
    for index, channel in enumerate(channels):
        vertices[channel] = rgb[:, index]
    lines = [
        "ply", "format binary_little_endian 1.0", "comment frame_id base_link",
        "comment units metre", f"element vertex {len(vertices)}",
        *(f"property float {axis}" for axis in axes),
        *(f"property uchar {channel}" for channel in channels),
        "end_header", "",
    ]
    temporary = path.with_suffix(".ply.tmp")
    with temporary.open("wb") as stream:
        stream.write("\n".join(lines).encode("ascii"))
        vertices.tofile(stream)
    temporary.replace(path)


def register(data, calibration, output, voxel_size, crop):
    report = json.loads(calibration.read_text(encoding="utf-8"))
    extrinsic = np.asarray(report["T_flange_camera"], dtype=float)
    if (
        report["camera_frame"] != CAMERA_FRAME or extrinsic.shape != (4, 4)
        or not np.isfinite(extrinsic).all() or not np.allclose(extrinsic[3], [0, 0, 0, 1])
        or not np.allclose(extrinsic[:3, :3].T @ extrinsic[:3, :3], np.eye(3), atol=1e-5)
        or not np.isclose(np.linalg.det(extrinsic[:3, :3]), 1)
    ):
        raise ValueError("手眼外参的方向、坐标系或矩阵格式不符合要求")

    chain = urdf_chain()
    clouds, colors = [], []
    used = set()
    joint_files = sorted((data / "Joint_angle").glob("*.txt"))
    if not joint_files:
        raise ValueError(f"没有找到关节角文件：{data / 'Joint_angle'}")
    for joint_file in joint_files:
        # TXT 里直接记录 PLY 文件名，因此配对与目录排序无关。
        sample = dict(line.split(": ", 1) for line in joint_file.read_text().splitlines() if line)
        name = sample["pointcloud_file"]
        if Path(name).name != name or name in used:
            raise ValueError(f"{joint_file.name} 的点云文件名非法或重复：{name}")
        if sample["frame_id"] != CAMERA_FRAME or sample["joint_unit"] != "rad":
            raise ValueError(f"{joint_file.name} 的相机坐标系或关节单位不匹配")
        used.add(name)
        xyz, rgb = read_ply(data / "pointcloud" / name)
        # p_base = T_base_flange(q) × T_flange_camera × p_camera。
        base_camera = flange_pose(chain, sample) @ extrinsic
        xyz = xyz @ base_camera[:3, :3].T + base_camera[:3, 3]
        valid = np.isfinite(xyz).all(axis=1)
        if crop is not None:
            lower, upper = np.reshape(crop, (2, 3))
            valid &= ((xyz >= lower) & (xyz <= upper)).all(axis=1)
        count = int(valid.sum())
        print(f"{name}: 保留 {count:,}/{len(xyz):,} 点")
        if count:
            clouds.append(xyz[valid])
            colors.append(None if rgb is None else rgb[valid])

    if len(clouds) < 2:
        raise ValueError("需要至少两帧有有效点的点云才能生成配准结果")
    xyz = np.concatenate(clouds)
    rgb = np.concatenate(colors) if all(color is not None for color in colors) else None
    xyz, rgb = voxel_average(xyz, rgb, voxel_size)
    write_ply(output, xyz, rgb)
    print(f"已配准 {len(clouds)} 帧，输出 {len(xyz):,} 点，坐标系 {BASE_FRAME}：{output}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=PACKAGE / "data")
    parser.add_argument("--calibration", type=Path,
                        default=SOURCE / "armrobot_debug_ui/data/handeye_calibration_result.json")
    parser.add_argument("--output", type=Path, default=PACKAGE / "registered_pointcloud.ply")
    parser.add_argument("--voxel-size", type=float, default=0.003, help="融合体素边长，单位米")
    parser.add_argument("--crop", type=float, nargs=6, metavar=("XMIN", "YMIN", "ZMIN", "XMAX", "YMAX", "ZMAX"),
                        help="可选，按 base_link 坐标裁剪点云")
    args = parser.parse_args()
    if not np.isfinite(args.voxel_size) or args.voxel_size <= 0:
        parser.error("体素边长必须是有限正数")
    if args.crop is not None and (
        not np.isfinite(args.crop).all() or np.any(np.asarray(args.crop[:3]) >= args.crop[3:])
    ):
        parser.error("裁剪下界必须小于上界")
    try:
        register(args.data, args.calibration, args.output, args.voxel_size, args.crop)
    except (OSError, ValueError, KeyError, xacro.XacroException) as error:
        parser.exit(1, f"配准失败：{error}\n")


if __name__ == "__main__":
    main()
