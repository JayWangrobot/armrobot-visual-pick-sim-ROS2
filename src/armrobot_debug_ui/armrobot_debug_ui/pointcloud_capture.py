"""将相机坐标系中的一帧点云与对应六轴关节角保存为配准样本。"""

from datetime import datetime

import numpy as np
from sensor_msgs_py.point_cloud2 import dtype_from_fields


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def save_sample(directory, cloud, joint_stamp, positions):
    """保存二进制 PLY 与 TXT，返回文件名和有效点数。"""
    dtype = dtype_from_fields(cloud.fields, point_step=cloud.point_step)
    dtype = dtype.newbyteorder(">" if cloud.is_bigendian else "<")
    points = np.ndarray(
        (cloud.height, cloud.width), dtype=dtype, buffer=cloud.data,
        strides=(cloud.row_step, cloud.point_step),
    )
    axes = ("x", "y", "z")
    if not set(axes).issubset(dtype.names):
        raise ValueError("点云缺少 XYZ 字段")
    valid = np.isfinite(points["x"]) & np.isfinite(points["y"]) & np.isfinite(points["z"])
    count = int(valid.sum())
    if not count:
        raise ValueError("点云没有有效三维点")

    # RGB-D 相机以单个 32 位字段打包颜色，PLY 使用独立的 R/G/B 字节。
    color = next((name for name in ("rgb", "rgba") if name in dtype.names), None)
    channels = ("red", "green", "blue")
    fields = [(axis, "<f4") for axis in axes]
    if color:
        fields.extend((channel, "u1") for channel in channels)
    vertices = np.empty(count, dtype=fields)
    for axis in axes:
        vertices[axis] = points[axis][valid]
    if color:
        packed = points[color].view(">u4" if cloud.is_bigendian else "<u4")[valid]
        for channel, shift in zip(channels, (16, 8, 0)):
            vertices[channel] = (packed >> shift) & 255

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    cloud_path = directory / "pointcloud" / f"cloud_{timestamp}.ply"
    joint_path = directory / "Joint_angle" / f"joints_{timestamp}.txt"
    cloud_stamp = stamp_ns(cloud.header.stamp)
    header = [
        "ply", "format binary_little_endian 1.0", f"element vertex {count}",
        *(f"property float {axis}" for axis in axes),
        *(f"property uchar {channel}" for channel in channels if color),
        "end_header", "",
    ]
    joint_text = (
        f"timestamp: {timestamp}\n"
        f"pointcloud_file: {cloud_path.name}\n"
        f"frame_id: {cloud.header.frame_id}\n"
        f"cloud_stamp_ns: {cloud_stamp}\n"
        f"joint_stamp_ns: {joint_stamp}\n"
        f"time_difference_ms: {abs(joint_stamp - cloud_stamp) / 1e6:.3f}\n"
        "joint_unit: rad\n"
        + "".join(f"{name}: {angle:.9f}\n" for name, angle in positions.items())
    )

    created = []
    try:
        for path in (cloud_path, joint_path):
            path.parent.mkdir(parents=True, exist_ok=True)
        with cloud_path.open("xb") as stream:
            created.append(cloud_path)
            stream.write("\n".join(header).encode("ascii"))
            vertices.tofile(stream)
        with joint_path.open("x", encoding="utf-8") as stream:
            created.append(joint_path)
            stream.write(joint_text)
    except OSError:
        # 避免磁盘写入失败后留下一半的样本。
        for path in created:
            path.unlink(missing_ok=True)
        raise
    return cloud_path.name, joint_path.name, count
