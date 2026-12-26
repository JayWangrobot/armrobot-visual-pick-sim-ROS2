# 采集手眼标定的数据的脚本
import threading
import tkinter as tk
from datetime import datetime
from pathlib import Path
from tkinter import messagebox, ttk

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState
from trajectory_msgs.msg import JointTrajectoryPoint


JOINT_NAMES = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]


class ArmrobotDebugNode(Node):
    def __init__(self):
        super().__init__("armrobot_debug_ui_node")
        self.latest_positions = {}
        self.latest_image = None
        self.image_lock = threading.Lock()
        self.last_result = None
        self.joint_state_sub = self.create_subscription(
            JointState, "/joint_states", self.joint_state_callback, 10
        )
        self.image_sub = self.create_subscription(
            Image, "/wrist_depth_camera/camera/image_raw", self.image_callback, 10
        )
        self.trajectory_client = ActionClient(
            self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory"
        )

    def joint_state_callback(self, message):
        self.latest_positions.update(dict(zip(message.name, message.position)))

    def image_callback(self, message):
        if message.encoding not in ("rgb8", "bgr8", "mono8"):
            return
        with self.image_lock:
            self.latest_image = (
                message.width,
                message.height,
                message.encoding,
                message.step,
                bytes(message.data),
            )

    def send_goal(self, values, duration_seconds):
        if not self.trajectory_client.wait_for_server(timeout_sec=0.2):
            self.last_result = "未找到 /arm_controller/follow_joint_trajectory"
            return False

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINT_NAMES
        point = JointTrajectoryPoint()
        point.positions = values
        point.time_from_start.sec = int(duration_seconds)
        point.time_from_start.nanosec = int((duration_seconds % 1.0) * 1e9)
        goal.trajectory.points = [point]
        future = self.trajectory_client.send_goal_async(goal)
        future.add_done_callback(self.goal_response_callback)
        self.last_result = "目标已发送"
        return True

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.last_result = "控制器拒绝了目标"
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_callback)

    def result_callback(self, future):
        result = future.result().result
        error_code = result.error_code
        self.last_result = "执行成功" if error_code == 0 else f"执行失败，错误码 {error_code}"


class DebugWindow:
    def __init__(self, node):
        self.node = node
        self.root = tk.Tk()
        self.root.title("UR5 Gazebo 调试控制台")
        self.root.geometry("920x480")
        self.entries = []
        self.photo = None
        self.last_image = None
        package_root = Path(__file__).resolve().parents[2]
        if package_root.name != "armrobot_debug_ui":
            package_root = Path("/home/robot/find_job/ROS2_learning/robot_3d/src/armrobot_debug_ui")
        self.image_dir = package_root / "data" / "image"
        self.joint_dir = package_root / "data" / "Joint_angle"
        self.image_dir.mkdir(parents=True, exist_ok=True)
        self.joint_dir.mkdir(parents=True, exist_ok=True)
        self.status = tk.StringVar(value="等待 /joint_states 和机械臂控制器")
        self.duration = tk.StringVar(value="5.0")
        self.build_widgets()
        self.root.after(100, self.refresh)
        self.root.protocol("WM_DELETE_WINDOW", self.close)

    def build_widgets(self):
        ttk.Label(self.root, text="Gazebo 机械臂关节控制", font=("Arial", 16, "bold")).pack(pady=12)
        ttk.Label(self.root, text="角度单位为弧度，目标通过 arm_controller 发送").pack()
        content = ttk.Frame(self.root)
        content.pack(pady=15, padx=20, fill="both", expand=True)
        table = ttk.Frame(content)
        table.grid(row=0, column=0, sticky="n")
        for index, name in enumerate(JOINT_NAMES):
            ttk.Label(table, text=name, width=24).grid(row=index, column=0, sticky="w", pady=3)
            entry = ttk.Entry(table, width=16)
            entry.grid(row=index, column=1, padx=8)
            ttk.Label(table, text="当前：").grid(row=index, column=2, sticky="e")
            current = ttk.Label(table, text="--", width=14)
            current.grid(row=index, column=3, sticky="w")
            self.entries.append((entry, current, name))

        controls = ttk.Frame(self.root)
        controls.pack(pady=8)
        ttk.Label(controls, text="运动时间（秒）").grid(row=0, column=0, padx=4)
        ttk.Entry(controls, textvariable=self.duration, width=8).grid(row=0, column=1, padx=4)
        ttk.Button(controls, text="填入当前角度", command=self.fill_current).grid(row=0, column=2, padx=4)
        ttk.Button(controls, text="发送关节目标", command=self.send).grid(row=0, column=3, padx=4)
        ttk.Button(controls, text="采集当前数据", command=self.capture_data).grid(row=0, column=4, padx=4)
        ttk.Label(self.root, textvariable=self.status, foreground="#174a7e").pack(pady=10)

        camera_frame = ttk.LabelFrame(content, text="腕部相机实时画面")
        camera_frame.grid(row=0, column=1, padx=(24, 0), sticky="n")
        self.camera_label = ttk.Label(camera_frame, text="等待相机图像...", width=42)
        self.camera_label.pack(padx=8, pady=8)

    def fill_current(self):
        for entry, _, name in self.entries:
            if name in self.node.latest_positions:
                entry.delete(0, tk.END)
                entry.insert(0, f"{self.node.latest_positions[name]:.6f}")

    def send(self):
        try:
            values = [float(entry.get()) for entry, _, _ in self.entries]
            duration = float(self.duration.get())
            if duration <= 0:
                raise ValueError
        except ValueError:
            messagebox.showerror("输入错误", "请输入六个合法的关节角和正数运动时间。")
            return
        if not self.node.send_goal(values, duration):
            self.status.set(self.node.last_result)

    def capture_data(self):
        with self.node.image_lock:
            frame = self.node.latest_image
        positions = dict(self.node.latest_positions)
        if frame is None:
            self.status.set("采集失败：还没有收到相机图像")
            return
        missing_joints = [name for name in JOINT_NAMES if name not in positions]
        if missing_joints:
            self.status.set("采集失败：还没有收到完整的关节状态")
            return

        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
        image_path = self.image_dir / f"camera_{timestamp}.png"
        joint_path = self.joint_dir / f"joints_{timestamp}.txt"
        try:
            width, height, _, _, _ = frame
            # 使用完整分辨率的临时 Tk 图像写出 PNG，避免保存界面缩放后的预览图。
            capture_photo = tk.PhotoImage(data=self.make_ppm(frame), format="PPM")
            capture_photo.write(str(image_path), format="png")
            joint_lines = [
                f"{name}: {positions[name]:.9f}\n" for name in JOINT_NAMES
            ]
            joint_path.write_text(
                f"timestamp: {timestamp}\n"
                f"image_file: {image_path.name}\n"
                f"width: {width}\n"
                f"height: {height}\n"
                + "".join(joint_lines),
                encoding="utf-8",
            )
        except OSError as error:
            self.status.set(f"采集失败：{error}")
            return
        self.status.set(f"采集完成：{image_path.name}，{joint_path.name}")

    def refresh(self):
        for _, label, name in self.entries:
            if name in self.node.latest_positions:
                label.configure(text=f"{self.node.latest_positions[name]: .6f}")
        if self.node.last_result:
            self.status.set(self.node.last_result)
        self.refresh_camera()
        self.root.after(100, self.refresh)

    def refresh_camera(self):
        with self.node.image_lock:
            frame = self.node.latest_image
        if frame is None or frame == self.last_image:
            return
        width, height, _, _, _ = frame
        ppm = self.make_ppm(frame)
        self.photo = tk.PhotoImage(data=ppm, format="PPM")
        scale = max(1, (width + 319) // 320)
        if scale > 1:
            self.photo = self.photo.subsample(scale, scale)
        self.camera_label.configure(image=self.photo, text="")
        self.last_image = frame

    @staticmethod
    def make_ppm(frame):
        width, height, encoding, step, pixels = frame
        if encoding == "mono8":
            rows = [pixels[row * step:row * step + width] for row in range(height)]
            rgb_pixels = b"".join(
                bytes((value, value, value)) for row in rows for value in row
            )
        elif encoding == "bgr8":
            rows = [pixels[row * step:row * step + width * 3] for row in range(height)]
            rgb_pixels = bytes(
                channel
                for row in rows
                for index in range(0, len(row), 3)
                for channel in (row[index + 2], row[index + 1], row[index])
            )
        else:
            rgb_pixels = b"".join(
                pixels[row * step:row * step + width * 3] for row in range(height)
            )
        return b"P6\n%d %d\n255\n" % (width, height) + rgb_pixels

    def close(self):
        self.root.destroy()


def main(args=None):
    rclpy.init(args=args)
    node = ArmrobotDebugNode()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    window = DebugWindow(node)
    try:
        window.root.mainloop()
    finally:
        node.destroy_node()
        rclpy.shutdown()
        spin_thread.join(timeout=1.0)
