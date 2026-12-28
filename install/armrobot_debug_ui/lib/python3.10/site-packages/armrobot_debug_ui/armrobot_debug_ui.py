# Gazebo 调试界面，提供关节控制、手眼标定采集和三色分拣操作。
import math
import signal
import threading
import tkinter as tk
from datetime import datetime
from pathlib import Path
from tkinter import messagebox, ttk

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint


JOINT_NAMES = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

SORTING_COLORS = {"red": "红色", "yellow": "黄色", "blue": "蓝色"}
SORTING_BUTTONS = (
    ("home", "返回 Home"),
    ("observe", "观察位置"),
    *((f"sort_{color}", f"分拣{label}方块") for color, label in SORTING_COLORS.items()),
)


class ArmrobotDebugNode(Node):
    def __init__(self):
        super().__init__("armrobot_debug_ui_node")
        self.latest_positions = {}
        self.latest_image = None
        self.image_lock = threading.Lock()
        self.last_result = None
        self.sorting_enabled = self.declare_parameter("sorting_enabled", False).value
        self.sorting_state = ("offline", "请使用分拣场景启动", frozenset())
        self.sorting_clients = {}
        if self.sorting_enabled:
            self.sorting_state = ("offline", "等待分拣节点就绪", frozenset())
            self.sorting_clients = {
                name: self.create_client(Trigger, f"/color_sorting_node/{name}")
                for name, _ in SORTING_BUTTONS
            }
            self.sorting_subscription = self.create_subscription(
                String, "/color_sorting_node/status", self.sorting_state_callback,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )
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

    def sorting_state_callback(self, message):
        state, _, payload = message.data.partition("|")
        text, _, placed = payload.partition("|")
        self.sorting_state = (state, text, frozenset(filter(None, placed.split(","))))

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
        self.root.minsize(880, 465)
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
        self.capture_status = tk.StringVar(value="等待图像与关节反馈")
        self.sorting_status = tk.StringVar(value=self.node.sorting_state[1])
        self.sorting_request = None
        self.sorting_error = None
        self.duration = tk.StringVar(value="5.0")
        self.build_widgets()
        self.root.after(100, self.refresh)
        self.root.protocol("WM_DELETE_WINDOW", self.close)

    def build_widgets(self):
        content = ttk.Frame(self.root, padding=16)
        content.pack(fill="both", expand=True)
        content.columnconfigure(0, weight=1)
        content.columnconfigure(1, weight=1)
        joints = ttk.LabelFrame(content, text="关节调试（弧度）", padding=10)
        joints.grid(row=0, column=0, sticky="new", padx=(0, 12))
        table = ttk.Frame(joints)
        table.pack(fill="x")
        for index, name in enumerate(JOINT_NAMES):
            ttk.Label(table, text=name, width=24).grid(row=index, column=0, sticky="w", pady=3)
            entry = ttk.Entry(table, width=16)
            entry.grid(row=index, column=1, padx=8)
            ttk.Label(table, text="当前：").grid(row=index, column=2, sticky="e")
            current = ttk.Label(table, text="--", width=14)
            current.grid(row=index, column=3, sticky="w")
            self.entries.append((entry, current, name))

        controls = ttk.Frame(joints)
        controls.pack(pady=8)
        ttk.Label(controls, text="运动时间（秒）").grid(row=0, column=0, padx=4)
        ttk.Entry(controls, textvariable=self.duration, width=8).grid(row=0, column=1, padx=4)
        ttk.Button(controls, text="填入当前角度", command=self.fill_current).grid(row=0, column=2, padx=4)
        self.send_button = ttk.Button(controls, text="发送关节目标", command=self.send)
        self.send_button.grid(row=0, column=3, padx=4)
        if self.node.sorting_enabled:
            self.send_button.state(["disabled"])
            self.status.set("分拣场景请使用下方运动控件")
        ttk.Label(joints, textvariable=self.status, foreground="#174a7e").pack()

        sorting = ttk.LabelFrame(content, text="三色分拣", padding=10)
        sorting.grid(row=1, column=0, sticky="new", padx=(0, 12), pady=(12, 0))
        buttons = ttk.Frame(sorting)
        buttons.pack(anchor="w")
        self.sorting_buttons = {}
        for index, (command, label) in enumerate(SORTING_BUTTONS):
            button = ttk.Button(
                buttons, text=label, command=lambda name=command: self.send_sorting(name)
            )
            row, column = (0, index) if index < 2 else (1, index - 2)
            button.grid(row=row, column=column, padx=(0, 8), pady=(0, 6), sticky="w")
            button.state(["disabled"])
            self.sorting_buttons[command] = button
        ttk.Label(sorting, textvariable=self.sorting_status, wraplength=410).pack(
            anchor="w", pady=(8, 0)
        )

        calibration = ttk.LabelFrame(content, text="相机画面", padding=10)
        calibration.grid(row=0, column=1, rowspan=2, sticky="new")
        self.camera_label = ttk.Label(calibration, text="等待腕部相机图像…")
        self.camera_label.pack(pady=(0, 8))
        ttk.Button(calibration, text="采集当前图像和关节角", command=self.capture_data).pack()
        ttk.Label(calibration, textvariable=self.capture_status, wraplength=340).pack(pady=(8, 0))

    def send_sorting(self, command):
        client = self.node.sorting_clients.get(command)
        if self.sorting_request is not None or client is None:
            return
        if not client.service_is_ready():
            self.sorting_status.set("分拣服务尚未就绪")
            return
        self.sorting_error = None
        self.sorting_request = client.call_async(Trigger.Request())
        self.refresh_sorting()

    def refresh_sorting(self):
        state, detail, placed = self.node.sorting_state
        if self.sorting_request is not None and self.sorting_request.done():
            try:
                response = self.sorting_request.result()
                if not response.success:
                    self.sorting_error = (state, detail, response.message)
            except Exception as error:
                self.sorting_error = (state, detail, f"命令失败：{error}")
            self.sorting_request = None

        clients_ready = bool(self.node.sorting_clients) and all(
            client.service_is_ready() for client in self.node.sorting_clients.values()
        )
        available = clients_ready and self.sorting_request is None
        allowed = {
            "home": state in ("idle", "ready"),
            "observe": state in ("idle", "ready") and len(placed) < len(SORTING_COLORS),
            **{f"sort_{color}": state == "ready" and color not in placed for color in SORTING_COLORS},
        }
        for name, button in self.sorting_buttons.items():
            button.state(["!disabled" if available and allowed[name] else "disabled"])
        if not clients_ready and self.node.sorting_enabled:
            detail = "等待分拣节点就绪"
        elif self.sorting_request is not None:
            detail = "正在提交命令…"
        elif self.sorting_error is not None:
            if self.sorting_error[:2] == (state, detail):
                detail = self.sorting_error[2]
            else:
                self.sorting_error = None
        if placed:
            done = "、".join(label for color, label in SORTING_COLORS.items() if color in placed)
            detail = f"{detail}\n已入盒：{done}"
        self.sorting_status.set(detail)

    def fill_current(self):
        for entry, _, name in self.entries:
            if name in self.node.latest_positions:
                entry.delete(0, tk.END)
                entry.insert(0, f"{self.node.latest_positions[name]:.6f}")

    def send(self):
        if self.node.sorting_enabled:
            return
        try:
            values = [float(entry.get()) for entry, _, _ in self.entries]
            duration = float(self.duration.get())
            if not all(map(math.isfinite, [*values, duration])) or duration <= 0:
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
            self.capture_status.set("采集失败：还没有收到相机图像")
            return
        missing_joints = [name for name in JOINT_NAMES if name not in positions]
        if missing_joints:
            self.capture_status.set("采集失败：还没有收到完整的关节状态")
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
        except (OSError, tk.TclError) as error:
            self.capture_status.set(f"采集失败：{error}")
            return
        self.capture_status.set(f"已保存 {image_path.name}\n{joint_path.name}")

    def refresh(self):
        for _, label, name in self.entries:
            if name in self.node.latest_positions:
                label.configure(text=f"{self.node.latest_positions[name]: .6f}")
        if self.node.last_result:
            self.status.set(self.node.last_result)
        self.refresh_camera()
        self.refresh_sorting()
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
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = ArmrobotDebugNode()
    stop_requested = False

    def request_stop(_signal, _frame):
        # 在 Tk 主循环的定时回调里关闭窗口，避免信号打断正在执行的 Tk 回调。
        nonlocal stop_requested
        stop_requested = True

    handlers = {
        signum: signal.signal(signum, request_stop) for signum in (signal.SIGINT, signal.SIGTERM)
    }
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    try:
        window = DebugWindow(node)

        def check_stop():
            if stop_requested:
                window.close()
            else:
                window.root.after(100, check_stop)

        window.root.after(100, check_stop)
        window.root.mainloop()
    finally:
        rclpy.try_shutdown()
        spin_thread.join()
        node.destroy_node()
        for signum, handler in handlers.items():
            signal.signal(signum, handler)
