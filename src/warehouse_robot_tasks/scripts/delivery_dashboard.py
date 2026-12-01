
from pathlib import Path
from datetime import datetime

import tkinter as tk
from tkinter import ttk, messagebox

import yaml
import rclpy

from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    DurabilityPolicy,
    ReliabilityPolicy
)

from std_msgs.msg import String, Int32, Empty


# ===============================
# ROS2 通信模块
# ===============================

class DeliveryBridge(Node):

    def __init__(self):

        super().__init__("delivery_dashboard")

        self.state = None
        self.pending = None

        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE
        )

        # 订阅机器人状态
        self.state_sub = self.create_subscription(
            String,
            "/delivery/state",
            self.on_state,
            qos
        )

        # 订阅任务队列数量
        self.queue_sub = self.create_subscription(
            Int32,
            "/delivery/queue_size",
            self.on_queue,
            qos
        )

        # 发布配送任务
        self.task_pub = self.create_publisher(
            String,
            "/delivery/task",
            10
        )

        # 发布取消指令
        self.cancel_pub = self.create_publisher(
            Empty,
            "/delivery/cancel",
            10
        )

        # 发布恢复指令
        self.reset_pub = self.create_publisher(
            Empty,
            "/delivery/reset",
            10
        )

    def on_state(self, msg):
        self.state = msg.data

    def on_queue(self, msg):
        self.pending = msg.data

    def connected(self):

        return (
            self.count_publishers("/delivery/state") == 1
            and
            self.count_publishers("/delivery/queue_size") == 1
            and
            self.task_pub.get_subscription_count() == 1
            and
            self.cancel_pub.get_subscription_count() == 1
            and
            self.reset_pub.get_subscription_count() == 1
        )

    def submit(self, pickup, dropoff):

        msg = String()

        msg.data = f"{pickup} {dropoff}"

        self.task_pub.publish(msg)

    def cancel(self):
        self.cancel_pub.publish(Empty())

    def reset(self):
        self.reset_pub.publish(Empty())


# ===============================
# 图形界面模块
# ===============================

class Dashboard:

    STATE_NAMES = {
        "IDLE": "空闲待命",
        "GO_PICKUP": "前往取货点",
        "LOADING": "正在装货",
        "GO_DROPOFF": "运输货物",
        "UNLOADING": "正在卸货",
        "RETURN_HOME": "返回停车区",
        "COMPLETED": "配送完成",
        "FAILED": "任务失败",
        "CANCELING": "正在取消",
        "CANCELED": "任务已取消"
    }

    PHASES = [
        ("GO_PICKUP", "前往取货"),
        ("LOADING", "装载货物"),
        ("GO_DROPOFF", "运输货物"),
        ("UNLOADING", "卸载货物"),
        ("RETURN_HOME", "返回停车")
    ]

    ACTIVE_STATES = {
        "GO_PICKUP",
        "LOADING",
        "GO_DROPOFF",
        "UNLOADING",
        "RETURN_HOME"
    }

    PAUSED_STATES = {
        "FAILED",
        "CANCELING",
        "CANCELED"
    }

    def __init__(self, root, bridge, stations):

        self.root = root
        self.bridge = bridge

        self.stations = stations

        self.last_state = None
        self.last_pending = None
        self.last_connected = None

        self.connected = False
        self.command_lock = False

        self.root.title("WarehouseBot | Control Center")
        self.root.geometry("1000x720")
        self.root.minsize(850, 650)
        self.root.configure(bg="#F2F5F9")

        style = ttk.Style()

        style.theme_use("clam")

        style.configure(
            "TButton",
            font=("Arial", 11),
            padding=10
        )

        style.configure(
            "TCombobox",
            padding=6
        )

        self.build_ui()

        self.log("SYSTEM", "控制面板已启动")

        self.root.after(50, self.update_ros)

    # 创建卡片
    def card(self, parent):

        return tk.Frame(
            parent,
            bg="white",
            padx=20,
            pady=15,
            highlightthickness=1,
            highlightbackground="#DFE5EC"
        )

    def build_ui(self):

        # 顶部标题
        header = tk.Frame(
            self.root,
            bg="#20354D",
            padx=24,
            pady=18
        )

        header.pack(fill="x")

        tk.Label(
            header,
            text="WarehouseBot",
            font=("Arial", 24, "bold"),
            fg="white",
            bg="#20354D"
        ).pack(anchor="w")

        tk.Label(
            header,
            text="仓储机器人智能配送控制中心",
            font=("Arial", 12),
            fg="#B9CBDD",
            bg="#20354D"
        ).pack(anchor="w")

        self.connection_label = tk.Label(
            header,
            text="等待连接",
            font=("Arial", 11, "bold"),
            bg="#20354D",
            fg="#F5C36A"
        )

        self.connection_label.place(
            relx=1.0, rely=0.5,
            anchor="e", x=-15
        )

        body = tk.Frame(
            self.root,
            bg="#F2F5F9",
            padx=20,
            pady=15
        )

        body.pack(fill="both", expand=True)

        # 状态卡片
        status_row = tk.Frame(body, bg="#F2F5F9")
        status_row.pack(fill="x")

        status_card = self.card(status_row)
        status_card.pack(
            side="left", fill="both",
            expand=True, padx=(0, 8)
        )

        tk.Label(
            status_card,
            text="机器人状态",
            bg="white",
            fg="#64748B",
            font=("Arial", 11)
        ).pack(anchor="w")

        self.state_label = tk.Label(
            status_card,
            text="--",
            font=("Arial", 22, "bold"),
            bg="white",
            fg="#24936E"
        )

        self.state_label.pack(anchor="w")

        self.state_desc = tk.Label(
            status_card,
            text="等待状态数据",
            bg="white",
            fg="#64748B"
        )

        self.state_desc.pack(anchor="w")

        queue_card = self.card(status_row)
        queue_card.pack(
            side="left", fill="both",
            expand=True, padx=(8, 0)
        )

        tk.Label(
            queue_card,
            text="等待配送订单",
            bg="white",
            fg="#64748B",
            font=("Arial", 11)
        ).pack(anchor="w")

        self.queue_label = tk.Label(
            queue_card,
            text="--",
            font=("Arial", 28, "bold"),
            bg="white",
            fg="#20354D"
        )

        self.queue_label.pack(anchor="w")

        # 配送任务区域
        order = self.card(body)
        order.pack(fill="x", pady=12)

        tk.Label(
            order,
            text="新建配送订单",
            font=("Arial", 15, "bold"),
            bg="white",
            fg="#20354D"
        ).pack(anchor="w")

        form = tk.Frame(order, bg="white")
        form.pack(fill="x", pady=12)

        form.columnconfigure(1, weight=1)
        form.columnconfigure(3, weight=1)

        tk.Label(
            form,
            text="取货站点",
            bg="white"
        ).grid(row=0, column=0, padx=8)

        self.pickup = ttk.Combobox(
            form,
            values=self.stations,
            state="readonly"
        )

        self.pickup.grid(
            row=0, column=1,
            sticky="ew", padx=8
        )

        self.pickup.set(
            "pickup_a" if "pickup_a" in self.stations
            else self.stations[0]
        )

        tk.Label(
            form,
            text="送货站点",
            bg="white"
        ).grid(row=0, column=2, padx=8)

        self.dropoff = ttk.Combobox(
            form,
            values=self.stations,
            state="readonly"
        )

        self.dropoff.grid(
            row=0, column=3,
            sticky="ew", padx=8
        )

        self.dropoff.set(
            "dropoff_b" if "dropoff_b" in self.stations
            else self.stations[1]
        )

        self.submit_button = ttk.Button(
            order,
            text="提交配送订单",
            command=self.submit,
            state="disabled"
        )

        self.submit_button.pack(fill="x")

        # 配送进度
        progress = self.card(body)
        progress.pack(fill="x", pady=(0, 12))

        tk.Label(
            progress,
            text="配送流程",
            font=("Arial", 15, "bold"),
            fg="#20354D",
            bg="white"
        ).pack(anchor="w")

        phase_row = tk.Frame(progress, bg="white")
        phase_row.pack(fill="x", pady=12)

        self.phase_labels = {}

        for state, title in self.PHASES:

            label = tk.Label(
                phase_row,
                text=title,
                bg="#EDF1F5",
                fg="#64748B",
                padx=10,
                pady=12
            )

            label.pack(
                side="left",
                expand=True,
                fill="x",
                padx=3
            )

            self.phase_labels[state] = label

        # 控制按钮
        buttons = tk.Frame(body, bg="#F2F5F9")
        buttons.pack(fill="x", pady=(0, 12))

        self.cancel_button = ttk.Button(
            buttons,
            text="取消当前任务",
            command=self.cancel,
            state="disabled"
        )

        self.cancel_button.pack(
            side="left",
            expand=True,
            fill="x",
            padx=(0, 6)
        )

        self.reset_button = ttk.Button(
            buttons,
            text="恢复任务调度",
            command=self.reset,
            state="disabled"
        )

        self.reset_button.pack(
            side="left",
            expand=True,
            fill="x",
            padx=(6, 0)
        )

        # 日志区域
        self.logs = tk.Text(
            body,
            height=9,
            bg="#20354D",
            fg="#D5E1ED",
            font=("DejaVu Sans Mono", 11),
            padx=12,
            pady=10,
            relief="flat",
            state="disabled"
        )

        self.logs.pack(fill="both", expand=True)

    # 日志记录
    def log(self, category, message):

        now = datetime.now().strftime("%H:%M:%S")

        self.logs.configure(state="normal")

        self.logs.insert(
            "end",
            f"[{now}] [{category}] {message}\n"
        )

        # 限制日志行数
        if int(self.logs.index("end-1c").split(".")[0]) > 300:
            self.logs.delete("1.0", "51.0")

        self.logs.see("end")

        self.logs.configure(state="disabled")

    # 提交任务
    def submit(self):

        if not self.bridge.connected():
            return

        if self.bridge.state not in (
            self.ACTIVE_STATES | {"IDLE", "COMPLETED"}
        ):
            return

        pickup = self.pickup.get()
        dropoff = self.dropoff.get()

        if pickup == dropoff:

            messagebox.showwarning(
                "参数错误",
                "取货站点与送货站点不能相同"
            )

            return

        self.bridge.submit(pickup, dropoff)

        self.log(
            "TASK",
            f"已发送订单: {pickup} -> {dropoff}"
        )

    # 取消任务
    def cancel(self):

        if self.command_lock:
            return

        if not self.bridge.connected():
            return

        if self.bridge.state not in self.ACTIVE_STATES:
            return

        self.command_lock = True

        try:

            confirm = messagebox.askyesno(
                "取消任务",
                "确认取消当前配送任务？\n"
                "剩余订单将保留。"
            )

            if (
                confirm
                and self.bridge.connected()
                and self.bridge.state in self.ACTIVE_STATES
            ):

                self.bridge.cancel()

                self.log(
                    "CONTROL",
                    "已发送取消请求"
                )

        finally:
            self.command_lock = False

    # 恢复任务
    def reset(self):

        if self.command_lock:
            return

        if not self.bridge.connected():
            return

        if self.bridge.state not in {
            "FAILED", "CANCELED"
        }:
            return

        self.command_lock = True

        try:

            confirm = messagebox.askyesno(
                "恢复调度",
                "请确认机器人已停车、故障已排除，"
                "货物状态已处理。\n"
                "确认恢复剩余订单？"
            )

            if (
                confirm
                and self.bridge.connected()
                and self.bridge.state in {
                    "FAILED", "CANCELED"
                }
            ):

                self.bridge.reset()

                self.log(
                    "CONTROL",
                    "已发送恢复请求"
                )

        finally:
            self.command_lock = False

    # 更新业务状态
    def update_state(self, state):

        self.state_label.configure(text=state)

        self.state_desc.configure(
            text=self.STATE_NAMES.get(state, state)
        )

        if state in self.PAUSED_STATES:
            color = "#D97745"

        elif state in self.ACTIVE_STATES:
            color = "#3478BF"

        else:
            color = "#24936E"

        self.state_label.configure(fg=color)

        for key, label in self.phase_labels.items():

            if key == state:

                label.configure(
                    bg="#3478BF",
                    fg="white"
                )

            else:

                label.configure(
                    bg="#EDF1F5",
                    fg="#64748B"
                )

        self.log("STATE", state)

    # 根据当前状态更新按钮
    def update_buttons(self):

        state = self.bridge.state

        submit_allowed = (
            self.connected
            and self.bridge.pending is not None
            and state in (
                self.ACTIVE_STATES |
                {"IDLE", "COMPLETED"}
            )
        )

        cancel_allowed = (
            self.connected
            and state in self.ACTIVE_STATES
        )

        reset_allowed = (
            self.connected
            and state in {"FAILED", "CANCELED"}
        )

        self.submit_button.configure(
            state="normal" if submit_allowed
            else "disabled"
        )

        self.cancel_button.configure(
            state="normal" if cancel_allowed
            else "disabled"
        )

        self.reset_button.configure(
            state="normal" if reset_allowed
            else "disabled"
        )

    # ROS2 与 Tkinter 事件循环
    def update_ros(self):

        if not rclpy.ok():
            self.root.destroy()
            return

        # 非阻塞处理 ROS2 消息
        for _ in range(4):
            rclpy.spin_once(
                self.bridge,
                timeout_sec=0.0
            )

        self.connected = self.bridge.connected()

        if self.connected != self.last_connected:

            if self.connected:

                self.connection_label.configure(
                    text="管理器已连接",
                    fg="#72D6AE"
                )

                self.log("SYSTEM", "已连接配送管理器")

            else:

                self.connection_label.configure(
                    text="等待连接 / 连接异常",
                    fg="#F5C36A"
                )

                self.log("SYSTEM", "配送管理器未就绪")

            self.last_connected = self.connected

        if not self.connected:

            self.state_label.configure(text="--")
            self.state_desc.configure(text="等待连接")
            self.queue_label.configure(text="--")

            if self.bridge.count_publishers(
                "/delivery/state"
            ) == 0:
                self.bridge.state = None

            if self.bridge.count_publishers(
                "/delivery/queue_size"
            ) == 0:
                self.bridge.pending = None

            self.last_state = None
            self.last_pending = None

            for label in self.phase_labels.values():
                label.configure(
                    bg="#EDF1F5",
                    fg="#64748B"
                )

        else:

            state = self.bridge.state
            pending = self.bridge.pending

            if state is not None and state != self.last_state:

                self.update_state(state)

                self.last_state = state

            if pending is not None and pending != self.last_pending:

                self.queue_label.configure(
                    text=str(pending)
                )

                self.log(
                    "QUEUE",
                    f"待执行订单: {pending}"
                )

                self.last_pending = pending

        self.update_buttons()

        self.root.after(50, self.update_ros)


# ===============================
# 主程序
# ===============================

def main():

    config_path = (
        Path(__file__).resolve().parent.parent
        / "config"
        / "manager.yaml"
    )

    config = yaml.safe_load(
        config_path.read_text()
    )

    params = config[
        "delivery_manager"
    ]["ros__parameters"]

    stations = params["station_names"]

    if len(stations) < 2:
        raise RuntimeError(
            "At least two stations required"
        )

    rclpy.init()

    bridge = None

    try:

        bridge = DeliveryBridge()

        root = tk.Tk()

        dashboard = Dashboard(
            root,
            bridge,
            stations
        )

        root.mainloop()

    except KeyboardInterrupt:
        pass

    finally:

        if bridge is not None:
            bridge.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
