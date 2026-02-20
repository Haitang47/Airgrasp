#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
from grasp_chassis_comm.msg import GraspSpeedCmdMsg

import tkinter as tk
from tkinter import ttk

# 修改：将最大速度限制改为 12.0
MAX_SPEED = 12.0
MIN_SPEED = 0.0
PUB_RATE_HZ = 20        # 发布频率
SERVO_ID = 1            # 要控制的舵机 ID

class ServoGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("Grasp Servo 控制面板 (12.0 Max)")

        # 当前状态
        self.speed = 0.0          
        self.direction = 1        # +1 正转, -1 反转

        # ROS publisher
        self.pub = rospy.Publisher(
            "/grasp_chassis/grasp_speed_cmd",
            GraspSpeedCmdMsg,
            queue_size=10
        )

        # ========== 界面布局 ==========
        main_frame = ttk.Frame(root, padding=10)
        main_frame.grid(row=0, column=0, sticky="nsew")

        # 速度滑条 - 修改标签文字为 0-12
        ttk.Label(main_frame, text="速度 (0-12.0)").grid(row=0, column=0, columnspan=2, sticky="w")

        self.speed_var = tk.DoubleVar(value=self.speed)
        self.speed_scale = ttk.Scale(
            main_frame,
            from_=MIN_SPEED,
            to=MAX_SPEED,
            orient="horizontal",
            variable=self.speed_var,
            command=self.on_speed_scale
        )
        self.speed_scale.grid(row=1, column=0, columnspan=4, sticky="ew", pady=5)

        # 方向选择
        ttk.Label(main_frame, text="方向").grid(row=2, column=0, sticky="w", pady=(10, 0))

        self.direction_var = tk.IntVar(value=self.direction)
        rb_forward = ttk.Radiobutton(
            main_frame, text="正转", value=1,
            variable=self.direction_var,
            command=self.on_direction_change
        )
        rb_reverse = ttk.Radiobutton(
            main_frame, text="反转", value=-1,
            variable=self.direction_var,
            command=self.on_direction_change
        )
        rb_forward.grid(row=2, column=1, sticky="w")
        rb_reverse.grid(row=2, column=2, sticky="w")

        # 速度快捷按钮 - 修改：循环范围改为 0~12
        ttk.Label(main_frame, text="速度快捷按钮 (0-12)").grid(
            row=3, column=0, columnspan=4, sticky="w", pady=(10, 0)
        )

        btn_frame = ttk.Frame(main_frame)
        btn_frame.grid(row=4, column=0, columnspan=4, sticky="ew")

        # 生成 0 到 12 的按钮
        for i in range(0, 13):  
            b = ttk.Button(btn_frame, text=str(i), width=4,
                           command=lambda v=i: self.set_speed(v))
            b.grid(row=i // 7, column=i % 7, padx=2, pady=2) # 自动换行排列

        # 急停按钮
        self.stop_button = ttk.Button(
            main_frame,
            text="急停 (速度=0)",
            command=self.emergency_stop
        )
        self.stop_button.grid(row=5, column=0, columnspan=4, sticky="ew", pady=(10, 0))

        # 状态显示
        self.status_var = tk.StringVar()
        self.status_label = ttk.Label(
            main_frame,
            textvariable=self.status_var,
            foreground="blue"
        )
        self.status_label.grid(row=6, column=0, columnspan=4, sticky="w", pady=(10, 0))

        self.update_status_label()

        self.publish_period_ms = int(1000.0 / PUB_RATE_HZ)
        self.root.after(self.publish_period_ms, self.periodic_publish)

        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

    # ---- 事件处理 ----
    def on_speed_scale(self, val):
        try:
            self.speed = float(val)
        except ValueError:
            self.speed = 0.0
        self.update_status_label()

    def on_direction_change(self):
        self.direction = self.direction_var.get()
        self.update_status_label()

    def set_speed(self, value):
        self.speed_scale.set(value)
        self.update_status_label()

    def emergency_stop(self):
        self.speed = 0.0
        self.speed_scale.set(0.0)
        self.update_status_label()

    def update_status_label(self):
        cmd = self.direction * self.speed
        text = "当前速度: {:.2f}, 方向: {:+d}, 下发 speed 字段: {:.2f}".format(
            self.speed, self.direction, cmd
        )
        self.status_var.set(text)

    def publish_once(self):
        cmd_val = self.direction * self.speed
        msg = GraspSpeedCmdMsg()
        msg.header.stamp = rospy.Time.now()
        msg.id = SERVO_ID
        msg.speed = cmd_val
        self.pub.publish(msg)

    def periodic_publish(self):
        if not rospy.is_shutdown():
            self.publish_once()
            self.root.after(self.publish_period_ms, self.periodic_publish)

    def on_close(self):
        try:
            msg = GraspSpeedCmdMsg()
            msg.header.stamp = rospy.Time.now()
            msg.id = SERVO_ID
            msg.speed = 0.0
            self.pub.publish(msg)
        except Exception:
            pass
        self.root.destroy()

def main():
    rospy.init_node("servo_gui", anonymous=True, disable_signals=True)
    root = tk.Tk()
    root.rowconfigure(0, weight=1)
    root.columnconfigure(0, weight=1)
    gui = ServoGUI(root)
    root.mainloop()

if __name__ == "__main__":
    main()
