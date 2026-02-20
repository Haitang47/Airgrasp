#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
from mavros_msgs.msg import RCIn
from grasp_chassis_comm.msg import GraspSpeedCmdMsg 

class RCServoBridge:
    def __init__(self):
        rospy.init_node('rc_servo_bridge_node', anonymous=False)

        # --- 核心参数 ---
        self.SERVO_ID = 1       
        # 【修改点】这里已经同步改为 12.0
        self.MAX_SPEED_LIMIT = 12.0    
        self.MOVE_DURATION = 1.0  # 触发后的持续时间（秒）

        # --- 通道索引 ---
        self.CH8_IDX = 7    # 模式切换
        self.CH10_IDX = 9   # 速度旋钮
        self.CH11_IDX = 10  # 触发拨杆

        # --- 状态变量 ---
        self.last_ch11_pos = None  # 记录上一次 CH11 的位置（上/下）
        self.move_start_time = rospy.Time(0) # 动作开始的时间戳
        self.is_moving = False     # 是否正在处于执行状态
        self.current_direction = 0 # 1 为正，-1 为负，0 为停止

        # --- 极速发布配置 ---
        self.servo_pub = rospy.Publisher(
            "/grasp_chassis/grasp_speed_cmd", 
            GraspSpeedCmdMsg, 
            queue_size=1
        )

        # 订阅
        self.rc_sub = rospy.Subscriber(
            "/mavros/rc/in", 
            RCIn, 
            self.rc_callback, 
            queue_size=1, 
            tcp_nodelay=True
        )

        rospy.loginfo("触发式控制模式已启动！")
        rospy.loginfo("CH8:选模式 | CH11:拨动触发1秒动作 | S1:调速度 (Max 12.0)")

    def rc_callback(self, data):
        if len(data.channels) < 11:
            return

        now = rospy.Time.now()
        pwm8  = data.channels[self.CH8_IDX]
        pwm10 = data.channels[self.CH10_IDX]
        pwm11 = data.channels[self.CH11_IDX]

        # 1. 确定模式 (CH8)
        if pwm8 > 1700:      # 模式：正转
            mode_direction = 1
        elif pwm8 < 1300:    # 模式：反转
            mode_direction = -1
        else:                # 模式：中间停止
            mode_direction = 0
            self.is_moving = False # 切换到中间位置立刻停止所有动作

        # 2. 检测 CH11 触发（边沿检测：从上变下或从下变上）
        # 判定当前 CH11 是在上还是在下
        current_ch11_pos = "UP" if pwm11 > 1500 else "DOWN"
        
        # 如果是第一次收到信号，先记录初始位置
        if self.last_ch11_pos is None:
            self.last_ch11_pos = current_ch11_pos

        # 如果 CH11 发生了切换，且 CH8 不在中间停止位
        if current_ch11_pos != self.last_ch11_pos:
            if mode_direction != 0:
                self.is_moving = True
                self.move_start_time = now
                self.current_direction = mode_direction
                rospy.loginfo("触发动作：方向 %d，持续 %.1fs", mode_direction, self.MOVE_DURATION)
            
            # 更新位置状态
            self.last_ch11_pos = current_ch11_pos

        # 3. 计算当前应该发送的速度
        out_speed = 0.0
        if self.is_moving:
            # 检查是否超时
            duration_passed = (now - self.move_start_time).to_sec()
            if duration_passed < self.MOVE_DURATION:
                # 依然在 1 秒范围内，计算速度
                speed_ratio = (pwm10 - 1000) / 1000.0
                speed_ratio = max(0.0, min(1.0, speed_ratio))
                out_speed = self.current_direction * speed_ratio * self.MAX_SPEED_LIMIT
            else:
                # 超过 1 秒，停止
                self.is_moving = False
                out_speed = 0.0

        # 4. 发布
        msg = GraspSpeedCmdMsg()
        msg.header.stamp = now
        msg.id = self.SERVO_ID
        msg.speed = out_speed
        self.servo_pub.publish(msg)

if __name__ == '__main__':
    try:
        RCServoBridge()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
