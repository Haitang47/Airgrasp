#!/usr/bin/env python3
import rospy
import math
import time

# TODO: 把 grasp_chassis 和 ServoCmd 换成你自己的包名和消息名
from grasp_chassis_comm.msg import GraspPIDCmdMsg


def sin_pos_vel_test(
        servo_id=1,
        topic_name="/grasp_chassis/grasp_pid_cmd",
        pos_center=0.0,   # 中心位置 (rad)
        pos_amp=1.0,      # 正弦幅值 (rad)
        freq=0.5,         # 频率 (Hz)
        duration=10.0,    # 测试总时长 (s)
        rate_hz=50       # 发布频率 (Hz)
):
    """
    期望轨迹：
        position(t) = pos_center + pos_amp * sin(2π f t)
        speed(t)    = d/dt position(t) = pos_amp * 2π f * cos(2π f t)
    """

    rospy.init_node("sin_pos_vel_test", anonymous=True)
    pub = rospy.Publisher(topic_name, GraspPIDCmdMsg, queue_size=10)
    rate = rospy.Rate(rate_hz)

    omega = 2.0 * math.pi * freq  # 角频率

    rospy.loginfo(
        "Sin pos+vel test: center=%.3f rad, amp=%.3f rad, freq=%.3f Hz, duration=%.2f s, rate=%d Hz",
        pos_center, pos_amp, freq, duration, rate_hz
    )

    msg = GraspPIDCmdMsg()
    msg.id = servo_id
    # 如果 ManufacturerMsg 有必须字段，可以在这里初始化：
    # msg.manufacturer.xxx = ...

    start_time = time.time()

    while not rospy.is_shutdown():
        t = time.time() - start_time
        if t > duration:
            break

        # 期望位置 (rad)
        position = pos_center + pos_amp * math.sin(omega * t)
        # 期望速度 (rad/s) —— 位置的一阶导
        speed = pos_amp * omega * math.cos(omega * t)

        msg.header.stamp = rospy.Time.now()
        msg.position = position
        msg.speed = speed

        rospy.loginfo(
            "t=%.3f s: pos=%.3f rad, vel=%.3f rad/s",
            t, position, speed
        )
        pub.publish(msg)
        rate.sleep()

    rospy.loginfo("Sin pos+vel test finished. Sending stop command...")

    # 测试结束后发一个“停下”命令（你可以按自己需求改）
    msg.header.stamp = rospy.Time.now()
    msg.position = pos_center
    msg.speed = 0.0
    pub.publish(msg)

    rospy.loginfo("Stop command sent. Node exit.")


if __name__ == "__main__":
    try:
        sin_pos_vel_test(
            servo_id=1,
            pos_center=0.0,   # 中心位置
            pos_amp=1.0,      # ±1 rad 摆动
            freq=0.5,         # 0.5 Hz 正弦
            duration=100,
            rate_hz=50
        )
    except rospy.ROSInterruptException:
        pass
