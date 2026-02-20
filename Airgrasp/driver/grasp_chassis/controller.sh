sudo setserial /dev/ttyACM0 low_latency


roslaunch /opt/ros/noetic/share/mavros/launch/px4.launch fcu_url:=/dev/ttyACM0:115200
# 虽然去掉了节点优先级优化，但这个频率提速是解决延迟最有效的方法
rosservice call /mavros/set_message_interval 65 100

# [步骤 3] 启动底盘驱动 (请确保 launch 里面已经去掉了冲突节点)
roslaunch grasp_chassis grasp_chassis.launch

rosrun grasp_chassis rc_servo_bridge.py


