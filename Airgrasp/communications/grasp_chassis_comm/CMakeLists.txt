cmake_minimum_required(VERSION 2.8.3)
project(grasp_chassis_comm)

## find catkin and any catkin packages
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages here
find_package(catkin REQUIRED COMPONENTS
    message_generation
    std_msgs
)

add_message_files(
    DIRECTORY msg
    FILES
        RobStrideMotorFeedbackMsg.msg
        OperationMsg.msg
        ManufacturerMsg.msg
        SpeedLevelMsg.msg
        GraspCmdMsg.msg
        FTServoFeedbackRawMsg.msg
        FTServoAllFeedbackRawMsg.msg
        GraspPIDCmdMsg.msg
        GraspSpeedCmdMsg.msg
)

add_service_files(
    DIRECTORY srv
    FILES
        SetServoPhaseSrv.srv
        ChooseServoModeSrv.srv
        CloseServoTorqueSrv.srv
        ServoPositionCalibrationSrv.srv
)

generate_messages(
    DEPENDENCIES
        std_msgs
)

catkin_package(
    CATKIN_DEPENDS
        message_runtime
        std_msgs
)