cmake_minimum_required(VERSION 2.8.3)
project(grasp_chassis)
add_compile_options(-std=c++14)
set(CMAKE_BUILD_TYPE Debug)

## find catkin and any catkin packages
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages here
find_package(catkin REQUIRED COMPONENTS
    cmake_modules
    roscpp
    std_msgs
    grasp_chassis_comm
    can_msgs
    tf2
    dynamic_reconfigure
)

generate_dynamic_reconfigure_options(
  cfg/grasp_pid.cfg
)

catkin_package(
    INCLUDE_DIRS include
    LIBRARIES grasp_chassis
    CATKIN_DEPENDS
        roscpp
        std_msgs
        grasp_chassis_comm
        can_msgs
        tf2
    DEPENDS
)

###########
## Build ##
###########

include_directories(
    include
    ${catkin_INCLUDE_DIRS}
)

file(GLOB SRC_FILES
    src/*.cpp
    src/FTServo/*.cpp
    src/FTServoInterface/*.cpp
    src/RobStride/*.cpp
    src/RobStrideMIT/*.cpp
    src/controller/*.cpp
)

add_executable(grasp_chassis ${SRC_FILES})


target_link_libraries(grasp_chassis
    ${catkin_LIBRARIES}
)

#############
## Install ##
#############

install(TARGETS grasp_chassis
    ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)