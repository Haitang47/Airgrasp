#include "grasp_chassis.h"

int main(int argc, char** argv) {
    ros::init(argc, argv, "grasp_chassis_node");
    std::shared_ptr<air_grasp_chassis::GraspChassis> grasp_chassis_ptr = std::make_shared<air_grasp_chassis::GraspChassis>();
    grasp_chassis_ptr->Initialize();
    ros::spin();
    return 0;
}