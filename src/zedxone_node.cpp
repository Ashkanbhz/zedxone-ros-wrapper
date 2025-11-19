#include "zedxone_ros_wrapper/zedxone_wrapper.hpp"
#include <ros/ros.h>

/**
 * @brief Main function - Entry point for the ROS node
 * 
 * This is what runs when you execute:
 *   rosrun zedxone_ros_wrapper zedxone_node
 * or
 *   roslaunch zedxone_ros_wrapper zedxone.launch
 */
int main(int argc, char** argv) {
    // Initialize ROS node
    // "zedxone_node" is the default node name
    ros::init(argc, argv, "zedxone_node");
    
    // Create node handles
    ros::NodeHandle nh;              // Public node handle
    ros::NodeHandle nh_private("~"); // Private node handle (for parameters)
    
    ROS_INFO("========================================");
    ROS_INFO("    ZED X One ROS Wrapper Starting     ");
    ROS_INFO("========================================");
    
    // Create the wrapper object
    zedxone_ros_wrapper::ZedXOneWrapper wrapper(nh, nh_private);
    
    // Initialize everything (camera, publishers, etc.)
    if (!wrapper.init()) {
        ROS_FATAL("Failed to initialize ZED X One wrapper");
        ROS_FATAL("Check camera connection and ZED SDK installation");
        return 1;  // Exit with error code
    }
    
    ROS_INFO("Initialization successful!");
    ROS_INFO("========================================");
    
    // Start the camera and capture loop
    // This function will block until ROS shuts down
    wrapper.run();
    
    ROS_INFO("ZED X One node shutting down");
    ROS_INFO("========================================");
    
    return 0;  // Exit successfully
}
