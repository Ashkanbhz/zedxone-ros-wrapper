#ifndef ZEDXONE_WRAPPER_HPP
#define ZEDXONE_WRAPPER_HPP

// ROS includes
#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>
#include <image_transport/image_transport.h>
#include <camera_info_manager/camera_info_manager.h>
#include <std_srvs/Trigger.h>

// ZED SDK includes
#include <sl/CameraOne.hpp>

// Standard C++ includes
#include <string>
#include <memory>
#include <thread>

namespace zedxone_ros_wrapper {

/**
 * @brief Main wrapper class for ZED X One camera
 */
class ZedXOneWrapper {
public:
    ZedXOneWrapper(ros::NodeHandle& nh, ros::NodeHandle& nh_private);
    ~ZedXOneWrapper();
    
    bool init();
    void run();

private:
    void loadParameters();
    bool initCamera();
    void setupPublishers();
    void setupCameraInfo();
    void captureLoop();
    
    void convertZedToROS(const sl::Mat& zed_image, 
                         sensor_msgs::Image& ros_image,
                         const std::string& frame_id,
                         const ros::Time& timestamp);
    
    bool startCameraCallback(std_srvs::Trigger::Request& req,
                            std_srvs::Trigger::Response& res);
    
    bool stopCameraCallback(std_srvs::Trigger::Request& req,
                           std_srvs::Trigger::Response& res);

    // ===== ROS Components =====
    ros::NodeHandle nh_;
    ros::NodeHandle nh_private_;
    
    // ===== ZED Camera Objects =====
    sl::CameraOne camera_;
    sl::InitParametersOne init_params_;
    // NOTE: SDK v5 doesn't have RuntimeParametersOne - removed!
    
    // ===== ROS Publishers =====
    std::shared_ptr<image_transport::ImageTransport> it_;
    image_transport::CameraPublisher camera_pub_;
    
    // ===== ROS Services =====
    ros::ServiceServer start_srv_;
    ros::ServiceServer stop_srv_;
    
    // ===== Camera Info =====
    std::shared_ptr<camera_info_manager::CameraInfoManager> camera_info_manager_;
    sensor_msgs::CameraInfo camera_info_msg_;
    
    // ===== Parameters =====
    std::string camera_name_;
    std::string camera_model_;
    int camera_index_;
    double pub_frame_rate_;
    int resolution_width_;
    int resolution_height_;
    int fps_;
    bool auto_exposure_;
    int exposure_time_;
    int gain_;
    bool auto_whitebalance_;
    int whitebalance_temperature_;
    std::string frame_id_;
    std::string optical_frame_id_;
    
    // ===== State Variables =====
    bool camera_running_;
    std::thread capture_thread_;
    
    // ===== Image Buffer =====
    sl::Mat zed_image_;
};

} // namespace zedxone_ros_wrapper

#endif // ZEDXONE_WRAPPER_HPP
