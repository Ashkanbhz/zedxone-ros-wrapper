#include "zedxone_ros_wrapper/zedxone_wrapper.hpp"
#include <opencv2/opencv.hpp>

namespace zedxone_ros_wrapper {

// ============================================
// Constructor - Creates the wrapper object
// ============================================
ZedXOneWrapper::ZedXOneWrapper(ros::NodeHandle& nh, ros::NodeHandle& nh_private)
    : nh_(nh)
    , nh_private_(nh_private)
    , camera_running_(false)
{
    ROS_INFO("ZED X One Wrapper initialized");
}

// ============================================
// Destructor - Cleans up when object is destroyed
// ============================================
ZedXOneWrapper::~ZedXOneWrapper() {
    // Stop camera if running
    if (camera_running_) {
        camera_running_ = false;
        if (capture_thread_.joinable()) {
            capture_thread_.join();
        }
    }
    
    // Close camera
    if (camera_.isOpened()) {
        camera_.close();
        ROS_INFO("ZED X One camera closed");
    }
}

// ============================================
// Initialize - Main initialization function
// ============================================
bool ZedXOneWrapper::init() {
    // Load parameters from ROS parameter server
    loadParameters();
    
    // Initialize camera
    if (!initCamera()) {
        ROS_ERROR("Failed to initialize ZED X One camera");
        return false;
    }
    
    // Setup camera info
    setupCameraInfo();
    
    // Setup publishers and services
    setupPublishers();
    
    ROS_INFO("ZED X One Wrapper initialization complete");
    return true;
}

// ============================================
// Load Parameters from YAML file
// ============================================
void ZedXOneWrapper::loadParameters() {
    // General settings
    nh_private_.param<std::string>("general/camera_name", camera_name_, "zedxone");
    nh_private_.param<std::string>("general/camera_model", camera_model_, "GS");
    nh_private_.param<int>("general/camera_index", camera_index_, 0);
    nh_private_.param<double>("general/pub_frame_rate", pub_frame_rate_, 60.0);
    
    // Camera settings
    nh_private_.param<int>("camera/fps", fps_, 60);
    
    // Image settings
    nh_private_.param<bool>("image/auto_exposure", auto_exposure_, true);
    nh_private_.param<int>("image/exposure_time", exposure_time_, 10000);
    nh_private_.param<int>("image/gain", gain_, 50);
    nh_private_.param<bool>("image/auto_whitebalance", auto_whitebalance_, true);
    nh_private_.param<int>("image/whitebalance_temperature", whitebalance_temperature_, 4600);
    
    // Frame IDs
    nh_private_.param<std::string>("frame_id/camera", frame_id_, "zedxone_camera_link");
    nh_private_.param<std::string>("frame_id/optical", optical_frame_id_, "zedxone_optical_frame");
    
    // Resolution for GS model is fixed at 1920x1200
    resolution_width_ = 1920;
    resolution_height_ = 1200;
    
    // Print loaded parameters
    ROS_INFO("=== Loaded Parameters ===");
    ROS_INFO("Camera Name: %s", camera_name_.c_str());
    ROS_INFO("Camera Model: %s", camera_model_.c_str());
    ROS_INFO("Camera Index: %d", camera_index_);
    ROS_INFO("Resolution: %dx%d @ %d fps", resolution_width_, resolution_height_, fps_);
    ROS_INFO("Publishing Rate: %.1f Hz", pub_frame_rate_);
    ROS_INFO("Frame ID: %s", frame_id_.c_str());
    ROS_INFO("Auto Exposure: %s", auto_exposure_ ? "true" : "false");
    ROS_INFO("Auto White Balance: %s", auto_whitebalance_ ? "true" : "false");
}

// ============================================
// Initialize Camera
// ============================================
bool ZedXOneWrapper::initCamera() {
    ROS_INFO("Initializing ZED X One camera...");
    
    // Set camera resolution - SDK v5 uses RESOLUTION (not RESOLUTION_ONE)
    init_params_.camera_resolution = sl::RESOLUTION::HD1200;  // 1920x1200
    init_params_.camera_fps = fps_;
    
    // Set camera index
    init_params_.input.setFromCameraID(camera_index_);
    
    // Verbose mode for debugging
    init_params_.sdk_verbose = true;
    
    // Open the camera - SDK v5 uses ERROR_CODE (not ERROR_CODE_ONE)
    sl::ERROR_CODE err = camera_.open(init_params_);
    
    if (err != sl::ERROR_CODE::SUCCESS) {
        ROS_ERROR("Failed to open ZED X One camera. Error code: %d", static_cast<int>(err));
        ROS_ERROR("Error description: %s", sl::toString(err).c_str());
        return false;
    }
    
    ROS_INFO("ZED X One camera opened successfully!");
    
    // Set camera settings - SDK v5 uses VIDEO_SETTINGS (not VIDEO_SETTINGS_ONE)
    if (!auto_exposure_) {
        camera_.setCameraSettings(sl::VIDEO_SETTINGS::EXPOSURE, exposure_time_);
        camera_.setCameraSettings(sl::VIDEO_SETTINGS::GAIN, gain_);
        ROS_INFO("Manual exposure set: %d us, Gain: %d", exposure_time_, gain_);
    } else {
        camera_.setCameraSettings(sl::VIDEO_SETTINGS::EXPOSURE, -1);  // -1 = Auto
        camera_.setCameraSettings(sl::VIDEO_SETTINGS::GAIN, -1);      // -1 = Auto
        ROS_INFO("Auto exposure enabled");
    }
    
    if (!auto_whitebalance_) {
        camera_.setCameraSettings(sl::VIDEO_SETTINGS::WHITEBALANCE_TEMPERATURE, 
                                 whitebalance_temperature_);
        ROS_INFO("Manual white balance: %d K", whitebalance_temperature_);
    } else {
        camera_.setCameraSettings(sl::VIDEO_SETTINGS::WHITEBALANCE_TEMPERATURE, -1);
        ROS_INFO("Auto white balance enabled");
    }
    
    return true;
}

// ============================================
// Setup Publishers
// ============================================
void ZedXOneWrapper::setupPublishers() {
    // Create image transport
    it_ = std::make_shared<image_transport::ImageTransport>(nh_);
    
    // Create camera publisher (publishes image + camera_info together)
    camera_pub_ = it_->advertiseCamera(camera_name_ + "/image_raw", 1);
    
    // Create services
    start_srv_ = nh_.advertiseService(camera_name_ + "/start_camera", 
                                      &ZedXOneWrapper::startCameraCallback, this);
    stop_srv_ = nh_.advertiseService(camera_name_ + "/stop_camera", 
                                     &ZedXOneWrapper::stopCameraCallback, this);
    
    ROS_INFO("Publishers and services ready:");
    ROS_INFO("  Image topic: %s/image_raw", camera_name_.c_str());
    ROS_INFO("  Camera info topic: %s/camera_info", camera_name_.c_str());
    ROS_INFO("  Start service: %s/start_camera", camera_name_.c_str());
    ROS_INFO("  Stop service: %s/stop_camera", camera_name_.c_str());
}

// ============================================
// Setup Camera Info from ZED calibration
// ============================================
void ZedXOneWrapper::setupCameraInfo() {
    // Get camera information from ZED SDK
    // SDK v5: getCameraInformation() returns CameraInformation (not CameraInformationOne)
    auto cam_info = camera_.getCameraInformation();
    
    // Get calibration parameters
    auto cam_params = cam_info.camera_configuration.calibration_parameters;
    
    // Fill camera info message
    camera_info_msg_.header.frame_id = optical_frame_id_;
    camera_info_msg_.height = resolution_height_;
    camera_info_msg_.width = resolution_width_;
    camera_info_msg_.distortion_model = "plumb_bob";
    
    // Distortion coefficients [k1, k2, t1, t2, k3]
    camera_info_msg_.D.resize(5);
    camera_info_msg_.D[0] = cam_params.disto[0];  // k1 - radial distortion
    camera_info_msg_.D[1] = cam_params.disto[1];  // k2 - radial distortion
    camera_info_msg_.D[2] = cam_params.disto[2];  // t1 - tangential distortion
    camera_info_msg_.D[3] = cam_params.disto[3];  // t2 - tangential distortion
    camera_info_msg_.D[4] = cam_params.disto[4];  // k3 - radial distortion
    
    // Camera matrix (intrinsic parameters)
    camera_info_msg_.K[0] = cam_params.fx;
    camera_info_msg_.K[1] = 0;
    camera_info_msg_.K[2] = cam_params.cx;
    camera_info_msg_.K[3] = 0;
    camera_info_msg_.K[4] = cam_params.fy;
    camera_info_msg_.K[5] = cam_params.cy;
    camera_info_msg_.K[6] = 0;
    camera_info_msg_.K[7] = 0;
    camera_info_msg_.K[8] = 1;
    
    // Rectification matrix (identity for monocular camera)
    camera_info_msg_.R[0] = 1;
    camera_info_msg_.R[1] = 0;
    camera_info_msg_.R[2] = 0;
    camera_info_msg_.R[3] = 0;
    camera_info_msg_.R[4] = 1;
    camera_info_msg_.R[5] = 0;
    camera_info_msg_.R[6] = 0;
    camera_info_msg_.R[7] = 0;
    camera_info_msg_.R[8] = 1;
    
    // Projection matrix
    camera_info_msg_.P[0] = cam_params.fx;
    camera_info_msg_.P[1] = 0;
    camera_info_msg_.P[2] = cam_params.cx;
    camera_info_msg_.P[3] = 0;
    camera_info_msg_.P[4] = 0;
    camera_info_msg_.P[5] = cam_params.fy;
    camera_info_msg_.P[6] = cam_params.cy;
    camera_info_msg_.P[7] = 0;
    camera_info_msg_.P[8] = 0;
    camera_info_msg_.P[9] = 0;
    camera_info_msg_.P[10] = 1;
    camera_info_msg_.P[11] = 0;
    
    ROS_INFO("Camera calibration loaded:");
    ROS_INFO("  fx: %.2f, fy: %.2f", cam_params.fx, cam_params.fy);
    ROS_INFO("  cx: %.2f, cy: %.2f", cam_params.cx, cam_params.cy);
}

// ============================================
// Convert ZED image to ROS message
// ============================================
void ZedXOneWrapper::convertZedToROS(const sl::Mat& zed_image, 
                                     sensor_msgs::Image& ros_image,
                                     const std::string& frame_id,
                                     const ros::Time& timestamp) {
    // Get image properties
    int width = zed_image.getWidth();
    int height = zed_image.getHeight();
    sl::MAT_TYPE mat_type = zed_image.getDataType();  // SDK v5: MAT_TYPE (not MAT_TYPE_ONE)
    
    // Set ROS image properties
    ros_image.header.stamp = timestamp;
    ros_image.header.frame_id = frame_id;
    ros_image.height = height;
    ros_image.width = width;
    ros_image.is_bigendian = false;
    
    // ZED X One outputs BGRA format (4 channels: Blue, Green, Red, Alpha)
    if (mat_type == sl::MAT_TYPE::U8_C4) {  // SDK v5: MAT_TYPE (not MAT_TYPE_ONE)
        ros_image.encoding = "bgra8";
        ros_image.step = width * 4;  // 4 bytes per pixel
        
        // Allocate memory for image data
        size_t size = ros_image.step * height;
        ros_image.data.resize(size);
        
        // Copy image data from ZED to ROS message
        memcpy(ros_image.data.data(), zed_image.getPtr<sl::uchar1>(), size);
    } else {
        ROS_ERROR("Unsupported image format from ZED camera");
    }
}

// ============================================
// Main capture loop (runs in separate thread)
// ============================================
void ZedXOneWrapper::captureLoop() {
    ros::Rate rate(pub_frame_rate_);
    
    ROS_INFO("Starting capture loop at %.1f Hz", pub_frame_rate_);
    
    while (ros::ok() && camera_running_) {
        // Grab a new frame from camera - SDK v5: ERROR_CODE (not ERROR_CODE_ONE)
        sl::ERROR_CODE grab_status = camera_.grab();  // No runtime_params needed in v5
        
        if (grab_status == sl::ERROR_CODE::SUCCESS) {
            // Get timestamp from camera - SDK v5: requires TIME_REFERENCE argument
            sl::Timestamp zed_timestamp = camera_.getTimestamp(sl::TIME_REFERENCE::IMAGE);
            ros::Time ros_timestamp;
            
            // Convert ZED timestamp (nanoseconds) to ROS time
            ros_timestamp.sec = zed_timestamp.getNanoseconds() / 1000000000ULL;
            ros_timestamp.nsec = zed_timestamp.getNanoseconds() % 1000000000ULL;
            
            // Retrieve the image from camera - SDK v5: no VIEW parameter needed
            camera_.retrieveImage(zed_image_);  // Default gets the image
            
            // Convert to ROS message
            sensor_msgs::Image ros_image;
            convertZedToROS(zed_image_, ros_image, optical_frame_id_, ros_timestamp);
            
            // Update camera info timestamp
            camera_info_msg_.header.stamp = ros_timestamp;
            
            // Publish image and camera info together
            camera_pub_.publish(ros_image, camera_info_msg_);
            
        } else if (grab_status == sl::ERROR_CODE::CAMERA_NOT_DETECTED) {
            ROS_ERROR_THROTTLE(1.0, "Camera not detected!");
            camera_running_ = false;
            break;
        } else {
            ROS_WARN_THROTTLE(1.0, "Grab failed with error: %s", 
                             sl::toString(grab_status).c_str());
        }
        
        ros::spinOnce();
        rate.sleep();
    }
    
    ROS_INFO("Capture loop stopped");
}

// ============================================
// Service: Start Camera
// ============================================
bool ZedXOneWrapper::startCameraCallback(std_srvs::Trigger::Request& req,
                                        std_srvs::Trigger::Response& res) {
    if (camera_running_) {
        res.success = false;
        res.message = "Camera is already running";
        ROS_WARN("Start camera service called, but camera already running");
        return true;
    }
    
    camera_running_ = true;
    if (!capture_thread_.joinable()) {
        capture_thread_ = std::thread(&ZedXOneWrapper::captureLoop, this);
    }
    
    res.success = true;
    res.message = "Camera started successfully";
    ROS_INFO("Camera started via service call");
    return true;
}

// ============================================
// Service: Stop Camera
// ============================================
bool ZedXOneWrapper::stopCameraCallback(std_srvs::Trigger::Request& req,
                                       std_srvs::Trigger::Response& res) {
    if (!camera_running_) {
        res.success = false;
        res.message = "Camera is not running";
        ROS_WARN("Stop camera service called, but camera not running");
        return true;
    }
    
    camera_running_ = false;
    if (capture_thread_.joinable()) {
        capture_thread_.join();
    }
    
    res.success = true;
    res.message = "Camera stopped successfully";
    ROS_INFO("Camera stopped via service call");
    return true;
}

// ============================================
// Run - Start everything
// ============================================
void ZedXOneWrapper::run() {
    if (!camera_.isOpened()) {
        ROS_ERROR("Camera not opened. Cannot start capture.");
        return;
    }
    
    // Start capture in separate thread
    camera_running_ = true;
    capture_thread_ = std::thread(&ZedXOneWrapper::captureLoop, this);
    
    ROS_INFO("Camera capture started - node is running");
    ROS_INFO("Press Ctrl+C to stop");
    
    // Spin in main thread
    ros::spin();
    
    // When ROS shuts down, stop capture thread
    camera_running_ = false;
    if (capture_thread_.joinable()) {
        capture_thread_.join();
    }
}

} // namespace zedxone_ros_wrapper
