# ZED X One ROS1 Wrapper

A ROS1 wrapper for the Stereolabs ZED X One GS monocular camera, providing access to camera images and calibration data.

## Features

- Real-time image streaming at up to 60 FPS
- Automatic camera calibration from factory settings
- ROS services for camera control (start/stop)
- Configurable camera settings (exposure, gain, white balance)
- Compatible with standard ROS image processing tools

## Requirements

- **Hardware:** ZED X One GS camera with GMSL2 connection
- **OS:** Ubuntu 18.04/20.04 (tested on NVIDIA Jetson)
- **ROS:** ROS Noetic
- **ZED SDK:** v5.x ([Download](https://www.stereolabs.com/developers/release))
- **CUDA:** 11.4+

## Installation

### 1. Install Dependencies

```bash
sudo apt-get install ros-noetic-image-transport ros-noetic-camera-info-manager
```

### 2. Build the Package

```bash
cd ~/catkin_ws/src
git clone https://github.com/YOUR_USERNAME/zedxone_ros_wrapper.git
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

## Usage

### Basic Launch

```bash
roslaunch zedxone_ros_wrapper zedxone.launch
```

### View Camera Stream

```bash
rosrun rqt_image_view rqt_image_view
```
Select topic: `/zedxone/image_raw`

### Configuration

Edit `config/zedxone.yaml` to customize camera settings:

```yaml
general:
  camera_name: "zedxone"
  pub_frame_rate: 60.0

image:
  auto_exposure: true
  auto_whitebalance: true
```

## Published Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/zedxone/image_raw` | `sensor_msgs/Image` | Raw camera image (BGRA) |
| `/zedxone/camera_info` | `sensor_msgs/CameraInfo` | Camera calibration data |

## Services

| Service | Type | Description |
|---------|------|-------------|
| `/zedxone/start_camera` | `std_srvs/Trigger` | Start camera capture |
| `/zedxone/stop_camera` | `std_srvs/Trigger` | Stop camera capture |

## Parameters

Launch with custom parameters:

```bash
roslaunch zedxone_ros_wrapper zedxone.launch camera_name:=front_camera camera_index:=0
```

## References

- [ZED X One Documentation](https://www.stereolabs.com/docs/cameras/zed-x-one)
- [ZED SDK API](https://www.stereolabs.com/docs/api)

