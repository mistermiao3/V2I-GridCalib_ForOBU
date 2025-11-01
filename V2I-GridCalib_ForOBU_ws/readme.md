# V2I-GridCalib: On-Board Unit (OBU)(WIP)

This repository contains the ROS2 implementation for the On-Board Unit (OBU) component of the V2I-GridCalib system. This vehicle-side software is responsible for initiating the calibration process, performing feature matching with data provided by a Roadside Unit (RSU), and estimating the vehicle's 6-DoF pose in real-time using a multi-constraint particle filter.

## Dependencies
*   **ROS2 Humble Hawksbill**
*   **Python 3.8+**
*   **Python Libraries:** `numpy`, `opencv-python`, `scipy`, `ros2-numpy`, `cv_bridge`
*   **Shared Interfaces:** This project requires the `v2i_gridcalib_interfaces` package, which must be identical to the one used in the RSU project.

## Installation & Build

1.  **Create a ROS2 workspace:**
    ```bash
    mkdir -p ~/V2I-GridCalib_ForOBU_ws/src
    cd ~/V2I-GridCalib_ForOBU_ws/src
    ```

2.  **Place the `v2i_gridcalib_interfaces` and `v2i_gridcalib_obu` packages into the `src` folder.**

3.  **Install Python dependencies:**
    ```bash
    pip install numpy opencv-python scipy ros2-numpy cv-bridge
    ```

4.  **Build and source the workspace:**
    ```bash
    cd ~/V2I-GridCalib_ForOBU_ws
    colcon build
    source install/setup.bash
    ```

## Usage

### Prerequisites
1.  **RSU Node:** The RSU node from the `V2I-GridCalib_ForRSU` project must be running on a machine accessible over the network. It must provide the `/v2i_gridcalib/request_calibration` action server.
2.  **Vehicle Camera:** A camera driver must be publishing the vehicle's front-facing camera images and its camera info. By default, the OBU node listens to:
    *   `/vehicle/front_camera/image_raw` (`sensor_msgs/msg/Image`)
    *   `/vehicle/front_camera/camera_info` (`sensor_msgs/msg/CameraInfo`)

### Launching the Node
In a sourced terminal, run the provided launch file:
```bash
ros2 launch v2i_gridcalib_obu obu.launch.py