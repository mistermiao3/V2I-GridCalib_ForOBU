---

### 中文版 README

`V2I-GridCalib_ForOBU_ws/README_CN.md` (中文版)

```markdown
# V2I-GridCalib：车载单元 (OBU)

本代码库包含 V2I-GridCalib 项目中车载单元（OBU）组件的ROS2实现。该车载端软件负责发起标定流程、与路侧单元（RSU）提供的数据进行特征匹配，并使用一个多约束的粒子滤波器实时估计车辆的六自由度（6-DoF）位姿。

## 依赖项
*   **ROS2 Humble Hawksbill**
*   **Python 3.8+**
*   **Python 库:** `numpy`, `opencv-python`, `scipy`, `ros2-numpy`, `cv_bridge`
*   **共享接口:** 本项目需要 `v2i_gridcalib_interfaces` 功能包，其内容必须与RSU项目中所使用的完全一致。

## 安装与编译

1.  **创建ROS2工作区:**
    ```bash
    mkdir -p ~/V2I-GridCalib_ForOBU_ws/src
    cd ~/V2I-GridCalib_ForOBU_ws/src
    ```

2.  **将 `v2i_gridcalib_interfaces` 和 `v2i_gridcalib_obu` 两个功能包放入 `src` 文件夹。**

3.  **安装Python依赖库:**
    ```bash
    pip install numpy opencv-python scipy ros2-numpy cv-bridge
    ```

4.  **编译并激活工作区:**
    ```bash
    cd ~/V2I-GridCalib_ForOBU_ws
    colcon build
    source install/setup.bash
    ```

## 使用方法

### 运行前提
1.  **RSU节点:** 来自 `V2I-GridCalib_ForRSU` 项目的RSU节点必须在网络可访问的机器上运行。它必须提供 `/v2i_gridcalib/request_calibration` Action服务。
2.  **车载相机:** 必须有一个相机驱动节点正在发布车辆前视摄像头的图像及其相机信息。OBU节点默认监听以下话题：
    *   `/vehicle/front_camera/image_raw` (`sensor_msgs/msg/Image`)
    *   `/vehicle/front_camera/camera_info` (`sensor_msgs/msg/CameraInfo`)

### 启动节点
在一个已经激活环境的终端中，运行我们提供的launch文件：```bash
ros2 launch v2i_gridcalib_obu obu.launch.py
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
