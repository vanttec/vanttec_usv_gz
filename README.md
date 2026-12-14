# VANTTEC USV Gazebo Simulator

This repository has the aim of facilitating the use of the ASV wave sim plugin for gazebo (https://github.com/srmainwaring/asv_wave_sim). By using docker, this repository enables anyone utilizing a linux distribution and an x11 display server to quickly and easily run the full simulation.


## Prerequisites
- Docker installed on your machine
- An x11 display server running on a linux machine
- Decent hardware (CPU/GPU) for smooth performance

 
Note: This repository has only been tested on Ubuntu 22.04, although it should probably work on any linux distribution that uses x11.

#### Optional for use with nvidia

1. Install the [appropriate nvidia driver](https://docs.nvidia.com/cuda/cuda-installation-guide-linux/)
2. Install the [nvidia container toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)
3. Register the nvidia runtime:

```
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```

## Installation

### Step 1: Clone the repository and its submodules

```
git clone https://github.com/vanttec/vanttec_usv_gz.git
cd vanttec_usv_gz
git submodule update --init --recursive
```

### Step 2: Build the Docker image

```
sudo docker build . -t usv-gz:latest
```
The build process may take a few minutes, be patient.

### Step 3: Run the container and simulation

Once the image is built, the following commands can be used to start the container:

```
chmod +x start_container.sh
./start_container.sh

```

For graphics acceleration using and nvidia chip, the correct drivers must be installed, and the alternate script should be used instead:

```
chmod +x nvidia_start_container.sh
./nvidia_start_container.sh
```

This will create a container from the built image and open a terminal in its /root directory. This container is already mostly set up to run the simulation. However, due to volume configurations the ros2 workspace used for topic bridging must still be built. Therefore the following process is necessary.

```
cd /root/sim_ws
colcon build
source ./install/setup.bash
```

Now the simulation can be ran. A common command to launch it is:

```
ros2 launch usv_description gazebo_launch.py
```
Or, to run the simulation in headless mode (ros2 topics should be visible in the host machine):
```
ros2 launch usv_description headless_gazebo_launch.py
```

### Auxiliary step: synchronize ros2 environment variables

To be able to see ros2 topics outside the container, which is the intended use case for this repository, multiple conditions must be met:

- You have ros2 humble installed on your machine, and it is using fast dds
- You have the ROS_LOCALHOST_ONLY environment variable set to "0"
- You have the ROS_DOMAIN_ID environment variable set to "46"

If you desire to use a distinct domain id, simply run the following command inside the container before launching the simulation (or modify in the Dockerfile before building):

```
export ROS_DOMAIN_ID=<your_desired_id>
```

Have fun!!


## Simulation ros2 topic configuration

The ros2 topics published by the simulation are designed to mimic the topics the physical USV publishes. Some notable topics are:

1. /usv/left_thruster [std_msgs/msg/Float64] and /usv/right_thruster [std_msgs/msg/Float64]: thruster inputs to move the boat
2. /sim/camera/image_raw [sensor_msgs/msg/Image] and /sim/camera/camera_info: RGB camera like the real Logitech C920 (1280x720, 30 Hz). /sim/lidar/points [sensor_msgs/msg/PointCloud2]: LiDAR like the real VLP-16. /sim/camera/boxes [vision_msgs/msg/Detection2DArray]: ground-truth boxes of the buoys. The visionsystemx sim vision launch turns these into the real boat topics (/bebblebrox/video, /velodyne_points). See "Vision simulation" below.
3. /sbg/ekf_quat [sbg_driver/msg/SbgEkfQuat], /imu/nav_sat_fix [sensor_msgs/msg/NavSatFix], and more Sbg topics recreating real INS measurements while deployed

To see all ros2 topics available, simply run the following command on your host machine (Assuming you have the ROS_DOMAIN_ID setup correctly)

```
ros2 topic list -t
```

## Modifying the simulation

The start_container.sh script links the external ./image_volumes/sim_ws folder on your machine to the internal /root/sim_ws folder inside the container. This allows you to modify the files in this ros2 workspace comfortably from your own machine without shutting down the container or manually copying files. This also means that there should be no risk of losing changes when shutting down the container, and including the changes in the git repository is simplified. However, remember that **after every modification, the workspace should be rebuild and sourced**. 
```
cd /root/sim_ws
colcon build
source ./install/setup.bash
```

## Vision simulation

The world `vision_course.sdf` is a RoboBoat-like course for the vision stack: red and green gates, yellow obstacles, and other buoys. Each buoy carries a semantic label, so a bounding-box camera on the boat gives ground-truth boxes.

The vision simulation uses its own bridge, `bridge_vision_config.yaml`. It sends the raw camera and LiDAR to `/sim/*`, adds the box camera and `/clock`, and keeps the other topics of `bridge_config.yaml`. The visionsystemx node `sim_sensor_degrader.py` then adds real-world camera and LiDAR problems and republishes on the boat topics.

1. Start the container with `./nvidia_start_container.sh` or `./start_container.sh`. Both scripts set `GZ_PARTITION=vanttec`.
2. In the container, build and source the workspace, then start Gazebo with the course and the vision bridge:

   ```
   ros2 launch usv_description gazebo_launch.py world:=vision_course.sdf bridge:=bridge_vision_config.yaml
   ```

3. In the `vanttec-dev` container, start the vision stack. The procedure is in `visionsystemx/SIM_VISION.md` of the vanttec_usv repository.
