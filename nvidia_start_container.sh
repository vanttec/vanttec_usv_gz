# Docker x11
xhost +local:docker > /dev/null

sudo docker run -it \
  --net=host \
  --rm \
  --gpus all \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e __NV_PRIME_RENDER_OFFLOAD=1 \
  -e __GLX_VENDOR_LIBRARY_NAME=nvidia \
  -e DISPLAY=$DISPLAY \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -e GZ_PARTITION=vanttec \
  -v ./image_vols/sim_ws:/root/sim_ws \
  usv-gz:latest
# GZ_PARTITION must match gz_partition in visionsystemx sim_vision.launch.py
# (ground-truth buoy poses and Gazebo markers for the vision simulation).
