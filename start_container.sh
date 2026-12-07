# Docker x11
# Container runs as root, so authorize local root (not "docker").
# Requires xorg-xhost on host: sudo pacman -S xorg-xhost
xhost +local:root > /dev/null

sudo docker run -it \
  --net=host \
  --gpus all \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e DISPLAY=$DISPLAY \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -e GZ_PARTITION=vanttec \
  -v "$(cd "$(dirname "$0")" && pwd)/image_files/sim_ws/src/usv_description:/root/sim_ws/src/usv_description" \
  usv-gz:latest \
  bash -c 'source /opt/ros/humble/setup.bash && cd /root/sim_ws &&
           colcon build --packages-select usv_description --symlink-install > /tmp/usv_description_build.log 2>&1 ||
           cat /tmp/usv_description_build.log; cd /root && exec bash'
# GZ_PARTITION must match sim_vision.launch.py gz_partition (ground truth and
# Gazebo markers for visionsystemx). The mount makes model, world and bridge
# changes on the host live without rebuilding the image.
