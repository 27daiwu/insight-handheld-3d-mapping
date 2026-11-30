# sandbox ROS env: NEVER domain 9 (real camera)
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1
unset RMW_IMPLEMENTATION
export CAP=~/insight-handheld-3d-mapping/capture
export LAB=/tmp/sigabrt_lab
export TOPICS="/camera/camera/color/image_rect_raw/compressed /camera/camera/infra1/image_rect_raw /camera/camera/infra2/image_rect_raw /camera/camera/depth/image_rect_raw /camera/camera/imu /camera/camera/vio_100hz /camera/camera/color/camera_info /camera/camera/infra1/camera_info /camera/camera/infra2/camera_info /tf_static /camera/camera/vio_image /camera/camera/vio_image_cov /camera/camera/vio_status"
if [ "$ROS_DOMAIN_ID" = 9 ]; then echo "refusing domain 9"; return 99 2>/dev/null || exit 99; fi
