# Ubuntu only; source from the workspace root.
source /home/hanning/anaconda3/etc/profile.d/conda.sh
conda activate planenv
source src/dynamic_obstacle_sim/tools/visual_acceptance_env.bash
export DISPLAY=:1 XAUTHORITY=/run/user/1000/gdm/Xauthority
export PYTHONDONTWRITEBYTECODE=1
export ROS_PACKAGE_PATH="/home/hanning/PX4_Firmware:/home/hanning/PX4_Firmware/Tools/sitl_gazebo:$ROS_PACKAGE_PATH"
source /home/hanning/PX4_Firmware/Tools/setup_gazebo.bash /home/hanning/PX4_Firmware /home/hanning/PX4_Firmware/build/px4_sitl_default
