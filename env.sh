source /opt/ros/jazzy/setup.bash
if [ -f $HOME/livox_ws/install/setup.bash ]; then source $HOME/livox_ws/install/setup.bash; fi
alias lidar-sleep='$HOME/livox_ws/tools/livox_mode sleep'
alias lidar-wake='$HOME/livox_ws/tools/livox_mode normal'
alias lidar-status='$HOME/livox_ws/tools/livox_mode status'
alias livox-viewer='$HOME/opt/Viewer2_2.5.9_Linux/LivoxViewer2.sh'
