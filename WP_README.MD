# TODO
- Update all firmware on dynamixel motors to version 50
- Update all settings on dynamixel motors

# Install instructions for EE484 Turtlebot. 

## Using Raspberry Pi Installer, install Ubuntu 24.04 Operating system.
## Boot the Turtlebot and complete the install of Ubuntu.
## In a terminal run the below commands:

## Added the below line to /boot/firmware/config.txt
usb_max_current_enable=1

## Update the system and install some common tools.
sudo apt update && sudo apt full-upgrade -y

sudo add-apt-repository universe
sudo apt install -y openssh-server git wget gpg curl apt-transport-https plocate terminator locales-all  software-properties-common lsb-release 


## Add the current to dialout to allow access to some hardware.
sudo adduser ${USER} dialout

## Improve boot time and remove some boot errors.
sudo touch /etc/cloud/cloud-init.disabled
sudo mkdir -p /var/lib/apport/autoreport

## Turning off Wi-Fi power save
sudo iwconfig wlan0 power off
sudo reboot now

## Copied PSK to .ssh directory and it to authorized keys
cat ee484_dml_id_ed25519.pub >> authorized_keys
chmod 600 authorized_keys
Added a .bash_aliases file

## From Install ROS Jazzy (https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) ===================================
locale  # check for UTF-8
sudo apt update && sudo apt install locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
locale  # verify settings

sudo apt update && sudo apt install curl -y
export ROS_APT_SOURCE_VERSION=$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

sudo apt update;sudo apt upgrade;sudo apt install ros-jazzy-desktop -y
sudo apt update && sudo apt install ros-dev-tools -y
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source /opt/ros/jazzy/setup.bash

## enable OpenCR hardware access ===================================
wget https://raw.githubusercontent.com/ROBOTIS-GIT/OpenCR/master/99-opencr-cdc.rules
sudo cp ./99-opencr-cdc.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger

## install ros dynamixel ===================================
sudo apt-get install ros-jazzy-dynamixel-sdk*

## Add psk for github access ================================
nano ~/.ssh/config
### Add the below lines with proper indent
Host github.com
  IdentityFile ~/.ssh/ee484_dml_id_ed25519

## Install and Build turtlebot3 packages ===================================
echo "export TURTLEBOT3_MODEL=waffle_pi" >> ~/.bashrc
echo "export LDS_MODEL=LDS-01" >> ~/.bashrc
echo "export ROS_DOMAIN_ID=99" >> ~/.bashrc

sudo apt install ros-jazzy-turtlebot3-msgs -y # TODO this should be in the dependency lists so rosdep installs it. 

source /opt/ros/jazzy/setup.bash
mkdir ~/ros2_ws/src -p
cd ~/ros2_ws/src/
git clone git@github.com:westpoint-robotics/turtlebot3_manipulation.git      # This should pull the default branch of Jazzy.

sudo rosdep init
rosdep update
cd ~/ros2_ws;rosdep install --from-paths src -y --ignore-src

cd ~/ros2_ws && colcon build --symlink-install
echo 'source ~/ros2_ws/install/setup.bash' >> ~/.bashrc
source ~/.bashrc

sudo apt install ros-jazzy-hls-lfcd-lds-driver # TODO add to dependencies so that rosdep installs

## Allow the control loop thread to have real-time priority to avoid jitter.
sudo groupadd realtime          # may already exist
sudo usermod -aG realtime $USER
sudo tee /etc/security/limits.d/realtime.conf <<'EOF'
@realtime soft rtprio 99
@realtime soft priority 99
@realtime soft memlock 102400
@realtime hard rtprio 99
@realtime hard priority 99
@realtime hard memlock 102400
EOF

# Enabling the updating of the code running on the OpenCR Board
# Need arm 32 bit, Pi5 is arm 64
sudo dpkg --add-architecture armhf  
sudo apt-get update  
sudo apt-get install libc6:armhf  
wget https://github.com/ROBOTIS-GIT/OpenCR-Binaries/raw/master/turtlebot3/ROS2/latest/opencr_update.tar.bz2 
tar -xvf opencr_update.tar.bz2

# Update the code
cd ~/opencr_update 
./update.sh /dev/ttyACM0 waffle.opencr

Then tested by holding down SW2 on the OpenCR board for about 3 seconds. Both wheels drove

# Speed Up Boot =======================================
# Find the top 10 items that slow down boot
systemd-analyze blame | head -20

# Disable NetworkManager-wait-online the bigest offender
sudo systemctl disable NetworkManager-wait-online.service
sudo systemctl mask apport.service whoopsie.service   # crash reporting
sudo systemctl mask geoclue.service                   # location services
sudo systemctl disable --now ModemManager

# Create a new custom firmware image to more accurately configure the Pi5 on Boot and speed up boot time:

## Creaet a new configuration file 
cat << 'EOF' > ~/bootconf.txt
[all]
BOOT_UART=1
BOOT_ORDER=0xf14
USB_MSD_PWR_OFF_TIME=0
NET_INSTALL_AT_POWER_ON=0
EOF

## Create custom firmware
LATEST_BIN=$(ls /usr/lib/firmware/raspberrypi/bootloader-2712/default/pieeprom-*.bin | sort | tail -n 1)
rpi-eeprom-config --out ~/pieeprom-custom.bin --config ~/bootconf.txt "$LATEST_BIN"

## Flash the firmware
sudo apt update && sudo apt install -y rpi-eeprom flashrom
sudo rpi-eeprom-update -d -f ~/pieeprom-custom.bin

## Check changes took place
rpi-eeprom-config
### Output should look like:
[all]
BOOT_UART=1
BOOT_ORDER=0xf14
USB_MSD_PWR_OFF_TIME=0
NET_INSTALL_AT_POWER_ON=0

## Run this command to time how long it takes (Currently 27 seconds):
ssh -t user1@192.168.17.158 "sudo reboot" ; sleep 5 ; SECONDS=0 ; until ssh -o ConnectTimeout=1 -o BatchMode=yes user1@192.168.17.158 true 2>/dev/null; do sleep 0.5; done ; echo "SSH ready in ${SECONDS}s"

# Setup environment for multi computer ROS2 using .bashrc on both robot and laptop

## IMPORTANT:
1. The last line can have multiple ip addresses. On the robot the IP addresses should be for your computer, on the laptop the IP addresses should be for the robot. This limits ROS2 network traffic to be only between the two. Avoids driving someone elses robot.

2. The ROS_DOMAIN should be your Turtlebot number. It should not be 99.

## On the robot:
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
export LDS_MODEL=LDS-01
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=99
export ROS_STATIC_PEERS='10.212.1.22;192.168.17.111'

## On the Laptop:
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
export LDS_MODEL=LDS-01
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=99
export ROS_STATIC_PEERS='10.212.1.22;192.168.17.158'

## Disable Powersave on the wifi adapter. This is important as it will go to sleep and interfere with network traffic.
sudo nmcli connection modify BELKIN24 802-11-wireless.powersave 2
sudo reboot

# Dynamixel Wizard Info:
- For filtering on Control Table use:
model num,firmw,id,baud,return delay,drive mode,operating,protoc



# TEST DRIVE AND MANIPULATOR Actuators
## On the Turtlebot run
ros2 launch turtlebot3_manipulation_bringup hardware.launch.py

## On the Laptop run

### To test motor Drive:
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/TwistStamped "{header: {stamp: now}, twist: {angular: {z: 0.5}}}"

### To test manipulator and MoveIt
ros2 launch turtlebot3_manipulation_moveit_config move_group.launch.py

# Changed the SSH banner and MOTD for EE484

## Disable MOTD for SSH connections
sudo sed -i 's/^\(session\s\+optional\s\+pam_motd\.so.*\)/# \1/' /etc/pam.d/sshd
sudo systemctl disable --now motd-news.timer
sudo systemctl restart ssh

## Add EE484 Banner
sudo cp ee484-banner.sh /etc/profile.d/ee484-banner.sh
sudo chmod 644 /etc/profile.d/ee484-banner.sh
sudo sshd -t && sudo systemctl restart ssh


# To limit log messages to warn and error in the terminal add this to .bashrc or alias file:
ros2() {
  if [[ "$1" == "launch" ]]; then
    shift
    command ros2 launch "$@" 2>&1 | grep --line-buffered -v "\[INFO\]"
  elif [[ "$1" == "run" ]]; then
    shift
    command ros2 run "$@" --ros-args --log-level WARN
  else
    command ros2 "$@"
  fi
}

## To also hide the known harmless warnings listed below, replace the grep in the launch line with:
command ros2 launch "$@" 2>&1 | grep --line-buffered -v -E "\[INFO\]|SEVERE WARNING!!! A namespace collision|did not fill out the 'planner_id'"


# Launch output: warnings that were fixed and warnings that are safe to ignore

## Fixed (should no longer appear after a rebuild)
- arm_controller: 'open_loop_control' parameter is deprecated
  - Replaced with 'interpolate_from_desired_state: true' in hardware_controller_manager.yaml and gazebo_controller_manager.yaml.
- diff_drive_controller: has_jerk_limits parameter is deprecated
  - Removed has_jerk_limits, max_jerk and min_jerk from hardware_controller_manager.yaml. Jerk is still unlimited.
  - Do not add back max_jerk/min_jerk of 0.0 without has_jerk_limits: a jerk limit of zero stops the base from moving.
- move_group: Resolution not specified for Octomap / No 3D sensor plugin(s) defined for octomap updates
  - Added turtlebot3_manipulation_moveit_config/config/sensors_3d.yaml, which declares a no-op sensor. The robot has no 3D camera, so MoveIt does not build an octomap.
  - A "No sensor plugin specified for octomap updater none; ignoring" message may still appear. It is harmless.

## Safe to ignore
- diff_drive_controller: Velocity command timed out. Braking.
  - Normal when nothing has published to /cmd_vel for 0.5 s (cmd_vel_timeout), e.g. at startup or after teleop stops.
  - Only a problem if it appears while driving: check the publisher sends TwistStamped (use_stamped_vel: true) at more than 2 Hz.
- rviz2: class_loader SEVERE WARNING!!! A namespace collision has occurred ... InteractiveMarkerDisplay
  - Known MoveIt/RViz packaging issue. Both copies of the plugin are identical; interactive markers work normally.
- move_group: The planner plugin did not fill out the 'planner_id' field of the MotionPlanResponse
  - OMPL in MoveIt 2.12 does not report the planner ID back. MoveIt fills it in from the request; planning is unaffected.

## MoveIt launch file
- move_group.launch.py (formerly move_group2.launch.py) uses MoveItConfigsBuilder with the Jazzy MoveIt defaults. The old hand-written move_group.launch.py used Humble parameter names and was removed.
- New files (such as sensors_3d.yaml) are only installed after a rebuild, even with --symlink-install:
cd ~/ros2_ws && colcon build --symlink-install --packages-select turtlebot3_manipulation_bringup turtlebot3_manipulation_moveit_config


# ================================================================
# ================================================================
# To Clean Image for distro:
1. Remove home access point 
2. Delete contents in ~/.ssh folder
3. Delete .bash_aliases file
4. Delete ros2_ws ??





# ---------------------------------------------
# Problems

[ros2_control_node-1] [WARN] [1796522329.640760553] [controller_manager]: Could not enable FIFO RT scheduling policy: with error number <1>(Operation not permitted). See [https://control.ros.org/master/doc/ros2_control/controller_manager/doc/userdoc.html] for details on how to enable realtime scheduling.

[ros2_control_node-1] [FATAL] [1796522329.943880309] [turtlebot3_manipulation]: Not connected manipulator
[ros2_control_node-1] [ERROR] [1796522329.944049980] [controller_manager]: Failed to initialize hardware 'TurtleBot3ManipulationSystem'
[ros2_control_node-1] [WARN] [1796522329.944204765] [controller_manager]: System hardware component 'TurtleBot3ManipulationSystem' from plugin 'turtlebot3_manipulation_hardware/TurtleBot3ManipulationSystemHardware' failed to initialize.
[ros2_control_node-1] [WARN] [1796522332.954683405] [controller_manager]: Could not load and initialize hardware. Please check previous output for more details. After you have corrected your URDF, try to publish robot description again.
[ros2_control_node-1] [WARN] [1796522332.965213266] [controller_manager]: Waiting for data on 'robot_description' topic to finish initialization




# ================================================================
# ================================================================
PROBLEM: STACK SMASH
[ros2_control_node-1] [ERROR] [DynamixelSDKWrapper] [TxRxResult] There is no status packet!
[ros2_control_node-1] [ERROR] [DynamixelSDKWrapper] [TxRxResult] There is no status packet!
[ros2_control_node-1] [ERROR] [1796522707.235868541] [turtlebot3_manipulation]: Can't control joints
[ros2_control_node-1] [ERROR] [DynamixelSDKWrapper] [TxRxResult] There is no status packet!
[ros2_control_node-1] *** stack smashing detected ***: terminated
[spawner-3] [WARN] [1796522717.176131998] [spawner_joint_state_broadcaster]: Failed getting a result from calling /controller_manager/switch_controller in 10.0. (Attempt 1 of 3.)
[spawner-3] [WARN] [1796522727.209844918] [spawner_joint_state_broadcaster]: Failed getting a result from calling /controller_manager/switch_controller in 10.0. (Attempt 2 of 3.)
[spawner-3] [WARN] [1796522737.244880022] [spawner_joint_state_broadcaster]: Failed getting a result from calling /controller_manager/switch_controller in 10.0. (Attempt 3 of 3.)
[ERROR] [ros2_control_node-1]: process has died [pid 2039, exit code -11, cmd '/opt/ros/jazzy/lib/controller_manager/ros2_control_node --ros-args --params-file /tmp/launch_params_qhjpighr --params-file /home/user1/ros2_ws/install/turtlebot3_manipulation_bringup/share/turtlebot3_manipulation_bringup/config/hardware_controller_manager.yaml'].
[spawner-3] Traceback (most recent call last):
[spawner-3]   File "/opt/ros/jazzy/lib/controller_manager/spawner", line 33, in <module>
[spawner-3]     sys.exit(load_entry_point('controller-manager==4.50.0', 'console_scripts', 'spawner')())
[spawner-3]              ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
[spawner-3]   File "/opt/ros/jazzy/lib/python3.12/site-packages/controller_manager/spawner.py", line 552, in main
[spawner-3]     ret = switch_controllers(
[spawner-3]           ^^^^^^^^^^^^^^^^^^^
[spawner-3]   File "/opt/ros/jazzy/lib/python3.12/site-packages/controller_manager/controller_manager_services.py", line 303, in switch_controllers
[spawner-3]     return service_caller(
[spawner-3]            ^^^^^^^^^^^^^^^
[spawner-3]   File "/opt/ros/jazzy/lib/python3.12/site-packages/controller_manager/controller_manager_services.py", line 164, in service_caller
[spawner-3]     raise RuntimeError(
[spawner-3] RuntimeError: Could not successfully call service /controller_manager/switch_controller after 3 attempts.
[ERROR] [spawner-3]: process has died [pid 2041, exit code 1, cmd '/opt/ros/jazzy/lib/controller_manager/spawner joint_state_broadcaster --controller-manager /controller_manager --ros-args'].

