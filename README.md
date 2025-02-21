1. Ubuntu 22.04 Jammy Jellyfish
https://releases.ubuntu.com/jammy/

source /opt/ros/humble/setup.bash
cd Bproject
. install/setup.bash

sudo apt update && sudo apt upgrade
sudo rosdep init
sudo rosdep update
sudo apt install ros-humble-xacro
sudo apt install ros-humble-joint-state-publisher ros-humble-joint-state-publisher-gui
sudo apt install ros-humble-ros2-control ros-humble-ros2-controllers
sudo apt install ros-humble-rplidar-ros
sudo apt-get install libserial-dev
sudo apt install ros-humble-twist-mux
sudo apt install ros-humble-slam-toolbox
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup
thêm user vào nhóm dialout:
sudo usermod -aG dialout ${whoami}

SSH:
Raspberry Pi:
sudo systemctl enable ssh
sudo systemctl start ssh
sudo systemctl status ssh
hostname -I	→	192.168.73.174 
PC:
ssh Client_name@Client_IP_address
sudo shutdown -h now

github:
cd Bproject
git init
echo "build/" >> .gitignore
echo "install/" >> .gitignore
echo "log/" >> .gitignore
echo "*.pyc" >> .gitignore
git add .
git commit -m "Initial commit"
git remote add origin https://github.com/fawkes2902/Bproject.git
git branch -M main
git push -u origin main

git pull origin main # Kéo code mới nhất về máy 
# Chỉnh sửa code, commit thay đổi 
git add .   
git add src
git commit -m "Update feature X" 
git push origin main # Đẩy code lên GitHub

# backup
mkdir -p ~/backup_bproject
mv src/ugv24 ~/backup_bproject/
mv src/ugv24_firmware ~/backup_bproject/

# remove temporary file
rm -rf build install log && git clean -fd

# pull code
git pull origin main

# restore backup file
cp -r ~/backup_bproject/* src/
2. ROS2 humble hawskbill
https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html

3. Gazebo classic 11
https://classic.gazebosim.org/

4. Build package:
colcon build –symlink-install --packages-select ugv24

5. Ros2 control
- Install ros2_control:
sudo apt install ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-gazebo-ros2-control
- Giới thiệu về ros2 control (Official link): https://control.ros.org/rolling/doc/getting_started/getting_started.html
- Giới thiệu nhanh tổng quan về ros2 control và ví dụ trong mô phỏng cho người mới:
	+ Vid: https://www.youtube.com/watch?v=4QKsDf1c4hc&list=PLunhqkrRNRhYAffV8JDiFOatQXuU-NnxT&index=12
	+ Bài viết: https://articulatedrobotics.xyz/tutorials/mobile-robot/applications/ros2_control-concepts/
- Giới thiệu kỹ hơn về ros2 control và thực hành với hardware interface tự viết:
	+ Vid: https://www.youtube.com/watch?v=4VVrTCnxvSw&list=PLunhqkrRNRhYAffV8JDiFOatQXuU-NnxT&index=15
	+ Bài viết: https://articulatedrobotics.xyz/tutorials/mobile-robot/applications/ros2_control-real/

- Hướng dẫn về Hardware interface (official link): https://control.ros.org/humble/doc/ros2_control/hardware_interface/doc/hardware_components_userdoc.html
- Code mẫu robot dùng diff drive: https://github.com/joshnewans/articubot_one/tree/c75cf3360e4574ff40aa6438c07739389ad3f8ed
- Code hardware interface cho diff drive:
https://github.com/joshnewans/diffdrive_arduino
- Một bản code khác về hardware interface (tham khảo):
https://github.com/dynamixel-community/dynamixel_hardware/tree/foxy


6. Launch
ros2 launch ugv24 launch_robot.launch.py use_sim_time:=true

7. rqt_graph
https://docs.ros.org/en/humble/Tutorials/Beginner-CLI-Tools/Using-Rqt-Console/Using-Rqt-Console.html

8. ros2 doctor (might not need)
https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Getting-Started-With-Ros2doctor.html

9. gazebo_ros2_control
sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control

10. micro ROS
https ://www.youtube.com/watch?v=SV7DeB7kDZs&list=WL&index=1&t=733s 
(OR https://www.youtube.com/watch?v=SV7DeB7kDZs)

Run micro ROS:
creat agent: ros2 run micro_ros_setup create_agent_ws.sh
build agent: ros2 run micro_ros_setup build_agent.sh
dry run: ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0

11. Ros2bag_editor (might not need)
https://github.com/alesof/rosbag2_editor
usr/bin/ 
./ros2bag_editor

12. Chạy kiểm tra
- Build đủ các phụ trợ cần thiết 
- Trỏ tới workspace1 
- Source file
- Chạy micro ROS (nếu cần kiểm tra Node tự viết)
- Chạy mô phỏng: ros2 launch ugv24 launch_sim.launch.py world:=./src/ugv24/worlds/w3.world
(Node e_ackermann_node đang được khai báo chạy trong file launch: rsp.launch.py)
- Rviz2: rviz2
- slam_toolbox: ros2 launch ugv24 online_async_launch.py
- navigation2: ros2 launch ugv24 navigation_launch.py

13. libserial
sudo apt-get install libserial-dev

14. Write a hardware interface
- header file
- src file
- xml file to register
- CmakeList.txt





