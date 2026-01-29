轮式机器人使用说明

1.使能

roscore
cd /home/agx01/q2_robot_ws/src/q2_robot
git checkout dev-q2w
./start_motor_master.bash

git checkout dev-q2w-PT 力控

2.初始化
cd /home/agx01/q2_robot_ws/src/q2_robot
./data_g.bash 
ctrl + c 

3.启动相机
（cd /media/nvme/yolo+6D/ultralytics
conda env list
conda activate /media/nvme/conda-envs/yolo_env
python run_wujian_you.py）


cd /media/nvme/yolo+6D/acrous
conda activate yolo
python aruco.py

docker exec -it QJ2M bash
cd home/robot_arm_v2/
source ./devel/setup.bash
rosrun robot_control rrt_test   RRT 默认
rosrun robot_control rrt_test 1  RRT* 规划时间长，路径最短
rosrun robot_control rrt_test 2   RRT-c 规划时间最短

4.启动rviz :root@agx01-desktop下
xhost +   
docker exec -it QJ2M bash
cd wheel_robot/src/robot_control/steps/
./rviz_sim.sh


5.启动全身控制
docker exec -it QJ2M bash
cd home/wheel_robot/
catkin_make -j32
source ./devel/setup.bash
rosrun robot_control whole_circle   实机运行
rosrun robot_control whole_circle 1 实机仿真
rosrun robot_control whole_circle 2 纯仿真

5.启动夹抓
docker exec -it QJ2M bash
cd /home/robot_arm_v2/
catkin_make
source devel/setup.bash
rosrun dh_gripper_control dh_getState 1

6.底盘手柄控制
启动地盘
        cd /home/agx01
        ./start_dipan.sh
        输入密码123
启动手柄
cd /home/agx01
rosrun joy joy_node

cd /home/agx01/catkin_ws
catkin_make
source ./devel/setup.bash
rosrun teleop_joy teleop_joy_cmdvel.py
手柄控制之前要先按START按钮
左边旋转按钮表示前后左右移动，右边旋转按钮表示原地宣战