/*
ompl库实现 RRT、RRT*、RRTConnect 测试代码
isValid为自定义的碰撞检测函数
RRT*是优化的路径，可以设置优化目标，默认用 “路径长度最小化” 作为优化目标

规划时间越长，RRT*的路径越好 ob::PlannerStatus solved = ss.solve(5.0);

设置边界和位姿采样器 space->setBounds(bounds);
通过自定义位姿采样器 BoundedSE3Sampler 设置采样的范围
经验正，若终点不在采样范围，规划的路径前面会在范围内，后面几个点会为了到达终点而超出范围
目前设置的边界是起点到终点构成的长方体，加上了一点余量，采样姿态限制是在起点和终点之间变化

可视化：显示模型
在rviz中 fixed frame 选择 world, 添加MarkerArray， topic 选择 /rrt_path_mesh
docker需要在内部启动rviz，否则无法显示

规划思路：
考虑了抓取物体，夹抓，相机的碰撞检测
经实际验证，当物体靠近箱子边缘时候由于考虑了物体和箱子的碰撞很容易检测到终点是碰撞的求不出来解
第一步先判断终点夹抓、相机是否与箱子碰撞。将终点改为箱子的中心且姿态固定，在规划后的路径中加上一个终点即可，这样可以避免在终点物体和箱子的碰撞

rrt规划失败：初始距离货架太近，开始就检测到碰撞，机器人初始位置距离货架远一点，求解不出来机器人向后移动

*/
#include "robot_control/robot_control.h"

#define GREEN "\033[32m"
#define RESET "\033[0m"


Eigen::VectorXd camera_data =
    (Eigen::VectorXd(6) << 0, 0.1, 1, 0, 0, M_PI_2).finished();
int camera_flag1 = 0;
int camera_flag2 = 0;
int camera_flag_hj = 0;
int camera_flag_goal = 0;
int camera_flag_goal_1 = -1;
int camera_flag_goal_2 = 0;
int camera_flag_goal_3 = 0;
// Vector4d camera_hj(0, 0, 0, 1);
// Vector4d camera_box(0, 0, 0, 1);
// Vector4d camera_goal(0, 0, 0, 1);
// Vector4d camera_base_hj(0, 0, 0, 1);
// Vector4d camera_base_box(0, 0, 0, 1);
// Vector4d camera_base_goal(0, 0, 0, 1);
Eigen::Matrix4d camera_hj = Eigen::Matrix4d::Identity();
Eigen::Matrix4d camera_goal = Eigen::Matrix4d::Identity();
Eigen::Matrix4d camera_box = Eigen::Matrix4d::Identity();
Eigen::Matrix4d camera_base_hj = Eigen::Matrix4d::Identity();
Eigen::Matrix4d camera_base_box = Eigen::Matrix4d::Identity();
Eigen::Matrix4d camera_base_goal = Eigen::Matrix4d::Identity();

Vector3d z_wt(0.07, 0.155, 0.06);

//ros2话题发布订阅结构体
class TopicSubscribe01 : public rclcpp::Node
{
public:
    // 构造函数
    TopicSubscribe01(std::string name) : Node(name)
    {
        RCLCPP_INFO(this->get_logger(), "节点 %s 已启动", name.c_str());
        
        sub = this->create_subscription<std_msgs::msg::Float64MultiArray>(
            "/aruco_poses", 1, 
            [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
                this->callback(msg);
            }
        );

        sub2 = this->create_subscription<std_msgs::msg::Float64MultiArray>(
            "/gripper_det_box", 1, 
            [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
                this->callback2(msg);
            }
        );
        marker_pub = this->create_publisher<visualization_msgs::msg::MarkerArray>("rrt_path_mesh", 1);

        path_pub = this->create_publisher<nav_msgs::msg::Path>("/rrt_path", 1);

        camera_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>("/get_camera_data", 1);

        Wheel_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>("/Wheel_data", 1);
    }

// private:
    // 成员变量
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr camera_pub;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr Wheel_pub;

    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub2;

    // 回调函数
    void callback(const std_msgs::msg::Float64MultiArray::SharedPtr& msg) {
        // 检查是否有16个数据（每8位表示一个物体）# (x,y,z,w)
        if (msg->data.size() == 16 && msg->data[7] == 23 && msg->data[15] == 33 && camera_flag_goal == 0)
        {
            
            printf("Received 16 numbers, camera_flag_goal set to 1");

            // ⚠️ Eigen 四元数顺序是 (w, x, y, z)
            Eigen::Quaterniond q(msg->data[6], msg->data[3], msg->data[4], msg->data[5]);
            q.normalize();  
            // 3. 填充齐次矩阵
            camera_box.block<3,3>(0,0) = q.toRotationMatrix();
            camera_box.block<3,1>(0,3) = Eigen::Vector3d(msg->data[0], msg->data[1], msg->data[2]);
            
            Eigen::Quaterniond q2(msg->data[6], msg->data[3], msg->data[4], msg->data[5]);
            q2.normalize();  
            // 3. 填充齐次矩阵
            camera_hj.block<3,3>(0,0) = q2.toRotationMatrix();
            camera_hj.block<3,1>(0,3) = Eigen::Vector3d(msg->data[0], msg->data[1], msg->data[2]);
            camera_flag_goal = 1;
            
        }else if(msg->data.size() == 16 && msg->data[7] == 33 && msg->data[15] == 23 && camera_flag_goal == 0){

            printf("Received 16 numbers, camera_flag_goal set to 1");
       
            // ⚠️ Eigen 四元数顺序是 (w, x, y, z)
            Eigen::Quaterniond q(msg->data[6], msg->data[3], msg->data[4], msg->data[5]);
            q.normalize();  
            // 3. 填充齐次矩阵
            camera_hj.block<3,3>(0,0) = q.toRotationMatrix();
            camera_hj.block<3,1>(0,3) = Eigen::Vector3d(msg->data[0], msg->data[1], msg->data[2]);
            
            Eigen::Quaterniond q2(msg->data[6], msg->data[3], msg->data[4], msg->data[5]);
            q2.normalize();  
            // 3. 填充齐次矩阵
            camera_box.block<3,3>(0,0) = q2.toRotationMatrix();
            camera_box.block<3,1>(0,3) = Eigen::Vector3d(msg->data[0], msg->data[1], msg->data[2]);
            camera_flag_goal = 1;
        }

    }

    //每个物体设置不同的抓取偏置和碰撞体
    void callback2(const std_msgs::msg::Float64MultiArray::SharedPtr& msg) {
        // 检查是否有16个数据（每8位表示一个物体）
        if (msg->data.size() >= 8 && camera_flag_goal_1 == -1)
        {
            printf("Received 4 numbers, camera_flag_goal set to 1");
            

            if(msg->data[7] == 0){
                z_wt << 0.07, 0.06, 0.08;
                msg->data[0] = msg->data[0] - 0.015;
                cout << "00000000 = \n" << camera_goal << endl;
                msg->data[2] = msg->data[2] + 0.03;///
            }
            if(msg->data[7] == 1){
                z_wt << 0.07, 0.07, 0.08;
                msg->data[0] = msg->data[0] - 0.01;
                cout << "1111111111 = \n" << camera_goal << endl;
                // camera_goal[2] = camera_goal[2] - 0.005;
            }
            if(msg->data[7] == 2){
                z_wt << 0.07, 0.155, 0.08;
                msg->data[0] = msg->data[0] - 0.01;
                msg->data[2] = msg->data[2] - 0.015;
                cout << "2222222222 = \n" << camera_goal << endl;
            }
            if(msg->data[7] == 3){
                z_wt << 0.07, 0.11, 0.08;
                msg->data[0] = msg->data[0] - 0.01;
                // msg->data[2] = msg->data[2] - 0.005;
                cout << "33333333333 = \n" << camera_goal << endl;
            }
            if(msg->data[7] == 4){
                z_wt << 0.08, 0.14, 0.08;
                msg->data[0] = msg->data[0] - 0.01;
                // msg->data[2] = msg->data[2] - 0.005;
                cout << "44444444444 = \n" << camera_goal << endl;
            }
            if(msg->data[7] == 5){
                z_wt << 0.07, 0.06, 0.08;
                msg->data[0] = msg->data[0] - 0.01;
                msg->data[2] = msg->data[2] - 0.0;
                cout << "555555555555 = \n" << camera_goal << endl;
            }
            if(msg->data[7] == 6){
                z_wt << 0.08, 0.12, 0.1;
                msg->data[0] = msg->data[0] - 0.01;
                // msg->data[2] = msg->data[2] - 0.005;
                cout << "666666666666 = \n" << camera_goal << endl;
            }
            if(msg->data[7] == 7){
                z_wt << 0.11, 0.17, 0.1;
                msg->data[0] = msg->data[0] - 0.01;
                // msg->data[2] = msg->data[2] - 0.005;
                cout << "777777777777 = \n" << camera_goal << endl;
            }
            if(msg->data[7] == 8){
                z_wt << 0.08, 0.11, 0.09;
                msg->data[0] = msg->data[0] - 0.01;
                // msg->data[2] = msg->data[2] - 0.02;
                cout << "88888888888888 = \n" << camera_goal << endl;
            }

            // ⚠️ Eigen 四元数顺序是 (w, x, y, z)
            Eigen::Quaterniond q(msg->data[6], msg->data[3], msg->data[4], msg->data[5]);
            q.normalize();  
            // 3. 填充齐次矩阵
            camera_goal.block<3,3>(0,0) = q.toRotationMatrix();
            camera_goal.block<3,1>(0,3) = Eigen::Vector3d(msg->data[0], msg->data[1], msg->data[2]);

            camera_flag_goal_1 = msg->data[3];
            
        }
    }

};

int main(int argc, char** argv)
{

    rclcpp::init(argc, argv);
    setlocale(LC_ALL,"");
    auto nh = std::make_shared<TopicSubscribe01>("ompl_rrt_se3_demo");
    rclcpp::Logger logger = nh->get_logger();

    rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);

    //启用多线程
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(nh);
    // 在单独的线程中启动执行器
    std::thread spin_thread([&executor]() {
        executor.spin();
    });

    RCLCPP_INFO(logger, "Async spinner started in separate thread");


    const char* urdf_path = getenv("URDF_2W");
    // ROBOT_CONTROL::robot_control robot(urdf_path,"base_link","arml_7","armr_7");
    // ROBOT_CONTROL::robot_control robot(urdf_path,"base_link","l_arm_Link7_tool","r_arm_Link7_tool");
    ROBOT_CONTROL::robot_control robot(urdf_path,"base_link","l_arm_Link7_tool","r_arm_Link7_tool","body-4-link");
    //相机坐标变换用
    ROBOT_CONTROL::robot_control robot_camera(urdf_path,"base_link","neck_3","neck_3");

    Eigen::VectorXd joint_r_initial(11), joint_l_initial(11), joint_head_initial(7);
    def_msgs::Pose pose;
    def_msgs::Pose pose_head;

    // Gripper_DataPub data_pub;
    
    // if (!data_pub.init()) {
    //     RCLCPP_ERROR(logger, "夹爪初始化失败");
    //     return 1;
    // }
    // RCLCPP_INFO(logger, "夹爪初始化成功");

    // data_pub.doubleDH(1000, 1000);

    // 箱子
    double L = 0.35, W = 0.52, H = 0.15;
    double tb = 0.01;

    // 货架
    double L_hj = 0.6, W_hj = 2, H_hj = 0.06;
    double L_hj2 = 0.01, W_hj2 = 2, H_hj2 = 2;

    Eigen::Matrix4d T_box;
    T_box <<
        0.000, -1.000, -0.000, -0.04,
        -0.000, -0.000,  1.000, 0.004,
        -1.000, -0.000, -0.000,  0.013 - L/2,
        0.000,  0.000,  0.000,  1.000;
    
    Eigen::Matrix4d T_hj;
    T_hj <<
        0.000, -1.000, -0.000, -0.0,
        -0.000, -0.000,  1.000, 0.523,
        -1.000, -0.000, -0.000,  -0.3,
        0.000,  0.000,  0.000,  1.000;

    istest = 0;  
    ctrl_mode = robot_ctrl;

    // 检查是否有输入参数
    if(argc > 1) {
        // 将第一个参数转换为整数
        int a = atoi(argv[1]);
        if(a == 1){
            istest = 0;
            ctrl_mode = rviz_ctrl;
            RCLCPP_INFO(logger, "运行在仿真模式");
        } else if(a == 2){
            istest = 1;
            ctrl_mode = rviz_ctrl;
            RCLCPP_INFO(logger, "运行在测试模式");
        }
    }
    string input;
    while(rclcpp::ok()){
        int flag_step = 0;
        RCLCPP_INFO(logger, GREEN "input step numble............." RESET);
        std::getline(std::cin, input);
        flag_step = std::stoi(input);
        // cout << "flag_step = " << flag_step << endl;
        if (flag_step == -1)
        {
            rclcpp::shutdown();
            return 0;
        }else if (flag_step == 1)
        {
            //底盘移动到第二层适合右臂抓取位置
            RCLCPP_INFO(logger, GREEN "step11111111....." RESET);
        }else if (flag_step == 2)
        {
            //右臂抓取
            RCLCPP_INFO(logger, GREEN "step22222222....." RESET);
        }else if (flag_step == 3)
        {   
            //底盘移动到第二层适合左臂抓取位置
            RCLCPP_INFO(logger, GREEN "step33333333....." RESET);
        }else if (flag_step == 4)
        {
            //左臂抓取
            RCLCPP_INFO(logger, GREEN "step444444444....." RESET);
        }else if (flag_step == 5)
        {
            //底盘移动到适合右臂放置位置
            RCLCPP_INFO(logger, GREEN "step5555555555....." RESET);
        }else if (flag_step == 6)
        {
            //右臂放置
            RCLCPP_INFO(logger, GREEN "step666666....." RESET);
        }else if (flag_step == 7)
        {
            //底盘移动到适合左臂放置位置
            RCLCPP_INFO(logger, GREEN "step7777777777....." RESET);
        }else if (flag_step == 8)
        {
            //左臂放置
            RCLCPP_INFO(logger, GREEN "step88888888888....." RESET);
        }else if (flag_step == 9)
        {
            //底盘移动到第二层适合右臂抓取位置
            RCLCPP_INFO(logger, GREEN "step999999999999....." RESET);
        }else if (flag_step == 10)
        {
            //右臂抓取，同步骤2
            RCLCPP_INFO(logger, GREEN "step10....." RESET);
        }else if (flag_step == 11)
        {
            //底盘移动到适合右臂放置位置，同步骤5
            RCLCPP_INFO(logger, GREEN "step11....." RESET);
        }else if (flag_step == 12)
        {
            //右臂放置，同步骤6
            RCLCPP_INFO(logger, GREEN "step12....." RESET);
        }
/////////////////////////搬运箱子       
        
        else if (flag_step == 13)
        {
            //拿箱子
            RCLCPP_INFO(logger,"%sflag_step = %d%s",GREEN, flag_step, RESET);
        }else if (flag_step == 14)
        {
            //底盘移动得到桌子B适合放箱子位置
            RCLCPP_INFO(logger,"%sflag_step = %d%s",GREEN, flag_step, RESET);
        }else if (flag_step == 15)
        {
            //放箱子
            RCLCPP_INFO(logger,"%sflag_step = %d%s",GREEN, flag_step, RESET);
        }
        /////////////////////////第二层抓取完成，抓取第一层
        else if (flag_step == 16)
        {
            //底盘移动到第一层适合右臂抓取位置
            RCLCPP_INFO(logger,"%sflag_step = %d%s",GREEN, flag_step, RESET);
        }else if (flag_step == 17)
        {
            //右臂第一层抓取
            RCLCPP_INFO(logger,"%sflag_step = %d%s",GREEN, flag_step, RESET);
        }else if (flag_step == 18)
        {   
            //底盘移动到第二层适合左臂抓取位置
            RCLCPP_INFO(logger,"%sflag_step = %d%s",GREEN, flag_step, RESET);
        }else if (flag_step == 19)
        {
            //左臂第一层抓取
            RCLCPP_INFO(logger,"%sflag_step = %d%s",GREEN, flag_step, RESET);
        }else if (flag_step == 20)
        {
            //底盘移动到适合右臂放置位置 同步骤5
            RCLCPP_INFO(logger,"%sflag_step = %d%s",GREEN, flag_step, RESET);
        }else if (flag_step == 21)
        {
            //右臂放置，同步骤6
            RCLCPP_INFO(logger,"%sflag_step = %d%s",GREEN, flag_step, RESET);
        }else if (flag_step == 22)
        {
            //底盘移动到适合左臂放置位置 同步骤7
            RCLCPP_INFO(logger,"%sflag_step = %d%s",GREEN, flag_step, RESET);
        }else if (flag_step == 23)
        {
            //左臂放置 同步骤8
            RCLCPP_INFO(logger,"%sflag_step = %d%s",GREEN, flag_step, RESET);
        }else if (flag_step == 24)
        {
            //底盘移动到第一层适合右臂抓取位置
            RCLCPP_INFO(logger,"%sflag_step = %d%s",GREEN, flag_step, RESET);
        }else if (flag_step == 25)
        {
            //右臂第一层抓取，同步骤14
            RCLCPP_INFO(logger,"%sflag_step = %d%s",GREEN, flag_step, RESET);
        }else if (flag_step == 26)
        {
            //底盘移动到适合右臂放置位置，同步骤5
            RCLCPP_INFO(logger,"%sflag_step = %d%s",GREEN, flag_step, RESET);
        }else if (flag_step == 27)
        {
            //右臂放置，同步骤6
            RCLCPP_INFO(logger,"%sflag_step = %d%s",GREEN, flag_step, RESET);
        }
    
        //视觉
        switch (flag_step) {
        //底盘移动到第二层右臂抓取位置
        case 1:
        {
            if(istest == 1){
                joint_r_initial << 0, 0, 0, 0,    -0.85, -0.23, 0.06, 1.75, -1.37, 0.08, -0.67;
                joint_l_initial << 0, 0, 0, 0,    -0.85, -0.23, 0.06, 1.75, -1.37, 0.08, -0.67;
                joint_head_initial << 0, 0, 0, 0,    0, -M_PI*0/180, 0; 

                // ⚠️ Eigen 四元数顺序是 (w, x, y, z)
                Eigen::Quaterniond q(0.5, 0.5, -0.5, -0.5);
                q.normalize();  
                // 3. 填充齐次矩阵
                Eigen::Matrix3d m1 = rpy2rotationMatrix(-M_PI*90/180, M_PI*0/180, M_PI*90/180); //ypr
                camera_hj.block<3,3>(0,0) = m1;
                camera_hj.block<3,1>(0,3) = Eigen::Vector3d(0.3 + 0.04, 0.199924, -0.546252);
                
            }else{
                sensor_msgs::msg::JointState JointState;
                robot.getCurrentState(JointState);
                Getpos(JointState, joint_l_initial, joint_r_initial, joint_head_initial);

                camera_flag_hj = 1;
                while(rclcpp::ok()){
                    if (camera_flag_hj == -1)
                    {
                        sleep(1);
                        cout << "camera_hj = \n" << camera_hj << endl;
                        // cout << "camera_box = \n" << camera_box << endl;
                        // cout << "camera_goal = \n" << camera_goal << endl;
                        break;
                    }else
                    {
                        // RCLCPP_INFO(logger, "wait for camera data .....");
                        sleep(0.1);
                    }
                }
            }
            //转换到中心点
            // camera_box = camera_box * T_box;
            camera_hj = camera_hj * T_hj;
            //頭部坐標系
            cout << "camera_hj = \n" << camera_hj << endl;
            // cout << "camera_box = \n" << camera_box << endl;

            //基坐標系
            robot_camera.kdl_fk(joint_head_initial, pose_head, left_arm);
            pose_cout("pose_head", pose_head);

            camera_base_hj = pose_head.T * camera_hj;
            cout << "camera_base_hj = \n" << camera_base_hj << endl;

            Eigen::Vector3d t = camera_base_hj.block<3,1>(0,3);
            Eigen::Matrix3d R = camera_base_hj.block<3,3>(0,0);
            Eigen::Quaterniond q(R); q.normalize();   
            
            std_msgs::msg::Float64MultiArray msg_wheel;
            msg_wheel.data.resize(8);
            msg_wheel.data[0] = t.x();
            msg_wheel.data[1] = t.y();
            msg_wheel.data[2] = t.z();
            msg_wheel.data[3] = q.x();
            msg_wheel.data[4] = q.y();
            msg_wheel.data[5] = q.z();
            msg_wheel.data[6] = q.w();
            msg_wheel.data[7] = 1;

            nh->Wheel_pub->publish(msg_wheel);
            break;
        }
        case 2:
            //右臂抓取
        {
            if(istest == 1){

                joint_r_initial << 0, 0, 0, 0,    -0.85, -0.23, 0.06, 1.75, -1.37, 0.08, -0.67;
                joint_l_initial << 0, 0, 0, 0,    -0.85, -0.23, 0.06, 1.75, -1.37, 0.08, -0.67;
                joint_head_initial << 0, 0, 0, 0,    0, -M_PI*0/180, 0;
                
                // ⚠️ Eigen 四元数顺序是 (w, x, y, z)
                Eigen::Quaterniond q(0.5, 0.5, -0.5, -0.5);
                q.normalize();  
                // 3. 填充齐次矩阵
                Eigen::Matrix3d m1 = rpy2rotationMatrix(-M_PI*90/180, M_PI*0/180, M_PI*90/180); //ypr
                camera_hj.block<3,3>(0,0) = m1;
                camera_hj.block<3,1>(0,3) = Eigen::Vector3d(0.3 + 0.04, 0.199924, -0.546252);
                
                Eigen::Quaterniond q2(0.5, 0.5, -0.5, -0.5);
                Eigen::Matrix3d m2 = rpy2rotationMatrix(-M_PI*90/180, M_PI*0/180, M_PI*90/180); //ypr
                camera_box.block<3,3>(0,0) = m2;
                camera_box.block<3,1>(0,3) = Eigen::Vector3d(0.3 + 0.04, 0.0793703, -0.380317-0.078);
                cout << "camera_box..................................... = \n" << camera_box << endl;
                Eigen::Quaterniond q3(1, -0, -0, 0);
                q3.normalize();  
                Eigen::Matrix3d m3 = rpy2rotationMatrix(M_PI*70/180, M_PI*0/180, M_PI*0/180); //ypr 90 0 0
                camera_goal.block<3,3>(0,0) = m3;
                camera_goal.block<3,1>(0,3) = Eigen::Vector3d(0.3 + 0.04 +  L/2  - 0.013 - 0.05, 0.0793703, -0.380317-0.078);
                
            }else{
                sensor_msgs::msg::JointState JointState;
                robot.getCurrentState(JointState);
                Getpos(JointState, joint_l_initial, joint_r_initial, joint_head_initial);
                //识别物体
                camera_flag_goal_1 = -1;
                while(rclcpp::ok()){
                    std_msgs::msg::Float64MultiArray msg_camera;
                    msg_camera.data.resize(2);
                    msg_camera.data[0] = 1; //抓取物体种类
                    msg_camera.data[1] = 1; //0是从左往右，1是从右往左
                    nh->camera_pub->publish(msg_camera);
                    if (camera_flag_goal_1 >= 0)
                    {
                        // cout << "00000000 = \n" << camera_goal << endl;
                        break;
                    }else
                    {
                        // ROS_INFO("wait for camera data .....");
                        sleep(0.1);
                    }
                }
                
                while(rclcpp::ok()){
                    camera_flag_hj = 2;
                    if (camera_flag_hj == -1)
                    {
                        sleep(1);
                        cout << "camera_hj = \n" << camera_hj << endl;
                        cout << "camera_box = \n" << camera_box << endl;
                        // cout << "camera_goal = \n" << camera_goal << endl;
                        break;
                    }else
                    {
                        // RCLCPP_INFO(logger, "wait for camera data .....");
                        sleep(0.1);
                    }
                }

            }
            //转换到中心点
            camera_box = camera_box * T_box;
            camera_hj = camera_hj * T_hj;

            //頭部坐標系
            cout << "camera_hj = \n" << camera_hj << endl;
            cout << "camera_box = \n" << camera_box << endl;
            cout << "camera_goal = \n" << camera_goal << endl;

            //基坐標系
            robot_camera.kdl_fk(joint_head_initial, pose_head, left_arm);
            pose_cout("pose_head", pose_head);

            camera_base_hj = pose_head.T * camera_hj;
            cout << "camera_base_hj = \n" << camera_base_hj << endl;

            camera_base_box = pose_head.T * camera_box;
            cout << "camera_base_box = \n" << camera_base_box << endl;

            camera_base_goal = pose_head.T * camera_goal;
            cout << "camera_base_goal = \n" << camera_base_goal << endl;
            break;
        }
        case 3:
        {
            if(istest == 1){
                joint_r_initial << 0, 0, 0, 0,    -0.85, -0.23, 0.06, 1.75, -1.37, 0.08, -0.67;
                joint_l_initial << 0, 0, 0, 0,    -0.85, -0.23, 0.06, 1.75, -1.37, 0.08, -0.67;
                joint_head_initial << 0, 0, 0, 0,    0, -M_PI*0/180, 0; 

                // ⚠️ Eigen 四元数顺序是 (w, x, y, z)
                Eigen::Quaterniond q(0.5, 0.5, -0.5, -0.5);
                q.normalize();  
                // 3. 填充齐次矩阵
                Eigen::Matrix3d m1 = rpy2rotationMatrix(-M_PI*90/180, M_PI*0/180, M_PI*90/180); //ypr
                camera_hj.block<3,3>(0,0) = m1;
                camera_hj.block<3,1>(0,3) = Eigen::Vector3d(0.3 + 0.04, 0.199924, -0.546252);
                
            }else{
                sensor_msgs::msg::JointState JointState;
                robot.getCurrentState(JointState);
                Getpos(JointState, joint_l_initial, joint_r_initial, joint_head_initial);

                camera_flag_hj = 1;
                while(rclcpp::ok()){
                    if (camera_flag_hj == -1)
                    {
                        sleep(1);
                        cout << "camera_hj = \n" << camera_hj << endl;
                        // cout << "camera_box = \n" << camera_box << endl;
                        // cout << "camera_goal = \n" << camera_goal << endl;
                        break;
                    }else
                    {
                        // RCLCPP_INFO(logger, "wait for camera data .....");
                        sleep(0.1);
                    }
                }
            }
            //转换到中心点
            // camera_box = camera_box * T_box;
            camera_hj = camera_hj * T_hj;
            //頭部坐標系
            cout << "camera_hj = \n" << camera_hj << endl;
            // cout << "camera_box = \n" << camera_box << endl;

            //基坐標系
            robot_camera.kdl_fk(joint_head_initial, pose_head, left_arm);
            pose_cout("pose_head", pose_head);

            camera_base_hj = pose_head.T * camera_hj;
            cout << "camera_base_hj = \n" << camera_base_hj << endl;

            Eigen::Vector3d t = camera_base_hj.block<3,1>(0,3);
            Eigen::Matrix3d R = camera_base_hj.block<3,3>(0,0);
            Eigen::Quaterniond q(R); q.normalize();   
            
            std_msgs::msg::Float64MultiArray msg_wheel;
            msg_wheel.data.resize(8);
            msg_wheel.data[0] = t.x();
            msg_wheel.data[1] = t.y();
            msg_wheel.data[2] = t.z();
            msg_wheel.data[3] = q.x();
            msg_wheel.data[4] = q.y();
            msg_wheel.data[5] = q.z();
            msg_wheel.data[6] = q.w();
            msg_wheel.data[7] = 1;

            nh->Wheel_pub->publish(msg_wheel);
            break;
        }
        case 4:
        {
            
        }
            break;
        case 5:
        {
            
        }
            break; 
        case 6:
        {
            
        }
            break;
        case 7:
        {
            
        }
            break;
        case 8:
        {
            
        }
            break;
        default:
            break;
        }

        //底盘
        switch (flag_step) {
        case 1:
            break;
        case 2:
            break;
        case 0:
            return 0;   // 或 break + 标志位
        default:
            break;
        }

        //机械臂复位
        switch (flag_step) {
        case 1:
            break;
        case 2:
            break;
        case 0:
            return 0;   // 或 break + 标志位
        default:
            break;
        }

        //机械臂规划
        switch (flag_step) {
        case 1:
            break;
        case 2:
            break;
        case 0:
            return 0;   // 或 break + 标志位
        default:
            break;
        }

        //夹爪
        switch (flag_step) {
        case 1:
            break;
        case 2:
            break;
        case 0:
            return 0;   // 或 break + 标志位
        default:
            break;
        }

    }

    if(istest == 1){

        joint_r_initial << 0, 0, 0, 0,    -0.85, -0.23, 0.06, 1.75, -1.37, 0.08, -0.67;
        joint_l_initial << 0, 0, 0, 0,    -0.85, -0.23, 0.06, 1.75, -1.37, 0.08, -0.67;
        joint_head_initial << 0, 0, 0, 0,    0, -M_PI*0/180, 0;

        // camera_hj << 0.3 + 0.04, 0.199924, -0.546252, 0.5, -0.5, -0.5, 0.5; // (x,y,z,w)
        // camera_box << 0.3 + 0.04, 0.0793703, -0.380317-0.078, 0.5, -0.5, -0.5, 0.5;
        // camera_goal << 0.3 + 0.04 +  L/2  - 0.013 - 0.11, 0.0793703, -0.380317-0.078, 0, 0, 0, 1;
        
        // ⚠️ Eigen 四元数顺序是 (w, x, y, z)
        Eigen::Quaterniond q(0.5, 0.5, -0.5, -0.5);
        q.normalize();  
        // 3. 填充齐次矩阵
        Eigen::Matrix3d m1 = rpy2rotationMatrix(-M_PI*90/180, M_PI*0/180, M_PI*90/180); //ypr
        camera_hj.block<3,3>(0,0) = m1;
        camera_hj.block<3,1>(0,3) = Eigen::Vector3d(0.3 + 0.04, 0.199924, -0.546252);
        
        Eigen::Quaterniond q2(0.5, 0.5, -0.5, -0.5);
        Eigen::Matrix3d m2 = rpy2rotationMatrix(-M_PI*90/180, M_PI*0/180, M_PI*90/180); //ypr
        camera_box.block<3,3>(0,0) = m2;
        camera_box.block<3,1>(0,3) = Eigen::Vector3d(0.3 + 0.04, 0.0793703, -0.380317-0.078);
        cout << "camera_box..................................... = \n" << camera_box << endl;
        Eigen::Quaterniond q3(1, -0, -0, 0);
        q3.normalize();  
        Eigen::Matrix3d m3 = rpy2rotationMatrix(M_PI*70/180, M_PI*0/180, M_PI*0/180); //ypr 90 0 0
        camera_goal.block<3,3>(0,0) = m3;
        camera_goal.block<3,1>(0,3) = Eigen::Vector3d(0.3 + 0.04 +  L/2  - 0.013 - 0.05, 0.0793703, -0.380317-0.078);
        
    }else{
        sensor_msgs::msg::JointState JointState;
        robot.getCurrentState(JointState);
        Getpos(JointState, joint_l_initial, joint_r_initial, joint_head_initial);
        //识别物体
        while(rclcpp::ok()){
            std_msgs::msg::Float64MultiArray msg_camera;
            msg_camera.data.resize(2);
            msg_camera.data[0] = 1; //抓取物体种类
            msg_camera.data[1] = 1; //0是从左往右，1是从右往左
            nh->camera_pub->publish(msg_camera);
            if (camera_flag_goal_1 >= 0)
            {
                // cout << "00000000 = \n" << camera_goal << endl;
                break;
            }else
            {
                // ROS_INFO("wait for camera data .....");
                sleep(0.1);
            }
        }
        
        while(rclcpp::ok()){
            if (camera_flag_goal == 1)
            {
                sleep(1);
                cout << "camera_hj = \n" << camera_hj << endl;
                cout << "camera_box = \n" << camera_box << endl;
                // cout << "camera_goal = \n" << camera_goal << endl;
                break;
            }else
            {
                // RCLCPP_INFO(logger, "wait for camera data .....");
                sleep(0.1);
            }
        }

    }
    //转换到中心点
    camera_box = camera_box * T_box;

    // camera_goal[0] = camera_goal[0];
    // camera_goal[1] = camera_goal[1];
    // camera_goal[2] = camera_goal[2]; //0.03
    
    //
    camera_hj = camera_hj * T_hj;

    //頭部坐標系
    cout << "camera_hj = \n" << camera_hj << endl;
    cout << "camera_box = \n" << camera_box << endl;
    cout << "camera_goal = \n" << camera_goal << endl;

    //基坐標系
    robot_camera.kdl_fk(joint_head_initial, pose_head, left_arm);
    pose_cout("pose_head", pose_head);

    camera_base_hj = pose_head.T * camera_hj;
    cout << "camera_base_hj = \n" << camera_base_hj << endl;

    camera_base_box = pose_head.T * camera_box;
    cout << "camera_base_box = \n" << camera_base_box << endl;

    camera_base_goal = pose_head.T * camera_goal;
    cout << "camera_base_goal = \n" << camera_base_goal << endl;

    robot.kdl_fk(joint_r_initial, pose, right_arm);
    pose_cout("r_pose", pose);

//定义障碍物
    std::vector<def_msgs::obstacle> obstacle;

    def_msgs::obstacle obstacle_box1, obstacle_box2, obstacle_box3, obstacle_box4, obstacle_box5;

    def_msgs::obstacle obstacle_hj1, obstacle_hj2, obstacle_hj3, obstacle_hj4, obstacle_hj5;

    def_msgs::obstacle obstacle_body;

    def_msgs::obstacle obstacle_object;

    def_msgs::obstacle obstacle_camera;

    Eigen::Matrix3d R_box = camera_base_box.block<3,3>(0,0);
    Eigen::Quaterniond quat_box(R_box);
    quat_box.normalize();

    // ---------- 底板 ----------
    obstacle_box1.size = Eigen::Vector3d(L, W, tb);
    obstacle_box1.quat = quat_box;
    obstacle_box1.position = Eigen::Vector3d(camera_base_box(0,3), camera_base_box(1,3), camera_base_box(2,3))
        + quat_box * Eigen::Vector3d(0, 0, -H/2 + tb/2); //v_rot = R(quat) · v

    // // ---------- +X 侧壁 ----------
    obstacle_box2.size = Eigen::Vector3d(tb, W, H - tb);
    obstacle_box2.quat = quat_box;
    obstacle_box2.position = Eigen::Vector3d(camera_base_box(0,3), camera_base_box(1,3), camera_base_box(2,3))
        + quat_box * Eigen::Vector3d( L/2 - tb/2, 0, tb/2);

    // ---------- -X 侧壁 ----------
    obstacle_box3.size = Eigen::Vector3d(tb, W, H - tb);
    obstacle_box3.quat = quat_box;
    obstacle_box3.position = Eigen::Vector3d(camera_base_box(0,3), camera_base_box(1,3), camera_base_box(2,3))
        + quat_box * Eigen::Vector3d(-L/2 + tb/2, 0, tb/2);

    // ---------- +Y 侧壁 ----------
    obstacle_box4.size = Eigen::Vector3d(L, W, H - tb);
    obstacle_box4.quat = quat_box;
    obstacle_box4.position = Eigen::Vector3d(camera_base_box(0,3), camera_base_box(1,3), camera_base_box(2,3))
        + quat_box * Eigen::Vector3d(0,  W/2 - tb + W/2, tb/2);
    // ---------- -Y 侧壁 ----------
    obstacle_box5.size = Eigen::Vector3d(L, W, H - tb);
    obstacle_box5.quat = quat_box;
    obstacle_box5.position = Eigen::Vector3d(camera_base_box(0,3), camera_base_box(1,3), camera_base_box(2,3))
        + quat_box * Eigen::Vector3d(0, -W/2 + tb - W/2, tb/2);

///////////////////////////////////////////////////////////////货架

    Eigen::Matrix3d R_hj = camera_base_hj.block<3,3>(0,0);
    Eigen::Quaterniond quat_hj(R_hj);
    quat_hj.normalize();
    // ---------- 底板 ----------
    obstacle_hj1.size = Eigen::Vector3d(L_hj, W_hj, H_hj);
    obstacle_hj1.quat = quat_hj;
    obstacle_hj1.position = Eigen::Vector3d(camera_base_hj(0,3), camera_base_hj(1,3), camera_base_hj(2,3))
        + quat_hj * Eigen::Vector3d(0, 0, 0);

    // ---------- +X 侧壁 ----------
    obstacle_hj2.size = Eigen::Vector3d(L_hj, W_hj, H_hj);
    obstacle_hj2.quat = quat_hj;
    obstacle_hj2.position = Eigen::Vector3d(camera_base_hj(0,3), camera_base_hj(1,3), camera_base_hj(2,3))
        + quat_hj * Eigen::Vector3d( 0, 0, -0.523);

    // ---------- -X 侧壁 ----------
    obstacle_hj3.size = Eigen::Vector3d(L_hj2, W_hj2, H_hj2);
    obstacle_hj3.quat = quat_hj;
    obstacle_hj3.position = Eigen::Vector3d(camera_base_hj(0,3), camera_base_hj(1,3), camera_base_hj(2,3))
        + quat_hj * Eigen::Vector3d( 0.3, 0, -0.1);
    
    // 小货架平面
    obstacle_hj4.size = Eigen::Vector3d(0.02, W_hj, H_hj);
    obstacle_hj4.quat = quat_hj;
    obstacle_hj4.position = Eigen::Vector3d(camera_base_hj(0,3), camera_base_hj(1,3), camera_base_hj(2,3))
        + quat_hj * Eigen::Vector3d(-L_hj/2 + 0.01, 0, -0.523);
/////////////////////////////////////////////////////////////////////身体
    Eigen::Quaterniond quat(1.0, 0.0, 0.0, 0.0);  // w, x, y, z
    obstacle_body.size = Eigen::Vector3d(0.15, 0.2, 0.4);
    obstacle_body.quat = quat;
    obstacle_body.position = Eigen::Vector3d(0.087, 0.008, 0.800);
/////////////////////////////////////////////////////////////////////物体
    
    // obstacle_object.size = Eigen::Vector3d(0.07, 0.155, 0.045);
    obstacle_object.size = Eigen::Vector3d(z_wt[0], z_wt[1], z_wt[2]);
    obstacle_object.quat = quat;
    obstacle_object.position = Eigen::Vector3d(0.00, 0.00, 0.0);
//////////////////////////////////////////////////////////////////////////////

/////////////////////////////////////////////////////////////////////相机
    // obstacle_object.size = Eigen::Vector3d(0.07, 0.155, 0.045);
    obstacle_camera.size = Eigen::Vector3d(0.045, 0.08, 0.06);
    obstacle_camera.quat = quat;
    obstacle_camera.position = Eigen::Vector3d(0.00, 0.00, 0.0);
//////////////////////////////////////////////////////////////////////////////

    obstacle.push_back(obstacle_box1);
    obstacle.push_back(obstacle_box2);
    obstacle.push_back(obstacle_box3);
    obstacle.push_back(obstacle_box4);
    obstacle.push_back(obstacle_box5);

    obstacle.push_back(obstacle_hj1);
    obstacle.push_back(obstacle_hj2);//6
    obstacle.push_back(obstacle_hj3);

    obstacle.push_back(obstacle_body);

    obstacle.push_back(obstacle_object);

    obstacle.push_back(obstacle_camera);//10

    obstacle.push_back(obstacle_hj4);//11


    // std::cout << "  position : [ "
    //           << obstacle_object.position.x() << ", "
    //           << obstacle_object.position.y() << ", "
    //           << obstacle_object.position.z() << " ]" << std::endl;

    // std::cout << "  size     : [ "
    //           << obstacle_object.size.x() << ", "
    //           << obstacle_object.size.y() << ", "
    //           << obstacle_object.size.z() << " ]" << std::endl;

    // std::cout << "  position : [ "
    //           << obstacle_box3.position.x() << ", "
    //           << obstacle_box3.position.y() << ", "
    //           << obstacle_box3.position.z() << " ]" << std::endl;

    // std::cout << "  size     : [ "
    //           << obstacle_box3.size.x() << ", "
    //           << obstacle_box3.size.y() << ", "
    //           << obstacle_box3.size.z() << " ]" << std::endl;

    //目标位置在箱子中心上方
    // robot_goal[0] = camera_base_goal[0];
    // robot_goal[1] = camera_base_goal[1];
    // robot_goal[2] = camera_base_goal[2];
    robot_goal[0] = camera_base_box(0,3);
    robot_goal[1] = camera_base_box(1,3);
    robot_goal[2] = camera_base_box(2,3);
    robot_goal[3] = 0;
    robot_goal[4] = 0;
    robot_goal[5] = M_PI_2;

    geometry_msgs::msg::PoseStamped ps_goal;         // 同一时间戳/坐标系
    ps_goal.pose.position.x = camera_base_goal(0,3);
    ps_goal.pose.position.y = camera_base_goal(1,3);
    ps_goal.pose.position.z = camera_base_goal(2,3);

    // Eigen::Matrix3d goal_Matrix = rpy2rotationMatrix(robot_goal[5], robot_goal[4], robot_goal[3]);
    Eigen::Matrix3d goal_Matrix = camera_base_goal.block<3,3>(0,0);
    Eigen::Quaterniond q_goal(goal_Matrix);
    ps_goal.pose.orientation.x = q_goal.x();
    ps_goal.pose.orientation.y = q_goal.y();
    ps_goal.pose.orientation.z = q_goal.z();
    ps_goal.pose.orientation.w = q_goal.w();

    robot_start << pose.position[0],pose.position[1],pose.position[2],pose.rpy[0],pose.rpy[1],pose.rpy[2];
    // std::cout << "shelve = " << shelve.transpose() << std::endl;
    // std::cout << "center = " << center.transpose() << std::endl;
    std::cout << "robot_start = " << robot_start.transpose() << std::endl;
    std::cout << "robot_goal = " << robot_goal.transpose() << std::endl;

    std::string stl_path = "/home/robot_arm/src/arms_gen2/meshes/armr_7.STL";
    int rrt_flag = 0;
    if (argc > 2) rrt_flag = atoi(argv[2]);

    std::vector<BoxWithPose> obstacle_boxes = convertObstacleToBoxWithPose(obstacle);

    bool collision_free = collide_check(stl_path, ps_goal, obstacle_boxes);

    if(!collision_free)
    {
        RCLCPP_INFO(logger, "目标点与障碍物发生碰撞");
        return 0;
    }

    nav_msgs::msg::Path rrt_path = robot.rrt_plan(stl_path, robot_start, robot_goal, obstacle_boxes, rrt_flag, 7.0);

    rrt_path.poses.push_back(ps_goal);

    nh->path_pub->publish(rrt_path);

//////////////////////////////////////////////////////

        // === 可视化 ===
        int id = 0;
        //坐标系
        visualization_msgs::msg::Marker world_axes;
        world_axes.header.frame_id = "base_link";
        world_axes.header.stamp = clock->now();

        world_axes.ns = "world_axes";
        world_axes.id = id++;
        world_axes.type = visualization_msgs::msg::Marker::LINE_LIST;
        world_axes.action = visualization_msgs::msg::Marker::ADD;
        world_axes.scale.x = 0.01;  // 线宽
        world_axes.pose.orientation.w = 1.0;

        // X 轴（红）
        geometry_msgs::msg::Point p0, px;
        p0.x = p0.y = p0.z = 0.0;
        px.x = 0.3; px.y = 0.0; px.z = 0.0;

        world_axes.points.push_back(p0);
        world_axes.points.push_back(px);

        std_msgs::msg::ColorRGBA red;
        red.r = 1.0; red.a = 1.0;
        world_axes.colors.push_back(red);
        world_axes.colors.push_back(red);

        // Y 轴（绿）
        geometry_msgs::msg::Point py;
        py.x = 0.0; py.y = 0.3; py.z = 0.0;

        world_axes.points.push_back(p0);
        world_axes.points.push_back(py);

        std_msgs::msg::ColorRGBA green;
        green.g = 1.0; green.a = 1.0;
        world_axes.colors.push_back(green);
        world_axes.colors.push_back(green);

        // Z 轴（蓝）
        geometry_msgs::msg::Point pz;
        pz.x = 0.0; pz.y = 0.0; pz.z = 0.3;

        world_axes.points.push_back(p0);
        world_axes.points.push_back(pz);

        std_msgs::msg::ColorRGBA blue;
        blue.b = 1.0; blue.a = 1.0;
        world_axes.colors.push_back(blue);
        world_axes.colors.push_back(blue);

        auto obstacles_markers = ObstaclesToMarkers(obstacle, "base_link", id);


        visualization_msgs::msg::MarkerArray marker_array;
        marker_array.markers.push_back(world_axes);
        for (size_t i = 0; i < obstacles_markers.size() -1 ; i++)
        {
            marker_array.markers.push_back(obstacles_markers[i]);
        }
        

        // 添加 path 上的每个点
        for (std::size_t i = 0; i < rrt_path.poses.size(); ++i)
        {
            geometry_msgs::msg::PoseStamped ps = rrt_path.poses[i];

            visualization_msgs::msg::Marker m;
            m.header.frame_id = "base_link";
            m.header.stamp = clock->now();

            m.ns = "rrt_mesh";
            m.id = id++;   // 每个点唯一
            m.type = visualization_msgs::msg::Marker::MESH_RESOURCE;
            m.action = visualization_msgs::msg::Marker::ADD;

            m.mesh_resource = m.mesh_resource = "file://" + stl_path;
            m.mesh_use_embedded_materials = false;

            // 創建機器人基座標系到世界坐標系的變換 T_base_world
            Eigen::Quaterniond q_base_world(ps.pose.orientation.w, ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z);
            Eigen::Isometry3d T_base_world = Eigen::Isometry3d::Identity();
            T_base_world.translation() = Eigen::Vector3d(ps.pose.position.x, ps.pose.position.y, ps.pose.position.z);
            T_base_world.linear() = q_base_world.toRotationMatrix();

            // 定義 T_base_e (從基座標系到末端執行器的變換)
            // 這裡的 T_7_e 實際上是從基座到末端的變換
            Eigen::Isometry3d T_base_e = Eigen::Isometry3d::Identity();
            T_base_e.translation() = Eigen::Vector3d(-0.035, 0.0, -0.250);
            T_base_e.linear() = Eigen::Quaterniond(1.0, 0.0, 0.0, 0.0).toRotationMatrix();

            // 計算碰撞檢測坐標系下的位姿
            // 如果您想要的是末端在碰撞檢測坐標系下的位姿，需要先確定碰撞檢測坐標系是什麼
            // 通常有兩種情況：
            // 1. 如果碰撞檢測坐標系是世界坐標系：T_world_e = T_base_world * T_base_e
            // 2. 如果碰撞檢測坐標系是機器人基座標系：T_base_e 已經是您要的結果

            // 假設碰撞檢測坐標系是世界坐標系
            Eigen::Isometry3d T_world_e = T_base_world * T_base_e.inverse();

            // 這裡的 T_7_camera 實際上是從基座到末端的變換
            Eigen::Isometry3d T_7_camera = Eigen::Isometry3d::Identity();
            T_7_camera.translation() = Eigen::Vector3d(-0.0345, -0.065, -0.085);
            T_7_camera.linear() = Eigen::Quaterniond(1.0, 0.0, 0.0, 0.0).toRotationMatrix();

            Eigen::Isometry3d T_robot_camera = T_world_e * T_7_camera;

            // 提取位置和四元數
            Eigen::Vector3d position = T_world_e.translation();
            Eigen::Quaterniond quat(T_world_e.linear());

            Eigen::Vector3d position2 = T_base_world.translation();
            Eigen::Quaterniond quat2(T_base_world.linear());

            Eigen::Vector3d position3 = T_robot_camera.translation();
            Eigen::Quaterniond quat3(T_robot_camera.linear());

            // 位姿
            m.pose.position.x =  position.x();
            m.pose.position.y =  position.y();
            m.pose.position.z =  position.z();

            m.pose.orientation.x = quat.x();
            m.pose.orientation.y = quat.y();
            m.pose.orientation.z = quat.z();
            m.pose.orientation.w = quat.w();

            // ⚠️ STL 通常是 mm 建模，1.0 往往太大
            m.scale.x = 1;
            m.scale.y = 1;
            m.scale.z = 1;

            m.color.r = 1.0;
            m.color.g = 0.3;
            m.color.b = 0.1;
            m.color.a = 0.8;

            marker_array.markers.push_back(m);

            visualization_msgs::msg::Marker m2;
            m2.header.stamp = clock->now();
            m2.header.frame_id = "base_link";
            m2.ns = "rrt_mesh";
            m2.id = id++;
            m2.type = visualization_msgs::msg::Marker::CUBE;
            m2.action = visualization_msgs::msg::Marker::ADD;
            m2.pose.position.x =  position2.x();
            m2.pose.position.y =  position2.y();
            m2.pose.position.z =  position2.z();

            m2.pose.orientation.x = quat2.x();
            m2.pose.orientation.y = quat2.y();
            m2.pose.orientation.z = quat2.z();
            m2.pose.orientation.w = quat2.w();

            // ⚠️ STL 通常是 mm 建模，1.0 往往太大
            m2.scale.x = obstacle[9].size[0];
            m2.scale.y = obstacle[9].size[1];
            m2.scale.z = obstacle[9].size[2];

            m2.color.r = 1.0;
            m2.color.g = 0.3;
            m2.color.b = 0.1;
            m2.color.a = 0.8;
            // marker_array.markers.push_back(m2);

            //相机
            visualization_msgs::msg::Marker m3;
            m3.header.stamp = clock->now();
            m3.header.frame_id = "base_link";
            m3.ns = "rrt_mesh";
            m3.id = id++;
            m3.type = visualization_msgs::msg::Marker::CUBE;
            m3.action = visualization_msgs::msg::Marker::ADD;
            m3.pose.position.x =  position3.x();
            m3.pose.position.y =  position3.y();
            m3.pose.position.z =  position3.z();

            m3.pose.orientation.x = quat3.x();
            m3.pose.orientation.y = quat3.y();
            m3.pose.orientation.z = quat3.z();
            m3.pose.orientation.w = quat3.w();

            // ⚠️ STL 通常是 mm 建模，1.0 往往太大
            m3.scale.x = obstacle[10].size[0];
            m3.scale.y = obstacle[10].size[1];
            m3.scale.z = obstacle[10].size[2];

            m3.color.r = 1.0;
            m3.color.g = 0.3;
            m3.color.b = 0.1;
            m3.color.a = 0.8;
            // marker_array.markers.push_back(m3);


        }
        nh->marker_pub->publish(marker_array);
        sleep(1);
        nh->marker_pub->publish(marker_array);
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
    IKSeq18 out;
    const int n = rrt_path.poses.size();
    {
        // const int n = rrt_path.poses.size();
        const int dof = 18;
        out.error_flag = 0;
        out.q  = Eigen::MatrixXd::Zero(n, dof);
        out.ok.assign(n, 0);
        out.t.resize(n);

        out.t[0] = 0.0;
        const double v_lin = 0.10;   // 例如 0.10 m/s，自行调整
        const double dt_min = 1e-3;  // 防止除零/过小
        // ===============================
        // 初始姿态
        // ===============================
        std::array<double, 18> q_init{0, 0, 0, 0,
                                    0.28, -0.56, -0.35, 0.81, -1.13, 0.35, -0.53,
                                    0.28, -0.56, -0.35, 0.81, -1.13, 0.35, -0.53};

        Eigen::Vector3d vecl, rpyl, bodyr;
        vecl << 0.298, 0.360, 0.607;
        rpyl << -1.514, 0.057, -0.260;
        bodyr << 0, 0, 0;

        std::array<double, dof> q_prev = q_init;
        bool has_ok = false;

        for (int i = 0; i < n; ++i) {
            Eigen::Vector3d pR;
            pR << rrt_path.poses[i].pose.position.x,rrt_path.poses[i].pose.position.y,rrt_path.poses[i].pose.position.z;
            Eigen::Vector3d rpyR;
            Eigen::Quaterniond tf_q(
                    rrt_path.poses[i].pose.orientation.w,
                    rrt_path.poses[i].pose.orientation.x,
                    rrt_path.poses[i].pose.orientation.y,
                    rrt_path.poses[i].pose.orientation.z
            );
            Eigen::Vector3d rpy5 = tf_q.toRotationMatrix().eulerAngles(2, 1, 0);
            rpyR << rpy5[2], rpy5[1], rpy5[0];

            std::array<double, dof> joint = q_prev;
            int ret = robot.kdl_ik_18body_dual_body(
                q_prev,//当前冠军额角度，圣体，左臂，右臂
                vecl, rpyl,//左臂位置
                pR, rpyR,//右臂位置
                bodyr, //圣体
                joint//圣体，左臂，右臂
            );

            if (ret == 0) {
                q_prev = joint;
                has_ok = true;
                out.ok[i] = 1;
            } else {
                RCLCPP_ERROR_STREAM(logger, 
                    "[IK] Fatal failure at index " << i
                    << " | pR = " << pR.transpose()
                    << " | rpyR = " << rpyR.transpose()
                );
                out.ok[i] = 0;
                out.error_flag = 1;
                exit(0);
                return 0;   // ← 关键：立刻退出
            }

            for (int j = 0; j < dof; ++j) out.q(i,j) = joint[j];

            // 时间戳：如果 traj 自带时间戳用它，否则用 i
            // out.t[i] = static_cast<double>(i);
            if (i == 0) {
            out.t[i] = 0.5;
            } else {
            Eigen::Vector3d dp;
            dp << rrt_path.poses[i].pose.position.x- rrt_path.poses[i-1].pose.position.x,
            rrt_path.poses[i].pose.position.y - rrt_path.poses[i-1].pose.position.y,
            rrt_path.poses[i].pose.position.z - rrt_path.poses[i-1].pose.position.z;

            const double ds = dp.norm();                 // 米
            double dt = ds / v_lin;                      // 秒
            if (dt < dt_min) dt = dt_min;                // 可选：避免重复点导致 dt=0
            // out.t[i] = out.t[i - 1] + dt;

            // 将值对齐到0.002的最近倍数
            double aligned = std::round(dt / 0.002) * 0.002;
            // 保留三位小数
            dt =  std::round(aligned * 1000.0) / 1000.0;
            out.t[i] = dt;
            RCLCPP_INFO_STREAM(logger, "out.t"<< i <<" = " << out.t[i]);
            }
        }
        // 全部成功
        RCLCPP_INFO_STREAM(logger, "[IK] solve_ik_seq_18body OK: " << n << " points solved.");
    }

/////////////////////////////////////////////////////////////////////////////////////////////////

    vector<array<double, 7>> qp_grasp;
    array<double, 7> pose_l, pose_r, pose_body;
    vector<array<double, 7>> qp_grasp_l, qp_grasp_r, qp_grasp_body;
    vector<double> t_action;
    Plan_Res_body action;

    for (size_t i = 0; i < 7; i++)
    {
        pose_body[i] = joint_head_initial[i];//后三位是头部关节
        pose_l[i] = joint_l_initial[i + 4];
        pose_r[i] = joint_r_initial[i + 4];
    }
    //左臂保持初始位置
    qp_grasp_l.push_back(pose_l);
    qp_grasp_l.push_back(pose_l);
    t_action.assign({100});
    action.left = robot.multi_joint_plan(qp_grasp_l, t_action, dt);

    qp_grasp_body.push_back(pose_body);
    qp_grasp_r.push_back(pose_r);
    t_action.clear();

    for (size_t k = 0; k < n; k++)
    {
        for (size_t i = 0; i < 7; i++)
        {
            pose_body[i] = joint_head_initial[i];//后三位是头部关节
        }
        for (size_t i = 0; i < 4; i++)
        {
            pose_body[i] = out.q(k,i);
        }
        for (size_t i = 0; i < 7; i++)
        {
            pose_l[i] = out.q(k,i + 4);
            pose_r[i] = out.q(k,i + 4 + 7);
        }
        qp_grasp_body.push_back(pose_body);
        // qp_grasp_l.push_back(pose_l);
        qp_grasp_r.push_back(pose_r);
        // array_cout("pose_r",pose_r);
        t_action.push_back(out.t[k]);
    }
    
    action.body = robot.multi_joint_plan(qp_grasp_body, t_action, dt);
    action.right = robot.multi_joint_plan(qp_grasp_r, t_action, dt);

    Plan_Res_body action_back;

    action_back.body  = robot.reverseArmTraj(action.body);
    action_back.left = action.left;
    action_back.right = robot.reverseArmTraj(action.right);

    RCLCPP_INFO(logger, GREEN "运动到目标位置....." RESET);
    robot.move(action, ctrl_mode);
    RCLCPP_INFO(logger, GREEN "运动完成!" RESET); 

//////////////////////////////////////////////////////////////////////////////////////////////

    // data_pub.doubleDH(200, 200);

    // RCLCPP_INFO(logger, "\n=== 读取夹爪位置和力信息 ===");
    // sleep(1);
    // vector<double> gripper_pos = data_pub.printGripperStatus();
    // if(gripper_pos[1] < 205){
    //     RCLCPP_INFO(logger, GREEN "抓取失败!" RESET);
    // }

////////////////////////////////////////////////////////////////////////////////////////////

    //键盘输入
    // std::cout << "keyboard input to continue " << std::endl;
    // std::getline(std::cin, input);
    // if (input == "q") return 0;

    RCLCPP_INFO(logger, GREEN "运动到目标位置....." RESET);
    robot.move(action_back, ctrl_mode);
    RCLCPP_INFO(logger, GREEN "运动完成!" RESET); 

    std::cout << "keyboard input to continue " << std::endl;
    std::getline(std::cin, input);
    if (input == "q") return 0;

    // data_pub.doubleDH(1000, 1000);

        ////////////////////////////////////////////////////////////////////////////求逆解
    rclcpp::shutdown();
    return 0;
}