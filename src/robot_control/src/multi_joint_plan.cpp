#include "robot_control/robot_control.h"

#define GREEN "\033[32m"
#define RESET "\033[0m"

//ros2话题发布订阅结构体
class TopicSubscribe01 : public rclcpp::Node
{
public:
    // 构造函数
    TopicSubscribe01(std::string name) : Node(name)
    {
        RCLCPP_INFO(this->get_logger(), "节点 %s 已启动", name.c_str());
        
    }

// private:
    // 成员变量
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr camera_pub;

    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub2;

};

int main(int argc, char** argv)
{

    rclcpp::init(argc, argv);
    setlocale(LC_ALL,"");
    auto nh = std::make_shared<TopicSubscribe01>("multi_joint_plan");
    rclcpp::Logger logger = nh->get_logger();

    rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);

    //启用多线程
    // rclcpp::executors::MultiThreadedExecutor executor;
    // executor.add_node(nh);
    // // 在单独的线程中启动执行器
    // std::thread spin_thread([&executor]() {
    //     executor.spin();
    // });
    // RCLCPP_INFO(logger, "Async spinner started in separate thread");


    const char* urdf_path = getenv("URDF_2W");
    // ROBOT_CONTROL::robot_control robot(urdf_path,"base_link","arml_7","armr_7");
    // ROBOT_CONTROL::robot_control robot(urdf_path,"base_link","l_arm_Link7_tool","r_arm_Link7_tool");
    ROBOT_CONTROL::robot_control robot(urdf_path,"base_link","l_arm_Link7_tool","r_arm_Link7_tool","body-4-link");
    //相机坐标变换用
    ROBOT_CONTROL::robot_control robot_camera(urdf_path,"base_link","neck_3","neck_3");

    Eigen::VectorXd joint_r_initial(11), joint_l_initial(11), joint_head_initial(7);
    def_msgs::Pose pose;
    def_msgs::Pose pose_head;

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

    if(istest == 1){

        joint_r_initial << 0, 0, 0, 0,    -0.0, -0.23, 0.0, 0, -0, 0.0, -0.0;
        joint_l_initial << 0, 0, 0, 0,    -0.0, -0.23, 0.0, 0, -0, 0.0, -0.0;
        joint_head_initial << 0, 0, 0, 0,    0, -M_PI*0/180, 0;

    }else{
        sensor_msgs::msg::JointState JointState;
        robot.getCurrentState(JointState);
        Getpos(JointState, joint_l_initial, joint_r_initial, joint_head_initial);
    }

    vector<array<double, 7>> qp_grasp;
    array<double, 7> pose_l, pose_r, pose_body;
    vector<array<double, 7>> qp_grasp_l, qp_grasp_r, qp_grasp_body;
    vector<double> t_action;
    Plan_Res_body action;
    array<double, 7> pose0, pose1, pose2, pose3, pose4, pose5;

    pose0 = arr_give(-0.85, -0.23, 0.06, 1.75, -1.37, 0.08, -0.67);

    pose1 = arr_give(-0.0, -0.0, 0.0, 0, -0, 0.0, -0.0);

    for (size_t i = 0; i < 7; i++)
    {
        pose_body[i] = joint_head_initial[i];//后三位是头部关节
        pose_l[i] = joint_l_initial[i + 4];
        pose_r[i] = joint_r_initial[i + 4];
    }
    qp_grasp_l.push_back(pose_l);
    qp_grasp_l.push_back(pose0);
    t_action.assign({5});
    action.left = robot.multi_joint_plan(qp_grasp_l, t_action, dt);

    qp_grasp_r.push_back(pose_r);
    qp_grasp_r.push_back(pose0);
    action.right = robot.multi_joint_plan(qp_grasp_r, t_action, dt);

    qp_grasp_body.push_back(pose_body);
    qp_grasp_body.push_back(pose1);
    action.body = robot.multi_joint_plan(qp_grasp_body, t_action, dt);

    RCLCPP_INFO(logger, GREEN "运动到目标位置....." RESET);
    robot.move(action, ctrl_mode);
    RCLCPP_INFO(logger, GREEN "运动完成!" RESET); 


}