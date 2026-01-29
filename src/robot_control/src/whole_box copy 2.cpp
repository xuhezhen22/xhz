#include "robot_control/robot_control.h"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <chrono>

using namespace std::chrono_literals;

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    setlocale(LC_ALL, "");
    
    // 创建节点
    auto node = std::make_shared<rclcpp::Node>("whole_box");
    auto logger = node->get_logger();
    
    // 获取URDF路径
    const char* urdf_path = std::getenv("URDF_2W");
    if (!urdf_path) {
        RCLCPP_ERROR(logger, "环境变量URDF_2W未设置");
        rclcpp::shutdown();
        return 1;
    }
    
    RCLCPP_INFO_STREAM(logger, "URDF path = " << urdf_path);
    
    // 创建机器人控制对象
    auto robot = std::make_shared<ROBOT_CONTROL::robot_control>(
        urdf_path, "base_link", "l_arm_Link7_tool", "r_arm_Link7_tool", "body-4-link");
    
    // 初始化关节位置
    std::array<double, 7> l_jnt_init = {0, 0, 0, 0, 0, 0.8, 0};
    std::array<double, 7> r_jnt_init = {0, 0, 0, 0, 0, 0.8, 0};
    std::array<double, 4> Body_jnt_init = {0, 0, 0, 0};
    
    // 辅助函数：将4关节数组转换为7关节数组
    auto body4to7 = [](const std::array<double, 4>& body4) -> std::array<double, 7> {
        std::array<double, 7> body7 = {0, 0, 0, 0, 0, 0, 0};
        for (int i = 0; i < 4; ++i) {
            body7[i] = body4[i];
        }
        // 后3个关节设为0（头部关节）
        body7[4] = 0;
        body7[5] = 0;
        body7[6] = 0;
        return body7;
    };
    
    std::array<double, 7> Body_jnt_init7 = body4to7(Body_jnt_init);
    
    // 轨迹规划相关变量
    Plan_Res_body action;
    std::vector<double> t_action;
    std::vector<std::array<double, 7>> qp_grasp;
    std::vector<std::array<double, 7>> qp_grasp_body;

    // 运动序列的关节位置
    std::array<double, 7> pose0_l, pose1_l, pose2_l, pose3_l, pose4_l;
    std::array<double, 7> pose0_r, pose1_r, pose2_r, pose3_r, pose4_r;

    // 辅助函数将数组转换为std::array
    auto arr_give = [](double a, double b, double c, double d, 
                       double e, double f, double g) -> std::array<double, 7> {
        return {a, b, c, d, e, f, g};
    };

    // 设置运行模式
    int istest = 0;
    int ctrl_mode = robot_ctrl;

    if (argc > 1) {
        int a = std::atoi(argv[1]);
        if (a == 1) {
            istest = 0;
            ctrl_mode = rviz_ctrl;
            RCLCPP_INFO(logger, "运行在仿真模式");
        } else if (a == 2) {
            istest = 1;
            ctrl_mode = rviz_ctrl;
            RCLCPP_INFO(logger, "运行在测试模式");
        }
    }

    // 获取头部关节初始状态
    std::array<double, 7> joint_head_initial = {0, 0, 0, 0, 0, 0, 0};

    if (istest == 1) { 
        joint_head_initial = {0, 0, 0, 0, 0, 0, 0};
    } else {
        sensor_msgs::msg::JointState JointState;
        robot->getCurrentState(JointState);
        
        // 提取关节角度
        std::array<double, 7> body_pose7;
        Getpos(JointState, l_jnt_init, r_jnt_init, body_pose7);
        
        // 从7关节中提取前4个作为身体关节
        for (int i = 0; i < 4; ++i) {
            Body_jnt_init[i] = body_pose7[i];
        }
        Body_jnt_init7 = body4to7(Body_jnt_init);
        
        int head_joint_count = 0;
        for (size_t i = 0; i < JointState.name.size(); i++) {
            std::string joint_name = JointState.name[i];
            if (joint_name.find("neck") != std::string::npos) {
                if (head_joint_count < 7) {
                    joint_head_initial[head_joint_count] = JointState.position[i];
                    head_joint_count++;
                }
            }
        }
        
        if (head_joint_count == 0) {
            RCLCPP_WARN(logger, "未找到头部关节，使用默认值");
        }
    }

    // ================ 运动序列 ================
    
    // 0. 初始位置运动（身体保持不动）
    qp_grasp_body.clear();
    qp_grasp_body.push_back(Body_jnt_init7);
    qp_grasp_body.push_back(Body_jnt_init7);
    t_action.assign({9});
    action.body = robot->multi_joint_plan(qp_grasp_body, t_action, dt);

    // 左臂运动规划
    pose0_l = arr_give(-1.08807, -0.0110727, 0.108032, 1.25393, -0.214421, 1.41653, -0.000757652);
    pose1_l = arr_give(-0.616999, -0.1110008, 0.106761, 1.79377, -0.0487752, 0.845966, -0.05104527);
    pose2_l = arr_give(0.809867,  -0.311613, 0.128261,  0.840014, 0.0849688, 0.128973, 0.0486653);
    qp_grasp.clear();
    qp_grasp.push_back(l_jnt_init);
    qp_grasp.push_back(pose0_l);
    qp_grasp.push_back(pose1_l);
    qp_grasp.push_back(pose2_l);
    t_action.assign({3, 3, 3});
    action.left = robot->multi_joint_plan(qp_grasp, t_action, dt);

    // 右臂运动规划（与左臂相同轨迹）
    pose0_r = arr_give(-1.08807, -0.0110727, 0.108032, 1.25393, -0.214421, 1.41653, -0.000757652);
    pose1_r = arr_give(-0.616999, -0.1110008, 0.106761, 1.79377, -0.0487752, 0.845966, -0.05104527);
    pose2_r = arr_give(0.809867,  -0.311613, 0.128261,  0.840014, 0.0849688, 0.128973, 0.0486653);
    qp_grasp.clear();
    qp_grasp.push_back(r_jnt_init);
    qp_grasp.push_back(pose0_r);
    qp_grasp.push_back(pose1_r);
    qp_grasp.push_back(pose2_r);
    t_action.assign({3, 3, 3});
    action.right = robot->multi_joint_plan(qp_grasp, t_action, dt);

    RCLCPP_INFO(logger, "运动到目标位置.....");
    robot->move(action, ctrl_mode);  
    RCLCPP_INFO(logger, "运动完成!");

    // 键盘输入
    std::string input;
    std::cout << "keyboard input to continue: ";
    std::getline(std::cin, input);
    if (input == "q") {
        rclcpp::shutdown();
        return 0;
    }

    // 简化：直接定义抬起动作
    // 3. 抬起箱子
    qp_grasp_body.clear();
    qp_grasp_body.push_back(Body_jnt_init7);
    qp_grasp_body.push_back(Body_jnt_init7);
    t_action.assign({3});
    action.body = robot->multi_joint_plan(qp_grasp_body, t_action, dt);

    // 左臂抬起
    pose3_l = pose2_l;  // 从pose2开始
    pose4_l = pose3_l;
    pose4_l[3] = pose3_l[3] + 0.1;  // Z轴方向加0.1米
    
    qp_grasp.clear();
    qp_grasp.push_back(pose3_l);
    qp_grasp.push_back(pose4_l);
    t_action.assign({3});
    action.left = robot->multi_joint_plan(qp_grasp, t_action, dt);

    // 右臂抬起
    pose3_r = pose2_r;  // 从pose2开始
    pose4_r = pose3_r;
    pose4_r[3] = pose3_r[3] + 0.1;  // Z轴方向加0.1米
    
    qp_grasp.clear();
    qp_grasp.push_back(pose3_r);
    qp_grasp.push_back(pose4_r);
    t_action.assign({3});
    action.right = robot->multi_joint_plan(qp_grasp, t_action, dt);

    RCLCPP_INFO(logger, "抬起箱子运动到目标位置.....");
    robot->move(action, ctrl_mode);
    RCLCPP_INFO(logger, "运动完成!");

    // 键盘输入
    std::cout << "keyboard input to continue: ";
    std::getline(std::cin, input);
    if (input == "q") {
        rclcpp::shutdown();
        return 0;
    }

    // 4. 返回初始位置
    qp_grasp_body.clear();
    qp_grasp_body.push_back(Body_jnt_init7);
    qp_grasp_body.push_back(Body_jnt_init7);
    t_action.assign({15});
    action.body = robot->multi_joint_plan(qp_grasp_body, t_action, dt);

    qp_grasp.clear(); 
    qp_grasp.push_back(pose4_l);
    qp_grasp.push_back(pose3_l);
    qp_grasp.push_back(pose2_l);
    qp_grasp.push_back(pose1_l);
    qp_grasp.push_back(pose0_l);
    qp_grasp.push_back(l_jnt_init);
    t_action.assign({3, 3, 3, 3, 3});
    action.left = robot->multi_joint_plan(qp_grasp, t_action, dt);
    
    qp_grasp.clear(); 
    qp_grasp.push_back(pose4_r);
    qp_grasp.push_back(pose3_r);
    qp_grasp.push_back(pose2_r);
    qp_grasp.push_back(pose1_r);
    qp_grasp.push_back(pose0_r);
    qp_grasp.push_back(r_jnt_init);
    t_action.assign({3, 3, 3, 3, 3});
    action.right = robot->multi_joint_plan(qp_grasp, t_action, dt);

    RCLCPP_INFO(logger, "返回初始位置运动.....");
    robot->move(action, ctrl_mode);
    RCLCPP_INFO(logger, "运动完成!");
    
    rclcpp::shutdown();
    return 0;
}