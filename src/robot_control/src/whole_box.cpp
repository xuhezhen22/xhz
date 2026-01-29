#include "robot_control/robot_control.h"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <atomic>
#include <thread>
#include <chrono>

using namespace std::chrono_literals;

// 全局变量用于存储ArUco数据
Eigen::Vector4d camera_box(0, 0, 0, 1);
Eigen::Vector4d camera_goal(0, 0, 0, 1);
std::atomic<int> camera_flag_goal(0);

// 添加电机监控相关变量
std::atomic<bool> stop_flag(false); // 线程安全的停止标志
std::atomic<bool> motion_running(false); // 运动是否正在执行
std::atomic<double> motor_id_11_effort(0.0);    // 存储电机ID11的effort值

// ROS2节点类，包含订阅器
class WholeBoxNode : public rclcpp::Node {
public:
    WholeBoxNode() : Node("whole_box") {
        // ArUco数据订阅器
        aruco_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
            "/aruco_poses", 1,
            std::bind(&WholeBoxNode::arucoCallback, this, std::placeholders::_1));
        
        // 电机状态订阅器
        motor_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "/motor/q2w_upper_motor_joint_state", 10,
            std::bind(&WholeBoxNode::motorCallback, this, std::placeholders::_1));
        
        RCLCPP_INFO(this->get_logger(), "节点已启动，订阅电机话题: /motor/q2w_upper_motor_joint_state");
    }
    
    // ArUco回调函数
    void arucoCallback(const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        if (msg->data.size() == 8 && msg->data[7] == 23 && camera_flag_goal == 0) {
            camera_flag_goal = 1;
            RCLCPP_INFO(this->get_logger(), "Received ArUco data, camera_flag_goal set to 1");
            
            for (int i = 0; i < 3; ++i) {
                camera_box[i] = msg->data[i];
            }
            
            RCLCPP_INFO(this->get_logger(), "Camera_box: (%.3f, %.3f, %.3f)", 
                       camera_box[0], camera_box[1], camera_box[2]);
        }
    }
    
    // 电机监控回调函数
    void motorCallback(const sensor_msgs::msg::JointState::SharedPtr msg) {
        // 查找电机ID11 - 关节名是 "motor_id_11"
        for (size_t i = 0; i < msg->name.size(); i++) {
            if (msg->name[i] == "motor_id_11") {
                
                if (i < msg->effort.size()) {
                    double new_effort = msg->effort[i];
                    
                    // 每次回调都更新值（用于监控线程读取）
                    motor_id_11_effort.store(new_effort);
                    
                    // 只在运动进行时监控并打印
                    if (motion_running) {
                        // 使用throttle控制打印频率（每秒2次）
                        auto now = this->now();
                        static rclcpp::Time last_print_time = now;
                        if ((now - last_print_time).seconds() >= 0.5) {
                            RCLCPP_INFO(this->get_logger(), 
                                       "电机11 (motor_id_11) effort = %.3f Nm", 
                                       motor_id_11_effort.load());
                            last_print_time = now;
                        }
                        
                        // 监控effort值
                        if (motor_id_11_effort.load() >= 20.0) {
                            RCLCPP_WARN(this->get_logger(), 
                                       "ALERT: Motor 11 effort = %.2f >= 20.0! Setting stop flag.", 
                                       motor_id_11_effort.load());
                            stop_flag.store(true);
                        }
                    }
                } else {
                    static bool warned_once = false;
                    if (!warned_once) {
                        RCLCPP_WARN(this->get_logger(), "电机11 (motor_id_11) 没有effort数据");
                        warned_once = true;
                    }
                }
                break;
            }
        }
    }

private:
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr aruco_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr motor_sub_;
};

// 辅助函数：从7关节数组中提取4个身体关节
std::array<double, 4> extractBodyJoints(const std::array<double, 7>& joints7) {
    std::array<double, 4> body4 = {0, 0, 0, 0};
    for (int i = 0; i < 4; ++i) {
        body4[i] = joints7[i];
    }
    return body4;
}

// 保持当前位置的运动执行函数
void executeMotionAndHold(std::shared_ptr<ROBOT_CONTROL::robot_control> robot, 
                          Plan_Res_body action, int ctrl_mode, 
                          std::array<double, 4>& body_jnt_hold, 
                          std::array<double, 7>& l_jnt_hold, 
                          std::array<double, 7>& r_jnt_hold,
                          rclcpp::Logger logger) {
    motion_running.store(true);
    
    // 执行原始运动，但会被中断
    robot->move(action, ctrl_mode);
    
    // 如果被中断，这里需要获取当前位置并保持
    if (stop_flag.load()) {
        // 获取当前关节状态
        sensor_msgs::msg::JointState JointState;
        robot->getCurrentState(JointState);
        
        // 提取关节角度
        std::array<double, 7> body_pose7;
        Getpos(JointState, l_jnt_hold, r_jnt_hold, body_pose7);
        body_jnt_hold = extractBodyJoints(body_pose7);
        
        RCLCPP_INFO(logger, "获取到当前位置并保持");
        RCLCPP_INFO(logger, "Body joints: %.3f, %.3f, %.3f, %.3f", 
                   body_jnt_hold[0], body_jnt_hold[1], 
                   body_jnt_hold[2], body_jnt_hold[3]);
    }
    
    motion_running.store(false);
}

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    setlocale(LC_ALL, "");
    
    // 创建节点
    auto node = std::make_shared<WholeBoxNode>();
    auto logger = node->get_logger();
    
    // 多线程执行器
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    
    // 在单独的线程中运行执行器
    std::thread spin_thread([&executor]() {
        executor.spin();
    });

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
    
    auto robot_camera = std::make_shared<ROBOT_CONTROL::robot_control>(
        urdf_path, "base_link", "neck_3", "neck_3");
    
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
    std::vector<std::array<double, 7>> qp_grasp_body;  // 使用7关节向量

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

    // 获取头部关节初始状态（用于坐标变换）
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
        } else {
            RCLCPP_INFO(logger, "提取到 %d 个头部关节", head_joint_count);
        }
    }

    // 等待ArUco数据
    RCLCPP_INFO(logger, "等待ArUco数据...");
    while(rclcpp::ok() && camera_flag_goal.load() == 0) {
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(100ms);
    }
    RCLCPP_INFO(logger, "已收到ArUco数据，开始执行任务");

    // ================ 坐标变换：相机坐标系 -> 机器人基座坐标系 ================
    def_msgs::Pose pose_head;
    robot_camera->kdl_fk(joint_head_initial, pose_head, left_arm);

    // 将Vector4d转换为Eigen::Vector4d
    Eigen::Vector4d camera_box_eigen(camera_box[0], camera_box[1], camera_box[2], 1.0);
    Eigen::Vector4d camera_base_box_eigen = pose_head.T * camera_box_eigen;
    
    // 转换回Vector4d格式
    Eigen::Vector4d camera_base_box;
    camera_base_box[0] = camera_base_box_eigen[0];
    camera_base_box[1] = camera_base_box_eigen[1];
    camera_base_box[2] = camera_base_box_eigen[2];
    camera_base_box[3] = camera_base_box_eigen[3];
    
    RCLCPP_INFO(logger, "相机坐标系中的箱子位置: (%.3f, %.3f, %.3f)", 
                camera_box[0], camera_box[1], camera_box[2]);
    RCLCPP_INFO(logger, "机器人基座坐标系中的箱子位置: (%.3f, %.3f, %.3f)", 
                camera_base_box[0], camera_base_box[1], camera_base_box[2]);
    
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
 
    // ================ 根据ArUco检测的箱子位置进行抓取 ================
    RCLCPP_INFO(logger, "箱子在机器人基座坐标系中的位置: (%.3f, %.3f, %.3f)", 
                camera_base_box[0], camera_base_box[1], camera_base_box[2]);

    // 键盘输入
    std::string input;
    std::cout << "keyboard input to continue: ";
    std::getline(std::cin, input);
    if (input == "q") {
        rclcpp::shutdown();
        spin_thread.join();
        return 0;
    }

    // ================ 开始逆解计算（使用rrt_test.cpp的方式） ================

    // 获取当前关节状态
    std::array<double, 7> current_l_jnt, current_r_jnt;
    std::array<double, 4> current_body_jnt;
    
    if (istest == 1) {
        current_l_jnt = pose2_l;
        current_r_jnt = pose2_r;
        current_body_jnt = Body_jnt_init;
    } else {
        sensor_msgs::msg::JointState current_joint_state;
        robot->getCurrentState(current_joint_state);
        
        // 使用正确的Getpos重载
        std::array<double, 7> current_body_jnt7;
        Getpos(current_joint_state, current_l_jnt, current_r_jnt, current_body_jnt7);
        current_body_jnt = extractBodyJoints(current_body_jnt7);
    }
    
    // 定义18关节初始值
    std::array<double, 18> q_init;
    // 身体关节 (0-3)
    for(int i = 0; i < 4; i++) q_init[i] = current_body_jnt[i];
    // 左臂关节 (4-10)
    for(int i = 0; i < 7; i++) q_init[4 + i] = current_l_jnt[i];
    // 右臂关节 (11-17)
    for(int i = 0; i < 7; i++) q_init[11 + i] = current_r_jnt[i];
    
    // 定义抓取姿态 - 参考rrt_test.cpp中的方式
    Eigen::Vector3d rpyl, rpyr, bodyr;
    rpyl << -1.514, 0.057, -0.260;  // 左臂姿态
    rpyr << -3.02567, -1.64064, 3.12181;  // 右臂姿态
    bodyr << 0, 0, 0;  // 身体姿态保持
    
    // 定义目标位置 - 箱子位置加偏移（根据实际需要调整）
    Eigen::Vector3d vecl, vecr;
    // 左臂目标位置
    vecl << camera_base_box[0] + 0.34, camera_base_box[1] + 0.47, camera_base_box[2] + 0.1;
    // 右臂目标位置
    vecr << camera_base_box[0] + 0.22, camera_base_box[1] - 0.205, camera_base_box[2] + 0.012;
    
    // 调用18关节逆解函数
    std::array<double, 18> joint_result = q_init;
    int ik_result = robot->kdl_ik_18body_dual_body(
        q_init,      // 初始关节角
        vecl, rpyl,  // 左臂位置和姿态
        vecr, rpyr,  // 右臂位置和姿态
        bodyr,       // 身体姿态
        joint_result // 输出结果
    );
    
    if (ik_result != 0) {
        RCLCPP_ERROR(logger, "逆运动学求解失败！");
        rclcpp::shutdown();
        spin_thread.join();
        return -1;
    }
    
    // 3. 接近箱子位置运动
    // 身体保持不动
    qp_grasp_body.clear();
    qp_grasp_body.push_back(Body_jnt_init7);
    qp_grasp_body.push_back(Body_jnt_init7);
    t_action.assign({3});
    action.body = robot->multi_joint_plan(qp_grasp_body, t_action, dt);

    // 左臂：接近箱子
    pose3_l[0] = joint_result[4];
    pose3_l[1] = joint_result[5];
    pose3_l[2] = joint_result[6];
    pose3_l[3] = joint_result[7];
    pose3_l[4] = joint_result[8];
    pose3_l[5] = joint_result[9];
    pose3_l[6] = joint_result[10] + 0.1;
    qp_grasp.clear();
    qp_grasp.push_back(pose2_l);
    qp_grasp.push_back(pose3_l);
    t_action.assign({3});
    action.left = robot->multi_joint_plan(qp_grasp, t_action, dt);

    // 右臂：接近箱子
    pose3_r[0] = joint_result[11];
    pose3_r[1] = joint_result[12];
    pose3_r[2] = joint_result[13];
    pose3_r[3] = joint_result[14];
    pose3_r[4] = joint_result[15];
    pose3_r[5] = joint_result[16];
    pose3_r[6] = joint_result[17];
    
    qp_grasp.clear();
    qp_grasp.push_back(pose2_r);
    qp_grasp.push_back(pose3_r);
    t_action.assign({3});
    action.right = robot->multi_joint_plan(qp_grasp, t_action, dt);

    RCLCPP_INFO(logger, "第3次规划: 接近箱子位置，开始监控电机11 (motor_id_11) effort...");
    
    // 重置停止标志
    stop_flag.store(false);
    motion_running.store(true);  // 设置运动标志
    
    // 用于存储当前位置的变量
    std::array<double, 4> body_jnt_hold = {0, 0, 0, 0};
    std::array<double, 7> l_jnt_hold = {0, 0, 0, 0, 0, 0, 0};
    std::array<double, 7> r_jnt_hold = {0, 0, 0, 0, 0, 0, 0};
    
    // 在线程中执行运动（阻塞的move）
    std::thread motion_thread(executeMotionAndHold, robot, action, ctrl_mode, 
                              std::ref(body_jnt_hold), std::ref(l_jnt_hold), 
                              std::ref(r_jnt_hold), logger);
    
    // 监控循环
    bool motion_interrupted = false;
    auto check_rate = rclcpp::Rate(20); // 20Hz检查频率
    
    while (motion_running.load()) {
        // 在主线程中也打印effort值，确保能看到
        static auto last_print_time = node->now();
        auto now = node->now();
        if ((now - last_print_time).seconds() >= 0.5) {
            RCLCPP_INFO(logger, "[监控] 电机11 effort = %.3f Nm", 
                       motor_id_11_effort.load());
            last_print_time = now;
        }
        
        // 检查是否应该停止
        if (stop_flag.load()) {
            RCLCPP_ERROR(logger, "检测到电机11 (motor_id_11) effort >= 20.0，停止运动!");
            
            motion_interrupted = true;
            motion_running.store(false);
            
            // 等待线程结束
            if (motion_thread.joinable()) {
                motion_thread.join();
            }
            
            // 直接跳转到第4步
            goto LIFT_BOX;
        }
        
        check_rate.sleep();
        rclcpp::spin_some(node);  // 处理回调，更新motor_id_11_effort值
    }
    
    // 等待运动线程结束
    if (motion_thread.joinable()) {
        motion_thread.join();
    }
    
    if (motion_interrupted) {
        RCLCPP_WARN(logger, "第3次规划被中断，跳转到第4步");
        // 直接跳转到第4步，不等待键盘输入
        goto LIFT_BOX;
    }
    
    RCLCPP_INFO(logger, "第3次规划完成!");
    RCLCPP_INFO(logger, "最终电机11 effort = %.3f Nm", motor_id_11_effort.load());

    // 键盘输入（只在正常完成时等待）
    std::cout << "keyboard input to continue: ";
    std::getline(std::cin, input);
    if (input == "q") {
        rclcpp::shutdown();
        spin_thread.join();
        return 0;
    }

    
LIFT_BOX:  // 第4步：抬起箱子
    // 4. 抬起箱子
    // 身体保持不动
    qp_grasp_body.clear();
    qp_grasp_body.push_back(Body_jnt_init7);
    qp_grasp_body.push_back(Body_jnt_init7);
    t_action.assign({3});
    action.body = robot->multi_joint_plan(qp_grasp_body, t_action, dt);

    // 左臂抬起
    pose4_l[0] = pose3_l[0];
    pose4_l[1] = pose3_l[1];
    pose4_l[2] = pose3_l[2];
    pose4_l[3] = pose3_l[3] + 0.1;
    pose4_l[4] = pose3_l[4];
    pose4_l[5] = pose3_l[5];
    pose4_l[6] = pose3_l[6];
    
    qp_grasp.clear();
    qp_grasp.push_back(pose3_l);
    qp_grasp.push_back(pose4_l);
    t_action.assign({3});
    action.left = robot->multi_joint_plan(qp_grasp, t_action, dt);

    // 右臂抬起
    pose4_r[0] = pose3_r[0];
    pose4_r[1] = pose3_r[1];
    pose4_r[2] = pose3_r[2];
    pose4_r[3] = pose3_r[3] + 0.1;
    pose4_r[4] = pose3_r[4];
    pose4_r[5] = pose3_r[5];
    pose4_r[6] = pose3_r[6];  
    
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
        spin_thread.join();
        return 0;
    }

    // 5. 返回初始位置
    // 身体保持不动
    qp_grasp_body.clear();
    qp_grasp_body.push_back(Body_jnt_init7);
    qp_grasp_body.push_back(Body_jnt_init7);
    t_action.assign({15});
    action.body = robot->multi_joint_plan(qp_grasp_body, t_action, dt);

    // 左臂返回
    qp_grasp.clear(); 
    qp_grasp.push_back(pose4_l);
    qp_grasp.push_back(pose3_l);
    qp_grasp.push_back(pose2_l);
    qp_grasp.push_back(pose1_l);
    qp_grasp.push_back(pose0_l);
    qp_grasp.push_back(l_jnt_init);
    t_action.assign({3, 3, 3, 3, 3});
    action.left = robot->multi_joint_plan(qp_grasp, t_action, dt);
    
    // 右臂返回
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
    
    // 清理
    rclcpp::shutdown();
 
    return 0;
}