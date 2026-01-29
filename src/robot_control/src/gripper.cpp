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
    auto nh = std::make_shared<TopicSubscribe01>("gripper");
    rclcpp::Logger logger = nh->get_logger();

    rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);


    Gripper_DataPub data_pub;
    
    if (!data_pub.init()) {
        RCLCPP_ERROR(logger, "夹爪初始化失败");
        return 1;
    }
    RCLCPP_INFO(logger, "夹爪初始化成功");

    // 检查是否有输入参数
    if(argc > 1) {
        // 将第一个参数转换为整数
        int a = atoi(argv[1]);
        if(a == 1){
            data_pub.doubleDH(1000, 1000);
            RCLCPP_INFO(logger, GREEN "open!" RESET); 
        } else if(a == 2){
            data_pub.doubleDH(200, 200);
            RCLCPP_INFO(logger, GREEN "close!" RESET); 

        }
    }

}