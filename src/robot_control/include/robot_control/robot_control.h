#pragma once

#include "robot_control/lib_common.h"

#include <string.h>
// #include <ros/ros.h>
#include "rclcpp/rclcpp.hpp"
#include <vector>
#include <cmath>
// #include <tf/transform_listener.h>
// #include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <rclcpp_action/rclcpp_action.hpp>
#include <boost/thread.hpp>
#include "thread"

// std_msgs
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int8.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "nav_msgs/msg/path.hpp"

#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolver.hpp>
#include <kdl/chainiksolverpos_lma.hpp>
#include <kdl/chainiksolverpos_nr.hpp>
#include <kdl/chainiksolverpos_nr_jl.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/chainiksolvervel_pinv.hpp>
#include <kdl/kdl.hpp>
#include <kdl/jacobian.hpp>
#include <kdl/tree.hpp>
#include <kdl/segment.hpp>
#include <kdl/chainfksolver.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <kdl/frames_io.hpp>

#include <ompl/base/SpaceInformation.h>
#include <ompl/base/spaces/SE3StateSpace.h> 
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/base/ScopedState.h>
#include <ompl/base/ProblemDefinition.h>
#include <ompl/base/PlannerStatus.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/planners/rrt/RRT.h>
#include <ompl/geometric/planners/rrt/RRTstar.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>

#include "coal/math/transform.h"
#include "coal/mesh_loader/loader.h"
#include "coal/BVH/BVH_model.h"
#include "coal/collision.h"
#include "coal/collision_data.h"

#include <urdf/model.h>

#include <libserial/SerialPort.h>

using namespace KDL;
using namespace std;
using namespace Eigen;
using namespace def_msgs;

inline array<double, 7> jnt_effort,jnt_position;
inline array<double, 7> jnt_effort_l,jnt_position_l,jnt_effort_r,jnt_position_r, jnt_pos_current_l2, jnt_pos_current_r2, jnt_pos_vir_l2, jnt_pos_vir_r2;
inline def_msgs::Pose car_pos_vir_l2, car_pos_vir_r2, car_pos_current_l2, car_pos_current_r2;
inline MatrixXd theta_limit;
inline MatrixXd effort_limit;
inline double dt = 0.002;
inline int istest = 0;
inline CONTROL_MODE_TYPE ctrl_mode = rviz_ctrl;

inline array<double, 80> container;
inline bool detect_flag = false;

inline int flag_cam = 0;
inline int flag_door = 0;


////////////////////////////////
namespace ob = ompl::base;
namespace og = ompl::geometric;

inline Eigen::VectorXd robot_goal =
    (Eigen::VectorXd(6) << 2, 0.1, 1, 0, 0, M_PI_2).finished();
inline Eigen::VectorXd robot_goal2 =
    (Eigen::VectorXd(6) << 2, 0.1, 1, 0, 0, M_PI_2).finished();
inline Eigen::VectorXd robot_start =
    (Eigen::VectorXd(6) << 1, 0, 0.33, 0, M_PI_2, M_PI).finished();
//调整货架整个的位置
inline Eigen::VectorXd shelve = //从上往下第二个货架
    (Eigen::VectorXd(6) << 2+0.0, 0+0, 0.1+0.52*2, 0, 0, 0).finished();

struct BoxWithPose
{
    std::shared_ptr<coal::Box> box;
    coal::Transform3s T;
};

//显示
inline std::vector<visualization_msgs::msg::Marker>
ObstaclesToMarkers(const std::vector<def_msgs::obstacle>& obstacles,
                   const std::string& frame_id,
                   int start_id = 0,
                   const std::string& ns = "obstacles")
{
  std::vector<visualization_msgs::msg::Marker> markers;
  markers.reserve(obstacles.size());

  int id = start_id;

  for (const auto& obs : obstacles)
  {
    visualization_msgs::msg::Marker m;

    // header
    m.header.frame_id = frame_id;
    rclcpp::Clock clock(RCL_ROS_TIME);    
    m.header.stamp = clock.now();
    // identity
    m.ns = ns;
    m.id = id++;
    m.type = visualization_msgs::msg::Marker::CUBE;
    m.action = visualization_msgs::msg::Marker::ADD;

    // pose
    m.pose.position.x = obs.position.x();
    m.pose.position.y = obs.position.y();
    m.pose.position.z = obs.position.z();

    m.pose.orientation.w = obs.quat.w();
    m.pose.orientation.x = obs.quat.x();
    m.pose.orientation.y = obs.quat.y();
    m.pose.orientation.z = obs.quat.z();

    // scale (size)
    m.scale.x = obs.size.x();
    m.scale.y = obs.size.y();
    m.scale.z = obs.size.z();

    // color（默认给个可见颜色，可按需修改）
    m.color.r = 0.1;
    m.color.g = 0.7;
    m.color.b = 1;
    m.color.a = 0.8;
    // lifetime（0 = 永久）
    m.lifetime = rclcpp::Duration(0, 0);
    markers.push_back(m);
  }

  return markers;
}

inline std::vector<BoxWithPose>
convertObstacleToBoxWithPose(const std::vector<def_msgs::obstacle>& obstacles)
{
    std::vector<BoxWithPose> result;
    result.reserve(obstacles.size());

    for (const auto& obs : obstacles)
    {
        BoxWithPose bwp;

        // 1. 创建 box（尺寸）
        bwp.box = std::make_shared<coal::Box>(
            obs.size[0],
            obs.size[1],
            obs.size[2]
        );

        // 2. 位姿 Transform
        bwp.T.setIdentity();

        bwp.T.translation() = coal::Vec3s(obs.position[0], obs.position[1], obs.position[2]);
        // 旋转
        Eigen::Quaterniond q = obs.quat;
        q.normalize();

        bwp.T.setRotation(
            q.toRotationMatrix().template cast<coal::CoalScalar>()
        );

        result.push_back(bwp);
    }

    return result;
}

inline void savePathPoseToTxt(const nav_msgs::msg::Path& out,
                       const std::string& filename)
{
    if (out.poses.empty())
    {
        printf("Path is empty, nothing to save.");
        return;
    }

    std::ofstream ofs(filename.c_str());
    if (!ofs.is_open())
    {
        std::cout << "Failed to open file: " << filename << std::endl;  
        return;
    }

    ofs << std::fixed << std::setprecision(6);

    for (const auto& ps : out.poses)
    {
        ofs << ps.pose.position.x << " "
            << ps.pose.position.y << " "
            << ps.pose.position.z << " "
            << ps.pose.orientation.x << " "
            << ps.pose.orientation.y << " "
            << ps.pose.orientation.z << " "
            << ps.pose.orientation.w << "\n";
    }

    ofs.close();

    std::cout << "Saved " << out.poses.size() << " poses to " << filename <<  std::endl;
}

// 输入：
// 箱子中心点 center (x,y,z)
// 箱子外尺寸 L, W, H
// 壁厚 t
// 输出：
// 5 个 std::shared_ptr<coal::Box>
// 同时给出它们各自的 Transform（否则只有 Box 没法用）
inline std::vector<BoxWithPose>
makeHollowBinFromCenter(const coal::Vec3s& center,
                        double L, double W, double H, double t)
{
    std::vector<BoxWithPose> boxes;

    coal::Transform3s T0 = coal::Transform3s::Identity();
    T0.translation() = center;

    // ======================
    // 1) 底板  L x W x t
    // ======================
    {
        auto box = std::make_shared<coal::Box>(L, W, t);
        coal::Transform3s T = T0;
        T.translation() += coal::Vec3s(0, 0, -(H * 0.5 - t * 0.5));
        boxes.push_back({box, T});
    }

    const double wallH = H - t;

    // ======================
    // 2) 前后墙  L x t x (H - t)
    // ======================
    {
        auto box = std::make_shared<coal::Box>(L, t, wallH);

        // y +
        coal::Transform3s T1 = T0;
        T1.translation() += coal::Vec3s(0, +(W * 0.5 - t * 0.5), -(t * 0.5));
        boxes.push_back({box, T1});

        // y -
        coal::Transform3s T2 = T0;
        T2.translation() += coal::Vec3s(0, -(W * 0.5 - t * 0.5), -(t * 0.5));
        boxes.push_back({box, T2});
    }

    // ======================
    // 3) 左右墙  t x W x (H - t)
    // ======================
    {
        auto box = std::make_shared<coal::Box>(t, W, wallH);

        // x +
        coal::Transform3s T1 = T0;
        T1.translation() += coal::Vec3s(+(L * 0.5 - t * 0.5), 0, -(t * 0.5));
        boxes.push_back({box, T1});

        // x -
        coal::Transform3s T2 = T0;
        T2.translation() += coal::Vec3s(-(L * 0.5 - t * 0.5), 0, -(t * 0.5));
        boxes.push_back({box, T2});
    }

    return boxes;
}

// coal::Vec3s center(2, 0.06 , 0.73);   // 箱体几何中心
// double L = 0.35, W = 0.52, H = 0.15;
// double t = 0.02;

inline std::vector<BoxWithPose> bin_boxes;

//显示函数
inline visualization_msgs::msg::Marker boxToMarker(
    const BoxWithPose& b,
    int id,
    const std::string& frame,
    const std_msgs::msg::ColorRGBA& color
    )
{
    visualization_msgs::msg::Marker m;
    m.header.frame_id = frame;
    rclcpp::Clock clock(RCL_ROS_TIME);    
    m.header.stamp = clock.now();
    m.ns = "bin";
    m.id = id;
    m.type = visualization_msgs::msg::Marker::CUBE;
    m.action = visualization_msgs::msg::Marker::ADD;

    // 位置（中心）
    m.pose.position.x = b.T.translation().x();
    m.pose.position.y = b.T.translation().y();
    m.pose.position.z = b.T.translation().z();

    // 方向（这里假设没旋转）
    Eigen::Quaterniond q(b.T.getRotation());
    m.pose.orientation.x = q.x();
    m.pose.orientation.y = q.y();
    m.pose.orientation.z = q.z();
    m.pose.orientation.w = q.w();

    // 尺寸
    const auto hs = b.box->halfSide;
    m.scale.x = 2.0 * hs[0];
    m.scale.y = 2.0 * hs[1];
    m.scale.z = 2.0 * hs[2];
    // std::cout << "halfSide = [ "
    //         << 2.0 *hs[0] << ", "
    //         << 2.0 *hs[1] << ", "
    //         << 2.0 *hs[2] << " ]" << std::endl;
    m.color = color;
    m.lifetime = rclcpp::Duration(0, 0);
    return m;
}

//凸包
inline std::shared_ptr<coal::ConvexBase> loadConvexMesh(const std::string& file_name) {
  coal::NODE_TYPE bv_type = coal::BV_AABB;
  coal::MeshLoader loader(bv_type);
  coal::BVHModelPtr_t bvh = loader.load(file_name);
  bvh->buildConvexHull(true, "Qt");//构建凸包，精度降低，碰撞检测快几个数量级
  return bvh->convex;
}
//原始网格
inline coal::BVHModelPtr_t loadMesh(const std::string& file_name) {
  coal::MeshLoader loader(coal::BV_AABB);
  coal::BVHModelPtr_t bvh = loader.load(file_name);
  return bvh;   
}

//自定义 SE3 姿态采样器
class BoundedSE3Sampler : public ompl::base::StateSampler
{
public:
    BoundedSE3Sampler(const ompl::base::StateSpace *space)
        : ompl::base::StateSampler(space),
          se3_(space->as<ompl::base::SE3StateSpace>()),
          uni_(0.0, 1.0)
    {
    }

    void sampleUniform(ompl::base::State *state) override
    {
        // static int cnt = 0;
        // if ((cnt++ % 200) == 0) printf("Custom sampler called");
        auto *s = state->as<ompl::base::SE3StateSpace::StateType>();

        // 给一点余量
        double margin = 0.0;

        ob::RealVectorBounds bounds(3);
        for (int i = 0; i < 3; ++i)
        {
            double low  = std::min(robot_start[i], robot_goal[i]) - margin;
            double high = std::max(robot_start[i], robot_goal[i]) + margin;

            bounds.setLow (i, low);
            bounds.setHigh(i, high);
        }

        // // // 1️⃣ 位置：正常采样
        // const auto &bounds = se3_->getBounds();
        s->setXYZ(
            rng_.uniformReal(bounds.low[0] - 0.05, bounds.high[0] + 0.12),
            rng_.uniformReal(bounds.low[1] - 0.07, bounds.high[1] + 0.07),
            rng_.uniformReal(bounds.low[2] - 0.05, bounds.high[2] + 0.2)
        );

        // double roll  = rng_.uniformReal(-M_PI_2,0);    // 固定
        double roll  = rng_.uniformReal(-M_PI_2,-M_PI_4);    // 固定
        // double pitch = rng_.uniformReal(0, 0);  // [0, π/2]
        double pitch = rng_.uniformReal(-M_PI_4, 0);  // [0, π/2]
        double yaw   = rng_.uniformReal(M_PI_2, M_PI_2);

        // double roll  = rng_.uniformReal(std::min(robot_start[3], robot_goal[3]), std::max(robot_start[3], robot_goal[3]));    // 固定
        // // double pitch = rng_.uniformReal(std::min(robot_start[4], robot_goal[4]), std::max(robot_start[4], robot_goal[4]));  // [0, π/2]
        // double pitch = rng_.uniformReal(-M_PI_2, 0);  // [0, π/2]
        // // double yaw   = rng_.uniformReal(std::min(robot_start[5], robot_goal[5]), std::max(robot_start[5], robot_goal[5]));                      // 固定
        // double yaw   = rng_.uniformReal(0, std::max(robot_start[5], robot_goal[5]));
        tf2::Quaternion q;
        q.setRPY(roll, pitch, yaw);
        q.normalize();

        s->rotation().x = q.x();
        s->rotation().y = q.y();
        s->rotation().z = q.z();
        s->rotation().w = q.w();
    }

    void sampleUniformNear(ompl::base::State *state,
                           const ompl::base::State *near,
                           double distance) override
    {
        sampleUniform(state);  // 简化处理（够用）
    }

    void sampleGaussian(ompl::base::State *state,
                        const ompl::base::State *mean,
                        double stdDev) override
    {
        sampleUniform(state);
    }

private:
    const ompl::base::SE3StateSpace *se3_;
    ompl::RNG rng_;
    std::uniform_real_distribution<double> uni_;
};


inline bool collide_check(const std::string& file_name, geometry_msgs::msg::PoseStamped ps_goal, std::vector<BoxWithPose> obstacle_boxes){

    std::shared_ptr<coal::ConvexBase> robot_mesh = loadConvexMesh(file_name);

    coal::Transform3s T_robot,T_robot_e, T_robot_camera;
    T_robot.setIdentity();  
    T_robot.setTranslation(coal::Vec3s(ps_goal.pose.position.x, ps_goal.pose.position.y, ps_goal.pose.position.z));
    coal::Quaternion3f qr(ps_goal.pose.orientation.w,ps_goal.pose.orientation.x, ps_goal.pose.orientation.y, ps_goal.pose.orientation.z);
    T_robot.setQuatRotation(qr);

    // 定义 T_7_e
    coal::Transform3s T_7_e;
    T_7_e.setIdentity();
    T_7_e.setTranslation(coal::Vec3s(-0.035, 0.0, -0.250));
    coal::Quaternion3f qT(1.0, 0.0, 0.0, 0.0); // w, x, y, z
    T_7_e.setQuatRotation(qT);

    // 定义 T_7_camera
    coal::Transform3s T_7_camera;
    T_7_camera.setIdentity();
    T_7_camera.setTranslation(coal::Vec3s(-0.0345, -0.065, -0.085));
    // coal::Quaternion3f qT(1.0, 0.0, 0.0, 0.0); // w, x, y, z
    T_7_camera.setQuatRotation(qT);

    //將末端的位姿轉換到碰撞檢測的坐標系，碰撞檢測的坐標系就是末端第七个关节坐标系
    T_robot_e = T_robot * T_7_e.inverse();

    //计算相机的坐标系
    T_robot_camera = T_robot_e * T_7_camera;

    // 3. coal 碰撞检测
    coal::CollisionRequest req, req2, req3, req4; 
    req.security_margin = 0.025;  // 这里设为 0.01，clearance 就是“真实距离”
    req2.security_margin = 0.03;  // 这里设为 0.01，clearance 就是“真实距离”
    coal::CollisionResult res, res2, res3, res4, res5, res6, res7, res8, res9, res10, res11,
                        res12, res13, res14, res15,res16,res17,
                        res18, res19, res20, res21, res22, res23;

    //相机和箱子，货架的碰撞检测    
    coal::collide(obstacle_boxes[1].box.get(), obstacle_boxes[1].T, //左右
                obstacle_boxes[10].box.get(), T_robot_camera,
                req, res18);

    coal::collide(obstacle_boxes[2].box.get(), obstacle_boxes[2].T,
                obstacle_boxes[10].box.get(), T_robot_camera,
                req, res19);

    coal::collide(obstacle_boxes[3].box.get(), obstacle_boxes[3].T,
                obstacle_boxes[10].box.get(), T_robot_camera,
                req, res20);

    coal::collide(obstacle_boxes[4].box.get(), obstacle_boxes[4].T,
                obstacle_boxes[10].box.get(), T_robot_camera,
                req, res21);

    //夹爪和箱子，货架，身体的碰撞检测 
    
    coal::collide(obstacle_boxes[1].box.get(), obstacle_boxes[1].T, //左右
                robot_mesh.get(), T_robot_e,
                req, res7);

    coal::collide(obstacle_boxes[2].box.get(), obstacle_boxes[2].T,
                robot_mesh.get(), T_robot_e,
                req, res8);

    coal::collide(obstacle_boxes[3].box.get(), obstacle_boxes[3].T,
                robot_mesh.get(), T_robot_e,
                req, res9);

    coal::collide(obstacle_boxes[4].box.get(), obstacle_boxes[4].T,
                robot_mesh.get(), T_robot_e,
                req, res10);

    if (res.isCollision()||res2.isCollision()||res3.isCollision()||res4.isCollision()||res5.isCollision()||res6.isCollision()||res7.isCollision()||res8.isCollision()||res9.isCollision()||res10.isCollision() 
    ||res11.isCollision()||res12.isCollision()||res13.isCollision()||res14.isCollision()||res15.isCollision()||res16.isCollision()||res17.isCollision()
    ||res18.isCollision()||res19.isCollision()||res20.isCollision()||res21.isCollision()||res22.isCollision()||res23.isCollision()
    )
    {
        return false;

    }
    return true;

}

// -----------------------------
// 自定义状态有效性检测（碰撞检测）
// 这里在 3D 空间中放了一个球形障碍
// 给 OMPL 注册了一个 StateValidityChecker，OMPL 在规划过程中自动调用 isValid() 来判断状态是否可用
// RRT 采样一个新状态 OMPL 立刻调用isValid：
// 不定义 isValid）OMPL 不会检查任何碰撞、不检查边界、不检查可达性
// -----------------------------
class ValidityChecker : public ob::StateValidityChecker
{
public:
    ValidityChecker(const ob::SpaceInformationPtr &si,
                    std::shared_ptr<coal::ConvexBase> &robot_mesh,
                    std::vector<BoxWithPose> obstacle_boxes)
        : ob::StateValidityChecker(si)
        , robot_mesh(robot_mesh)
        , obstacle_boxes(obstacle_boxes)
    {}

    bool isValid(const ob::State *state) const override
    { 
        return clearance(state) > 0.0;   // >0 视为无碰
    }

    double clearance(const ob::State *state) const override
    {
        // sleep(0.01);
        // 1. 取出 SE3 状态
        const auto *se3 = state->as<ob::SE3StateSpace::StateType>();
        const auto &q   = se3->rotation();   // SO3  部分

        // 2. 把 OMPL 的状态转成 coal 的变换 T_robot
        coal::Transform3s T_robot,T_robot_e, T_robot_camera;
        T_robot.setIdentity();  
        T_robot.setTranslation(coal::Vec3s(se3->getX(), se3->getY(), se3->getZ()));
        coal::Quaternion3f qr(q.w,q.x, q.y, q.z);
        T_robot.setQuatRotation(qr);

        // 定义 T_7_e
        coal::Transform3s T_7_e;
        T_7_e.setIdentity();
        T_7_e.setTranslation(coal::Vec3s(-0.035, 0.0, -0.250));
        coal::Quaternion3f qT(1.0, 0.0, 0.0, 0.0); // w, x, y, z
        T_7_e.setQuatRotation(qT);

        // 定义 T_7_camera
        coal::Transform3s T_7_camera;
        T_7_camera.setIdentity();
        T_7_camera.setTranslation(coal::Vec3s(-0.0345, -0.065, -0.085));
        // coal::Quaternion3f qT(1.0, 0.0, 0.0, 0.0); // w, x, y, z
        T_7_camera.setQuatRotation(qT);

        //將末端的位姿轉換到碰撞檢測的坐標系，碰撞檢測的坐標系就是末端第七个关节坐标系
        T_robot_e = T_robot * T_7_e.inverse();

        //计算相机的坐标系
        T_robot_camera = T_robot_e * T_7_camera;

        // 3. coal 碰撞检测
        coal::CollisionRequest req, req2, req3, req4; 
        req.security_margin = 0.025;  // 这里设为 0.01，clearance 就是“真实距离”
        req2.security_margin = 0.03;  // 这里设为 0.01，clearance 就是“真实距离”
        coal::CollisionResult res, res2, res3, res4, res5, res6, res7, res8, res9, res10, res11,
                            res12, res13, res14, res15,res16,res17,
                            res18, res19, res20, res21, res22, res23;

        //相机和箱子，货架的碰撞检测    
        coal::collide(obstacle_boxes[1].box.get(), obstacle_boxes[1].T, //左右
                    obstacle_boxes[10].box.get(), T_robot_camera,
                    req, res18);

        coal::collide(obstacle_boxes[2].box.get(), obstacle_boxes[2].T,
                    obstacle_boxes[10].box.get(), T_robot_camera,
                    req, res19);

        coal::collide(obstacle_boxes[3].box.get(), obstacle_boxes[3].T,
                    obstacle_boxes[10].box.get(), T_robot_camera,
                    req, res20);

        coal::collide(obstacle_boxes[4].box.get(), obstacle_boxes[4].T,
                    obstacle_boxes[10].box.get(), T_robot_camera,
                    req, res21);
        coal::collide(obstacle_boxes[6].box.get(), obstacle_boxes[6].T,
                    obstacle_boxes[10].box.get(), T_robot_camera,
                    req, res22);
        coal::collide(obstacle_boxes[5].box.get(), obstacle_boxes[5].T,
                    obstacle_boxes[10].box.get(), T_robot_camera,
                    req, res23);


        //抓取物体和箱子，货架的碰撞检测    
        coal::collide(obstacle_boxes[1].box.get(), obstacle_boxes[1].T, //左右
                    obstacle_boxes[9].box.get(), T_robot,
                    req, res12);

        coal::collide(obstacle_boxes[2].box.get(), obstacle_boxes[2].T,
                    obstacle_boxes[9].box.get(), T_robot,
                    req, res13);

        coal::collide(obstacle_boxes[3].box.get(), obstacle_boxes[3].T,
                    obstacle_boxes[9].box.get(), T_robot,
                    req, res14);

        coal::collide(obstacle_boxes[4].box.get(), obstacle_boxes[4].T,
                    obstacle_boxes[9].box.get(), T_robot,
                    req, res15);
                    ///////////////////////////////////////////
        coal::collide(obstacle_boxes[11].box.get(), obstacle_boxes[11].T,
                    obstacle_boxes[9].box.get(), T_robot,
                    req, res16);
        coal::collide(obstacle_boxes[5].box.get(), obstacle_boxes[5].T,
                    obstacle_boxes[9].box.get(), T_robot,
                    req, res17);
        //box 
        // coal::collide(bin_boxes[0].box.get(), bin_boxes[0].T, //底板
        //             robot_mesh.get(), T_robot_e,
        //             req, res6);
        //夹爪和箱子，货架，身体的碰撞检测 
        
        coal::collide(obstacle_boxes[1].box.get(), obstacle_boxes[1].T, //左右
                    robot_mesh.get(), T_robot_e,
                    req, res7);

        coal::collide(obstacle_boxes[2].box.get(), obstacle_boxes[2].T,
                    robot_mesh.get(), T_robot_e,
                    req, res8);

        coal::collide(obstacle_boxes[3].box.get(), obstacle_boxes[3].T,
                    robot_mesh.get(), T_robot_e,
                    req, res9);

        coal::collide(obstacle_boxes[4].box.get(), obstacle_boxes[4].T,
                    robot_mesh.get(), T_robot_e,
                    req, res10);

        coal::collide(obstacle_boxes[5].box.get(), obstacle_boxes[5].T,
                      robot_mesh.get(), T_robot_e,
                      req, res);
        coal::collide(obstacle_boxes[6].box.get(), obstacle_boxes[6].T,
                      robot_mesh.get(), T_robot_e,
                      req, res2);
        coal::collide(obstacle_boxes[7].box.get(), obstacle_boxes[7].T,
                      robot_mesh.get(), T_robot_e,
                      req, res3);
        coal::collide(obstacle_boxes[8].box.get(), obstacle_boxes[8].T,
                      robot_mesh.get(), T_robot_e,
                      req, res4);
        /////////////////////////////////////////////////////////////////////////////
        // coal::collide(obstacle_boxes[9].box.get(), obstacle_boxes[9].T,
        //               robot_mesh.get(), T_robot_e,
        //               req, res5);

        // coal::collide(obstacle_boxes[10].box.get(), obstacle_boxes[10].T,
        //               robot_mesh.get(), T_robot_e,
        //               req, res11);
        
        // 4. 把结果转成 OMPL 需要的 “距离”
        // 如果发生碰撞：返回一个负值（穿透深度的相反数）
        // if (res6.isCollision()||res7.isCollision()||res8.isCollision()||res9.isCollision()||res10.isCollision())
        if (res.isCollision()||res2.isCollision()||res3.isCollision()||res4.isCollision()||res5.isCollision()||res6.isCollision()||res7.isCollision()||res8.isCollision()||res9.isCollision()||res10.isCollision() 
        ||res11.isCollision()||res12.isCollision()||res13.isCollision()||res14.isCollision()||res15.isCollision()||res16.isCollision()||res17.isCollision()
        ||res18.isCollision()||res19.isCollision()||res20.isCollision()||res21.isCollision()||res22.isCollision()||res23.isCollision()
        )
        {
            return -1;
            // coal::Contact c = res.getContact(0);
            // // penetration_depth 通常是 >0（重叠深度）
            // return -c.penetration_depth;
        }
        else
        {
            // 没碰撞：如果库有最小距离接口用它，没有就给个固定的小正数
            // TODO: 如果 coal::CollisionResult 有 getMinDistance() 可改成真实距离
            return 1;  // 例如默认安全 5cm，自己按需要改
        }
    }

private:
    std::shared_ptr<coal::ConvexBase> robot_mesh;
    std::vector<BoxWithPose> obstacle_boxes;
};


inline geometry_msgs::msg::Pose toPose(const coal::Transform3s& T) {
  geometry_msgs::msg::Pose p;
  auto t = T.getTranslation();
  auto q = T.getQuatRotation();
  p.position.x = t[0]; p.position.y = t[1]; p.position.z = t[2];
  p.orientation.x = q.x(); p.orientation.y = q.y();
  p.orientation.z = q.z(); p.orientation.w = q.w();
  return p;
}

///////////////////////////////////////////////////////////////////////////////////////

namespace ROBOT_CONTROL{
    class robot_control
    {
        private:
            Chain l_chain, r_chain, body_chain;

            rclcpp::Node::SharedPtr nh;
            // 2. 创建发布者和订阅者（使用SharedPtr）
            rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_motor;
            rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_rviz;
            rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr current_sub;

            bool CurSubFlag;
            sensor_msgs::msg::JointState CurrentState;
            // MatrixXd theta_limit;
            // MatrixXd effort_limit;
            std::vector<std::string> joint_names_18_;
            urdf::Model urdf_model_;
            KDL::Tree   kdl_tree_;
            rclcpp::Logger logger_{rclcpp::get_logger("robot_control")};
            rclcpp::Clock::SharedPtr clock;
        public:
            MatrixXd theta_limit;
            MatrixXd theta_limit_18body;
            MatrixXd effort_limit;
            // robot_control();
            robot_control(const char* urdf_path, const char* base_link, const char* l_end_link, const char* r_end_link);
            robot_control(const char* urdf_path, const char* base_link, const char* l_end_link, const char* r_end_link, const char* body_end_link);
            // ~robot_control();
            MatrixXd computejacobian(std::array<double, 7> jnt_pos_current, int arm);
            int kdl_fk(Eigen::VectorXd joint, def_msgs::Pose& pose, int arm);
            int kdl_fk(std::array<double, 7> joint, def_msgs::Pose& pose, int arm);
            int kdl_ik(std::array<double, 7> j, Eigen::Vector3d vec, Eigen::Vector3d rpy, std::array<double, 7>& result, int arm);
            bool getCurrentState(sensor_msgs::msg::JointState& JointState);
            void CurrentStateCallback(const sensor_msgs::msg::JointState::SharedPtr &msg);
            Plan_Res_Arm four_joint_plan(std::array<double, 4> qp, std::array<double, 4> qv, std::array<double, 4> qa, std::array<double, 4> qp2, double t, double dt);
            Plan_Res_Arm multi_joint_plan(vector<array<double, 7>> joint_point, vector<double> t, double dt);
            Plan_Res_Arm line_plan(array<double, 7> q_init, VectorXd pose_start, VectorXd pose_end, double t, int arm);
            Plan_Res_Arm circle_plan(array<double, 7> q_init, Vector3d vec, Vector3d rpy, double t, int arm);
            void move(Plan_Res_body motion, int move_mode);
            void move(Plan_Res_Dual motion, int move_mode);
            void move(Plan_Res_Dual motion, int move_mode, int mode);
            void move(Plan_Res_Arm motion, int move_mode);
            void move(Plan_Res_Arm motion, int move_mode, int four);
            void move_ele(Plan_Res_Dual motion, int move_mode);
            void move_ele(Plan_Res_Dual motion, int move_mode, int mode);

            nav_msgs::msg::Path rrt_plan(const std::string& file_name, Eigen::VectorXd robot_start, Eigen::VectorXd robot_goal, std::vector<BoxWithPose> obstacle_boxes, int rrt_flag, double rrt_time);
            
            int kdl_ik_18body_dual_body(std::array<double, 18> j_init,Eigen::Vector3d vecL,Eigen::Vector3d rpyL,Eigen::Vector3d vecR,Eigen::Vector3d rpyR,Eigen::Vector3d rpyBody,std::array<double, 18>& result);
            bool compute_com_and_jac_base_18(
                const std::string& base_link_name,
                const std::array<double,18>& q18,
                Eigen::Vector3d& com_base,
                Eigen::Matrix<double,3,18>& Jcom_base,
                bool verbose_per_link=false) const;
            int findSegIndex(const KDL::Chain& chain,const std::string& link_name) const;
            Plan_Res_Arm reverseArmTraj(const Plan_Res_Arm& in);
    };
}

namespace CAMERA_READ{
    class camera_read
    {
        private:
            vector<double> container;
            bool detect_flag, detect_flag2;
            rclcpp::Node::SharedPtr nh;
            rclcpp::Logger logger_{rclcpp::get_logger("robot_control")};
            rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr vision_pose_base, door_plane_normal;
            std_msgs::msg::Float64MultiArray msg_camera, msg_camera2;
        public:
            camera_read();
            // ~camera_read();
            bool getCurrentState(std_msgs::msg::Float64MultiArray& camera_data);
            bool get_plane_normal(std_msgs::msg::Float64MultiArray& camera_data);
            void CurrentStateCallback(const std_msgs::msg::Float64MultiArray::SharedPtr& msg);
            void CurrentStateCallback2(const std_msgs::msg::Float64MultiArray::SharedPtr& msg);
    };
}


inline uint16_t calculateCRC(uint8_t* data, size_t length) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < length; i++) {
        crc ^= data[i];
        for (int j = 0; j < 8; j++) {
            if (crc & 0x0001) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc = crc >> 1;
            }
        }
    }
    return crc;
}

class DHGripperController {
private:
    LibSerial::SerialPort ser_; 
    
public:
    DHGripperController(const std::string& port = "/dev/ttyUSB0", int baudrate = 115200) {
        
        // 1. 打开串口（使用Open，不是open）
        ser_.Open(port);
        
        // 2. 设置波特率（需要转换枚举）
        using namespace LibSerial;
        BaudRate baud;
        switch(baudrate) {
            case 9600: baud = BaudRate::BAUD_9600; break;
            case 19200: baud = BaudRate::BAUD_19200; break;
            case 38400: baud = BaudRate::BAUD_38400; break;
            case 57600: baud = BaudRate::BAUD_57600; break;
            case 115200: baud = BaudRate::BAUD_115200; break;
            default: baud = BaudRate::BAUD_115200;
        }
        ser_.SetBaudRate(baud);
        
        // 3. 设置8N1参数
        // ser_.SetCharacterSize(CharacterSize::CHAR_SIZE_8);
        // ser_.SetFlowControl(FlowControl::FLOW_CONTROL_NONE);
        // ser_.SetParity(Parity::PARITY_NONE);
        // ser_.SetStopBits(StopBits::STOP_BITS_1);
        
        // 4. 设置超时
        ser_.SetVTime(5);  // 500ms超时
        
        // 5. 检查是否打开（使用IsOpen，不是isOpen）
        if (!ser_.IsOpen()) {
            throw std::runtime_error("无法打开串口: " + port);
        }
        
        // 6. 如果是ROS2环境，使用printf
        // 如果还没有rclcpp节点，先用printf
        printf("串口 %s 打开成功，波特率: %d\n", port.c_str(), baudrate);
            
    }
    
    ~DHGripperController() {
        if (ser_.IsOpen()) {      // 注意是IsOpen()
            ser_.Close();         // 注意是Close()
        }
    }

    
    bool sendCommand(uint8_t gripper_id, uint8_t function_code, std::vector<uint8_t> data) {
        // 构建命令
        std::vector<uint8_t> cmd = {gripper_id, function_code};
        cmd.insert(cmd.end(), data.begin(), data.end());
        
        // 计算CRC
        uint16_t crc = calculateCRC(cmd.data(), cmd.size());
        cmd.push_back(crc & 0xFF);
        cmd.push_back((crc >> 8) & 0xFF);
        
        // 发送命令
        // 清空缓冲区
        ser_.FlushIOBuffers();
        ser_.Write(cmd);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        
        // 读取响应
        std::string response;
        size_t bytes_available = ser_.GetNumberOfBytesAvailable();
        
        if (bytes_available > 0) {
            ser_.Read(response, bytes_available, 500); // 500ms超时
        }
        
        // 打印调试信息
        printf("发送到夹爪 %d: ", gripper_id);
        for (auto b : cmd) printf("%02X ", b);
        printf("\n");
        
        if (!response.empty()) {
                printf("收到响应 (%zu 字节): ", response.size());
                for (auto b : response) printf("%02X ", (uint8_t)b);
                printf("\n");
        }
            
        return !response.empty();
        
    }
    
    bool initializeGripper(uint8_t gripper_id) {
        printf("初始化夹爪 %d...", gripper_id);
        bool success = sendCommand(gripper_id, 0x06, {0x01, 0x00, 0x00, 0xA5});
        if (success) {
            printf("夹爪 %d 初始化命令发送成功", gripper_id);
        } else {
            printf("夹爪 %d 初始化命令发送失败", gripper_id);
        }
        return success;
    }
    
    bool setPosition(uint8_t gripper_id, uint16_t position) {
        printf("设置夹爪 %d 位置: %d", gripper_id, position);
        return sendCommand(gripper_id, 0x06, {
            0x01, 0x03,
            static_cast<uint8_t>((position >> 8) & 0xFF),
            static_cast<uint8_t>(position & 0xFF)
        });
    }
    
    bool setSpeed(uint8_t gripper_id, uint16_t speed) {
        printf("设置夹爪 %d 速度: %d", gripper_id, speed);
        return sendCommand(gripper_id, 0x06, {
            0x01, 0x04,
            static_cast<uint8_t>((speed >> 8) & 0xFF),
            static_cast<uint8_t>(speed & 0xFF)
        });
    }
    
    bool setForce(uint8_t gripper_id, uint16_t force) {
        printf("设置夹爪 %d 力: %d", gripper_id, force);
        return sendCommand(gripper_id, 0x06, {
            0x01, 0x01,
            static_cast<uint8_t>((force >> 8) & 0xFF),
            static_cast<uint8_t>(force & 0xFF)
        });
    }
    
    // 读取寄存器值
    uint16_t readRegister(uint8_t gripper_id, uint16_t register_addr) {
        std::vector<uint8_t> cmd = {
            gripper_id, 
            0x03,  // 功能码：读保持寄存器
            static_cast<uint8_t>((register_addr >> 8) & 0xFF),
            static_cast<uint8_t>(register_addr & 0xFF),
            0x00,  // 读取数量高字节
            0x01   // 读取数量低字节（读1个寄存器）
        };
        
        // 计算CRC
        uint16_t crc = calculateCRC(cmd.data(), cmd.size());
        cmd.push_back(crc & 0xFF);
        cmd.push_back((crc >> 8) & 0xFF);
        
        // 发送命令
        // 清空缓冲区
        ser_.FlushIOBuffers();
        ser_.Write(cmd);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        
       // 读取响应
        std::vector<uint8_t> response;
        uint16_t received_crc;
        size_t bytes_available = ser_.GetNumberOfBytesAvailable();
        
        if (bytes_available > 0) {
            ser_.Read(response, bytes_available, 1000); // 1秒超时
        }
            
        if (response.size() >= 7) {
            // 验证响应格式：地址 + 功能码 + 字节数 + 数据高字节 + 数据低字节 + CRC低字节 + CRC高字节
            if (response[0] == gripper_id && response[1] == 0x03 && response[2] == 0x02) {
                // 提取数据值
                uint16_t value = (response[3] << 8) | response[4];
                reinterpret_cast<uint8_t*>(response.data()), 
                // 验证CRC
                received_crc = (response[6] << 8) | response[5];
                uint16_t calculated_crc = calculateCRC(response.data(), 5);
                
                if (received_crc == calculated_crc) {
                    return value;
                } else {
                    printf("夹爪 %d 读取寄存器 0x%04X CRC校验失败\n", gripper_id, register_addr);
                }
            }
        }
        
        return 0xFFFF;  // 返回错误值
    }
    
    // 读取当前位置
    uint16_t getCurrentPosition(uint8_t gripper_id) {
        // 寄存器 0x0202: 当前位置
        return readRegister(gripper_id, 0x0202);
    }
    
    // 读取当前目标力
    uint16_t getTargetForce(uint8_t gripper_id) {
        // 寄存器 0x0101: 目标力
        return readRegister(gripper_id, 0x0101);
    }
    
    // 读取初始化状态
    bool checkInitState(uint8_t gripper_id) {
        // 寄存器 0x0200: 初始化状态
        uint16_t state = readRegister(gripper_id, 0x0200);
        printf("夹爪 %d 初始化状态: %d (0=未初始化, 1=已初始化)", gripper_id, state);
        return state == 1;
    }
    
    bool autoInitialize() {
        bool success = true;
        // 初始化夹爪1
        if (!checkInitState(1)) {
            if (initializeGripper(1)) {
                // 等待并检查
                for (int i = 0; i < 10; i++) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                    if (checkInitState(1)) {
                        printf("夹爪1初始化成功");
                        break;
                    }
                }
            }
        } else {
            printf("夹爪1已经初始化");
        }
        
        // 初始化夹爪2
        if (!checkInitState(2)) {
            if (initializeGripper(2)) {
                // 等待并检查
                for (int i = 0; i < 10; i++) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                    if (checkInitState(2)) {
                        printf("夹爪2初始化成功");
                        break;
                    }
                }
            }
        } else {
            printf("夹爪2已经初始化");
        }
        
        // 设置默认参数
        setForce(1, 100);
        setSpeed(1, 50);
        setForce(2, 100);
        setSpeed(2, 50);
        return true;
    }
};

class Gripper_DataPub {
public:
    Gripper_DataPub() {
        // 获取ROS参数
        rclcpp::Node::SharedPtr private_nh;
        std::string port = "/dev/ttyUSB0";
        int baudrate = 115200;
        
        printf("创建DHGripperController: port=%s, baudrate=%d", port.c_str(), baudrate);
        
        // 创建控制器
        controller_ = new DHGripperController(port, baudrate);
    }
    
    ~Gripper_DataPub() {
        if (controller_) {
            delete controller_;
        }
    }
    
    bool init() {
        return controller_->autoInitialize();
    }
    
    // 完整控制接口
    void rightHand(uint16_t position) {
        printf("手到位置: %d", position);
        controller_->setPosition(1, position);
    }
    
    void leftHand(uint16_t position) {
        printf("右手到位置: %d", position);
        controller_->setPosition(2, position);
    }
    
    // 两个夹爪到相同位置
    void doubleDH(uint16_t position) {
        printf("两个夹爪到位置: %d", position);
        controller_->setPosition(1, position);
        controller_->setPosition(2, position);
    }
    
    // 两个夹爪到不同位置
    void doubleDH(uint16_t position1, uint16_t position2) {
        printf("左手到 %d, 右手到 %d", position1, position2);
        controller_->setPosition(1, position1);
        controller_->setPosition(2, position2);
    }
    
    void rightHandSpeed(uint16_t position, uint16_t speed) {
        printf("左手到位置 %d, 速度 %d", position, speed);
        controller_->setSpeed(1, speed);
        controller_->setPosition(1, position);
    }
    
    void leftHandSpeed(uint16_t position, uint16_t speed) {
        printf("右手到位置 %d, 速度 %d", position, speed);
        controller_->setSpeed(2, speed);
        controller_->setPosition(2, position);
    }
    
    void doubleDHSpeed(uint16_t position, uint16_t speed) {
        printf("两个夹爪到位置 %d, 速度 %d", position, speed);
        controller_->setSpeed(1, speed);
        controller_->setSpeed(2, speed);
        controller_->setPosition(1, position);
        controller_->setPosition(2, position);
    }
    
    void doubleDHSpeed(uint16_t position1, uint16_t speed1, 
                       uint16_t position2, uint16_t speed2) {
        printf("左手到位置 %d(速度 %d), 右手到位置 %d(速度 %d)", 
                position1, speed1, position2, speed2);
        controller_->setSpeed(1, speed1);
        controller_->setSpeed(2, speed2);
        controller_->setPosition(1, position1);
        controller_->setPosition(2, position2);
    }
    
    void goHome() {
        printf("回到默认位置 (张开)");
        doubleDH(0, 0);
    }
    
    // 读取夹爪状态信息
    vector<double>  printGripperStatus() {
        
        // 读取夹爪1信息
        uint16_t pos1 = controller_->getCurrentPosition(1);
        uint16_t force1 = controller_->getTargetForce(1);
        bool init1 = controller_->checkInitState(1);
        printf("夹爪1 (左手):");
        printf("  当前位置: %d", pos1);
        printf("  目标力: %d", force1);
        printf("  初始化状态: %s", init1 ? "已初始化" : "未初始化");
        
        // 读取夹爪2信息
        uint16_t pos2 = controller_->getCurrentPosition(2);
        uint16_t force2 = controller_->getTargetForce(2);
        bool init2 = controller_->checkInitState(2); 
        printf("夹爪2 (右手):");
        printf("  当前位置: %d", pos2);
        printf("  目标力: %d", force2);

        double d1 = (double)pos1;
        double d2 = (double)pos2;

        vector<double> gripper_pos;
        gripper_pos.push_back(d1);
        gripper_pos.push_back(d2);
        return gripper_pos;
    }
    
private:
    DHGripperController* controller_;
};