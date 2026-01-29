cmake_minimum_required(VERSION 3.8)
project(robot_control)

## Compile as C++11, supported in ROS Kinetic and newer
# add_compile_options(-std=c++11)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(urdf REQUIRED)
find_package(rosbag2 REQUIRED)

find_package(nav_msgs REQUIRED)
find_package(urdf REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# find_package(libserial REQUIRED)
include_directories(/usr/include/libserial)
link_directories(/usr/lib/aarch64-linux-gnu)
# 2. 查找 pkg-config
# 系统依赖
find_package(Threads REQUIRED)
include_directories(opt/ros/humble/include/sensor_msgs)
include_directories(
    /opt/ros/humble/include  
)
include_directories(
    /opt/ros/humble/include/action_msgs
    /opt/ros/humble/include/actionlib_msgs
    /opt/ros/humble/include/ament_index_cpp
    /opt/ros/humble/include/builtin_interfaces
    /opt/ros/humble/include/class_loader
    # /opt/ros/humble/include/coal
    /opt/ros/humble/include/composition_interfaces
    /opt/ros/humble/include/control_msgs
    /opt/ros/humble/include/diagnostic_msgs
    /opt/ros/humble/include/eigenpy
    /opt/ros/humble/include/fastcdr
    /opt/ros/humble/include/fastrtps
    /opt/ros/humble/include/foonathan_memory
    /opt/ros/humble/include/geometry_msgs
    /opt/ros/humble/include/image_transport
    /opt/ros/humble/include/interactive_markers
    /opt/ros/humble/include/kdl_parser
    /opt/ros/humble/include/keyboard_handler
    /opt/ros/humble/include/laser_geometry
    /opt/ros/humble/include/libstatistics_collector
    /opt/ros/humble/include/libyaml_vendor
    /opt/ros/humble/include/lifecycle_msgs
    /opt/ros/humble/include/map_msgs
    /opt/ros/humble/include/message_filters
    /opt/ros/humble/include/moodycamel
    /opt/ros/humble/include/nav_msgs
    /opt/ros/humble/include/pluginlib
    /opt/ros/humble/include/rcl
    /opt/ros/humble/include/rcl_action
    /opt/ros/humble/include/rcl_interfaces
    /opt/ros/humble/include/rcl_lifecycle
    /opt/ros/humble/include/rcl_logging_interface
    /opt/ros/humble/include/rcl_yaml_param_parser
    /opt/ros/humble/include/rclcpp
    /opt/ros/humble/include/rclcpp_action
    /opt/ros/humble/include/rclcpp_components
    /opt/ros/humble/include/rclcpp_lifecycle
    /opt/ros/humble/include/rcpputils
    /opt/ros/humble/include/rcutils
    /opt/ros/humble/include/resource_retriever
    /opt/ros/humble/include/rmw
    /opt/ros/humble/include/rmw_dds_common
    /opt/ros/humble/include/rmw_fastrtps_cpp
    /opt/ros/humble/include/rmw_fastrtps_shared_cpp
    /opt/ros/humble/include/robot_state_publisher
    /opt/ros/humble/include/rosbag2_compression
    /opt/ros/humble/include/rosbag2_compression_zstd
    /opt/ros/humble/include/rosbag2_cpp
    /opt/ros/humble/include/rosbag2_interfaces
    /opt/ros/humble/include/rosbag2_storage
    /opt/ros/humble/include/rosbag2_storage_default_plugins
    /opt/ros/humble/include/rosbag2_transport
    /opt/ros/humble/include/rosgraph_msgs
    /opt/ros/humble/include/rosidl_runtime_c
    /opt/ros/humble/include/rosidl_runtime_cpp
    /opt/ros/humble/include/rosidl_typesupport_c
    /opt/ros/humble/include/rosidl_typesupport_cpp
    /opt/ros/humble/include/rosidl_typesupport_fastrtps_c
    /opt/ros/humble/include/rosidl_typesupport_fastrtps_cpp
    /opt/ros/humble/include/rosidl_typesupport_interface
    /opt/ros/humble/include/rosidl_typesupport_introspection_c
    /opt/ros/humble/include/rosidl_typesupport_introspection_cpp
    /opt/ros/humble/include/rviz_common
    /opt/ros/humble/include/rviz_default_plugins
    /opt/ros/humble/include/rviz_rendering
    /opt/ros/humble/include/sensor_msgs
    /opt/ros/humble/include/shape_msgs
    /opt/ros/humble/include/statistics_msgs
    /opt/ros/humble/include/std_msgs
    /opt/ros/humble/include/std_srvs
    /opt/ros/humble/include/stereo_msgs
    /opt/ros/humble/include/tf2
    /opt/ros/humble/include/tf2_bullet
    /opt/ros/humble/include/tf2_eigen
    /opt/ros/humble/include/tf2_eigen_kdl
    /opt/ros/humble/include/tf2_geometry_msgs
    /opt/ros/humble/include/tf2_kdl
    /opt/ros/humble/include/tf2_msgs
    /opt/ros/humble/include/tf2_ros
    /opt/ros/humble/include/tf2_sensor_msgs
    /opt/ros/humble/include/tracetools
    /opt/ros/humble/include/trajectory_msgs
    /opt/ros/humble/include/unique_identifier_msgs
    /opt/ros/humble/include/urdf
    /opt/ros/humble/include/urdf_parser_plugin
    /opt/ros/humble/include/urdfdom
    /opt/ros/humble/include/urdfdom_headers
    /opt/ros/humble/include/visualization_msgs
)
#############
## EIGEN3 ##
#############
find_package(Eigen3 REQUIRED)
include_directories(${EIGEN3_INCLUDE_DIRS})
include_directories(/usr/include/eigen3)

#########
## COAL ##
#########
# 设置conda环境路径
set(CONDA_ENV_PATH /root/miniconda3/envs/coal)
# 添加conda环境中的库路径
list(APPEND CMAKE_PREFIX_PATH ${CONDA_ENV_PATH})
# 查找coal库
# 强制使用 conda 环境中的 COAL（支持 qhull）
set(coal_DIR ${CONDA_ENV_PATH}/lib/cmake/coal)

# 添加conda环境的库路径到链接器搜索路径
link_directories(${CONDA_ENV_PATH}/lib)

include_directories(
include
  ${CONDA_ENV_PATH}/include
  ${CONDA_ENV_PATH}/include/coal
)

# 设置运行时库路径（RPATH）
set(CMAKE_INSTALL_RPATH "${CONDA_ENV_PATH}/lib")
find_package(coal REQUIRED)


#########
## KDL ##
#########
find_package(orocos_kdl REQUIRED)
include_directories(${orocos_kdl_INCLUDE_DIRS})
find_package(kdl_parser REQUIRED)
include_directories(${kdl_parser_INCLUDE_DIRS})

#########
## ompl ##
#########
find_package(ompl REQUIRED)
include_directories(${ompl_INCLUDE_DIRS})
include_directories(/usr/include/ompl-1.5)


# add_library(robot_lib5
#   src/robot_control.cpp
# )

# target_link_libraries(robot_lib5
#   ${orocos_kdl_LIBRARIES}
#   ${kdl_parser_LIBRARIES}
#   ${COAL_LIBRARIES}
#   ${OMPL_LIBRARIES}
#   ${libserial_LIBRARIES}
# )

add_executable(rrt_test src/rrt_test.cpp src/robot_control.cpp)  # 直接编译两个cpp
target_link_libraries(rrt_test
  # robot_lib5  # 删除这行，不链接静态库
  ${orocos_kdl_LIBRARIES}
  ${kdl_parser_LIBRARIES}
  ${COAL_LIBRARIES}
  ${OMPL_LIBRARIES}
  serial
)

add_executable(whole_box src/whole_box.cpp src/robot_control.cpp)  # 直接编译两个cpp
target_link_libraries(whole_box
  # robot_lib5  # 删除这行，不链接静态库
  ${orocos_kdl_LIBRARIES}
  ${kdl_parser_LIBRARIES}
  ${COAL_LIBRARIES}
  ${OMPL_LIBRARIES}
  serial
)

add_executable(multi_joint_plan src/multi_joint_plan.cpp src/robot_control.cpp)  # 直接编译两个cpp
target_link_libraries(multi_joint_plan
  # robot_lib5  # 删除这行，不链接静态库
  ${orocos_kdl_LIBRARIES}
  ${kdl_parser_LIBRARIES}
  ${COAL_LIBRARIES}
  ${OMPL_LIBRARIES}
  serial
)

ament_target_dependencies(multi_joint_plan
  rclcpp
  std_msgs
  visualization_msgs
  nav_msgs
  urdf
  sensor_msgs
  geometry_msgs
  kdl_parser
  orocos_kdl
)

ament_target_dependencies(rrt_test
  rclcpp
  std_msgs
  visualization_msgs
  nav_msgs
  urdf
  sensor_msgs
  geometry_msgs
  kdl_parser
  orocos_kdl
)

ament_target_dependencies(whole_box
  rclcpp
  std_msgs
  visualization_msgs
  nav_msgs
  urdf
  sensor_msgs
  geometry_msgs
  kdl_parser
  orocos_kdl
)

add_executable(gripper src/gripper.cpp src/robot_control.cpp)  # 直接编译两个cpp
target_link_libraries(gripper
  # robot_lib5  # 删除这行，不链接静态库
  ${orocos_kdl_LIBRARIES}
  ${kdl_parser_LIBRARIES}
  ${COAL_LIBRARIES}
  ${OMPL_LIBRARIES}
  serial
)
ament_target_dependencies(gripper
  rclcpp
  std_msgs
  visualization_msgs
  nav_msgs
  urdf
  sensor_msgs
  geometry_msgs
  kdl_parser
  orocos_kdl
)

# 安装可执行文件
install(TARGETS
  multi_joint_plan
  gripper
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  rrt_test
  DESTINATION lib/${PROJECT_NAME}
)
install(TARGETS
  whole_box
  DESTINATION lib/${PROJECT_NAME}
)

# add_executable(rrt_test src/rrt_test.cpp)
# target_link_libraries(rrt_test
#   robot_lib5
# )
# ament_target_dependencies(rrt_test rclcpp)
# # add_executable(get_JointState src/get_JointState.cpp)
# # target_link_libraries(get_JointState
# #   robot_lib5
# # )

ament_package()