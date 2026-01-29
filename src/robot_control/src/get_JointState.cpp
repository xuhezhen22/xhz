#include "robot_control/robot_control.h"

int main(int argc, char *argv[])
{
   ros::init(argc, argv, "get_JointPos");
   
   const char* urdf_path = getenv("URDF_2W");
   ROBOT_CONTROL::robot_control robot(urdf_path,"body-4-link","neck_3","neck_3");

   ROBOT_CONTROL::robot_control robot_arm(urdf_path,"base_link","l_arm_Link7_tool","r_arm_Link7_tool");

   sensor_msgs::JointState JointState;
   robot.getCurrentState(JointState);

   cout << JointState << endl;

   Eigen::VectorXd joint_r_initial(11), joint_l_initial(11), joint_head_initial(7);
   Getpos(JointState, joint_l_initial, joint_r_initial, joint_head_initial);

   std::array<double, 7> l_q, r_q;
   for (size_t i = 0; i < 3; i++)
   {
      l_q[i] = joint_head_initial[i+4];
   }
   def_msgs::Pose pose;
   robot.kdl_fk(l_q, pose, left_arm);
   // array_cout("head_q", l_q);
   pose_cout("head_pose", pose);

   robot_arm.kdl_fk(joint_l_initial, pose, left_arm);
   pose_cout("l_pose", pose);

   robot_arm.kdl_fk(joint_r_initial, pose, right_arm);
   pose_cout("r_pose", pose);

   // robot.kdl_fk(r_q, pose, right_arm);
   // array_cout("r_q", r_q);
   // pose_cout("r_pose", pose);

   return 0;
}