#include "robot_control/robot_control.h"

double* cross(double* a, double* b)
{
   double* c = new double[3];
   c[0] = a[1] * b[2] - a[2] * b[1];
   c[1] = a[2] * b[0] - a[0] * b[2];
   c[2] = a[0] * b[1] - a[1] * b[0];
   return c;
}
void ikine_IteraFcn(KDL::Frame& cur,
                    KDL::Frame& cart,
                    Eigen::Matrix<double,6,1>& dA)
   {
         Eigen::MatrixXd An(4,4); //当前位置姿态变化矩阵
         Eigen::MatrixXd T_h(4,4); //目标位置姿态变换矩阵
         An.setZero();
         T_h.setZero();


         // 写旋转部分
         for (int r = 0; r < 3; ++r)
         {
            for (int c = 0; c < 3; ++c)
            {
               An(r, c) = cur.M(r, c);
               T_h(r, c) = cart.M(r, c);
            }
         }

         // 写平移部分
         An(0, 3) = cur.p[0];
         An(1, 3) = cur.p[1];
         An(2, 3) = cur.p[2];

         T_h(0, 3) = cart.p[0];
         T_h(1, 3) = cart.p[1];
         T_h(2, 3) = cart.p[2];

         // 最后一行
         An(3, 0) = 0.0;
         An(3, 1) = 0.0;
         An(3, 2) = 0.0;
         An(3, 3) = 1.0;

         T_h(3, 0) = 0.0;
         T_h(3, 1) = 0.0;
         T_h(3, 2) = 0.0;
         T_h(3, 3) = 1.0;   


         double An_1[] = { An(0,0), An(1,0),An(2,0) };
         double T_h_1[] = { T_h(0,0), T_h(1,0),T_h(2,0) };
         double An_2[] = { An(0,1),An(1,1),An(2,1) };
         double T_h_2[] = { T_h(0,1),T_h(1,1),T_h(2,1) };
         double An_3[] = { An(0,2),An(1,2),An(2,2) };
         double T_h_3[] = { T_h(0,2),T_h(1,2),T_h(2,2) };

         // Eigen::MatrixXd dA(6, 1);
         dA << T_h(0, 3) - An(0, 3), T_h(1, 3) - An(1, 3), T_h(2, 3) - An(2, 3),
            0.5 * (cross(An_1, T_h_1)[0] + cross(An_2, T_h_2)[0] + cross(An_3, T_h_3)[0]), 0.5 * (cross(An_1, T_h_1)[1] + cross(An_2, T_h_2)[1] + cross(An_3, T_h_3)[1]), 0.5 * (cross(An_1, T_h_1)[2] + cross(An_2, T_h_2)[2] + cross(An_3, T_h_3)[2]);
        
   }
namespace ROBOT_CONTROL{

int robot_control::findSegIndex(
   const KDL::Chain& chain,
   const std::string& link_name
) const {
   for (unsigned int i = 0; i < chain.getNrOfSegments(); ++i) {
      if (chain.getSegment(i).getName() == link_name) {
            return static_cast<int>(i);
      }
   }
   return -1;
}

int robot_control::kdl_ik_18body_dual_body(std::array<double, 18> j_init,
                                       Eigen::Vector3d vecL,
                                       Eigen::Vector3d rpyL,
                                       Eigen::Vector3d vecR,
                                       Eigen::Vector3d rpyR,
                                       Eigen::Vector3d rpyBody,
                                       std::array<double, 18>& result)
   {
      // 求逆解耗时统计 1
      auto t0 = std::chrono::steady_clock::now(); //每次迭代需要的时间
      // 1. KDL 链
      KDL::ChainFkSolverPos_recursive fk_l(l_chain);
      KDL::ChainFkSolverPos_recursive fk_r(r_chain);
      KDL::ChainFkSolverPos_recursive fk_body(body_chain);

      KDL::ChainJntToJacSolver        jac_l(l_chain);
      KDL::ChainJntToJacSolver        jac_r(r_chain);
      KDL::ChainJntToJacSolver        jac_body(body_chain);


      Eigen::Vector3d rpyLarm4;
      rpyLarm4 << 2.034, -1.571, -0.464;
      Eigen::Vector3d rpyRarm4;
      rpyRarm4 << 2.034, -1.571, -0.464;
      KDL::Rotation R_L4_des = KDL::Rotation::Quaternion(0.707, 0.0, 0.0, 0.707); // x y z w，用四元数表示，防止接近90度时候出现的奇异现象
      KDL::Rotation R_R4_des = KDL::Rotation::Quaternion(0.707, -0.5, 0.5, 0.707);
      // 2. 目标位姿（左 / 右）
      KDL::Frame cartL( KDL::Rotation::RPY(rpyL[0], rpyL[1], rpyL[2]),
                        KDL::Vector(vecL[0], vecL[1], vecL[2]) );
      KDL::Frame cartR( KDL::Rotation::RPY(rpyR[0], rpyR[1], rpyR[2]),
                        KDL::Vector(vecR[0], vecR[1], vecR[2]) );
      KDL::Frame cartBody( KDL::Rotation::RPY(rpyBody[0], rpyBody[1], rpyBody[2]),
                        KDL::Vector(0, 0, 0) ); // 位置向量无所谓，用不到
      KDL::Frame cartLarm4( R_L4_des, KDL::Vector(0, 0, 0) ); // 位置向量无所谓，用不到
      KDL::Frame cartRarm4( R_R4_des, KDL::Vector(0, 0, 0) ); // 位置向量无所谓，用不到
      // 3. 当前 18 维关节
      KDL::JntArray q(18);
      for (int i = 0; i < 18; ++i)
         q(i) = j_init[i];
      bool body_shuzhi = true;
      // bool body_shuzhi = false;
      const int    maxiter = 10000;
      const double pos_eps = 2e-3;
      const double rot_eps = 2e-4;
      const double dir_eps = 10;    // 身体竖直误差阈值
      const double alpha   = 0.1;
      int J_rows = 12;
      if (body_shuzhi) J_rows = 16;
      // 4. 关节权重 Wq (18x18)
      Eigen::Matrix<double, 18, 18> Wq = Eigen::Matrix<double,18,18>::Zero();
      const double w_body = 2.1;
      const double w_arm  = 0.1;
      const double w_c_x = 0.5; // 越大越看重“竖直”
      const double w_c_y = 0.5; // 越大越看重“竖直”
      double wL4 = 0.01;
      double wR4 = 0.01;
      double eL4;
      double eR4;
      bool use_L4 = true;
      bool use_R4 = true;
      // bool use_L4 = false;
      // bool use_R4 = false;
      bool switch_damping = true; //是否使用阻尼最小二乘求逆解，true是，false选择QP。
      Eigen::Matrix<double, Eigen::Dynamic, 1> e(J_rows);
      // 求位置姿态误差
      Eigen::Vector3d r_err_R1, p_err_R1;
      Eigen::Vector3d r_err_L1, p_err_L1;
      Eigen::Vector3d R_err_Body1, p_err_Body1;
      Eigen::Vector3d R_err_Larm4, p_err_Larm4;
      Eigen::Vector3d R_err_Rarm4, p_err_Rarm4;
      double norm_dir;
      def_msgs::Pose pose;
      for (int i = 0; i < 4;  ++i) Wq(i, i) = w_body;
      for (int i = 4; i < 11; ++i) Wq(i, i) = w_arm;
      for (int i = 11; i < 18; ++i) Wq(i, i) = w_arm;
      Wq(7, 7) = w_body;
      Wq(14, 14) = w_body;

      int body_seg_index, Larm4_seg_index, Rarm4_seg_index;
      body_seg_index  = findSegIndex(body_chain, "body-4-link");
      Larm4_seg_index = findSegIndex(l_chain,    "AL4");
      Rarm4_seg_index = findSegIndex(r_chain,    "AR4");

      // 将打印的数据存为.txt文件 1
      // std::ofstream debug_file;
      // debug_file.open("/tmp/J_big_debug.txt");  // 路径可以自己改

      // 求逆解耗时统计 2
      double total_iter_us = 0.0;
      int iter_used = 0;

      for (int iter = 0; iter < maxiter; ++iter)
      {
         auto it0 = std::chrono::steady_clock::now();
         // === 5. 构造左右侧的 11 维关节向量 ===
         KDL::JntArray q_l(11), q_r(11), q_body(4);
         // torso: 0..3
         for (int i = 0; i < 4; ++i) {
               q_l(i) = q(i);
               q_r(i) = q(i);
               q_body(i) = q(i);
         }
         // left arm: q[4..10] -> q_l[4..10]
         for (int i = 4; i < 11; ++i) {
               q_l(i) = q(i);
         }
         // right arm: q[11..17] -> q_r[4..10]
         for (int i = 11; i < 18; ++i) {
               q_r(4 + (i - 11)) = q(i);
         }

         // === 6. FK 当前末端位姿 ===
         KDL::Frame curL, curR, curBody, curLarm4, curRarm4;
         int kinematics_status_l = fk_l.JntToCart(q_l, curL);
         int kinematics_status_r = fk_r.JntToCart(q_r, curR);
         int kinematics_status_body = fk_body.JntToCart(q_body, curBody);
         int kinematics_status_l4 = fk_l.JntToCart(q_l, curLarm4, Larm4_seg_index);
         int kinematics_status_r4 = fk_r.JntToCart(q_r, curRarm4, Rarm4_seg_index);

         Eigen::Matrix<double,2,1> e_dir;

         // =========  期望 xL4 · zw = 1 ========= 
         KDL::Vector xL4_kdl = curLarm4.M * KDL::Vector(1,0,0);
         Eigen::Vector3d xL4(xL4_kdl[0], xL4_kdl[1], xL4_kdl[2]);
         Eigen::Vector3d zw(0,0,1);

         eL4 = xL4.dot(zw) - 1.0; // 重合的时候xL4.dot(zw)是1,相减等于0

         // ========= 期望 xR4 · zw = 1 ============
         KDL::Vector xR4_kdl = curRarm4.M * KDL::Vector(1,0,0);
         Eigen::Vector3d xR4(xR4_kdl[0], xR4_kdl[1], xR4_kdl[2]);
         Eigen::Vector3d zw1(0,0,1);

         eR4 = xR4.dot(zw1) - 1.0; // 重合的时候xR4.dot(zw)是1,相减等于0

         // ======== 计算手臂末端姿态误差=========
         Eigen::Matrix<double,6,1> dA1;
         ikine_IteraFcn(curL, cartL, dA1);
         p_err_L1 << dA1(0,0), dA1(1,0), dA1(2,0);
         r_err_L1 << dA1(3,0), dA1(4,0), dA1(5,0);

         Eigen::Matrix<double,6,1> dA;
         ikine_IteraFcn(curR, cartR, dA);
         p_err_R1 << dA(0,0), dA(1,0), dA(2,0);
         r_err_R1 << dA(3,0), dA(4,0), dA(5,0);

         // === 身体不要歪误差 ===
         Eigen::Matrix<double,6,1> dA2;
         ikine_IteraFcn(curBody, cartBody, dA2);
         p_err_Body1 << dA2(0,0), dA2(1,0), dA2(2,0);
         R_err_Body1 << dA2(3,0), dA2(4,0), dA2(5,0);

         // === 左臂不要歪误差 ===
         Eigen::Matrix<double,6,1> dALarm4;
         ikine_IteraFcn(curLarm4, cartLarm4, dALarm4);
         p_err_Larm4 << dALarm4(0,0), dALarm4(1,0), dALarm4(2,0);
         R_err_Larm4 << dALarm4(3,0), dALarm4(4,0), dALarm4(5,0);
         // std::cout << "R_err_Larm4 =" << R_err_Larm4 << std::endl;

         // === 右臂不要歪误差 ===
         Eigen::Matrix<double,6,1> dARarm4;
         ikine_IteraFcn(curRarm4, cartRarm4, dARarm4);
         p_err_Rarm4 << dARarm4(0,0), dARarm4(1,0), dARarm4(2,0);
         R_err_Rarm4 << dARarm4(3,0), dARarm4(4,0), dARarm4(5,0);
         // std::cout << "R_err_Rarm4 =" << R_err_Rarm4 << std::endl;

         // === 9. 总误差 e: 14x1 ===
         e.setZero();

         p_err_L1 << 0,0,0;
         r_err_L1 << 0,0,0; //这个是为了再读bag包的形式的时候，单独给右壁求逆解的，如果要是双臂的话，就注释掉

         // 0..5  左手
         e.segment<3>(0) = p_err_L1;
         e.segment<3>(3) = r_err_L1;

         // 6..11 右手
         e.segment<3>(6)  = p_err_R1;
         e.segment<3>(9)  = r_err_R1;

         if (body_shuzhi) {
            // 12..13 身体：只约束 roll/pitch（旋转误差向量 x/y）
            e(12) = w_c_x * R_err_Body1(0);
            e(13) = w_c_y * R_err_Body1(1);

            e(14) = use_L4 ? (wL4 * eL4) : 0.0;
            e(15) = use_R4 ? (wR4 * eR4) : 0.0;
         }

         e_dir << R_err_Body1(0), R_err_Body1(1);    // 期望 = 0,0 ：不向世界 x/y 倾斜
         double norm_posL = p_err_L1.norm();
         double norm_rotL = r_err_L1.norm();
         double norm_posR = p_err_R1.norm();
         double norm_rotR = r_err_R1.norm();
         norm_dir = body_shuzhi ? e_dir.norm() : 0.0;

         // 收敛判断: 两个末端都达到精度认为收敛
         if (p_err_L1.norm() < pos_eps && r_err_L1.norm() < rot_eps &&
             p_err_R1.norm() < pos_eps && r_err_R1.norm() < rot_eps &&
            (!body_shuzhi || norm_dir < dir_eps) )
         {
               // std::cout << "1111" <<std::endl;
               // RCLCPP_INFO_STREAM("e = " << e.transpose());
               break;
         }

         // === 10. 左右雅可比 J_l, J_r (6x11) ===
         KDL::Jacobian J_kdl_L(11), J_kdl_R(11);
         jac_l.JntToJac(q_l, J_kdl_L);
         jac_r.JntToJac(q_r, J_kdl_R);

         // === 9.5 身体 link 的 Jacobian，用于方向约束 ===
         KDL::Jacobian J_body(4);
         KDL::Jacobian J_Larm4(11);
         KDL::Jacobian J_Rarm4(11);
         jac_body.JntToJac(q_body, J_body, body_seg_index);   // 6×4，在该 link 处
         jac_l.JntToJac(q_l, J_Larm4, Larm4_seg_index);   // 6×8，在该 link 处
         jac_r.JntToJac(q_r, J_Rarm4, Rarm4_seg_index);   // 6×8，在该 link 处

         // === 11. 构造大 Jacobian J_big (J_rowsx18) ===
         Eigen::Matrix<double, Eigen::Dynamic, 18> J_big(J_rows, 18);
         J_big.setZero();

         // 左手: rows 0..5
         for (int r = 0; r < 6; ++r) {
               for (int c = 0; c < 4; ++c) {
                  J_big(r, c) = J_kdl_L(r, c);
                  // J_big(r, c) = 0;
               }
               for (int c = 4; c < 11; ++c) {
                  J_big(r, c) = J_kdl_L(r, c);
               }
         }

         // 右手: rows 6..11
         for (int r = 0; r < 6; ++r) {
               int rr = r + 6;  // 行偏移
               for (int c = 0; c < 4; ++c) {
                  J_big(rr, c) = J_kdl_R(r, c);
               }
               for (int c = 4; c < 11; ++c) {
                  int col = 11 + (c - 4);  // 4→11, 10→17
                  J_big(rr, col) = J_kdl_R(r, c);
               }
         }
         Eigen::Matrix<double,2,18> J_dir;
         Eigen::Matrix<double,2,18> J_L4;
         Eigen::Matrix<double,2,18> J_R4;
         J_dir.setZero();

         // J_big *= 10000;
         if(body_shuzhi){
            // --- 身体 roll/pitch：row 12,13 只影响 q 的 0..3 ---
            for (int j = 0; j < 4; ++j) {
               J_big(12, j) = w_c_x * J_body(3, j);  // ωx
               J_big(13, j) = w_c_y * J_body(4, j);  // ωy
            }
            
            // row 14: L4
            if (use_L4) {
            for (int j=0; j<11; ++j){
               Eigen::Vector3d omega(J_Larm4(3,j), J_Larm4(4,j), J_Larm4(5,j));
               double de = (omega.cross(xL4)).dot(zw);
               int col = j;
               J_big(14, col) = wL4 * de;
            }
            } else {
            J_big.row(14).setZero();
            }

            // row 15: R4
            if (use_R4) {
            for (int j=0; j<11; ++j){
               int col1 = (j < 4) ? j : (11 + (j - 4));
               Eigen::Vector3d omega(J_Rarm4(3,j), J_Rarm4(4,j), J_Rarm4(5,j));
               double de1 = (omega.cross(xR4)).dot(zw1);
               J_big(15, col1) = wR4 * de1;
            }
            } else {
            J_big.row(15).setZero();
            }
         }

         // -------- COM_x in [a,b] soft constraint (base_link frame) --------
         const double lower = -0.20;     // 下界
         const double upper =  0.20;     // 上界
         const double w_com = 0.1;   // 权重：越大越“硬”，但可能影响末端任务

         Eigen::Vector3d com;
         Eigen::Matrix<double,3,18> Jcom;
         std::array<double,18> q18;
         for (int i=0;i<18;++i) q18[i] = q(i);

         bool ok = compute_com_and_jac_base_18("base_link", q18, com, Jcom, false);
         if (ok) {
            double cx = com.x();
            Eigen::Matrix<double,1,18> Jcx = Jcom.row(0);

            int row = 16; // 原本最后一行+1（两手12 + body2 + L4/R4=2）

            // 如果当前 J_big/e 是动态大小，确保它至少有 row 行
            // 然后按需再加行
            double vL = std::max(0.0, lower - cx);
            if (vL > 0) {
               e.conservativeResize(row+1);
               J_big.conservativeResize(row+1, 18);
               e(row) = w_com * vL;          // vL = lower - cx
               J_big.row(row) = -w_com * Jcx; // d(a-cx)/dq = -Jcx
               row++;
            }

            double vU = std::max(0.0, cx - upper);
            if (vU > 0) {
               e.conservativeResize(row+1);
               J_big.conservativeResize(row+1, 18);
               e(row) = w_com * vU;          // vU = cx - upper
               J_big.row(row) =  w_com * Jcx; // d(cx-b)/dq = +Jcx
               row++;
            }
            J_rows = row; // 最终行数
            // if (iter % 40 == 0)
            // std::cout << "J_rows" << J_rows << std::endl;
         }
         
         // ===📔📔📔📔📔📔原始的阻尼最小二乘求解📔📔📔📔📔===
         // === 12. 计算 Δq = (J^T J + Wq)^(-1) J^T e ===
         //      - λ 是阻尼项：防止奇异/病态时爆炸
         //      - Wq 是关节正则：偏好某些关节少动
         if (switch_damping){
            double lambda = 1e-4; //加一个阻尼，让迭代更稳定
            Eigen::Matrix<double, 18, 18> A =
            J_big.transpose() * J_big + Wq + lambda*Eigen::Matrix<double,18,18>::Identity();        // (18,20)*(20,18)=18x18
            Eigen::Matrix<double, 18, 1> b =
            J_big.transpose() * e;                 // (18,20)*(20,1)=18x1
            
            Eigen::Matrix<double, 18, 1> dq =
            A.ldlt().solve(b);
            
            dq *= alpha;
   
            // 将打印的数据存为.txt文件 2
            // if (iter % 20 == 0) {
            // debug_file << "iter=" << iter
            //             << " |pL|=" << p_err_L1.norm()
            //             << " |rL|=" << r_err_L1.norm()
            //             << " |pR|=" << p_err_R1.norm()
            //             << " |rR|=" << r_err_R1.norm()
            //             << " |edir|=" << e_dir.norm()
            //             << " eL4_raw=" << eL4
            //             << " eR4_raw=" << eR4
            //             << " e14=" << e(14)
            //             << " e15=" << e(15)
            //             << " |dq|=" << dq.norm()
            //             << "\n";
            // debug_file.flush();
            // }
   
            // === 13. 更新 q 并做 18 维关节限幅 ===
            for (int i = 0; i < 18; ++i)
            {
                  double new_q = q(i) + dq(i);
   
                  // 需要自己提供 theta_limit_18body(i,0/1) 或类似函数
                  new_q = std::max(theta_limit_18body(i, 0),
                                 std::min(theta_limit_18body(i, 1), new_q));
   
                  q(i) = new_q;
            }
         }
         // ===📔📔📔📔📔📔原始的阻尼最小二乘求解📔📔📔📔📔===
         // ========== 1) 目标函数：min 0.5*dq^T H dq + g^T dq ==========

         // 打印质心的位置
         // if (iter % 50 == 0) {
         //    RCLCPP_INFO_STREAM("[IK] iter=" << iter);
         //    std::array<double,18> q18;
         //    for (int i=0;i<18;++i) q18[i] = q(i);
         //    Eigen::Vector3d com = compute_com_base_from_q18("base_link", q18, false);
         //    RCLCPP_INFO_STREAM("[IK] iter=" << iter << " COM(base)=" << com.transpose());
         // }

         // 求逆解耗时统计 3
         // auto it1 = std::chrono::steady_clock::now();
         // total_iter_us += std::chrono::duration<double, std::micro>(it1 - it0).count();
         // iter_used = iter;
      }
      // 求逆解耗时统计 4
      // double avg_us = (iter_used > 0) ? total_iter_us / (iter_used + 1) : total_iter_us;
      // RCLCPP_INFO_STREAM("[IK18] avg iter time = " << avg_us << " us, iters=" << (iter_used+1));
      
      // p_err_L1 << 1000, 1000, 1000; //测试失败的时候报错的情况

      if (p_err_L1.norm() < pos_eps && r_err_L1.norm() < rot_eps &&
            p_err_R1.norm() < pos_eps && r_err_R1.norm() < rot_eps  &&
         //    eL4 < rot_eps && eR4 < rot_eps &&
         (!body_shuzhi || norm_dir < dir_eps)
          )
      {
         for (int i = 0; i < 18; ++i){
            result[i] = q(i);
         }
         // RCLCPP_INFO(logger_,"求解成功");
      }else{
         if(p_err_L1.norm() > pos_eps)
            RCLCPP_INFO_STREAM(logger_,"p_err_L1 = " << p_err_L1.norm());
         else if(r_err_L1.norm() > rot_eps)
            RCLCPP_INFO_STREAM(logger_,"r_err_L1 =" << r_err_L1.norm());
         else if(p_err_R1.norm() > pos_eps)
            RCLCPP_INFO_STREAM(logger_,"p_err_R1 =" << p_err_R1.norm());
         else if(r_err_R1.norm() > rot_eps)
            RCLCPP_INFO_STREAM(logger_,"r_err_R1 =" << r_err_R1.norm());
         else if(norm_dir > dir_eps)
            RCLCPP_INFO_STREAM(logger_,"norm_dir =" << norm_dir);
         else if(eL4 > rot_eps)
            RCLCPP_INFO_STREAM(logger_,"eL4 =" << eL4);
         else if(eR4 > rot_eps)
            RCLCPP_INFO_STREAM(logger_,"eR4 =" << eR4);
         RCLCPP_INFO(logger_,"求解失败");
         RCLCPP_INFO_STREAM(logger_,"e = " << e.transpose());
         // 求逆解耗时统计 5
         // auto t1 = std::chrono::steady_clock::now();
         // double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
         // ROS_WARN_STREAM("[IK18] fail, time=" << ms << " ms");

         return -1;
      }

      // 将打印的数据存为.txt文件 3
      // debug_file.close();
      // auto t1 = std::chrono::steady_clock::now();
      // double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
      // RCLCPP_INFO_STREAM("[IK18] success, iter=" << iter_used << ", time=" << ms << " ms");

      return 0;
   }

bool robot_control::compute_com_and_jac_base_18(
         const std::string& base_link_name,
         const std::array<double,18>& q18,
         Eigen::Vector3d& com_base,
         Eigen::Matrix<double,3,18>& Jcom_base,
         bool verbose_per_link) const
   {
      com_base.setZero();
      Jcom_base.setZero();

      // if (!com_model_ready_) {
      //    RCLCPP_ERROR(logger_,"[COM] model not ready");
      //    return false;
      // }

      // 18维关节名 -> index
      std::unordered_map<std::string,int> jname2idx;
      jname2idx.reserve(joint_names_18_.size());
      for (int i=0; i<(int)joint_names_18_.size(); ++i) {
         jname2idx[joint_names_18_[i]] = i;
      }

      double M = 0.0;
      Eigen::Vector3d c_sum = Eigen::Vector3d::Zero();
      Eigen::Matrix<double,3,18> J_sum = Eigen::Matrix<double,3,18>::Zero();

      for (const auto& kv : urdf_model_.links_) {
         const std::string& link_name = kv.first;
         const urdf::LinkConstSharedPtr& link = kv.second;

         if (!link || !link->inertial) continue;
         const double m = link->inertial->mass;
         if (m <= 0) continue;

         // base -> link 的 chain
         KDL::Chain chain;
         if (!kdl_tree_.getChain(base_link_name, link_name, chain)) {
               continue;
         }

         // 组 chain 关节角
         const int nj = (int)chain.getNrOfJoints();
         KDL::JntArray q_chain(nj);
         std::vector<int> global_col(nj, -1);

         int j = 0;
         for (unsigned int seg=0; seg<chain.getNrOfSegments(); ++seg) {
               const KDL::Joint& joint = chain.getSegment(seg).getJoint();
               if (joint.getType() == KDL::Joint::None) continue;

               const std::string& jn = joint.getName();
               auto it = jname2idx.find(jn);
               if (it != jname2idx.end()) {
                  global_col[j] = it->second;
                  q_chain(j) = q18[it->second];
               } else {
                  // 这个 joint 不在18维列表里（比如 fixed/被忽略的）
                  global_col[j] = -1;
                  q_chain(j) = 0.0;
               }
               j++;
         }

         // FK: base->link
         KDL::ChainFkSolverPos_recursive fk(chain);
         KDL::Frame T_base_link;
         fk.JntToCart(q_chain, T_base_link);

         // link -> inertial(COM)
         const urdf::Vector3& p_I = link->inertial->origin.position;
         const urdf::Rotation& r_I = link->inertial->origin.rotation;

         KDL::Frame T_link_inertial(
               KDL::Rotation::Quaternion(r_I.x, r_I.y, r_I.z, r_I.w),
               KDL::Vector(p_I.x, p_I.y, p_I.z)
         );

         // base -> COM
         KDL::Frame T_base_com = T_base_link * T_link_inertial;
         Eigen::Vector3d p_com(T_base_com.p.x(), T_base_com.p.y(), T_base_com.p.z());

         // Jacobian at link origin, expressed in base
         KDL::ChainJntToJacSolver jac_solver(chain);
         KDL::Jacobian J_link(nj);
         jac_solver.JntToJac(q_chain, J_link); // at end-effector of this chain (= link frame)

         // move ref point from link origin to COM point
         // r = p_com - p_link (both in base coordinates)
         KDL::Vector r_base = T_base_com.p - T_base_link.p;
         J_link.changeRefPoint(r_base);  // now J is for COM point

         // accumulate mass-weighted COM and mass-weighted Jcom
         M += m;
         c_sum += m * p_com;

         for (int k=0; k<nj; ++k) {
               int gc = global_col[k];
               if (gc < 0) continue;

               // After changeRefPoint: top 3 rows are linear velocity Jacobian of COM point
               J_sum(0, gc) += m * J_link(0, k);
               J_sum(1, gc) += m * J_link(1, k);
               J_sum(2, gc) += m * J_link(2, k);
         }

         if (verbose_per_link) {
               RCLCPP_INFO_STREAM(logger_,"[COM] link=" << link_name
                              << " m=" << m
                              << " p_base=" << p_com.transpose());
         }
      }

      if (M < 1e-12) return false;

      com_base = c_sum / M;
      Jcom_base = J_sum / M;
      return true;
   }

   nav_msgs::msg::Path robot_control::rrt_plan(const std::string& file_name, Eigen::VectorXd robot_start, Eigen::VectorXd robot_goal, 
      std::vector<BoxWithPose> obstacle_boxes, int rrt_flag, double rrt_time){
         nav_msgs::msg::Path out;

    std::shared_ptr<coal::ConvexBase> shape2 = loadConvexMesh(file_name);
    // std::shared_ptr<coal::ConvexBase> shape2 = loadMesh("/home/yu2/Q_ws/robot_arm/src/arms_gen2/meshes/armr_7.STL");

      // 1. 定义 SE(3) 状态空间：位置 + 姿态（四元数）
      auto space = std::make_shared<ob::SE3StateSpace>();

      // // 2. 给位置部分设置边界 [0,1]^3，把 RRT 规划的空间限制在一个立方体里：
      // 硬性限制整个空间所有状态
      // 给一点余量
      double margin = 0.2;

      ob::RealVectorBounds bounds(3);
      for (int i = 0; i < 3; ++i)
      {
         double low  = std::min(robot_start[i], robot_goal[i]) - margin;
         double high = std::max(robot_start[i], robot_goal[i]) + margin;

         bounds.setLow (i, low);
         bounds.setHigh(i, high);
      }
      space->setBounds(bounds);

      //设置姿态采样空间
      space->setStateSamplerAllocator(
         [](const ompl::base::StateSpace *space) {
            return std::make_shared<BoundedSE3Sampler>(space);
         }
      );

      // 3. SimpleSetup 封装
      og::SimpleSetup ss(space);

      // 4. 碰撞检测
      ss.setStateValidityChecker(std::make_shared<ValidityChecker>(ss.getSpaceInformation(), shape2, obstacle_boxes));

      // 5. 起点：位置 + 姿态
      ob::ScopedState<ob::SE3StateSpace> start(space);
      start->setXYZ(robot_start[0], robot_start[1], robot_start[2]);
      // 起点姿态：单位四元数（不旋转）
      tf2::Quaternion q;
      q.setRPY(robot_start[3], robot_start[4], robot_start[5]);//roll, pitch, yaw
      q.normalize();

      start->rotation().x = q.x();
      start->rotation().y = q.y();
      start->rotation().z = q.z();
      start->rotation().w = q.w();

      // 6. 终点：位置 + 姿态（比如绕 Z 轴 180 度）
      ob::ScopedState<ob::SE3StateSpace> goal(space);
      goal->setXYZ(robot_goal[0], robot_goal[1], robot_goal[2]);

      tf2::Quaternion q2;
      q2.setRPY(robot_goal[3], robot_goal[4], robot_goal[5]);//roll, pitch, yaw
      q2.normalize();

      goal->rotation().x = q2.x();
      goal->rotation().y = q2.y();
      goal->rotation().z = q2.z();
      goal->rotation().w = q2.w();
      ss.setStartAndGoalStates(start, goal);


      std::shared_ptr<ompl::base::Planner> planner;
   
      if (rrt_flag == 1)
      {
         auto p = std::make_shared<og::RRTstar>(ss.getSpaceInformation());
         p->setRange(0.2);
         planner = p;
         rrt_time = 7;
         RCLCPP_INFO(logger_,"RRT*");
      }
      else if (rrt_flag == 2)
      {
         auto p = std::make_shared<og::RRTConnect>(ss.getSpaceInformation());
         // RRTConnect 有些版本没有 setRange，有就开，没有就别写
         planner = p;
         RCLCPP_INFO(logger_,"RRTConnect");
      }
      else
      {
         auto p = std::make_shared<og::RRT>(ss.getSpaceInformation());
         p->setRange(0.3);//每次树向随机采样点“最多扩展的距离”
         planner = p;
         RCLCPP_INFO(logger_,"RRT");
      }
      
      ss.setPlanner(planner);

      // 8. 开始规划（最多 5 秒）给规划器最多 5 秒时间。如果 5 秒内找到路径就返回成功，否则返回失败。
      ob::PlannerStatus solved = ss.solve(rrt_time);

      if (solved)
      {

         og::PathGeometric path = ss.getSolutionPath();
         const ob::State *last = path.getState(path.getStateCount() - 1);

         double dist = 0.0;
         if (!ss.getGoal()->isSatisfied(last, &dist))
         {
            RCLCPP_ERROR(logger_,"Goal not satisfied, dist = %.6f", dist);
            exit(0);
         }

         std::cout << "✅ Found solution!" << std::endl;

         // 获取路径
         std::size_t n_o = path.getStateCount();
         RCLCPP_INFO_STREAM(logger_,"Path state count = " << n_o);
         std::size_t n_o2 = n_o*1.5;
         // 插值，让路径更平滑（50 个点）
         path.interpolate(n_o2);

         std::cout << "Path has " << path.getStateCount() << " states.\n";
         std::cout << "States along the path (x, y, z, qx, qy, qz, qw):\n";

         
         out.header.frame_id = "world";
         out.header.stamp = clock->now();

         for (std::size_t i = 0; i < path.getStateCount(); ++i)
         {
            const ob::State *state = path.getState(i);
            const auto *se3 = state->as<ob::SE3StateSpace::StateType>();

            double x = se3->getX();
            double y = se3->getY();
            double z = se3->getZ();
            const auto &q = se3->rotation();

            Eigen::Quaterniond tf_q(
                  q.w, q.x, q.y, q.z   // 注意：Eigen 构造是 (w, x, y, z)
            );
            Eigen::Vector3d rpy = tf_q.toRotationMatrix().eulerAngles(2, 1, 0);
            double roll  = rpy[2];
            double pitch = rpy[1];
            double yaw   = rpy[0];

            geometry_msgs::msg::PoseStamped ps;
            ps.header = out.header;          // 同一时间戳/坐标系
            ps.pose.position.x = x;
            ps.pose.position.y = y;
            ps.pose.position.z = z;

            ps.pose.orientation.x = q.x;
            ps.pose.orientation.y = q.y;
            ps.pose.orientation.z = q.z;
            ps.pose.orientation.w = q.w;

            out.poses.push_back(ps);

            std::cout << i << ": "
                        << x << ", " << y << ", " << z << "   |   "
                        << q.x << ", " << q.y << ", " << q.z << ", " << q.w << "   |   "
                        // << "   |   RPY(rad)=("
                        // << roll << ", " << pitch << ", " << yaw << ")"
                        << "   RPY(deg)=("
                        << roll * 180.0 / M_PI << ", "
                        << pitch * 180.0 / M_PI << ", "
                        << yaw * 180.0 / M_PI << ")"
                        << std::endl;
         }

         // if (!out.poses.empty())
         // {
         //    geometry_msgs::msg::PoseStamped last_ps = out.poses.back();

         //    last_ps.pose.position.z -= 0.0;   // z 轴向下 0.075 m

         //    out.poses.push_back(last_ps);
         // }
         savePathPoseToTxt(out, "/home/robot_arm/src/robot_control/data/path_pose.txt");
         return out;
      }else
      {
         std::cout << "❌ No solution found." << std::endl;
         exit(0);
      }

      return out;
      }


   // robot_control::robot_control(){}

   robot_control::robot_control(const char* urdf_path, const char* base_link, const char* l_end_link, const char* r_end_link)
   {
      nh = rclcpp::Node::make_shared("robot_control_internal");
      clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
      //kdl初始化
      Tree my_tree; 
      kdl_parser::treeFromFile(urdf_path, my_tree);
      bool exit_value; 
      exit_value = my_tree.getChain(base_link,l_end_link,l_chain);
      if(!exit_value){ 
         cout << "Error:could not find chain Arm_left" << endl; 
      }else{
         unsigned int c_i = l_chain.getNrOfJoints();
         std::cout << "左臂关节数: " << c_i << std::endl;
      }
      exit_value = my_tree.getChain(base_link,r_end_link,r_chain);
      if(!exit_value){ 
         cout << "Error:could not find chain Arm_right" << endl; 
      }else{
         unsigned int c_i = r_chain.getNrOfJoints();
         std::cout << "右臂关节数: " << c_i << std::endl;
      }
      //关节限制
      theta_limit = MatrixXd(7, 2); // 初始化为 7x2 矩阵
      // theta_limit << -M_PI, M_PI,
      //                -M_PI, M_PI*20/180,
      //                -M_PI, M_PI,
      //                -1, 130*M_PI/180,
      //                -M_PI, M_PI,
      //                -M_PI, M_PI,
      //                -M_PI, M_PI;
      theta_limit << -PI, PI,
                     -PI*135/180, 0.2,
                     -PI, PI/2,
                     -PI*10/180, 2,
                     -PI, PI,
                     -PI, PI,
                     -PI, PI;

      theta_limit_18body = MatrixXd(18, 2); // 初始化为 11x2 矩阵
      theta_limit_18body << -0.0, 0.88,
                       -PI/2, PI/2,
                       -PI/2, PI/2,
                       -PI, PI, //body
                     -M_PI, M_PI,
                     -M_PI, M_PI*20/180,
                     -M_PI, M_PI,
                     -1, 130*M_PI/180,
                     -M_PI, M_PI,
                     -M_PI, M_PI,
                     -M_PI, M_PI, //l

                     -M_PI, M_PI,
                     -M_PI, M_PI*20/180,
                     -M_PI, M_PI,
                     -1, 130*M_PI/180,
                     -M_PI, M_PI,
                     -M_PI, M_PI,
                     -M_PI, M_PI; //r
      //力矩限制
      effort_limit = MatrixXd(7, 2); // 初始化为 7x2 矩阵
      effort_limit << -15, 15,
                      -15, 15,
                      -15, 15,
                      -15, 15,
                      -15, 15,
                      -15, 15,
                      -15, 15;
      CurSubFlag = false;  

      current_sub = nh->create_subscription<sensor_msgs::msg::JointState>("/motor/q2w_upper_motor_joint_state",10, 
         [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
                this->CurrentStateCallback(msg);
            }
      );
      pub_motor = nh->create_publisher<std_msgs::msg::Float64MultiArray>("/motor/q2w_upper_motor_tor_des", 1);
      pub_rviz = nh->create_publisher<sensor_msgs::msg::JointState>("joint_states",10);
   }

   robot_control::robot_control(const char* urdf_path, const char* base_link, const char* l_end_link, const char* r_end_link, const char* body_end_link)
   {
      nh = rclcpp::Node::make_shared("robot_control_internal");
      clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
      //kdl初始化
      Tree my_tree; 
      kdl_parser::treeFromFile(urdf_path, my_tree);
      bool exit_value; 
      exit_value = my_tree.getChain(base_link,l_end_link,l_chain);
      if(!exit_value){ 
         cout << "Error:could not find chain Arm_left" << endl; 
      }else{
         unsigned int c_i = l_chain.getNrOfJoints();
         std::cout << "左臂关节数: " << c_i << std::endl;
      }
      exit_value = my_tree.getChain(base_link,r_end_link,r_chain);
      if(!exit_value){ 
         cout << "Error:could not find chain Arm_right" << endl; 
      }else{
         unsigned int c_i = r_chain.getNrOfJoints();
         std::cout << "右臂关节数: " << c_i << std::endl;
      }
      exit_value = my_tree.getChain(base_link,body_end_link,body_chain);
      if(!exit_value){ 
         cout << "Error:could not find chain Arm_right" << endl; 
      }else{
         unsigned int c_i = body_chain.getNrOfJoints();
         std::cout << "右臂关节数: " << c_i << std::endl;
      }


      //关节限制
      theta_limit = MatrixXd(7, 2); // 初始化为 7x2 矩阵
      // theta_limit << -M_PI, M_PI,
      //                -M_PI, M_PI*20/180,
      //                -M_PI, M_PI,
      //                -1, 130*M_PI/180,
      //                -M_PI, M_PI,
      //                -M_PI, M_PI,
      //                -M_PI, M_PI;
      theta_limit << -PI, PI,
                     -PI*135/180, 0.2,
                     -PI, PI/2,
                     -PI*10/180, 2,
                     -PI, PI,
                     -PI, PI,
                     -PI, PI;

      theta_limit_18body = MatrixXd(18, 2); // 初始化为 11x2 矩阵
      theta_limit_18body << -0.0, 0.88,
                       -PI/2, PI/2,
                       -PI/2, PI/2,
                       -PI, PI, //body
                     -M_PI, M_PI,
                     -M_PI, M_PI*20/180,
                     -M_PI, M_PI,
                     -1, 130*M_PI/180,
                     -M_PI, M_PI,
                     -M_PI, M_PI,
                     -M_PI, M_PI, //l

                     -M_PI, M_PI,
                     -M_PI, M_PI*20/180,
                     -M_PI, M_PI,
                     -1, 130*M_PI/180,
                     -M_PI, M_PI,
                     -M_PI, M_PI,
                     -M_PI, M_PI; //r
      //力矩限制
      effort_limit = MatrixXd(7, 2); // 初始化为 7x2 矩阵
      effort_limit << -15, 15,
                      -15, 15,
                      -15, 15,
                      -15, 15,
                      -15, 15,
                      -15, 15,
                      -15, 15;

      // 18维关节名顺序（之前 main 里就是这个）
      joint_names_18_ = {
         "body_joint1", "body_joint2", "body_joint3", "body_joint4",
         "l_arm_Joint1", "l_arm_Joint2", "l_arm_Joint3",
         "l_arm_Joint4", "l_arm_Joint5", "l_arm_Joint6", "l_arm_Joint7",
         "r_arm_Joint1", "r_arm_Joint2", "r_arm_Joint3",
         "r_arm_Joint4", "r_arm_Joint5", "r_arm_Joint6", "r_arm_Joint7"
      };

      if (!urdf_model_.initFile(urdf_path)) {
         RCLCPP_ERROR_STREAM(logger_,"[COM] urdf_model.initFile failed: " << urdf_path);
      } else {
         if (!kdl_parser::treeFromUrdfModel(urdf_model_, kdl_tree_)) {
            RCLCPP_ERROR(logger_,"[COM] treeFromUrdfModel failed");
         }
      }

      CurSubFlag = false;  
      current_sub = nh->create_subscription<sensor_msgs::msg::JointState>("/motor/q2w_upper_motor_joint_state",10, 
         [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
                this->CurrentStateCallback(msg);
            }
      );
      pub_motor = nh->create_publisher<std_msgs::msg::Float64MultiArray>("/motor/q2w_upper_motor_tor_des", 1);
      pub_rviz = nh->create_publisher<sensor_msgs::msg::JointState>("joint_states",10);
   }

   void robot_control::CurrentStateCallback(const sensor_msgs::msg::JointState::SharedPtr &msg)
   {
      CurSubFlag = true;
      CurrentState = *msg;
      return;
   }


   bool robot_control::getCurrentState(sensor_msgs::msg::JointState& JointState)
   {
      while(!CurSubFlag && rclcpp::ok())
      {
         RCLCPP_INFO(logger_,"waiting for joint position");
         usleep(1000);
         rclcpp::spin_some(nh);
      }
      JointState = CurrentState;
      if (CurSubFlag)
      {
         CurSubFlag = false;
         return true;
      }else{
         printf("%s \n","Error: could not getCurrentState : ");
         rclcpp::shutdown();
         exit(0);
      }
      return false;
   }

   MatrixXd robot_control::computejacobian(std::array<double, 7> jnt_pos_current, int arm){
      Chain chain;
      switch(arm){
         case 0:
            chain = l_chain;
            break;
         case 1:
            chain = r_chain;
            break;
         case 2:
            break;
      }
      int n = chain.getNrOfJoints();
      KDL::JntArray joint_angles(n);
      for (size_t i = 0; i < n; i++) {
         joint_angles(i) = jnt_pos_current[i];
      }
      // 创建用于存储雅可比矩阵的 KDL::Jacobian 对象
      KDL::Jacobian jacobian(n);

      // 创建正向运动学求解器
      KDL::ChainJntToJacSolver jnt_to_jac_solver(chain);

      // 计算雅可比矩阵
      jnt_to_jac_solver.JntToJac(joint_angles, jacobian);

      MatrixXd jacobian_matrix = jacobian.data;

      return jacobian_matrix;
   }

   int robot_control::kdl_fk(std::array<double, 7> joint, def_msgs::Pose& pose, int arm){
      Chain chain;
      switch(arm){
         case 0:
            chain = l_chain;
            break;
         case 1:
            chain = r_chain;
            break;
         case 2:
            break;
      }
      // Create solver based on kinematic chain
      ChainFkSolverPos_recursive fksolver = ChainFkSolverPos_recursive(chain);

      // Create joint array
      unsigned int nj = chain.getNrOfJoints();
      KDL::JntArray jointpositions = JntArray(nj);

      // Assign some values to the joint positions
      for( int i=0; i<nj; i++){
         jointpositions(i) = joint[i];
      }

      // Create the frame that will contain the results
      KDL::Frame cartpos;

      // Calculate forward position kinematics
      int kinematics_status = fksolver.JntToCart(jointpositions,cartpos);

      if(kinematics_status == 0){
         Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
         // 提取旋转矩阵和平移向量
         for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                  T(i, j) = cartpos.M(i, j);  // KDL 的 Rotation -> Eigen 的旋转部分
            }
            T(i, 3) = cartpos.p[i];  // KDL 的 Translation -> Eigen 的平移部分
         }
         EigenMatrixToPose(T, pose);
         // std::cout << cartpos <<std::endl;
         // printf("%s \n","Succes, thanks KDL!");
      }else{
         printf("%s \n","Error: could not calculate forward kinematics : ");
         rclcpp::shutdown();
         exit(0);
      }
      
      return kinematics_status;
   }

   int robot_control::kdl_fk(Eigen::VectorXd joint, def_msgs::Pose& pose, int arm){
      Chain chain;
      switch(arm){
         case 0:
            chain = l_chain;
            break;
         case 1:
            chain = r_chain;
            break;
         case 2:
            break;
      }
      // Create solver based on kinematic chain
      ChainFkSolverPos_recursive fksolver = ChainFkSolverPos_recursive(chain);

      // Create joint array
      unsigned int nj = chain.getNrOfJoints();
      KDL::JntArray jointpositions = JntArray(nj);

      // Assign some values to the joint positions
      for( int i=0; i<nj; i++){
         jointpositions(i) = joint[i];
      }

      // Create the frame that will contain the results
      KDL::Frame cartpos;

      // Calculate forward position kinematics
      int kinematics_status = fksolver.JntToCart(jointpositions,cartpos);

      if(kinematics_status == 0){
         Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
         // 提取旋转矩阵和平移向量
         for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                  T(i, j) = cartpos.M(i, j);  // KDL 的 Rotation -> Eigen 的旋转部分
            }
            T(i, 3) = cartpos.p[i];  // KDL 的 Translation -> Eigen 的平移部分
         }
         EigenMatrixToPose(T, pose);
         // std::cout << cartpos <<std::endl;
         // printf("%s \n","Succes, thanks KDL!");
      }else{
         printf("%s \n","Error: could not calculate forward kinematics : ");
         rclcpp::shutdown();
         exit(0);
      }
      
      return kinematics_status;
   }

   // rpy roll, pitch, yaw
   int robot_control::kdl_ik(std::array<double, 7> j_init, Eigen::Vector3d vec, Eigen::Vector3d rpy, std::array<double, 7>& result, int arm) {
      // const std::string first_joint_name = chain.getSegment(0).getName();
      Chain chain;
      switch(arm){
         case 0:
            chain = l_chain;
            break;
         case 1:
            chain = r_chain;
            break;
         case 2:
            break;
      }
      KDL::Vector vector = KDL::Vector(vec[0], vec[1], vec[2]);
      KDL::Rotation rot = KDL::Rotation::RPY(rpy[0], rpy[1], rpy[2]);
      KDL::Frame cartpos =  KDL::Frame(rot,vector);
      double eps=1E-5;
      int maxiter=500;
      double eps_joints=1E-15;
      KDL::ChainIkSolverPos_LMA iksolver = KDL::ChainIkSolverPos_LMA(chain,eps,maxiter,eps_joints);

      KDL::JntArray jointpositions =  KDL::JntArray(7);
      KDL::JntArray jointGuesspositions =  KDL::JntArray(7);
      // std::array<double, 7> j{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
      for (size_t i = 0; i < 7; i++)
      {
         jointGuesspositions(i) = j_init[i];
      }

      int kinematics_status;
      kinematics_status = iksolver.CartToJnt(jointGuesspositions,cartpos,jointpositions);  

      if(kinematics_status == 0)
      {

         for(int i = 0; i < 7; i++){
            if (jointpositions(i) < theta_limit(i,0) || jointpositions(i) > theta_limit(i,1)){
                  // RCLCPP_ERROR(logger_,"Error:  backword kinematics exceeds the limit position : ");
                  // for (unsigned int i = 0; i < jointpositions.rows(); ++i)
                  // {
                  //    RCLCPP_INFO(logger_,"jointpositions[%d] = %f", i, jointpositions(i));
                  // }               
                  kinematics_status = -1;
                  
                  // rclcpp::shutdown();
                  // exit(0);
                  return kinematics_status;
            }
         }

         for(int i = 0;i < 7; i++)
         {
            result[i] = jointpositions(i);
            // std::cout << jointpositions(i) << std::endl;
         }
         // printf("%s \n","Success, thanks KDL!");
      }
      else
      {
         // printf("%s \n","Error:could not calculate backword kinematics : ");
         kinematics_status = -2;
         // rclcpp::shutdown();
         // exit(0);
         return kinematics_status;
      }

      return kinematics_status;
   }

   Plan_Res_Arm robot_control::reverseArmTraj(const Plan_Res_Arm& in)
   {
      Plan_Res_Arm out = in;
      int N = in.pos.rows();

      // out.pos.resize(N, in.pos.cols());
      // out.vel.resize(N, in.vel.cols());
      // out.acc.resize(N, in.acc.cols());
      // out.t.resize(N);

      for (int i = 0; i < N; ++i)
      {
         out.pos.row(i) = in.pos.row(N - 1 - i);
         // out.vel.row(i) = -in.vel.row(N - 1 - i);  
         // out.acc.row(i) = in.acc.row(N - 1 - i);
         // out.t(i)       = in.t(N - 1 - i);
      }

      out.error_flag = in.error_flag;
      return out;
   }

   Plan_Res_Arm robot_control::multi_joint_plan(vector<std::array<double, 7>> qp, vector<double> t, double dt){
      int n = qp.size();
      
      vector<std::array<double, 7>> qv;
      vector<std::array<double, 7>> qa;

      //速度都设为相邻速度的最小值
      std::array<double, 7> qv0 = {0, 0, 0 ,0 ,0 ,0 , 0};
      qv.push_back(qv0);
      for (size_t i = 1; i < n - 1; i++)
      {
         std::array<double, 7> qp_l = qp[i-1];
         std::array<double, 7> qp_c = qp[i];
         std::array<double, 7> qp_r = qp[i+1];
         std::array<double, 7> qvx;
         for (size_t j = 0; j < 7; j++)
         {
               double l = (qp_c[j] - qp_l[j])/t[i-1]*2;
               double r = (qp_r[j] - qp_c[j])/t[i]*2;
               if( l*r <= 0){
                  qvx[j] = 0;
               }else if(l > 0){
                  qvx[j] = min(l, r);
               }else if(l < 0){
                  qvx[j] = max(l, r);
               }
         }
         qv.push_back(qvx);
         // array_cout("qvx", qvx);
         
      }
      qv.push_back(qv0);        

      //加速度都设为0
      for (size_t i = 0; i < n; i++)
      {
         std::array<double, 7> qax = {0, 0, 0 ,0 ,0 ,0 , 0};
         qa.push_back(qax);
      }
      double tt = 0.0;
      for (size_t i = 0; i < t.size(); i++)
      {
         tt += t[i];
      }
      
      int sum = 0;
      for (size_t i = 0; i < t.size(); ++i) {
         int nums2 = std::round(t[i] / dt);
         sum += nums2;
      }

      MatrixXd x = MatrixXd::Zero(sum,7);
      MatrixXd dx = MatrixXd::Zero(sum,7);
      MatrixXd ddx = MatrixXd::Zero(sum,7);
      VectorXd time(sum);
      double t_c = dt;
      int ii = 0;
      for (size_t i = 0; i < t.size(); i++)
      {
         std::array<double, 7> p0 = qp[i];
         std::array<double, 7> v0 = qv[i];
         std::array<double, 7> a0 = qa[i];
         std::array<double, 7> p1 = qp[i+1];
         std::array<double, 7> v1 = qv[i+1];
         std::array<double, 7> a1 = qa[i+1];
         double qp0[7] = {0};
         double qv0[7] = {0};
         double qa0[7] = {0};
         double qpf[7] = {0};
         double qvf[7] = {0};
         double qaf[7] = {0};
         std::copy(p0.begin(), p0.end(), qp0);
         std::copy(v0.begin(), v0.end(), qv0);
         std::copy(a0.begin(), a0.end(), qa0);
         std::copy(p1.begin(), p1.end(), qpf);
         std::copy(v1.begin(), v1.end(), qvf);
         std::copy(a1.begin(), a1.end(), qaf);

         double ct = dt;
         int num = std::round(t[i] / dt);
         for (size_t k = 0; k < num; k++)
         {
               double** aaa = Interp5rdPoly_Param_fcn(qp0, qv0, qa0, qpf, qvf, qaf, t[i]);
               double** pva = Interp5rdPoly_Data_t_fcn(aaa, ct , 7);
               for (size_t j = 0; j < 7; j++)
               {
                  x(ii,j) = pva[0][j];    
                  dx(ii,j) = pva[1][j];
                  ddx(ii,j) = pva[2][j];
               }
               time[ii] = t_c;
               ct += dt;
               t_c += dt;
               ii++;
         }
      }

      Plan_Res_Arm res;
      res.t = time;
      res.pos = x;
      res.vel = dx;
      res.acc = ddx;
      res.error_flag = 0;
      return res;
   }

   Plan_Res_Arm robot_control::four_joint_plan(std::array<double, 4> qp, std::array<double, 4> qv, std::array<double, 4> qa, std::array<double, 4> qp2, double t, double dt){
      
      int sum = std::round(t / dt);
      MatrixXd x = MatrixXd::Zero(sum,7);
      MatrixXd dx = MatrixXd::Zero(sum,7);
      MatrixXd ddx = MatrixXd::Zero(sum,7);
      VectorXd time(sum);
      double ct = dt;
      int ii = 0;
   
      double qp0[4] = {0};
      double qv0[4] = {0};
      double qa0[4] = {0};
      double qpf[4] = {0};
      double qvf[4] = {0};
      double qaf[4] = {0};
      std::copy(qp.begin(), qp.end(), qp0);
      std::copy(qv.begin(), qv.end(), qv0);
      std::copy(qa.begin(), qa.end(), qa0);
      std::copy(qp2.begin(), qp2.end(), qpf);

      for (size_t k = 0; k < sum; k++)
      {
            double** aaa = Interp5rdPoly_Param_fcn(qp0, qv0, qa0, qpf, qvf, qaf, t);
            double** pva = Interp5rdPoly_Data_t_fcn(aaa, ct , 4);
            for (size_t j = 0; j < 4; j++)
            {
               x(k,j) = pva[0][j];    
               dx(k,j) = pva[1][j];
               ddx(k,j) = pva[2][j];
            }
            time[k] = ct;
            ct += dt;
      }
   
      Plan_Res_Arm res;
      res.t = time;
      res.pos = x;
      res.vel = dx;
      res.acc = ddx;
      res.error_flag = 0;
      return res;
   }

   Plan_Res_Arm robot_control::line_plan(array<double, 7> q_init, VectorXd pose_start, VectorXd pose_end, double t, int arm){
      double dt1 = 0.1;
      double qp0[7] = { 0.0 };
      double qv0[7] = { 0.0 };
      double qa0[7] = { 0.0 };
      double qpf[7] = { 0.0 }; 
      double qvf[7] = { 0.0 };
      double qaf[7] = { 0.0 };
      const int nn = sizeof(qp0) / sizeof(qp0[0]);
      for (size_t i = 0; i < pose_start.size(); i++)
      {
         qp0[i] = pose_start[i];
         qpf[i] = pose_end[i];      
      }
      int num = std::round(t / dt1) + 1;
      MatrixXd x = MatrixXd::Zero(num,nn);
      MatrixXd dx = MatrixXd::Zero(num,nn);
      MatrixXd ddx = MatrixXd::Zero(num,nn);
      VectorXd time(num);
      double ct = 0.0;
      Plan_Res_Arm res;
      
      res.error_flag = 0;
      for (size_t i = 0; i < num; i++)
      {
         double** aaa = Interp5rdPoly_Param_fcn(qp0, qv0, qa0, qpf, qvf, qaf, t);
         double** pva = Interp5rdPoly_Data_t_fcn(aaa, ct , nn);
         Vector3d vec, rpy;
         vec << pva[0][0], pva[0][1], pva[0][2];
         rpy << pva[0][3], pva[0][4], pva[0][5]; //roll, pitch, yaw
         // array<double, 7> q_init{1.38, -0.11, 1.62, -0.63, -1.76, 0.11, 1.23 };
         array<double, 7> joint;
         int a = kdl_ik(q_init, vec, rpy, joint, arm);
         if (a!=0)
         {
            res.error_flag = -1;
            // return res;
         }
         
         for (size_t j = 0; j < nn; j++)
         {
            x(i,j) = joint[j];    
         }

         time[i] = ct;
         ct += dt1;
      }
      
      // 计算速度 dx (中心差分法)
      for (int i = 1; i < num - 1; ++i) {
         dx.row(i) = (x.row(i + 1) - x.row(i - 1)) / (2 * dt1); // 中心差分
      }

      // 计算加速度 ddx (速度的中心差分法)
      for (int i = 1; i < num - 1; ++i) {
         ddx.row(i) = (dx.row(i + 1) - dx.row(i - 1)) / (2 * dt1); // 中心差分
      }
      
      // 计算插值后的位置（1000Hz）
      int num2 = std::round(t / 0.001);
      MatrixXd x2 = MatrixXd::Zero(num2,nn);
      MatrixXd dx2 = MatrixXd::Zero(num2,nn);
      MatrixXd ddx2 = MatrixXd::Zero(num2,nn);
      VectorXd t2(num2);

      for (size_t i = 0; i < num - 1; i++)
      {
         // 将第 i 行的值赋给 qp0
         for (int j = 0; j < 7; j++) {
            qp0[j] = x(i, j);
            qv0[j] = dx(i, j);
            qa0[j] = ddx(i, j);
            qpf[j] = x(i+1, j);
            qvf[j] = dx(i+1, j);
            qaf[j] = ddx(i+1, j);
         }
         ct = 0.001;
         int l = dt1/0.001;
         for (size_t k = 0; k < l; k++)
         {
            double** aaa = Interp5rdPoly_Param_fcn(qp0, qv0, qa0, qpf, qvf, qaf, dt1);
            double** pva = Interp5rdPoly_Data_t_fcn(aaa, ct , nn);
            for (size_t m = 0; m < nn; m++)
            {
               x2(i*l+k, m) = pva[0][m];  
               dx2(i*l+k, m) = pva[1][m];
               ddx2(i*l+k, m) = pva[2][m];  
            }
            t2[i*l+k] = ct;
            ct += 0.001;
         }

      }
      // std::cout << "行数 (rows): " << x2.rows() << std::endl;
      // std::cout << "列数 (cols): " << x2.cols() << std::endl;
      // std::cout << "列数 (cols): " << t2.size() << std::endl;
      res.t = t2;
      res.pos = x2;
      res.vel = dx2;
      res.acc = ddx2;
      return res;
   }

   Plan_Res_Arm robot_control::circle_plan(array<double, 7> q_init, Vector3d vec, Vector3d rpy, double t, int arm){
      dt = 0.1;
      double r = 0.1;
      double qp0[7] = { 0.0 };
      double qv0[7] = { 0.0 };
      double qa0[7] = { 0.0 };
      double qpf[7] = { t/1.5 * M_PI }; 
      double qvf[7] = { 0.0 };
      double qaf[7] = { 0.0 };
      const int nn = sizeof(qp0) / sizeof(qp0[0]);
      int num = std::round(t / dt ) + 1;
      MatrixXd x = MatrixXd::Zero(num,nn);
      MatrixXd dx = MatrixXd::Zero(num,nn);
      MatrixXd ddx = MatrixXd::Zero(num,nn);
      VectorXd time(num);
      double ct = 0.0;
      Plan_Res_Arm res;
      res.error_flag = 0;
      for (size_t i = 0; i < num; i++)
      {
         double** aaa = Interp5rdPoly_Param_fcn(qp0, qv0, qa0, qpf, qvf, qaf, t);
         double** pva = Interp5rdPoly_Data_t_fcn(aaa, ct , nn);
         Vector3d vec2;
         vec2 << vec[0] - r + r * cos(pva[0][0]), vec[1] + r * sin(pva[0][0]), vec[2];
         array<double, 7> joint;
         int a = kdl_ik(q_init, vec2, rpy, joint, arm);
         if (a!=0)
         {
            res.error_flag = 1;
            // return res;
         }
         
         for (size_t j = 0; j < nn; j++)
         {
            x(i,j) = joint[j];    
         }

         time[i] = ct;
         ct += dt;
      }

      // 计算速度 dx (中心差分法)
      for (int i = 1; i < num - 1; ++i) {
         dx.row(i) = (x.row(i + 1) - x.row(i - 1)) / (2 * dt); // 中心差分
      }

      // 计算加速度 ddx (速度的中心差分法)
      for (int i = 1; i < num - 1; ++i) {
         ddx.row(i) = (dx.row(i + 1) - dx.row(i - 1)) / (2 * dt); // 中心差分
      }

      // 计算插值后的位置（1000Hz）
      int num2 = std::round(t / 0.001);
      MatrixXd x2 = MatrixXd::Zero(num2,nn);
      MatrixXd dx2 = MatrixXd::Zero(num2,nn);
      MatrixXd ddx2 = MatrixXd::Zero(num2,nn);

      for (size_t i = 0; i < num - 1; i++)
      {
         // 将第 i 行的值赋给 qp0
         for (int j = 0; j < 7; j++) {
            qp0[j] = x(i, j);
            qv0[j] = dx(i, j);
            qa0[j] = ddx(i, j);
            qpf[j] = x(i+1, j);
            qvf[j] = dx(i+1, j);
            qaf[j] = ddx(i+1, j);
         }
         ct = 0.001;
         int l = dt/0.001;
         for (size_t k = 0; k < l; k++)
         {
            double** aaa = Interp5rdPoly_Param_fcn(qp0, qv0, qa0, qpf, qvf, qaf, dt);
            double** pva = Interp5rdPoly_Data_t_fcn(aaa, ct , nn);
            for (size_t m = 0; m < nn; m++)
            {
               x2(i*l+k, m) = pva[0][m];  
               dx2(i*l+k, m) = pva[1][m];
               ddx2(i*l+k, m) = pva[2][m];  
            }
            ct += 0.001;
         }

      }
      
      res.t = x2;
      res.pos = x2;
      res.vel = dx2;
      res.acc = ddx2;
      return res;
   }

   void robot_control::move(Plan_Res_body motion, int move_mode){

      sensor_msgs::msg::JointState jnt_state_msgs_rviz;
      int num_jnt = 21;
      std_msgs::msg::Float64MultiArray jnt_state_msgs;
      jnt_state_msgs.data.resize(num_jnt);
      int n1 = motion.left.t.rows();
      int n2 = motion.right.t.rows();
      int n3 = motion.body.t.rows();
      int n = std::min(n1, std::min(n2, n3));
      int num = 7;
      int num2 = 4;
      int num3 = 3;
      rclcpp::Rate rate(500);
      //腰部+左臂+右臂+头部，头部是反的
      for(int i = 0; i < n; i++){
         if(move_mode == robot_ctrl){
               for(int j = 0; j < num; j++){
                  jnt_state_msgs.data[j+num2] = motion.left.pos(i,j);
                  jnt_state_msgs.data[j+num2+num] = motion.right.pos(i,j);
               }
               for(int j = 0; j < num2; j++){
                  jnt_state_msgs.data[j] = motion.body.pos(i,j);
               }
               for(int j = 0; j < num3; j++){
                  jnt_state_msgs.data[j+num*2+num2] = motion.body.pos(i,6-j);
               }
               // for(int j = 0; j < num_jnt; j++){
               //    jnt_state_msgs.data[j+num*2+num2+num3] = 0;
               // }
               pub_motor->publish(jnt_state_msgs);
         }

         jnt_state_msgs_rviz.header.stamp = clock->now();
         jnt_state_msgs_rviz.header.frame_id = "pub2rviz";

         jnt_state_msgs_rviz.name.resize(num_jnt);
         jnt_state_msgs_rviz.position.resize(num_jnt);
         jnt_state_msgs_rviz.velocity.resize(num_jnt);
         
         for(int j = 0; j < num; j++){
               jnt_state_msgs_rviz.name[j+num2+num] = "r_arm_Joint" + to_string(j+1);
               jnt_state_msgs_rviz.position[j+num2+num] = motion.right.pos(i,j);
               jnt_state_msgs_rviz.velocity[j+num2+num] = motion.right.vel(i,j);
               jnt_state_msgs_rviz.name[j+num2] = "l_arm_Joint" + to_string(j+1);
               jnt_state_msgs_rviz.position[j+num2] = motion.left.pos(i,j);
               jnt_state_msgs_rviz.velocity[j+num2] = motion.left.vel(i,j);
               // RCLCPP_INFO(logger_,"%s: %.4f",jnt_state_msgs.name[j].c_str(),jnt_state_msgs.position[j]);

         }
         for(int j = 0; j < num2; j++){
               jnt_state_msgs_rviz.name[j] = "body_joint" + to_string(j+1);
               jnt_state_msgs_rviz.position[j] = motion.body.pos(i,j);
               jnt_state_msgs_rviz.velocity[j] = motion.body.vel(i,j);
         }
         for(int j = 0; j < num3; j++){
               jnt_state_msgs_rviz.name[j+num*2+num2] = "head_joint" + to_string(j+1);
               jnt_state_msgs_rviz.position[j+num*2+num2] = motion.body.pos(i,6-j);
         }
         // jnt_state_msgs.position[0] = 0.2;
         pub_rviz->publish(jnt_state_msgs_rviz);

         rate.sleep();
      }
   }

   void robot_control::move(Plan_Res_Arm motion, int move_mode){

      sensor_msgs::msg::JointState jnt_state_msgs_rviz;
      int num_jnt = 14;
      std_msgs::msg::Float64MultiArray jnt_state_msgs;
      jnt_state_msgs.data.resize(14);
      int n = motion.t.rows();
      int num = 7;
      rclcpp::Rate rate(1000);

      for(int i = 0; i < n; i++){
         if(move_mode == robot_ctrl){
               for(int j = 0; j < num; j++){
                  jnt_state_msgs.data[j] = motion.pos(i,j);
                  jnt_state_msgs.data[j+7] = 0;
               }
               pub_motor->publish(jnt_state_msgs);
         }

         jnt_state_msgs_rviz.header.stamp = clock->now();
         jnt_state_msgs_rviz.header.frame_id = "pub2rviz";

         jnt_state_msgs_rviz.name.resize(num_jnt);
         jnt_state_msgs_rviz.position.resize(num_jnt);
         jnt_state_msgs_rviz.velocity.resize(num_jnt);
         
         for(int j = 0; j < num; j++){
               jnt_state_msgs_rviz.name[j] = "r_arm_Joint" + to_string(j+1);
               jnt_state_msgs_rviz.position[j] = motion.pos(i,j);
               jnt_state_msgs_rviz.velocity[j] = motion.vel(i,j);
               jnt_state_msgs_rviz.name[j+num] = "l_arm_Joint" + to_string(j+1);
               jnt_state_msgs_rviz.position[j+num] = 0;
               jnt_state_msgs_rviz.velocity[j+num] = 0;
               // RCLCPP_INFO(logger_,"%s: %.4f",jnt_state_msgs.name[j].c_str(),jnt_state_msgs.position[j]);

         }
         // jnt_state_msgs.position[0] = 0.2;
         pub_rviz->publish(jnt_state_msgs_rviz);

         rate.sleep();
      }
   }

   void robot_control::move(Plan_Res_Arm motion, int move_mode, int four){

      sensor_msgs::msg::JointState jnt_state_msgs_rviz;
      int num_jnt = 4;
      std_msgs::msg::Float64MultiArray jnt_state_msgs;
      jnt_state_msgs.data.resize(8);
      int n = motion.t.rows();
      int num = 4;
      rclcpp::Rate rate(1000);

      for(int i = 0; i < n; i++){
         if(move_mode == robot_ctrl){
               for(int j = 0; j < num; j++){
                  jnt_state_msgs.data[j] = motion.pos(i,j);
                  jnt_state_msgs.data[j+num] = 0;
               }
               pub_motor->publish(jnt_state_msgs);
         }

         jnt_state_msgs_rviz.header.stamp = clock->now();
         jnt_state_msgs_rviz.header.frame_id = "pub2rviz";

         jnt_state_msgs_rviz.name.resize(num_jnt);
         jnt_state_msgs_rviz.position.resize(num_jnt);
         jnt_state_msgs_rviz.velocity.resize(num_jnt);
         
         for(int j = 0; j < num; j++){
               jnt_state_msgs_rviz.name[j] = "r_arm_Joint" + to_string(j+1);
               jnt_state_msgs_rviz.position[j] = motion.pos(i,j);
               jnt_state_msgs_rviz.velocity[j] = motion.vel(i,j);
               // jnt_state_msgs_rviz.name[j+num] = "l_arm_Joint" + to_string(j+1);
               // jnt_state_msgs_rviz.position[j+num] = 0;
               // jnt_state_msgs_rviz.velocity[j+num] = 0;
               // RCLCPP_INFO(logger_,"%s: %.4f",jnt_state_msgs.name[j].c_str(),jnt_state_msgs.position[j]);

         }
         // for(int j = num; j < 7; j++){
         //       jnt_state_msgs_rviz.name[j] = "r_arm_Joint" + to_string(j+1);
         //       jnt_state_msgs_rviz.position[j] = 0;
         //       jnt_state_msgs_rviz.velocity[j] = 0;
         //       jnt_state_msgs_rviz.name[j+num] = "l_arm_Joint" + to_string(j+1);
         //       jnt_state_msgs_rviz.position[j+num] = 0;
         //       jnt_state_msgs_rviz.velocity[j+num] = 0;
         //       // RCLCPP_INFO(logger_,"%s: %.4f",jnt_state_msgs.name[j].c_str(),jnt_state_msgs.position[j]);
         // }
         // jnt_state_msgs.position[0] = 0.2;
         pub_rviz->publish(jnt_state_msgs_rviz);

         rate.sleep();
      }
   }
   void robot_control::move_ele(Plan_Res_Dual motion, int move_mode, int mode){

      sensor_msgs::msg::JointState jnt_state_msgs_rviz;
      int num_jnt = 11;
      std_msgs::msg::Float64MultiArray jnt_state_msgs;
      jnt_state_msgs.data.resize(22);
      int n1 = motion.left.t.rows();
      int n2 = motion.right.t.rows();
      int n = min(n1, n2);
      int num = 7;
      int num2 = 4;
      rclcpp::Rate rate(1000);
      int q = 0;int q1 = 0;
      int f1 = 0;int f2 = 0;

      for(int i = 0; i < n; i++){

         if (mode == 1)
         {
            if(flag_door == 1){
               RCLCPP_INFO(logger_,"接触到门");
               return;
            }
         }

         if(move_mode == robot_ctrl){

            if (mode == 1)
            {
               if(flag_door == 1){
                  RCLCPP_INFO(logger_,"接触到门");
                  return;
               }
               //接触条件
               if (abs((car_pos_vir_l2.position[0] - car_pos_current_l2.position[0])*1000) > 0.6)//0.2
               {
                  if (q1 > 100) // 120
                  {
                     f1 = 1;
                  }else{
                        q1++;
                  }                

               } else{
                  q1 = 0;
               }
               if(f1 == 1){
                  if (abs((car_pos_vir_l2.position[0] - car_pos_current_l2.position[0])*1000) < 0.1)//0.2
                  {
                     if (q > 100) // 120
                     {
                        RCLCPP_INFO(logger_,"接触到门");
                        return;
                     }else{
                           q++;
                     }                

                  } else{
                     q = 0;
                  }
               }


            }
            if (mode == 2)
            {
               RCLCPP_INFO(logger_,"识别到门把手");
               return;
            }
         }

         if(move_mode == robot_ctrl){

               for(int j = 0; j < num; j++){
                  jnt_state_msgs.data[j] = motion.left.pos(i,j);
               }
               for(int j = 0; j < num2; j++){
                  jnt_state_msgs.data[j + num] = motion.right.pos(i,j);
               }
               for(int j = num + num2; j < 22; j++){
                  jnt_state_msgs.data[j] = 0;
               }

               pub_motor->publish(jnt_state_msgs);
         }

         jnt_state_msgs_rviz.header.stamp = clock->now();
         jnt_state_msgs_rviz.header.frame_id = "pub2rviz";

         jnt_state_msgs_rviz.name.resize(num_jnt);
         jnt_state_msgs_rviz.position.resize(num_jnt);
         jnt_state_msgs_rviz.velocity.resize(num_jnt);
         
         for(int j = 0; j < num; j++){
               jnt_state_msgs_rviz.name[j+num2] = "l_arm_Joint" + to_string(j+1);
               jnt_state_msgs_rviz.position[j+num2] = motion.left.pos(i,j);
               jnt_state_msgs_rviz.velocity[j+num2] = motion.left.vel(i,j);
               // RCLCPP_INFO(logger_,"%s: %.4f",jnt_state_msgs.name[j].c_str(),jnt_state_msgs.position[j]);

         }
         for(int j = 0; j < num2; j++){
               jnt_state_msgs_rviz.name[j] = "r_arm_Joint" + to_string(j+1);
               jnt_state_msgs_rviz.position[j] = motion.right.pos(i,j);
               jnt_state_msgs_rviz.velocity[j] = motion.right.vel(i,j);
               // RCLCPP_INFO(logger_,"%s: %.4f",jnt_state_msgs.name[j].c_str(),jnt_state_msgs.position[j]);

         }
         // jnt_state_msgs.position[0] = 0.2;
         pub_rviz->publish(jnt_state_msgs_rviz);

         rate.sleep();
      }
   }
   void robot_control::move_ele(Plan_Res_Dual motion, int move_mode){

      sensor_msgs::msg::JointState jnt_state_msgs_rviz;
      int num_jnt = 11;
      std_msgs::msg::Float64MultiArray jnt_state_msgs;
      jnt_state_msgs.data.resize(22);
      int n1 = motion.left.t.rows();
      int n2 = motion.right.t.rows();
      int n = min(n1, n2);
      int num = 7;
      int num2 = 4;
      rclcpp::Rate rate(1000);

      for(int i = 0; i < n; i++){
         if(move_mode == robot_ctrl){

               for(int j = 0; j < num; j++){
                  jnt_state_msgs.data[j] = motion.left.pos(i,j);
               }
               for(int j = 0; j < num2; j++){
                  jnt_state_msgs.data[j + num] = motion.right.pos(i,j);
               }
               for(int j = num + num2; j < 22; j++){
                  jnt_state_msgs.data[j] = 0;
               }

               pub_motor->publish(jnt_state_msgs);
         }

         jnt_state_msgs_rviz.header.stamp = clock->now();
         jnt_state_msgs_rviz.header.frame_id = "pub2rviz";

         jnt_state_msgs_rviz.name.resize(num_jnt);
         jnt_state_msgs_rviz.position.resize(num_jnt);
         jnt_state_msgs_rviz.velocity.resize(num_jnt);
         
         for(int j = 0; j < num; j++){
               jnt_state_msgs_rviz.name[j+num2] = "l_arm_Joint" + to_string(j+1);
               jnt_state_msgs_rviz.position[j+num2] = motion.left.pos(i,j);
               jnt_state_msgs_rviz.velocity[j+num2] = motion.left.vel(i,j);
               // RCLCPP_INFO(logger_,"%s: %.4f",jnt_state_msgs.name[j].c_str(),jnt_state_msgs.position[j]);

         }
         for(int j = 0; j < num2; j++){
               jnt_state_msgs_rviz.name[j] = "r_arm_Joint" + to_string(j+1);
               jnt_state_msgs_rviz.position[j] = motion.right.pos(i,j);
               jnt_state_msgs_rviz.velocity[j] = motion.right.vel(i,j);
               // RCLCPP_INFO(logger_,"%s: %.4f",jnt_state_msgs.name[j].c_str(),jnt_state_msgs.position[j]);

         }
         // jnt_state_msgs.position[0] = 0.2;
         pub_rviz->publish(jnt_state_msgs_rviz);

         rate.sleep();
      }
   }

   void robot_control::move(Plan_Res_Dual motion, int move_mode){

      sensor_msgs::msg::JointState jnt_state_msgs_rviz;
      int num_jnt = 14;
      std_msgs::msg::Float64MultiArray jnt_state_msgs;
      jnt_state_msgs.data.resize(28);
      int n1 = motion.left.t.rows();
      int n2 = motion.right.t.rows();
      int n = min(n1, n2);
      int num = 7;
      rclcpp::Rate rate(1000);

      for(int i = 0; i < n; i++){
         if(move_mode == robot_ctrl){
               for(int j = 0; j < num; j++){
                  jnt_state_msgs.data[j] = motion.left.pos(i,j);
                  jnt_state_msgs.data[j+num] = motion.right.pos(i,j);
                  jnt_state_msgs.data[j+2*num] = 0;
                  jnt_state_msgs.data[j+3*num] = 0;
               }
               pub_motor->publish(jnt_state_msgs);
         }

         jnt_state_msgs_rviz.header.stamp = clock->now();
         jnt_state_msgs_rviz.header.frame_id = "pub2rviz";

         jnt_state_msgs_rviz.name.resize(num_jnt);
         jnt_state_msgs_rviz.position.resize(num_jnt);
         jnt_state_msgs_rviz.velocity.resize(num_jnt);
         
         for(int j = 0; j < num; j++){
               jnt_state_msgs_rviz.name[j] = "r_arm_Joint" + to_string(j+1);
               jnt_state_msgs_rviz.position[j] = motion.right.pos(i,j);
               jnt_state_msgs_rviz.velocity[j] = motion.right.vel(i,j);
               jnt_state_msgs_rviz.name[j+num] = "l_arm_Joint" + to_string(j+1);
               jnt_state_msgs_rviz.position[j+num] = motion.left.pos(i,j);
               jnt_state_msgs_rviz.velocity[j+num] = motion.left.vel(i,j);
               // RCLCPP_INFO(logger_,"%s: %.4f",jnt_state_msgs.name[j].c_str(),jnt_state_msgs.position[j]);

         }
         // jnt_state_msgs.position[0] = 0.2;
         pub_rviz->publish(jnt_state_msgs_rviz);

         rate.sleep();
      }
   }

   void robot_control::move(Plan_Res_Dual motion, int move_mode, int mode){

      sensor_msgs::msg::JointState jnt_state_msgs_rviz;
      int num_jnt = 14;
      std_msgs::msg::Float64MultiArray jnt_state_msgs;
      jnt_state_msgs.data.resize(28);
      int n1 = motion.left.t.rows();
      int n2 = motion.right.t.rows();
      int n = min(n1, n2);
      int num = 7;
      int q = 0;int q1 = 0;
      rclcpp::Rate rate(1000);

      for(int i = 0; i < n; i++){

         if(move_mode == robot_ctrl){

            if (mode == 1)
            {
               //接触条件
               if (abs((car_pos_vir_l2.position[0] - car_pos_current_l2.position[0])*1000) > 0.035)//0.2
               {
                  if (q1 > 100) // 120
                  {
                        RCLCPP_INFO(logger_,"接触到孔（左）");
                        return;
                  }else{
                        q1++;
                  }                

               } else{
                  q1 = 0;
               }           
            }
         }
         if(move_mode == robot_ctrl){
               for(int j = 0; j < num; j++){
                  jnt_state_msgs.data[j] = motion.left.pos(i,j);
                  jnt_state_msgs.data[j+num] = motion.right.pos(i,j);
                  jnt_state_msgs.data[j+2*num] = 0;
                  jnt_state_msgs.data[j+3*num] = 0;
               }
               pub_motor->publish(jnt_state_msgs);
         }

         jnt_state_msgs_rviz.header.stamp = clock->now();
         jnt_state_msgs_rviz.header.frame_id = "pub2rviz";

         jnt_state_msgs_rviz.name.resize(num_jnt);
         jnt_state_msgs_rviz.position.resize(num_jnt);
         jnt_state_msgs_rviz.velocity.resize(num_jnt);
         
         for(int j = 0; j < num; j++){
               jnt_state_msgs_rviz.name[j] = "r_arm_Joint" + to_string(j+1);
               jnt_state_msgs_rviz.position[j] = motion.right.pos(i,j);
               jnt_state_msgs_rviz.velocity[j] = motion.right.vel(i,j);
               jnt_state_msgs_rviz.name[j+num] = "l_arm_Joint" + to_string(j+1);
               jnt_state_msgs_rviz.position[j+num] = motion.left.pos(i,j);
               jnt_state_msgs_rviz.velocity[j+num] = motion.left.vel(i,j);
               // RCLCPP_INFO(logger_,"%s: %.4f",jnt_state_msgs.name[j].c_str(),jnt_state_msgs.position[j]);

         }
         // jnt_state_msgs.position[0] = 0.2;
         pub_rviz->publish(jnt_state_msgs_rviz);

         rate.sleep();
      }
   }

}

namespace CAMERA_READ{

   camera_read::camera_read()
   {
      nh = rclcpp::Node::make_shared("CAMERA_READ");
      detect_flag = false;
      vision_pose_base = nh->create_subscription<std_msgs::msg::Float64MultiArray>("/gripper_det_box",1, 
         [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
               this->CurrentStateCallback(msg);
         }
      );
      detect_flag2 = false;
      door_plane_normal = nh->create_subscription<std_msgs::msg::Float64MultiArray>("/door_plane_normal",1, 
         [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
               this->CurrentStateCallback2(msg);
         }
      );
   }

   void camera_read::CurrentStateCallback(const std_msgs::msg::Float64MultiArray::SharedPtr& msg)
   {
      detect_flag = true;
      msg_camera = *msg;  
      return;
   }
   void camera_read::CurrentStateCallback2(const std_msgs::msg::Float64MultiArray::SharedPtr& msg)
   {
      detect_flag2 = true;
      msg_camera2 = *msg;  
      return;
   }
   bool camera_read::getCurrentState(std_msgs::msg::Float64MultiArray& camera_data)
   {
      while(!detect_flag && rclcpp::ok())
      {
         RCLCPP_INFO(logger_,"waiting for camera data");
         usleep(1000);
         rclcpp::spin_some(nh);
      }
      if (detect_flag)
      {
         camera_data = msg_camera;
         detect_flag = false;
         return true;
      }else{
         printf("%s \n","Error: could not get camera data");
         rclcpp::shutdown();
         exit(0);
      }
      return false;
   }

   bool camera_read::get_plane_normal(std_msgs::msg::Float64MultiArray& camera_data)
   {
      while(!detect_flag2 && rclcpp::ok())
      {
         // RCLCPP_INFO(logger_,"waiting for door_plane_normal data");
         usleep(1000);
         rclcpp::spin_some(nh);
      }
      if (detect_flag2)
      {
         camera_data = msg_camera2;
         detect_flag2 = false;
         return true;
      }else{
         printf("%s \n","Error: could not get door_plane_normal data");
         rclcpp::shutdown();
         exit(0);
      }
      return false;
   }

}