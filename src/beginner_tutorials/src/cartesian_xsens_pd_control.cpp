/*
 * KINOVA (R) KORTEX (TM) - XSens Cartesian PD Control (Fixed & Compile-Ready)
 * 修正項目：
 * 1. 改用 Base->SendTwistCommand 發送速度 (解決 mutable_twist 錯誤)
 * 2. 移除 LOW_LEVEL_SERVOING (Twist 是 High Level 指令)
 * 3. 修正 Main 函式結尾的語法錯誤與拼字錯誤
 * 4. 夾爪控制改為「有按鍵才發送」，避免阻塞通訊
 */

#include <iostream>
#include <cmath>
#include <string>
#include <vector>
#include <thread>
#include <chrono>
#include <algorithm>

// [數學庫]
#include <Eigen/Dense>
#include <Eigen/Geometry>

// [ROS]
#include "ros/ros.h"
#include "xsens_mtw_driver/xsens2kinova.h"
#include <geometry_msgs/Point.h>

// [Kortex API]
#include <BaseClientRpc.h>
#include <BaseCyclicClientRpc.h>
#include <SessionManager.h>
#include <RouterClient.h>
#include <TransportClientTcp.h>
#include <TransportClientUdp.h>

// [System]
#include <unistd.h>
#include <termios.h>
#include <fcntl.h>

// [Utilities]
#include "utilities.h" 
#include "beginner_tutorials/conio.h" 

namespace k_api = Kinova::Api;

#define PORT 10000
#define PORT_REAL_TIME 10001

// ==========================================
// 全域變數
// ==========================================
Eigen::VectorXd imu_pose_(6); // [x, y, z, roll, pitch, yaw]
Eigen::VectorXd imu_vel_(6);  // [vx, vy, vz, wx, wy, wz]
Eigen::VectorXd current_pose_(6);
Eigen::VectorXd current_vel_(6);
Eigen::VectorXd desired_pose_(6);   // kinova's desired pose
bool control_running_ = true;
bool g_data_received = false;

// ==========================================
// 輔助函式
// ==========================================

// [核心修正] 角度最短路徑處理 (Wrap Angle)
float wrap_angle(float error) {
    while (error > 180.0f) error -= 360.0f;
    while (error < -180.0f) error += 360.0f;
    return error;
}

// 數值限制 (Clamp)
float clamp_val(float val, float limit) {
    if (val > limit) return limit;
    if (val < -limit) return -limit;
    return val;
}

// 回到 Home 點
bool example_move_to_home_position(k_api::Base::BaseClient* base) {
    std::cout << "Moving to Home Position..." << std::endl;
    auto action_type = k_api::Base::RequestedActionType();
    action_type.set_action_type(k_api::Base::REACH_JOINT_ANGLES);
    auto action_list = base->ReadAllActions(action_type);
    auto action_handle = k_api::Base::ActionHandle();
    action_handle.set_identifier(0);

    for (auto action : action_list.action_list()) {
        if (action.name() == "Home") {
            action_handle = action.handle();
        }
    }

    if (action_handle.identifier() == 0) {
        std::cout << "Can't find Home Action" << std::endl;
        return false;
    } else {
        try {
            base->ExecuteActionFromReference(action_handle);
        } catch (k_api::KDetailedException& ex) {
            std::cout << "Kortex Error: " << ex.toString() << std::endl;
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        return true;
    }
}

// 發送夾爪命令 (使用 Base Service)
void send_gripper_command(k_api::Base::BaseClient* base, float value) {
    auto gripper_command = k_api::Base::GripperCommand();
    auto finger = gripper_command.mutable_gripper()->add_finger();
    finger->set_finger_identifier(1);
    finger->set_value(value);
    gripper_command.set_mode(k_api::Base::GRIPPER_POSITION);
    try {
        base->SendGripperCommand(gripper_command);
    } catch(...) {}
}

// ROS Callback
void ros_callback(const xsens_mtw_driver::xsens2kinova::ConstPtr& msg) {
    // Scaling
    imu_pose_ << msg->position[0] * 2.0, 
                    msg->position[1], 
                    msg->position[2] * 1.5, 
                    msg->attitude[0], 
                    msg->attitude[1], 
                    msg->attitude[2];

    imu_vel_ << msg->velocity_pos[0] * 2.0, 
                   msg->velocity_pos[1], 
                   msg->velocity_pos[2] * 1.5, 
                   msg->velocity_att[0], 
                   msg->velocity_att[1], 
                   msg->velocity_att[2];
                   
    g_data_received = true;
}

// 取得當前手臂狀態 (使用 BaseCyclic 讀取最快)
void get_current_pose(k_api::BaseCyclic::BaseCyclicClient* base_cyclic) {
    auto feedback = base_cyclic->RefreshFeedback();

    float x = feedback.base().tool_pose_x();
    float y = feedback.base().tool_pose_y();
    float z = feedback.base().tool_pose_z();

    // base -> kinova: +x -> -y; +y -> +x
    float theta_x = -feedback.base().tool_pose_theta_y();
    float theta_y = feedback.base().tool_pose_theta_x();
    float theta_z = feedback.base().tool_pose_theta_z();

    float arm_vel_x = feedback.base().tool_twist_linear_x();
    float arm_vel_y = feedback.base().tool_twist_linear_y();
    float arm_vel_z = feedback.base().tool_twist_linear_z();
    float arm_omega_x = feedback.base().tool_twist_angular_x();
    float arm_omega_y = feedback.base().tool_twist_angular_y();
    float arm_omega_z = feedback.base().tool_twist_angular_z();


    current_pose_ << x, y, z, theta_x, theta_y, theta_z;
    current_vel_ << arm_vel_x, arm_vel_y, arm_vel_z, arm_omega_x, arm_omega_y, arm_omega_z;
}

// ==========================================
// 控制主迴圈 (PD Control)
// ==========================================
bool xsens_pd_control(k_api::Base::BaseClient* base, k_api::BaseCyclic::BaseCyclicClient* base_cyclic) {
    
    // [新增] 用於 RQT Plot 的 Publisher
    ros::NodeHandle nh;
    ros::Publisher pub_target = nh.advertise<geometry_msgs::Point>("/debug/imu_pos", 1);
    ros::Publisher pub_current = nh.advertise<geometry_msgs::Point>("/debug/current_pos", 1);
    // ros::Publisher pub_error   = nh.advertise<geometry_msgs::Point>("/debug/error_pos", 1); // 選用

    float Kp_pos = 1.0f;  
    float Kp_att = 4.0f; 
    float MAX_LIN_VEL = 0.4f;
    float MAX_ANG_VEL = 30.0f;

    std::cout << "Waiting for Xsens data..." << std::endl;
    while(ros::ok() && !g_data_received) {
        ros::spinOnce();
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    std::cout << "Calibrating... Keep steady for 1 second." << std::endl;
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    
    ros::spinOnce(); 
    get_current_pose(base_cyclic);

    Eigen::VectorXd offset_pose = imu_pose_ - current_pose_;
    Eigen::VectorXd imu_init = imu_pose_;
    Eigen::VectorXd kinova_init = current_pose_;
    desired_pose_.setZero();

    cout << "[Initial] dthetax target: "<< imu_pose_(3)<<", current: "<< current_pose_(3) << ", offset: "<< offset_pose(3)<<endl;
    // offset_pose(3) = wrap_angle(offset_pose(3));
    // offset_pose(4) = wrap_angle(offset_pose(4));
    // offset_pose(5) = wrap_angle(offset_pose(5));

    std::cout << "Control Start! RQT Plot Topics Ready." << std::endl;
    
    float gripper_pos = 0.0f; 
    float last_gripper_pos = -1.0f;

    while (ros::ok() && control_running_) {
        // 1. 鍵盤輸入
        if (_kbhit()) {
            char c = _getch();
            if (c == 'q') control_running_ = false;
            else if (c == 't') gripper_pos = 1.0f; // Close
            else if (c == 'g') gripper_pos = 0.0f; // Open
        }

        if (abs(gripper_pos - last_gripper_pos) > 0.01f) {
            send_gripper_command(base, gripper_pos);
            last_gripper_pos = gripper_pos;
        }

        // 2. 更新數據
        ros::spinOnce();
        get_current_pose(base_cyclic);

        // 3. 計算誤差
        Eigen::VectorXd error(6);
        desired_pose_ = imu_pose_ - imu_init + kinova_init;
        // Position Error
        error(0) = desired_pose_(0) - current_pose_(0);
        error(1) = desired_pose_(1) - current_pose_(1);
        error(2) = desired_pose_(2) - current_pose_(2);
        // Attitude Error
        error(3) = wrap_angle(desired_pose_(3) - current_pose_(3));
        error(4) = wrap_angle(desired_pose_(4) - current_pose_(4));
        error(5) = wrap_angle(desired_pose_(5) - current_pose_(5));
        // error(3) = desired_pose_(3) - current_pose_(3);
        // error(4) = desired_pose_(4) - current_pose_(4);
        // error(5) = desired_pose_(5) - current_pose_(5);
        
        // cout << "[Now] dx desired: "<< desired_pose_(0)<<", current: "<< current_pose_(0) << ", offset: "<< offset_pose(0)<<endl;
        // cout << "[Now] dy desired: "<< desired_pose_(1)<<", current: "<< current_pose_(1) << ", offset: "<< offset_pose(1)<<endl;
        // cout << "[Now] dz desired: "<< desired_pose_(2)<<", current: "<< current_pose_(2) << ", offset: "<< offset_pose(2)<<endl;

        // cout << "[Now] dthetax desired: "<< desired_pose_(3)<<", current: "<< current_pose_(3) << ", offset: "<< offset_pose(3)<<endl;
        // cout << "[Now] dthetay desired: "<< desired_pose_(4)<<", current: "<< current_pose_(4) << ", offset: "<< offset_pose(4)<<endl;
        // cout << "[Now] dthetaz desired: "<< desired_pose_(5)<<", current: "<< current_pose_(5) << ", offset: "<< offset_pose(5)<<endl;

        cout << "[current position] X:" << current_pose_(0) << ", Y:" << current_pose_(1) << ", Z:" << current_pose_(2) << endl;
        cout << "[current position] thetaX:" << current_pose_(3) << ", thetaY:" << current_pose_(4) << ", thetaZ:" << current_pose_(5) << endl;

        cout << "[current velocity] X:" << current_vel_(0) << ", Y:" << current_vel_(1) << ", Z:" << current_vel_(2) << endl;
        cout << "[current velocity] thetaX:" << current_vel_(3) << ", thetaY:" << current_vel_(4) << ", thetaZ:" << current_vel_(5) << endl;

        cout << "[target position] X:" << imu_pose_(0) << ", Y:" << imu_pose_(1) << ", Z:" << imu_pose_(2) << endl;
        cout << "[target position] thetaX:" << imu_pose_(3) << ", thetaY:" << imu_pose_(4) << ", thetaZ:" << imu_pose_(5) << endl;
        
        // 4. [新增] 發送 Debug 數據給 RQT Plot
        geometry_msgs::Point msg_target, msg_current, msg_error;
        
        // 為了方便繪圖，我們要把 Target 還原成「如果沒有 Offset 時機器人該去的位置」
        // Robot_imu_Absolute = Human_Target - Offset
        msg_target.x = imu_pose_(0) - offset_pose(0);
        msg_target.y = imu_pose_(1) - offset_pose(1);
        msg_target.z = imu_pose_(2) - offset_pose(2);
        
        msg_current.x = current_pose_(0);
        msg_current.y = current_pose_(1);
        msg_current.z = current_pose_(2);

        // msg_error.x = error(0);
        // msg_error.y = error(1);
        // msg_error.z = error(2);

        pub_target.publish(msg_target);
        pub_current.publish(msg_current);
        // pub_error.publish(msg_error);

        // 5. 計算控制命令
        Eigen::VectorXd v_cmd(6);
        // for(int i=0; i<3; ++i) v_cmd(i) = imu_vel_(i) - Kp_pos * error(i);
        // for(int i=3; i<6; ++i) v_cmd(i) = imu_vel_(i) - Kp_att * error(i);
        for(int i=0; i<3; ++i) v_cmd(i) =  Kp_pos * error(i);
        for(int i=3; i<6; ++i) v_cmd(i) =  Kp_att * error(i);

        v_cmd(0) = clamp_val(v_cmd(0), MAX_LIN_VEL);
        v_cmd(1) = clamp_val(v_cmd(1), MAX_LIN_VEL);
        v_cmd(2) = clamp_val(v_cmd(2), MAX_LIN_VEL);
        v_cmd(3) = clamp_val(v_cmd(3), MAX_ANG_VEL);
        v_cmd(4) = clamp_val(v_cmd(4), MAX_ANG_VEL);
        v_cmd(5) = clamp_val(v_cmd(5), MAX_ANG_VEL);
        

        // 6. 發送 Twist 命令
        auto command = k_api::Base::TwistCommand();
        command.set_reference_frame(k_api::Common::CARTESIAN_REFERENCE_FRAME_BASE);
        auto twist = command.mutable_twist();
        
        twist->set_linear_x(v_cmd(0));
        twist->set_linear_y(v_cmd(1));
        twist->set_linear_z(v_cmd(2));
        twist->set_angular_x(v_cmd(3));
        twist->set_angular_y(v_cmd(4));
        twist->set_angular_z(v_cmd(5));

        try {
            base->SendTwistCommand(command);
        } catch (...) {}

        std::this_thread::sleep_for(std::chrono::milliseconds(10)); 
    }
    
    return true;
}

int main(int argc, char **argv) {
    ros::init(argc, argv, "kinova_xsens_pd_control");
    ros::NodeHandle nh;
    ros::Subscriber sub = nh.subscribe("/xsens2kinova", 1, ros_callback);

    auto parsed_args = ParseExampleArguments(argc, argv);
    
    // TCP 用於指令 (SendTwist)，UDP 用於讀取 (RefreshFeedback)
    auto transport_tcp = new k_api::TransportClientTcp();
    auto transport_udp = new k_api::TransportClientUdp();
    
    transport_tcp->connect(parsed_args.ip_address, PORT);
    transport_udp->connect(parsed_args.ip_address, PORT_REAL_TIME);

    auto router_tcp = new k_api::RouterClient(transport_tcp, [](k_api::KError err){ std::cout << "Kortex Error: " << err.toString() << std::endl; });
    auto router_udp = new k_api::RouterClient(transport_udp, [](k_api::KError err){ std::cout << "Kortex Error: " << err.toString() << std::endl; });
    
    auto create_session_info = k_api::Session::CreateSessionInfo();
    create_session_info.set_username(parsed_args.username);
    create_session_info.set_password(parsed_args.password);
    create_session_info.set_session_inactivity_timeout(60000);

    auto session_manager_tcp = new k_api::SessionManager(router_tcp);
    session_manager_tcp->CreateSession(create_session_info);
    auto session_manager_udp = new k_api::SessionManager(router_udp);
    session_manager_udp->CreateSession(create_session_info);

    auto base = new k_api::Base::BaseClient(router_tcp);
    auto base_cyclic = new k_api::BaseCyclic::BaseCyclicClient(router_udp);

    bool success = true;
    try { base->ClearFaults(); } catch(...) {}

    success &= example_move_to_home_position(base);

    if (success) {
        success &= xsens_pd_control(base, base_cyclic);
    }

    
    session_manager_tcp->CloseSession();
    session_manager_udp->CloseSession();
    router_tcp->SetActivationStatus(false);
    router_udp->SetActivationStatus(false);
    transport_tcp->disconnect();
    transport_udp->disconnect();

    delete base; delete base_cyclic;
    delete session_manager_tcp; delete session_manager_udp;
    delete router_tcp; delete router_udp;
    delete transport_tcp; delete transport_udp;

    return 0;
}