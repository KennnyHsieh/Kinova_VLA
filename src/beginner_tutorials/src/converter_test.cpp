/**
 * Xsens to Kinova Converter (Debug Version)
 * 功能:
 * 1. 100Hz 定頻發送控制指令
 * 2. [Debug] 每 0.5 秒印出所有中間運算步驟 (矩陣、尤拉角、速度)
 * 3. 協助判斷數值是在 "相對運算"、"座標變換" 還是 "尤拉角解算" 出錯
 */

#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <deque>
#include <vector>
#include <cmath>
#include <iostream>
#include <iomanip> // 用於排版

#include "xsens_mtw_driver/xsens2kinova.h" 

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

class XsensDebugConverter {
public:
    XsensDebugConverter() : nh_("~"), window_size_(5), dt_(0.01), initialized_(false), loop_count_(0) {
        // [身體參數]
        body_size_.resize(5);
        body_size_ << 0.10, 0.20, 0.23, 0.27, 0.06; 

        // [座標轉換] Thorax -> Kinova Base
        thorax_to_kinova_base_ << 0, 0, 1,
                                  0, 1, 0,
                                 -1, 0, 0;

        // 初始化矩陣
        mat_thorax_ = Eigen::Matrix3d::Identity();
        mat_elbow_  = Eigen::Matrix3d::Identity();
        mat_wrist_  = Eigen::Matrix3d::Identity();
        mat_hand_   = Eigen::Matrix3d::Identity();

        for (int i = 0; i < 3; ++i) {
            pos_queues_[i] = std::deque<double>(window_size_, 0.0);
            att_queues_[i] = std::deque<double>(window_size_, 0.0);
            vel_pos_queues_[i] = std::deque<double>(window_size_, 0.0);
            vel_att_queues_[i] = std::deque<double>(window_size_, 0.0);
        }

        sub_thorax_ = nh_.subscribe("/xsens/thorax_quat", 1, &XsensDebugConverter::cb_thorax, this);
        sub_elbow_  = nh_.subscribe("/xsens/elbow_quat", 1, &XsensDebugConverter::cb_elbow, this);
        sub_wrist_  = nh_.subscribe("/xsens/wrist_quat", 1, &XsensDebugConverter::cb_wrist, this);
        sub_hand_   = nh_.subscribe("/xsens/hand_quat", 1, &XsensDebugConverter::cb_hand, this);

        pub_ = nh_.advertise<xsens_mtw_driver::xsens2kinova>("/xsens2kinova", 1);
        
        ROS_INFO("=== DEBUG Mode Started ===");
        ROS_INFO("Checking calculations step-by-step every 0.5s...");
    }

    // 主處理函式
    void process_and_publish() {
        loop_count_++;
        // 設定是否要印出 Debug 資訊 (每 50 次迴圈印一次 = 0.5秒)
        bool debug = (loop_count_ % 50 == 0); 

        if (debug) {
            std::cout << "\n================ [DEBUG FRAME " << loop_count_ << "] ================" << std::endl;
            std::cout << std::fixed << std::setprecision(3);
        }

        // --- 1. 檢查輸入矩陣是否更新 ---
        if (debug) {
            // 印出矩陣的第一個元素，檢查是否全為 1.000 (Identity) 代表沒收到訊號
            std::cout << "[STEP 1] Input Check (Should NOT stay 1.000):" << std::endl;
            std::cout << "  Thorax(0,0): " << mat_thorax_(0,0) 
                      << " | Hand(0,0): " << mat_hand_(0,0) << std::endl;
        }

        // --- 2. 位置計算 (Forward Kinematics) ---
        Eigen::Vector3d shoulder(-body_size_(0), -body_size_(1), 0);
        Eigen::Vector3d upperarm = mat_thorax_.transpose() * mat_elbow_ * Eigen::Vector3d(body_size_(2), 0, 0);
        Eigen::Vector3d forearm  = mat_thorax_.transpose() * mat_wrist_ * Eigen::Vector3d(body_size_(3), 0, 0);
        Eigen::Vector3d hand_vec = mat_thorax_.transpose() * mat_hand_ * Eigen::Vector3d(body_size_(4), 0, 0);

        Eigen::Vector3d position_thorax = shoulder + upperarm + forearm + hand_vec;
        Eigen::Vector3d position_kinova = thorax_to_kinova_base_ * position_thorax;

        if (debug) {
            std::cout << "[STEP 2] Position Output (m):" << std::endl;
            std::cout << "  X: " << position_kinova.x() 
                      << " Y: " << position_kinova.y() 
                      << " Z: " << position_kinova.z() << std::endl;
        }

        // --- 3. 姿態計算 (Attitude) ---
        // (A) 計算相對旋轉 (手相對於胸)
        Eigen::Matrix3d R_relative = mat_thorax_.transpose() * mat_hand_;
        
        // (B) 映射到 Kinova Base
        Eigen::Matrix3d R_final = thorax_to_kinova_base_ * R_relative;

        if (debug) {
            std::cout << "[STEP 3] Matrix Analysis:" << std::endl;
            // 檢查關鍵數值 Pitch Source: R(2,0)
            std::cout << "  R_final(2,0) [Should be -sin(Pitch)]: " << R_final(2,0) << std::endl;
            std::cout << "  R_final(2,1): " << R_final(2,1) << " | R_final(2,2): " << R_final(2,2) << std::endl;
        }

        // (C) 尤拉角解算 (Extrinsic XYZ)
        Eigen::Vector3d att_euler = rotm2euler_deg(R_final);

        if (debug) {
            std::cout << "[STEP 4] Euler Angles (Deg) [Extrinsic XYZ]:" << std::endl;
            std::cout << "  Roll (X):  " << att_euler(0) << std::endl;
            std::cout << "  Pitch (Y): " << att_euler(1) << std::endl;
            std::cout << "  Yaw (Z):   " << att_euler(2) << std::endl;
        }

        // --- 4. 速度計算 ---
        Eigen::Vector3d velocity_pos = Eigen::Vector3d::Zero();
        Eigen::Vector3d velocity_att = Eigen::Vector3d::Zero();

        if (!initialized_) {
            prev_position_ = position_kinova;
            prev_attitude_ = att_euler;
            initialized_ = true;
        } else {
            velocity_pos = (position_kinova - prev_position_) / dt_;
            velocity_att = (att_euler - prev_attitude_) / dt_; // Deg/s
            
            prev_position_ = position_kinova;
            prev_attitude_ = att_euler;
        }

        if (debug) {
            std::cout << "[STEP 5] Velocity (Deg/s):" << std::endl;
            std::cout << "  Vel_R: " << velocity_att(0) 
                      << " Vel_P: " << velocity_att(1) 
                      << " Vel_Y: " << velocity_att(2) << std::endl;
            
            // 警告檢查
            if (std::abs(velocity_att(0)) > 300 || std::abs(velocity_att(1)) > 300) {
                 std::cout << "  [WARNING] High velocity detected! Potential Wrap/Jump issue." << std::endl;
            }
        }

        // --- 5. Publish ---
        xsens_mtw_driver::xsens2kinova msg;
        for (int i = 0; i < 3; ++i) {
            msg.position[i] = movingAverage(pos_queues_[i], position_kinova(i));
            msg.attitude[i] = movingAverage(att_queues_[i], att_euler(i)); 
            msg.velocity_pos[i] = movingAverage(vel_pos_queues_[i], velocity_pos(i));
            msg.velocity_att[i] = movingAverage(vel_att_queues_[i], velocity_att(i)); 
        }
        pub_.publish(msg);
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber sub_thorax_, sub_elbow_, sub_wrist_, sub_hand_;
    ros::Publisher pub_;
    long long loop_count_; // 計數器

    Eigen::Matrix3d mat_thorax_, mat_elbow_, mat_wrist_, mat_hand_;
    Eigen::VectorXd body_size_;
    Eigen::Matrix3d thorax_to_kinova_base_;
    std::deque<double> pos_queues_[3], att_queues_[3], vel_pos_queues_[3], vel_att_queues_[3];
    int window_size_;
    double dt_;
    Eigen::Vector3d prev_position_, prev_attitude_; 
    bool initialized_;

    Eigen::Matrix3d quatToMatrix(const geometry_msgs::Quaternion& q) {
        return Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
    }

    // Kinova Extrinsic XYZ (R = Rz * Ry * Rx)
    Eigen::Vector3d rotm2euler_deg(const Eigen::Matrix3d& R) {
        Eigen::Vector3d euler_rad;
        // Pitch (Y) = atan2(-R20, sqrt(R00^2 + R10^2))
        float sy = -R(2, 0);
        euler_rad(1) = std::atan2(sy, std::sqrt(R(0, 0) * R(0, 0) + R(1, 0) * R(1, 0)));
        // Roll (X)
        euler_rad(0) = std::atan2(R(2, 1), R(2, 2));
        // Yaw (Z)
        euler_rad(2) = std::atan2(R(1, 0), R(0, 0));
        return euler_rad * (180.0 / M_PI);
    }

    double movingAverage(std::deque<double>& q, double val) {
        q.push_back(val);
        if (q.size() > window_size_) q.pop_front();
        double sum = 0.0;
        for (double v : q) sum += v;
        return sum / q.size();
    }

    void cb_thorax(const sensor_msgs::ImuConstPtr& msg) { mat_thorax_ = quatToMatrix(msg->orientation); }
    void cb_elbow(const sensor_msgs::ImuConstPtr& msg)  { mat_elbow_  = quatToMatrix(msg->orientation); }
    void cb_wrist(const sensor_msgs::ImuConstPtr& msg)  { mat_wrist_  = quatToMatrix(msg->orientation); }
    void cb_hand(const sensor_msgs::ImuConstPtr& msg)   { mat_hand_   = quatToMatrix(msg->orientation); }
};

int main(int argc, char **argv) {
    ros::init(argc, argv, "xsens_debug_converter");
    XsensDebugConverter converter;
    ros::Rate loop_rate(100);
    while (ros::ok()) {
        ros::spinOnce(); 
        converter.process_and_publish();
        loop_rate.sleep();
    }
    return 0;
}