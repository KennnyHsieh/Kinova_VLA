/**
 * Xsens to Kinova Converter (Modified 100Hz Fixed)
 * 修改項目:
 * 1. 旋轉矩陣解算: 改為 Extrinsic X-Y-Z (Kinova 標準)，使用 R(2,0) 計算 Pitch
 * 2. 架構: 移除 MessageFilters Synchronizer，改為獨立 Callback + 100Hz Main Loop
 * 3. 簡化: 移除萬向鎖 (Gimbal Lock) 保護、移除角度 Wrap 保護
 */

#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <deque>
#include <vector>
#include <cmath>

#include "xsens_mtw_driver/xsens2kinova.h" 

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

class XsensToKinovaConverter {
public:
    XsensToKinovaConverter() : nh_("~"), window_size_(5), dt_(0.01), initialized_(false) {
        // [身體參數] (單位: m)
        body_size_.resize(5);
        body_size_ << 0.10, 0.20, 0.23, 0.27, 0.06; 

        // [座標轉換] Thorax -> Kinova Base
        // 這裡維持您原本的矩陣設定
        thorax_to_kinova_base_ << 0, 0, 1,
                                  0, 1, 0,
                                 -1, 0, 0;
        // thorax_to_kinova_base_ << 1, 0, 0,
        //                           0, 1, 0,
        //                           0, 0, 1;

        // 初始化矩陣為單位矩陣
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

        // 1. 改為獨立訂閱 (Standard Subscribers)
        sub_thorax_ = nh_.subscribe("/xsens/thorax_quat", 1, &XsensToKinovaConverter::cb_thorax, this);
        sub_elbow_  = nh_.subscribe("/xsens/elbow_quat", 1, &XsensToKinovaConverter::cb_elbow, this);
        sub_wrist_  = nh_.subscribe("/xsens/wrist_quat", 1, &XsensToKinovaConverter::cb_wrist, this);
        sub_hand_   = nh_.subscribe("/xsens/hand_quat", 1, &XsensToKinovaConverter::cb_hand, this);

        pub_ = nh_.advertise<xsens_mtw_driver::xsens2kinova>("/xsens2kinova", 1);
        
        ROS_INFO("Xsens Converter Ready (100Hz Fixed).");
        ROS_INFO("Mode: Extrinsic XYZ, No Wrap/Lock Protection.");
    }

    // 主處理函式，由 Main Loop 呼叫
    void process_and_publish() {
        // --- 1. 位置計算 ---
        Eigen::Vector3d shoulder = Eigen::Vector3d(-body_size_(0), -body_size_(1), 0);
        // 使用當前最新的矩陣變數進行運算
        Eigen::Vector3d upperarm = mat_thorax_.transpose() * mat_elbow_ * Eigen::Vector3d(body_size_(2), 0, 0);
        Eigen::Vector3d forearm  = mat_thorax_.transpose() * mat_wrist_ * Eigen::Vector3d(body_size_(3), 0, 0);
        Eigen::Vector3d hand_pos_vec = mat_thorax_.transpose() * mat_hand_ * Eigen::Vector3d(body_size_(4), 0, 0);

        Eigen::Vector3d position_thorax = shoulder + upperarm + forearm + hand_pos_vec;
        Eigen::Vector3d position_kinova = thorax_to_kinova_base_ * position_thorax;

        // --- 2. 姿態計算 (Extrinsic XYZ) ---
        Eigen::Matrix3d A = thorax_to_kinova_base_ * (mat_thorax_.transpose() * mat_hand_);
        Eigen::Vector3d attitude_euler_deg = rotm2euler_deg(A); 

        // --- 3. 速度與濾波 ---
        Eigen::Vector3d velocity_pos = Eigen::Vector3d::Zero();
        Eigen::Vector3d velocity_att = Eigen::Vector3d::Zero();

        if (!initialized_) {
            prev_position_ = position_kinova;
            prev_attitude_ = attitude_euler_deg;
            initialized_ = true;
        } else {
            velocity_pos = (position_kinova - prev_position_) / dt_;
            
            // [已移除 Wrap 保護] 直接相減
            velocity_att = (attitude_euler_deg - prev_attitude_) / dt_; 
            
            prev_position_ = position_kinova;
            prev_attitude_ = attitude_euler_deg;
        }

        xsens_mtw_driver::xsens2kinova msg;
        for (int i = 0; i < 3; ++i) {
            msg.position[i] = movingAverage(pos_queues_[i], position_kinova(i));
            msg.attitude[i] = movingAverage(att_queues_[i], attitude_euler_deg(i)); 
            msg.velocity_pos[i] = movingAverage(vel_pos_queues_[i], velocity_pos(i));
            msg.velocity_att[i] = movingAverage(vel_att_queues_[i], velocity_att(i)); 
        }

        pub_.publish(msg);
    }

private:
    ros::NodeHandle nh_;
    // 獨立的 Subscribers
    ros::Subscriber sub_thorax_, sub_elbow_, sub_wrist_, sub_hand_;
    ros::Publisher pub_;
    
    // 儲存最新的旋轉矩陣
    Eigen::Matrix3d mat_thorax_, mat_elbow_, mat_wrist_, mat_hand_;

    Eigen::VectorXd body_size_;
    Eigen::Matrix3d thorax_to_kinova_base_;
    std::deque<double> pos_queues_[3], att_queues_[3], vel_pos_queues_[3], vel_att_queues_[3];
    int window_size_;
    double dt_;
    Eigen::Vector3d prev_position_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d prev_attitude_ = Eigen::Vector3d::Zero(); 
    bool initialized_;

    Eigen::Matrix3d quatToMatrix(const geometry_msgs::Quaternion& q) {
        Eigen::Quaterniond e_q(q.w, q.x, q.y, q.z);
        return e_q.normalized().toRotationMatrix();
    }

    Eigen::Vector3d rotm2euler_deg(const Eigen::Matrix3d& R) {
    // 1. 使用 Eigen 內建函式解算
    // eulerAngles(2, 1, 0) 代表 Intrinsic Z-Y-X 順序 (即 Extrinsic X-Y-Z)
    // 回傳的向量順序是: [0]=Z(Yaw), [1]=Y(Pitch), [2]=X(Roll)
    Eigen::Vector3d ea = R.eulerAngles(2, 1, 0); 

    // 2. 重新排列順序並轉為角度
    // 因為您的程式碼下游預期的是 [Roll(X), Pitch(Y), Yaw(Z)]
    // 所以要把 ea[2] 放到第一個，ea[0] 放到最後一個
    return Eigen::Vector3d(ea[2], ea[1], ea[0]) * (180.0 / M_PI);
}   

    double movingAverage(std::deque<double>& q, double val) {
        q.push_back(val);
        if (q.size() > window_size_) q.pop_front();
        double sum = 0.0;
        for (double v : q) sum += v;
        return sum / q.size();
    }

    // 獨立 Callbacks，只負責更新數據
    void cb_thorax(const sensor_msgs::ImuConstPtr& msg) { mat_thorax_ = quatToMatrix(msg->orientation); }
    void cb_elbow(const sensor_msgs::ImuConstPtr& msg)  { mat_elbow_  = quatToMatrix(msg->orientation); }
    void cb_wrist(const sensor_msgs::ImuConstPtr& msg)  { mat_wrist_  = quatToMatrix(msg->orientation); }
    void cb_hand(const sensor_msgs::ImuConstPtr& msg)   { mat_hand_   = quatToMatrix(msg->orientation); }
};

int main(int argc, char **argv) {
    ros::init(argc, argv, "xsens_to_kinova_converter_100hz");
    XsensToKinovaConverter converter;
    
    // 設定 100Hz 迴圈
    ros::Rate loop_rate(100);

    while (ros::ok())
    {
        // 1. 處理所有待處理的 Callbacks (更新矩陣)
        ros::spinOnce(); 
        
        // 2. 執行轉換演算法並發布 (不管數據有沒有變，時間到就發)
        converter.process_and_publish();

        // 3. 等待直到滿 10ms
        loop_rate.sleep();
    }
    
    return 0;
}