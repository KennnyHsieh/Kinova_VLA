/**
 * Xsens to Kinova Converter Node (Robust Final Version)
 * 功能: 
 * 1. 接收 Xsens IMU 四元數
 * 2. 轉換為 Kinova Base 座標系 (含 Thorax 變換矩陣)
 * 3. 使用 atan2 手寫公式避免姿態跳變
 * 4. 計算角速度時處理 Wrap-around 防止速度暴衝
 */

#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h> 
#include <message_filters/synchronizer.h>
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
    typedef message_filters::sync_policies::ApproximateTime<
        sensor_msgs::Imu, sensor_msgs::Imu, sensor_msgs::Imu, sensor_msgs::Imu
    > MySyncPolicy;

    XsensToKinovaConverter() : nh_("~"), window_size_(5), dt_(0.01), initialized_(false) {
        // [身體參數] (單位: m)
        body_size_.resize(5);
        body_size_ << 0.10, 0.20, 0.23, 0.27, 0.06; 

        // [座標轉換] Thorax -> Kinova Base
        thorax_to_kinova_base_ << 0, 0, 1,
                                  0, 1, 0,
                                 -1, 0, 0;

        // 初始化濾波佇列
        for (int i = 0; i < 3; ++i) {
            pos_queues_[i] = std::deque<double>();
            att_queues_[i] = std::deque<double>();
            vel_pos_queues_[i] = std::deque<double>();
            vel_att_queues_[i] = std::deque<double>();
        }

        sub_thorax_.subscribe(nh_, "/xsens/thorax_quat", 1);
        sub_elbow_.subscribe(nh_, "/xsens/elbow_quat", 1);
        sub_wrist_.subscribe(nh_, "/xsens/wrist_quat", 1);
        sub_hand_.subscribe(nh_, "/xsens/hand_quat", 1);

        sync_.reset(new message_filters::Synchronizer<MySyncPolicy>(
            MySyncPolicy(10), sub_thorax_, sub_elbow_, sub_wrist_, sub_hand_
        ));
        sync_->registerCallback(boost::bind(&XsensToKinovaConverter::callback, this, _1, _2, _3, _4));

        pub_ = nh_.advertise<xsens_mtw_driver::xsens2kinova>("/xsens2kinova", 1);
        ROS_INFO("Xsens Converter Ready (Robust atan2 + Velocity Wrap).");
    }

private:
    ros::NodeHandle nh_;
    message_filters::Subscriber<sensor_msgs::Imu> sub_thorax_, sub_elbow_, sub_wrist_, sub_hand_;
    std::shared_ptr<message_filters::Synchronizer<MySyncPolicy>> sync_;
    ros::Publisher pub_;
    
    Eigen::VectorXd body_size_;
    Eigen::Matrix3d thorax_to_kinova_base_;
    std::deque<double> pos_queues_[3], att_queues_[3], vel_pos_queues_[3], vel_att_queues_[3];
    
    int window_size_;
    double dt_;
    Eigen::Vector3d prev_position_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d prev_attitude_ = Eigen::Vector3d::Zero(); 
    bool initialized_;

    // Helper: Quaternion to Matrix
    Eigen::Matrix3d quatToMatrix(const geometry_msgs::Quaternion& q) {
        Eigen::Quaterniond e_q(q.w, q.x, q.y, q.z);
        return e_q.normalized().toRotationMatrix();
    }

    // Helper: Wrap angle for Velocity Calculation
    double wrap_angle_diff(double diff) {
        while (diff > 180.0) diff -= 360.0;
        while (diff < -180.0) diff += 360.0;
        return diff;
    }

    // Helper: Moving Average
    double movingAverage(std::deque<double>& queue, double value) {
        queue.push_back(value);
        if (queue.size() > window_size_) {
            queue.pop_front();
        }
        double sum = 0.0;
        for (double v : queue) sum += v;
        return sum / queue.size();
    }

    // [核心修正] 旋轉矩陣 -> 尤拉角 (XYZ Degrees, Tait-Bryan)
    // 使用 atan2 確保解的唯一性與穩定性
    Eigen::Vector3d rotm2euler_deg(const Eigen::Matrix3d& R) {
        Eigen::Vector3d euler_rad;
        
        // 1. 計算 Pitch (Y)
        // 使用 R(0,2) 來反推 Y 軸角度，限制在 [-90, 90]
        float sy = R(0, 2);
        bool singular = (std::abs(sy) > 0.99999); 

        if (!singular) {
            // 一般情況
            // Roll (X): atan2(-R12, R22)
            euler_rad(0) = std::atan2(-R(1, 2), R(2, 2)); 
            // Pitch (Y): atan2(R02, sqrt(R00^2 + R01^2))
            euler_rad(1) = std::atan2(sy, std::sqrt(R(0, 0)*R(0, 0) + R(0, 1)*R(0, 1))); 
            // Yaw (Z): atan2(-R01, R00)
            euler_rad(2) = std::atan2(-R(0, 1), R(0, 0)); 
        }
        else {
            // 奇異點 (Gimbal Lock) - 強制 Z=0，將旋轉歸給 X
            euler_rad(2) = 0.0;
            if (sy > 0) { 
                euler_rad(1) = M_PI / 2.0;
                euler_rad(0) = std::atan2(R(1, 0), R(1, 1));
            } else { 
                euler_rad(1) = -M_PI / 2.0;
                euler_rad(0) = std::atan2(-R(1, 0), R(1, 1));
            }
        }
        return euler_rad * (180.0 / M_PI); // 轉為 Degrees
    }

    void callback(const sensor_msgs::ImuConstPtr& thorax_msg, 
                  const sensor_msgs::ImuConstPtr& elbow_msg, 
                  const sensor_msgs::ImuConstPtr& wrist_msg, 
                  const sensor_msgs::ImuConstPtr& hand_msg) {
        
        Eigen::Matrix3d mat_thorax = quatToMatrix(thorax_msg->orientation);
        Eigen::Matrix3d mat_elbow = quatToMatrix(elbow_msg->orientation);
        Eigen::Matrix3d mat_wrist = quatToMatrix(wrist_msg->orientation);
        Eigen::Matrix3d mat_hand = quatToMatrix(hand_msg->orientation);

        // --- 1. 位置計算 ---
        Eigen::Vector3d shoulder = Eigen::Vector3d(-body_size_(0), -body_size_(1), 0);
        Eigen::Vector3d upperarm = mat_thorax.transpose() * mat_elbow * Eigen::Vector3d(body_size_(2), 0, 0);
        Eigen::Vector3d forearm  = mat_thorax.transpose() * mat_wrist * Eigen::Vector3d(body_size_(3), 0, 0);
        Eigen::Vector3d hand_pos_vec = mat_thorax.transpose() * mat_hand * Eigen::Vector3d(body_size_(4), 0, 0);

        Eigen::Vector3d position_thorax = shoulder + upperarm + forearm + hand_pos_vec;
        
        // 應用座標變換矩陣 (Thorax -> Kinova Base)
        Eigen::Vector3d position_kinova = thorax_to_kinova_base_ * position_thorax;

        // --- 2. 姿態計算 ---
        Eigen::Matrix3d A = thorax_to_kinova_base_ * (mat_thorax.transpose() * mat_hand);
        
        // 使用穩健的 atan2 公式 (解決 Eigen::eulerAngles 跳變問題)
        Eigen::Vector3d attitude_euler_deg = rotm2euler_deg(A); 

        // --- 3. 速度計算 (含 Wrap-around 修正) ---
        Eigen::Vector3d velocity_pos = Eigen::Vector3d::Zero();
        Eigen::Vector3d velocity_att = Eigen::Vector3d::Zero();

        if (!initialized_) {
            prev_position_ = position_kinova;
            prev_attitude_ = attitude_euler_deg;
            initialized_ = true;
        } else {
            velocity_pos = (position_kinova - prev_position_) / dt_;
            
            // [修正] 計算角速度時處理 +/- 180 度跨越問題
            // 若不處理，從 179 變 -179 會被當作轉了 -358 度，導致速度計算極大
            double diff_x = wrap_angle_diff(attitude_euler_deg(0) - prev_attitude_(0));
            double diff_y = wrap_angle_diff(attitude_euler_deg(1) - prev_attitude_(1));
            double diff_z = wrap_angle_diff(attitude_euler_deg(2) - prev_attitude_(2));

            velocity_att(0) = diff_x / dt_;
            velocity_att(1) = diff_y / dt_;
            velocity_att(2) = diff_z / dt_;
            
            prev_position_ = position_kinova;
            prev_attitude_ = attitude_euler_deg;
        }

        // --- 4. 輸出 ---
        xsens_mtw_driver::xsens2kinova msg;
        for (int i = 0; i < 3; ++i) {
            msg.position[i] = movingAverage(pos_queues_[i], position_kinova(i));
            msg.attitude[i] = movingAverage(att_queues_[i], attitude_euler_deg(i));
            msg.velocity_pos[i] = movingAverage(vel_pos_queues_[i], velocity_pos(i));
            msg.velocity_att[i] = movingAverage(vel_att_queues_[i], velocity_att(i));
        }
        
        // --- Debug 用: 每 0.5 秒印出一次角度 ---
        ROS_INFO_THROTTLE(0.5, "Roll: %.2f | Pitch: %.2f | Yaw: %.2f", 
                  msg.attitude[0], msg.attitude[1], msg.attitude[2]);
        pub_.publish(msg);
    }
};

int main(int argc, char **argv) {
    ros::init(argc, argv, "xsens_to_kinova_converter");
    XsensToKinovaConverter converter;
    ros::spin();
    return 0;
}