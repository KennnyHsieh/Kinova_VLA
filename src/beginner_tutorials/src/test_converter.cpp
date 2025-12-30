/**
 * Xsens to Kinova Converter (Simplified & 100Hz Fixed)
 * [修改版]：已將 Wrap Angle 保護機制註解掉
 */

#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <vector>
#include <deque>
#include <cmath>
#include "xsens_mtw_driver/xsens2kinova.h" 

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// 全域變數
Eigen::Matrix3d g_mat_thorax = Eigen::Matrix3d::Identity();
Eigen::Matrix3d g_mat_elbow  = Eigen::Matrix3d::Identity();
Eigen::Matrix3d g_mat_wrist  = Eigen::Matrix3d::Identity();
Eigen::Matrix3d g_mat_hand   = Eigen::Matrix3d::Identity();

// 輔助函式：四元數轉矩陣
Eigen::Matrix3d quatToMatrix(const geometry_msgs::Quaternion& q) {
    return Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
}

// Callbacks
void cb_thorax(const sensor_msgs::ImuConstPtr& msg) { g_mat_thorax = quatToMatrix(msg->orientation); }
void cb_elbow(const sensor_msgs::ImuConstPtr& msg)  { g_mat_elbow  = quatToMatrix(msg->orientation); }
void cb_wrist(const sensor_msgs::ImuConstPtr& msg)  { g_mat_wrist  = quatToMatrix(msg->orientation); }
void cb_hand(const sensor_msgs::ImuConstPtr& msg)   { g_mat_hand   = quatToMatrix(msg->orientation); }

/* [已註解] 暫時移除 wrap_angle_diff
double wrap_angle_diff(double diff) {
    while (diff > 180.0) diff -= 360.0;
    while (diff < -180.0) diff += 360.0;
    return diff;
}
*/

// 輔助函式：矩陣轉尤拉角 (XYZ)
Eigen::Vector3d rotm2euler_deg(const Eigen::Matrix3d& R) {
    Eigen::Vector3d euler_rad;
    float sy = R(0, 2);
    bool singular = (std::abs(sy) > 0.99999); 

    if (!singular) {
        euler_rad(0) = std::atan2(-R(1, 2), R(2, 2)); 
        euler_rad(1) = std::atan2(sy, std::sqrt(R(0, 0)*R(0, 0) + R(0, 1)*R(0, 1))); 
        euler_rad(2) = std::atan2(-R(0, 1), R(0, 0)); 
    } else {
        euler_rad(2) = 0.0;
        euler_rad(1) = (sy > 0) ? M_PI/2.0 : -M_PI/2.0;
        euler_rad(0) = std::atan2(R(1, 0), R(1, 1));
    }
    return euler_rad * (180.0 / M_PI);
}

// 簡單濾波器
std::deque<double> filter_queues[6]; 
double movingAverage(int index, double value) {
    filter_queues[index].push_back(value);
    if (filter_queues[index].size() > 5) filter_queues[index].pop_front(); 
    double sum = 0.0;
    for (double v : filter_queues[index]) sum += v;
    return sum / filter_queues[index].size();
}

int main(int argc, char **argv) {
    ros::init(argc, argv, "xsens_converter_simple");
    ros::NodeHandle nh;

    ros::Subscriber sub1 = nh.subscribe("/xsens/thorax_quat", 1, cb_thorax);
    ros::Subscriber sub2 = nh.subscribe("/xsens/elbow_quat",  1, cb_elbow);
    ros::Subscriber sub3 = nh.subscribe("/xsens/wrist_quat",  1, cb_wrist);
    ros::Subscriber sub4 = nh.subscribe("/xsens/hand_quat",   1, cb_hand);

    ros::Publisher pub = nh.advertise<xsens_mtw_driver::xsens2kinova>("/xsens2kinova", 1);

    Eigen::VectorXd body_size(5);
    body_size << 0.10, 0.20, 0.23, 0.27, 0.06;
    Eigen::Matrix3d T_thorax_base;
    T_thorax_base << 0, 0, 1, 0, 1, 0, -1, 0, 0;

    Eigen::Vector3d prev_pos = Eigen::Vector3d::Zero();
    Eigen::Vector3d prev_att = Eigen::Vector3d::Zero();
    bool first_run = true;
    double dt = 0.01;

    ROS_INFO("Simple Converter Started (100Hz Fixed) - NO WRAP ANGLE PROTECTION");

    ros::Rate loop_rate(100); 

    while (ros::ok()) {
        ros::spinOnce(); 

        Eigen::Vector3d shoulder(-body_size(0), -body_size(1), 0);
        Eigen::Vector3d upperarm = g_mat_thorax.transpose() * g_mat_elbow * Eigen::Vector3d(body_size(2), 0, 0);
        Eigen::Vector3d forearm  = g_mat_thorax.transpose() * g_mat_wrist * Eigen::Vector3d(body_size(3), 0, 0);
        Eigen::Vector3d hand     = g_mat_thorax.transpose() * g_mat_hand  * Eigen::Vector3d(body_size(4), 0, 0);

        Eigen::Vector3d pos_local = shoulder + upperarm + forearm + hand;
        Eigen::Vector3d pos_kinova = T_thorax_base * pos_local; 

        Eigen::Matrix3d R_final = T_thorax_base * (g_mat_thorax.transpose() * g_mat_hand);
        Eigen::Vector3d att_kinova = rotm2euler_deg(R_final);   

        Eigen::Vector3d vel_pos = Eigen::Vector3d::Zero();
        Eigen::Vector3d vel_att = Eigen::Vector3d::Zero();

        if (first_run) {
            prev_pos = pos_kinova;
            prev_att = att_kinova;
            first_run = false;
        } else {
            vel_pos = (pos_kinova - prev_pos) / dt;
            
            // [已修改] 這裡原本有 wrap_angle_diff，現在改為直接相減
            // vel_att(0) = wrap_angle_diff(att_kinova(0) - prev_att(0)) / dt;
            vel_att(0) = (att_kinova(0) - prev_att(0)) / dt;

            // vel_att(1) = wrap_angle_diff(att_kinova(1) - prev_att(1)) / dt;
            vel_att(1) = (att_kinova(1) - prev_att(1)) / dt;

            // vel_att(2) = wrap_angle_diff(att_kinova(2) - prev_att(2)) / dt;
            vel_att(2) = (att_kinova(2) - prev_att(2)) / dt;
            
            prev_pos = pos_kinova;
            prev_att = att_kinova;
        }

        xsens_mtw_driver::xsens2kinova msg;
        for(int i=0; i<3; ++i) {
            // msg.position[i] = movingAverage(i, pos_kinova(i));
            msg.position[i] = pos_kinova(i);
            // msg.attitude[i] = movingAverage(i+3, att_kinova(i));
            msg.attitude[i] = att_kinova(i);
            msg.velocity_pos[i] = vel_pos(i); 
            msg.velocity_att[i] = vel_att(i);
        }

        pub.publish(msg);
        loop_rate.sleep();
    }

    return 0;
}