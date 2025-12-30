/*
 * Kinova Gen3 - XSens Twist (Robust Orientation Error, Compile-Ready)
 *
 * Key fixes:
 * 1) Clamp bug fixed (was clamping zeros).
 * 2) Orientation control uses SO(3) error (AngleAxis) instead of Euler subtraction.
 * 3) Desired orientation computed via relative rotation from IMU init, applied to Kinova init.
 *
 * Units (Kortex):
 * - tool_pose_theta_* : degrees
 * - tool_twist_angular_* : degrees/s
 */

#include <iostream>
#include <cmath>
#include <string>
#include <vector>
#include <thread>
#include <chrono>
#include <algorithm>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "ros/ros.h"
#include "xsens_mtw_driver/xsens2kinova.h"
#include <geometry_msgs/Point.h>

#include <BaseClientRpc.h>
#include <BaseCyclicClientRpc.h>
#include <SessionManager.h>
#include <RouterClient.h>
#include <TransportClientTcp.h>
#include <TransportClientUdp.h>

#include <unistd.h>
#include <termios.h>
#include <fcntl.h>

#include "utilities.h"
#include "beginner_tutorials/conio.h"

namespace k_api = Kinova::Api;

#define PORT 10000
#define PORT_REAL_TIME 10001

// --------------------------- Globals ---------------------------
Eigen::VectorXd imu_pose_(6);    // [x,y,z, roll, pitch, yaw]  (deg)
Eigen::VectorXd imu_vel_(6);     // [vx,vy,vz, wx,wy,wz]       (m/s, deg/s) optional
Eigen::VectorXd current_pose_(6);
Eigen::VectorXd current_vel_(6);

bool control_running_ = true;
bool g_data_received = false;

// --------------------------- Helpers ---------------------------
static inline double deg2rad(double d) { return d * M_PI / 180.0; }
static inline double rad2deg(double r) { return r * 180.0 / M_PI; }

static inline float clamp_val(float val, float limit)
{
    if (val >  limit) return  limit;
    if (val < -limit) return -limit;
    return val;
}

// Wrap to (-180,180]
static inline float wrap180(float a_deg)
{
    while (a_deg <= -180.0f) a_deg += 360.0f;
    while (a_deg >   180.0f) a_deg -= 360.0f;
    return a_deg;
}

// Build rotation matrix consistent with Kinova pose angles:
// theta_x=roll, theta_y=pitch, theta_z=yaw and
// R = Rz(yaw)*Ry(pitch)*Rx(roll)  (this corresponds to Kinova extrinsic XYZ definition)
static Eigen::Matrix3d rpyDegToRotm(double roll_deg, double pitch_deg, double yaw_deg)
{
    const double r = deg2rad(roll_deg);
    const double p = deg2rad(pitch_deg);
    const double y = deg2rad(yaw_deg);

    Eigen::AngleAxisd Rx(r, Eigen::Vector3d::UnitX());
    Eigen::AngleAxisd Ry(p, Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd Rz(y, Eigen::Vector3d::UnitZ());

    return (Rz * Ry * Rx).toRotationMatrix();
}

// Extract [roll,pitch,yaw] (deg) from R where R = Rz(yaw)*Ry(pitch)*Rx(roll)
static Eigen::Vector3d rotmToRpyDeg(const Eigen::Matrix3d& R)
{
    Eigen::Vector3d ea = R.eulerAngles(2, 1, 0);       // [yaw, pitch, roll] (rad)
    Eigen::Vector3d rpy(rad2deg(ea[2]), rad2deg(ea[1]), rad2deg(ea[0]));
    return rpy;
}

// Move to Home
bool example_move_to_home_position(k_api::Base::BaseClient* base)
{
    std::cout << "Moving to Home Position..." << std::endl;
    auto action_type = k_api::Base::RequestedActionType();
    action_type.set_action_type(k_api::Base::REACH_JOINT_ANGLES);

    auto action_list = base->ReadAllActions(action_type);
    auto action_handle = k_api::Base::ActionHandle();
    action_handle.set_identifier(0);

    for (auto action : action_list.action_list())
    {
        if (action.name() == "Home") action_handle = action.handle();
    }

    if (action_handle.identifier() == 0)
    {
        std::cout << "Can't find Home Action" << std::endl;
        return false;
    }

    try
    {
        base->ExecuteActionFromReference(action_handle);
    }
    catch (k_api::KDetailedException& ex)
    {
        std::cout << "Kortex Error: " << ex.toString() << std::endl;
        return false;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    return true;
}

// Gripper command
void send_gripper_command(k_api::Base::BaseClient* base, float value)
{
    auto gripper_command = k_api::Base::GripperCommand();
    auto finger = gripper_command.mutable_gripper()->add_finger();
    finger->set_finger_identifier(1);
    finger->set_value(value);
    gripper_command.set_mode(k_api::Base::GRIPPER_POSITION);

    try { base->SendGripperCommand(gripper_command); }
    catch(...) {}
}

// ROS callback
void ros_callback(const xsens_mtw_driver::xsens2kinova::ConstPtr& msg)
{
    // Your scaling retained
    imu_pose_.resize(6);
    imu_vel_.resize(6);

    imu_pose_ << msg->position[0] * 3.0,
                 msg->position[1] * 3.0,
                 msg->position[2] * 1.5,
                 msg->attitude[0],   // roll  (deg)
                 msg->attitude[1] * 0.6,   // pitch (deg)
                 msg->attitude[2] * 0.6;   // yaw   (deg)

    imu_vel_ << msg->velocity_pos[0] * 3.0,
                msg->velocity_pos[1] * 3.0,
                msg->velocity_pos[2] * 1.5,
                msg->velocity_att[0],  // deg/s
                msg->velocity_att[1] * 0.6,
                msg->velocity_att[2] * 0.6;

    g_data_received = true;
}

// Read current pose/twist from BaseCyclic (units already: m, deg, m/s, deg/s)
void get_current_pose(k_api::BaseCyclic::BaseCyclicClient* base_cyclic)
{
    auto feedback = base_cyclic->RefreshFeedback();

    const float x = feedback.base().tool_pose_x();
    const float y = feedback.base().tool_pose_y();
    const float z = feedback.base().tool_pose_z();

    const float theta_x = feedback.base().tool_pose_theta_x(); // deg
    const float theta_y = feedback.base().tool_pose_theta_y(); // deg
    const float theta_z = feedback.base().tool_pose_theta_z(); // deg

    const float v_x = feedback.base().tool_twist_linear_x();   // m/s
    const float v_y = feedback.base().tool_twist_linear_y();   // m/s
    const float v_z = feedback.base().tool_twist_linear_z();   // m/s

    const float w_x = feedback.base().tool_twist_angular_x();  // deg/s
    const float w_y = feedback.base().tool_twist_angular_y();  // deg/s
    const float w_z = feedback.base().tool_twist_angular_z();  // deg/s

    current_pose_.resize(6);
    current_vel_.resize(6);

    current_pose_ << x, y, z, theta_x, theta_y, theta_z;
    current_vel_  << v_x, v_y, v_z, w_x, w_y, w_z;
}

// --------------------------- Main control loop ---------------------------
bool xsens_pd_control(k_api::Base::BaseClient* base,
                      k_api::BaseCyclic::BaseCyclicClient* base_cyclic)
{
    ros::NodeHandle nh;
    ros::Publisher pub_target  = nh.advertise<geometry_msgs::Point>("/debug/target_pos", 1);
    ros::Publisher pub_current = nh.advertise<geometry_msgs::Point>("/debug/current_pos", 1);

    // Gains
    float Kp_pos = 5.0f;
    float Kd_pos = 0.0f;   // set >0 if you want damping using measured tool twist
    float Kp_att = 5.0f;
    float Kd_att = 0.0f;

    // Limits (Kortex twist limits are m/s and deg/s)
    float MAX_LIN_VEL = 0.4f;
    float MAX_ANG_VEL = 30.0f;

    // Optional axis enable (set false to freeze axes)
    bool en_lin[3] = {true, true, true};
    bool en_ang[3] = {true, true, true};

    std::cout << "Waiting for Xsens data..." << std::endl;
    while (ros::ok() && !g_data_received)
    {
        ros::spinOnce();
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    std::cout << "Calibrating... Keep steady for 1 second." << std::endl;
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    ros::spinOnce();
    get_current_pose(base_cyclic);

    // --- Initialization snapshots ---
    const Eigen::Vector3d imu_init_pos = imu_pose_.head<3>();
    const Eigen::Vector3d kin_init_pos = current_pose_.head<3>();

    const Eigen::Matrix3d R_imu_init   = rpyDegToRotm(imu_pose_(3), imu_pose_(4), imu_pose_(5));
    const Eigen::Matrix3d R_kin_init   = rpyDegToRotm(current_pose_(3), current_pose_(4), current_pose_(5));

    std::cout << "Control Start." << std::endl;

    float gripper_pos = 0.0f;
    float last_gripper_pos = -1.0f;

    while (ros::ok() && control_running_)
    {
        // Keyboard
        if (_kbhit())
        {
            char c = _getch();
            if (c == 'q') control_running_ = false;
            else if (c == 't') gripper_pos = 1.0f; // close
            else if (c == 'g') gripper_pos = 0.0f; // open
        }

        if (std::abs(gripper_pos - last_gripper_pos) > 0.01f)
        {
            send_gripper_command(base, gripper_pos);
            last_gripper_pos = gripper_pos;
        }

        // Update data
        ros::spinOnce();
        get_current_pose(base_cyclic);

        // -------- Desired position (same as your additive mapping) --------
        const Eigen::Vector3d imu_cur_pos = imu_pose_.head<3>();
        const Eigen::Vector3d p_des = (imu_cur_pos - imu_init_pos) + kin_init_pos;
        const Eigen::Vector3d p_cur = current_pose_.head<3>();
        const Eigen::Vector3d v_cur = current_vel_.head<3>();

        // -------- Desired orientation (SO(3) relative mapping) --------
        const Eigen::Matrix3d R_imu_cur = rpyDegToRotm(imu_pose_(3), imu_pose_(4), imu_pose_(5));
        const Eigen::Matrix3d R_delta   = R_imu_init.transpose() * R_imu_cur;
        const Eigen::Matrix3d R_des     = R_kin_init * R_delta;

        const Eigen::Matrix3d R_cur = rpyDegToRotm(current_pose_(3), current_pose_(4), current_pose_(5));

        // Orientation error in BASE frame: R_err = R_des * R_cur^T
        Eigen::Matrix3d R_err = R_des * R_cur.transpose();
        Eigen::AngleAxisd aa(R_err);

        double ang = aa.angle();                 // rad in [0,pi]
        if (ang > M_PI) ang -= 2.0 * M_PI;       // shortest (defensive)

        Eigen::Vector3d axis = aa.axis();
        if (!axis.allFinite() || !std::isfinite(ang))
        {
            axis = Eigen::Vector3d::Zero();
            ang = 0.0;
        }

        // Rotation vector (deg) in base frame
        Eigen::Vector3d e_rot_deg = axis * rad2deg(ang);

        // For debug printing: desired euler (roll,pitch,yaw)
        Eigen::Vector3d des_rpy = rotmToRpyDeg(R_des);
        des_rpy(0) = wrap180((float)des_rpy(0));
        des_rpy(1) = wrap180((float)des_rpy(1));
        des_rpy(2) = wrap180((float)des_rpy(2));

        // -------- PD twist command --------
        Eigen::Vector3d e_pos = p_des - p_cur;

        Eigen::Vector3d v_cmd = (Kp_pos * e_pos) - (Kd_pos * v_cur);
        Eigen::Vector3d w_cur = current_vel_.tail<3>();          // deg/s
        Eigen::Vector3d w_cmd = (Kp_att * e_rot_deg) - (Kd_att * w_cur);

        // Axis enable
        for (int i = 0; i < 3; ++i)
        {
            if (!en_lin[i]) v_cmd(i) = 0.0;
            if (!en_ang[i]) w_cmd(i) = 0.0;
        }

        // Clamp (FIXED)
        v_cmd(0) = clamp_val((float)v_cmd(0), MAX_LIN_VEL);
        v_cmd(1) = clamp_val((float)v_cmd(1), MAX_LIN_VEL);
        v_cmd(2) = clamp_val((float)v_cmd(2), MAX_LIN_VEL);

        w_cmd(0) = clamp_val((float)w_cmd(0), MAX_ANG_VEL);
        w_cmd(1) = clamp_val((float)w_cmd(1), MAX_ANG_VEL);
        w_cmd(2) = clamp_val((float)w_cmd(2), MAX_ANG_VEL);

        // Debug topics
        geometry_msgs::Point msg_t, msg_c;
        msg_t.x = p_des(0); msg_t.y = p_des(1); msg_t.z = p_des(2);
        msg_c.x = p_cur(0); msg_c.y = p_cur(1); msg_c.z = p_cur(2);
        pub_target.publish(msg_t);
        pub_current.publish(msg_c);

        // Console
        std::cout << "[Current] pos: " << p_cur.transpose()
                  << "  rpy(deg): " << current_pose_.tail<3>().transpose() << std::endl;
        std::cout << "[Desired] pos: " << p_des.transpose()
                  << "  rpy(deg): " << des_rpy.transpose() << std::endl;
        std::cout << "[Error]   pos: " << e_pos.transpose()
                  << "  rotvec(deg): " << e_rot_deg.transpose() << std::endl;
        std::cout << "[Cmd]     v(m/s): " << v_cmd.transpose()
                  << "  w(deg/s): " << w_cmd.transpose() << std::endl;

        // Send Twist (BASE frame)
        auto command = k_api::Base::TwistCommand();
        command.set_reference_frame(k_api::Common::CARTESIAN_REFERENCE_FRAME_BASE);

        auto twist = command.mutable_twist();
        twist->set_linear_x((float)v_cmd(0));
        twist->set_linear_y((float)v_cmd(1));
        twist->set_linear_z((float)v_cmd(2));
        twist->set_angular_x((float)w_cmd(0));
        twist->set_angular_y((float)w_cmd(1));
        twist->set_angular_z((float)w_cmd(2));

        try { base->SendTwistCommand(command); }
        catch (...) {}

        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    return true;
}

// --------------------------- main ---------------------------
int main(int argc, char** argv)
{
    ros::init(argc, argv, "kinova_xsens_pd_control");
    ros::NodeHandle nh;

    imu_pose_.setZero(6);
    imu_vel_.setZero(6);
    current_pose_.setZero(6);
    current_vel_.setZero(6);

    ros::Subscriber sub = nh.subscribe("/xsens2kinova", 1, ros_callback);

    auto parsed_args = ParseExampleArguments(argc, argv);

    auto transport_tcp = new k_api::TransportClientTcp();
    auto transport_udp = new k_api::TransportClientUdp();

    transport_tcp->connect(parsed_args.ip_address, PORT);
    transport_udp->connect(parsed_args.ip_address, PORT_REAL_TIME);

    auto router_tcp = new k_api::RouterClient(transport_tcp, [](k_api::KError err){
        std::cout << "Kortex Error: " << err.toString() << std::endl;
    });
    auto router_udp = new k_api::RouterClient(transport_udp, [](k_api::KError err){
        std::cout << "Kortex Error: " << err.toString() << std::endl;
    });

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
