/*
 * Kinova Gen3 - XSens Twist (Robust + Thread-Safe + Linear FF)
 *
 * Fixes in this revision:
 * 1) Thread-safe IMU data (mutex) + fixed-size Eigen vectors (no resize race).
 * 2) IMU stale check -> send zero twist for safety.
 * 3) Linear velocity feedforward from /xsens2kinova (velocity_pos) to reduce lag.
 * 4) Throttled printing to avoid slowing 100 Hz loop.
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
#include <mutex>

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
// Fixed-size to avoid resize race
using Vec6 = Eigen::Matrix<double, 6, 1>;

static std::mutex g_imu_mtx;
static Vec6 imu_pose_ = Vec6::Zero();   // [x,y,z, roll, pitch, yaw] (m, deg)
static Vec6 imu_vel_  = Vec6::Zero();   // [vx,vy,vz, wx,wy,wz]      (m/s, deg/s)

static ros::Time g_last_imu_time(0.0);
static bool g_data_received = false;

static Vec6 current_pose_ = Vec6::Zero(); // [x,y,z, roll, pitch, yaw] (m, deg)
static Vec6 current_vel_  = Vec6::Zero(); // [vx,vy,vz, wx,wy,wz]      (m/s, deg/s)

static bool control_running_ = true;

// --------------------------- Helpers ---------------------------
static inline double deg2rad(double d) { return d * M_PI / 180.0; }
static inline double rad2deg(double r) { return r * 180.0 / M_PI; }

static inline double clamp_val(double val, double limit)
{
    if (val >  limit) return  limit;
    if (val < -limit) return -limit;
    return val;
}

// Wrap to (-180,180]
static inline double wrap180(double a_deg)
{
    while (a_deg <= -180.0) a_deg += 360.0;
    while (a_deg >   180.0) a_deg -= 360.0;
    return a_deg;
}

// Build rotation matrix consistent with Kinova pose angles:
// theta_x=roll, theta_y=pitch, theta_z=yaw and R = Rz(yaw)*Ry(pitch)*Rx(roll)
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
    Eigen::Vector3d ea = R.eulerAngles(2, 1, 0); // [yaw, pitch, roll] (rad)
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

// Send zero twist (safety stop)
static void send_zero_twist(k_api::Base::BaseClient* base)
{
    auto command = k_api::Base::TwistCommand();
    command.set_reference_frame(k_api::Common::CARTESIAN_REFERENCE_FRAME_BASE);

    auto twist = command.mutable_twist();
    twist->set_linear_x(0.0f);
    twist->set_linear_y(0.0f);
    twist->set_linear_z(0.0f);
    twist->set_angular_x(0.0f);
    twist->set_angular_y(0.0f);
    twist->set_angular_z(0.0f);

    try { base->SendTwistCommand(command); }
    catch (...) {}
}

// ROS callback: /xsens2kinova
void ros_callback(const xsens_mtw_driver::xsens2kinova::ConstPtr& msg)
{
    // Scaling retained (your previous tuning)
    // NOTE: msg.position is m, msg.attitude is deg
    Vec6 pose, vel;

    pose << msg->position[0] * 3.0,
            msg->position[1] * 3.0,
            msg->position[2] * 1.5,
            msg->attitude[0],         // roll (deg)
            msg->attitude[1] * 0.6,   // pitch
            msg->attitude[2] * 0.6;   // yaw

    vel  << msg->velocity_pos[0] * 3.0,
            msg->velocity_pos[1] * 3.0,
            msg->velocity_pos[2] * 1.5,
            msg->velocity_att[0],      // deg/s (NOT used as FF in this revision)
            msg->velocity_att[1] * 0.6,
            msg->velocity_att[2] * 0.6;

    {
        std::lock_guard<std::mutex> lk(g_imu_mtx);
        imu_pose_ = pose;
        imu_vel_  = vel;
        g_last_imu_time = ros::Time::now();
        g_data_received = true;
    }
}

// Read current pose/twist from BaseCyclic (units already: m, deg, m/s, deg/s)
void get_current_pose(k_api::BaseCyclic::BaseCyclicClient* base_cyclic)
{
    auto feedback = base_cyclic->RefreshFeedback();

    const double x = feedback.base().tool_pose_x();
    const double y = feedback.base().tool_pose_y();
    const double z = feedback.base().tool_pose_z();   

    const double theta_x = feedback.base().tool_pose_theta_x(); // deg
    const double theta_y = feedback.base().tool_pose_theta_y(); // deg
    const double theta_z = feedback.base().tool_pose_theta_z(); // deg

    const double v_x = feedback.base().tool_twist_linear_x();   // m/s
    const double v_y = feedback.base().tool_twist_linear_y();   // m/s
    const double v_z = feedback.base().tool_twist_linear_z();   // m/s

    const double w_x = feedback.base().tool_twist_angular_x();  // deg/s (base frame)
    const double w_y = feedback.base().tool_twist_angular_y();  // deg/s
    const double w_z = feedback.base().tool_twist_angular_z();  // deg/s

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
    double Kp_pos = 5.0;
    double Kd_pos = 0.0;   // add damping with tool twist if needed
    double Kp_att = 5.0;
    double Kd_att = 0.0;

    // Linear feedforward gain (use IMU velocity to reduce lag)
    double Kv_ff  = 0.3;   // v_cmd = Kv_ff*v_ff + Kp*e - Kd*v_cur

    // Limits (Kortex twist limits are m/s and deg/s)
    double MAX_LIN_VEL = 0.2;
    double MAX_ANG_VEL = 30.0;

    // IMU stale timeout (s)
    double IMU_TIMEOUT = 0.25;

    // Optional axis enable (set false to freeze axes)
    bool en_lin[3] = {true, true, true};
    bool en_ang[3] = {true, true, true};

    // Control period
    const int loop_ms = 10; // 100 Hz

    std::cout << "Waiting for /xsens2kinova ..." << std::endl;
    while (ros::ok())
    {
        ros::spinOnce();
        bool ok = false;
        {
            std::lock_guard<std::mutex> lk(g_imu_mtx);
            ok = g_data_received;
        }
        if (ok) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    std::cout << "Calibrating... Keep steady for 1 second." << std::endl;
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    ros::spinOnce();
    get_current_pose(base_cyclic);

    // Snapshot initial IMU & Kinova
    Vec6 imu_pose_init = Vec6::Zero();
    Vec6 imu_vel_init  = Vec6::Zero();
    {
        std::lock_guard<std::mutex> lk(g_imu_mtx);
        imu_pose_init = imu_pose_;
        imu_vel_init  = imu_vel_;
    }

    const Eigen::Vector3d imu_init_pos = imu_pose_init.head<3>();
    const Eigen::Vector3d kin_init_pos = current_pose_.head<3>();

    const Eigen::Matrix3d R_imu_init   = rpyDegToRotm(imu_pose_init(3), imu_pose_init(4), imu_pose_init(5));
    const Eigen::Matrix3d R_kin_init   = rpyDegToRotm(current_pose_(3), current_pose_(4), current_pose_(5));

    std::cout << "Control Start. (q=quit, t=close gripper, g=open gripper)" << std::endl;

    float gripper_pos = 0.0f;
    float last_gripper_pos = -1.0f;

    int print_div = 0;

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

        // Copy latest IMU safely + stale check
        Vec6 imu_pose_cur = Vec6::Zero();
        Vec6 imu_vel_cur  = Vec6::Zero();
        ros::Time imu_time;
        {
            std::lock_guard<std::mutex> lk(g_imu_mtx);
            imu_pose_cur = imu_pose_;
            imu_vel_cur  = imu_vel_;
            imu_time     = g_last_imu_time; 
        }

        const double imu_age = (ros::Time::now() - imu_time).toSec();
        if (imu_age > IMU_TIMEOUT)
        {
            ROS_WARN_THROTTLE(1.0, "[kinova] IMU stale (age=%.3f > %.3f). Sending zero twist.", imu_age, IMU_TIMEOUT);
            send_zero_twist(base);
            std::this_thread::sleep_for(std::chrono::milliseconds(loop_ms));
            continue;
        }

        // -------- Desired position (incremental mapping) --------
        const Eigen::Vector3d imu_pos = imu_pose_cur.head<3>();
        const Eigen::Vector3d p_des = (imu_pos - imu_init_pos) + kin_init_pos;

        const Eigen::Vector3d p_cur = current_pose_.head<3>();
        const Eigen::Vector3d v_cur = current_vel_.head<3>();

        // Desired linear velocity feedforward (already in Kinova base from your converter)
        const Eigen::Vector3d v_ff = imu_vel_cur.head<3>();

        // -------- Desired orientation (SO(3) relative mapping) --------
        const Eigen::Matrix3d R_imu_cur = rpyDegToRotm(imu_pose_cur(3), imu_pose_cur(4), imu_pose_cur(5));
        const Eigen::Matrix3d R_delta   = R_imu_init.transpose() * R_imu_cur;
        const Eigen::Matrix3d R_des     = R_kin_init * R_delta;

        const Eigen::Matrix3d R_cur = rpyDegToRotm(current_pose_(3), current_pose_(4), current_pose_(5));

        // Orientation error in BASE frame: R_err = R_des * R_cur^T
        Eigen::Matrix3d R_err = R_des * R_cur.transpose();
        Eigen::AngleAxisd aa(R_err);

        double ang = aa.angle(); // rad in [0,pi]
        if (!std::isfinite(ang)) ang = 0.0;

        Eigen::Vector3d axis = aa.axis();
        if (!axis.allFinite() || ang < 1e-12)
        {
            axis.setZero();
            ang = 0.0;
        }

        // shortest direction (defensive)
        if (ang > M_PI) ang -= 2.0 * M_PI;

        // Rotation vector (deg) in base frame
        Eigen::Vector3d e_rot_deg = axis * rad2deg(ang);

        // -------- PD + FF twist command --------
        const Eigen::Vector3d e_pos = p_des - p_cur;

        // Linear: FF + P - D
        Eigen::Vector3d v_cmd = (Kv_ff * v_ff) + (Kp_pos * e_pos) - (Kd_pos * v_cur);

        // Angular: P - D (keep your stable SO(3) PD)
        const Eigen::Vector3d w_cur = current_vel_.tail<3>(); // deg/s (base)
        Eigen::Vector3d w_cmd = (Kp_att * e_rot_deg) - (Kd_att * w_cur);

        // Axis enable
        for (int i = 0; i < 3; ++i)
        {
            if (!en_lin[i]) v_cmd(i) = 0.0;
            if (!en_ang[i]) w_cmd(i) = 0.0;
        }

        // Clamp
        v_cmd(0) = clamp_val(v_cmd(0), MAX_LIN_VEL);
        v_cmd(1) = clamp_val(v_cmd(1), MAX_LIN_VEL);
        v_cmd(2) = clamp_val(v_cmd(2), MAX_LIN_VEL);

        w_cmd(0) = clamp_val(w_cmd(0), MAX_ANG_VEL);
        w_cmd(1) = clamp_val(w_cmd(1), MAX_ANG_VEL);
        w_cmd(2) = clamp_val(w_cmd(2), MAX_ANG_VEL);

        // Debug topics
        geometry_msgs::Point msg_t, msg_c;
        msg_t.x = p_des(0); msg_t.y = p_des(1); msg_t.z = p_des(2);
        msg_c.x = p_cur(0); msg_c.y = p_cur(1); msg_c.z = p_cur(2);
        pub_target.publish(msg_t);
        pub_current.publish(msg_c);

        // Throttled console (every 0.2s at 100Hz -> every 20 loops)
        if ((print_div++ % 20) == 0)
        {
            Eigen::Vector3d des_rpy = rotmToRpyDeg(R_des);
            des_rpy(0) = wrap180(des_rpy(0));
            des_rpy(1) = wrap180(des_rpy(1));
            des_rpy(2) = wrap180(des_rpy(2));

            std::cout << "[Cur] pos: " << p_cur.transpose()
                      << " rpy(deg): " << current_pose_.tail<3>().transpose() << "\n";
            std::cout << "[Des] pos: " << p_des.transpose()
                      << " rpy(deg): " << des_rpy.transpose() << "\n";
            std::cout << "[Err] e_pos: " << e_pos.transpose()
                      << " e_rot(deg): " << e_rot_deg.transpose() << "\n";
            std::cout << "[Cmd] v(m/s): " << v_cmd.transpose()
                      << " w(deg/s): " << w_cmd.transpose()
                      << " (imu_age=" << imu_age << ")\n\n";
        }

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

        std::this_thread::sleep_for(std::chrono::milliseconds(loop_ms));
    }

    // Safety stop on exit
    send_zero_twist(base);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    send_zero_twist(base);

    return true;
}

// --------------------------- main ---------------------------
int main(int argc, char** argv)
{
    ros::init(argc, argv, "kinova_xsens_pd_control");
    ros::NodeHandle nh;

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

    // ensure stop
    try { send_zero_twist(base); } catch(...) {}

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
