/**
 * Xsens (MTw) -> Kinova Converter (Robust 100 Hz, Standalone, Simple-loop format)
 *
 * This version adds/ENFORCES the full linear part (position + linear velocity),
 * while keeping the orientation logic you said works well:
 * - Quaternion SLERP low-pass per IMU
 * - Relative hand w.r.t thorax rotation (and optional incremental)
 * - Proper basis change to Kinova base: R_MB = R_c_MB * R_delta * R_c_MB^T
 * - Continuous ZYX Euler (roll,pitch,yaw) in deg
 * - Angular velocity from rotation increment (AngleAxis) (deg/s)
 * - Linear position from 4 IMUs (thorax, elbow, wrist, hand) + body segment lengths
 * - Linear velocity from position difference (m/s)
 *
 * Publishes:
 *   /xsens2kinova (xsens_mtw_driver::xsens2kinova):
 *     position[3] (m), attitude[3] (deg), velocity_pos[3] (m/s), velocity_att[3] (deg/s)
 *   /kinova_target_pose (geometry_msgs::PoseStamped):
 *     position + quaternion orientation in Kinova base
 *
 * Parameters (private "~"):
 *   loop_hz                  (double) default 100
 *   dt                       (double) default 0.01   // used for filter alpha; velocity uses measured dt by default
 *   window_size              (int)    default 5
 *   quat_tau                 (double) default 0.08
 *
 *   enable_freshness_check   (bool)   default false  // start false for bring-up
 *   freshness_timeout        (double) default 0.25
 *
 *   use_incremental_rotation (bool)   default true
 *   kinova_init_rpy_deg      (double[3]) default [0,0,0]  // [roll,pitch,yaw] deg
 *
 * Notes:
 * - Assumes IMU quaternion is IMU->Global (common in ROS pipelines).
 * - Requires ALL FOUR IMUs to compute linear position/velocity (thorax, elbow, wrist, hand).
 */

#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <geometry_msgs/PoseStamped.h>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <deque>
#include <vector>
#include <cmath>
#include <mutex>
#include <algorithm>

#include "xsens_mtw_driver/xsens2kinova.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// ------------------------ Global IMU states (filtered) ------------------------
struct ImuState
{
  Eigen::Quaterniond q_filt = Eigen::Quaterniond::Identity();
  ros::Time stamp;
  bool has = false;
};

std::mutex g_mtx;
ImuState g_thorax, g_elbow, g_wrist, g_hand;

// ------------------------ Utility helpers ------------------------
static Eigen::Quaterniond msgQuatToEigen(const geometry_msgs::Quaternion& q)
{
  // ROS: x,y,z,w ; Eigen ctor: w,x,y,z
  Eigen::Quaterniond e(q.w, q.x, q.y, q.z);
  if (e.norm() == 0.0) return Eigen::Quaterniond::Identity();
  return e.normalized();
}

static Eigen::Quaterniond slerpShortest(const Eigen::Quaterniond& q_from,
                                        Eigen::Quaterniond q_to,
                                        double alpha)
{
  alpha = std::min(1.0, std::max(0.0, alpha));
  if (q_from.dot(q_to) < 0.0) q_to.coeffs() *= -1.0; // shortest path
  return q_from.slerp(alpha, q_to).normalized();
}

static double alphaFromTau(double dt, double tau)
{
  if (tau <= 1e-6) return 1.0;
  return dt / (tau + dt);
}

static double wrapToPi(double a)
{
  while (a >  M_PI) a -= 2.0 * M_PI;
  while (a <= -M_PI) a += 2.0 * M_PI;
  return a;
}

static double unwrapNear(double a, double ref)
{
  a = wrapToPi(a);
  const double d = wrapToPi(a - ref);
  return ref + d;
}

static double rad2deg(double r) { return r * (180.0 / M_PI); }
static double deg2rad(double d) { return d * (M_PI / 180.0); }

// Build rotation matrix from [roll,pitch,yaw] deg using ZYX: R = Rz(yaw)*Ry(pitch)*Rx(roll)
static Eigen::Matrix3d rpyDegToRotmZYX(const Eigen::Vector3d& rpy_deg)
{
  const double r = deg2rad(rpy_deg(0));
  const double p = deg2rad(rpy_deg(1));
  const double y = deg2rad(rpy_deg(2));
  const Eigen::AngleAxisd Rx(r, Eigen::Vector3d::UnitX());
  const Eigen::AngleAxisd Ry(p, Eigen::Vector3d::UnitY());
  const Eigen::AngleAxisd Rz(y, Eigen::Vector3d::UnitZ());
  return (Rz * Ry * Rx).toRotationMatrix();
}

// Continuous ZYX Euler extraction (roll,pitch,yaw in deg) from R = Rz(yaw)*Ry(pitch)*Rx(roll)
static Eigen::Vector3d rotmToEulerZYX_continuous_deg(const Eigen::Matrix3d& R,
                                                     bool& have_prev,
                                                     Eigen::Vector3d& prev_deg)
{
  const double r31 = R(2, 0);
  const double eps = 1e-7;

  // Gimbal lock if |r31| ~ 1
  if (std::abs(std::abs(r31) - 1.0) < eps)
  {
    const double pitch = (r31 < 0.0) ? ( M_PI / 2.0) : (-M_PI / 2.0);

    // Choose roll = 0, solve yaw from remaining terms
    double roll = 0.0;
    double yaw  = 0.0;
    if (r31 < 0.0)  yaw = std::atan2(R(0,1), R(0,2));     // pitch=+90
    else            yaw = std::atan2(-R(0,1), -R(0,2));   // pitch=-90

    if (have_prev)
    {
      roll = unwrapNear(roll, deg2rad(prev_deg(0)));
      yaw  = unwrapNear(yaw,  deg2rad(prev_deg(2)));
    }

    Eigen::Vector3d out_deg(rad2deg(roll), rad2deg(pitch), rad2deg(yaw));
    prev_deg = out_deg;
    have_prev = true;
    return out_deg;
  }

  // Two valid solutions (A/B)
  const double pitch1 = std::asin(std::clamp(-r31, -1.0, 1.0));
  const double roll1  = std::atan2(R(2,1), R(2,2));
  const double yaw1   = std::atan2(R(1,0), R(0,0));

  const double pitch2 = M_PI - pitch1;
  const double roll2  = std::atan2(-R(2,1), -R(2,2));
  const double yaw2   = std::atan2(-R(1,0), -R(0,0));

  Eigen::Vector3d A(roll1, pitch1, yaw1);
  Eigen::Vector3d B(roll2, pitch2, yaw2);

  if (!have_prev)
  {
    Eigen::Vector3d out_deg(rad2deg(A(0)), rad2deg(A(1)), rad2deg(A(2)));
    prev_deg = out_deg;
    have_prev = true;
    return out_deg;
  }

  const Eigen::Vector3d prev_rad(deg2rad(prev_deg(0)), deg2rad(prev_deg(1)), deg2rad(prev_deg(2)));
  for (int i = 0; i < 3; ++i)
  {
    A(i) = unwrapNear(A(i), prev_rad(i));
    B(i) = unwrapNear(B(i), prev_rad(i));
  }

  const double costA = (A - prev_rad).squaredNorm();
  const double costB = (B - prev_rad).squaredNorm();
  const Eigen::Vector3d best = (costA <= costB) ? A : B;

  Eigen::Vector3d out_deg(rad2deg(best(0)), rad2deg(best(1)), rad2deg(best(2)));
  prev_deg = out_deg;
  have_prev = true;
  return out_deg;
}

// Angular velocity from rotation matrices:
// R_prev^T * R_curr = exp([w]*dt). Returns w (deg/s) expressed in prev frame.
static Eigen::Vector3d angularVelocityDegFromR(const Eigen::Matrix3d& R_prev,
                                               const Eigen::Matrix3d& R_curr,
                                               double dt)
{
  if (dt <= 1e-9) return Eigen::Vector3d::Zero();

  const Eigen::Matrix3d R_err = R_prev.transpose() * R_curr;
  Eigen::AngleAxisd aa(R_err);

  double angle = aa.angle();
  Eigen::Vector3d axis = aa.axis();

  if (!std::isfinite(angle) || !axis.allFinite())
    return Eigen::Vector3d::Zero();

  if (angle > M_PI) angle -= 2.0 * M_PI;

  const Eigen::Vector3d omega_rad_s = axis * (angle / dt);
  return omega_rad_s * (180.0 / M_PI);
}

static double movingAverage(std::deque<double>& q, double val, int window_size)
{
  q.push_back(val);
  if ((int)q.size() > window_size) q.pop_front();
  double sum = 0.0;
  for (double v : q) sum += v;
  return sum / std::max<size_t>(1, q.size());
}

// ------------------------ Callback alpha (shared) ------------------------
static double& cbAlpha()
{
  static double alpha = 1.0;
  return alpha;
}

static void updateImu(ImuState& st, const sensor_msgs::ImuConstPtr& msg, double alpha)
{
  const Eigen::Quaterniond q_meas = msgQuatToEigen(msg->orientation);

  if (!st.has)
  {
    st.q_filt = q_meas;
    st.has = true;
  }
  else
  {
    st.q_filt = slerpShortest(st.q_filt, q_meas, alpha);
  }

  st.stamp = msg->header.stamp.isZero() ? ros::Time::now() : msg->header.stamp;
}

static void cb_thorax(const sensor_msgs::ImuConstPtr& msg)
{
  std::lock_guard<std::mutex> lk(g_mtx);
  updateImu(g_thorax, msg, cbAlpha());
}
static void cb_elbow(const sensor_msgs::ImuConstPtr& msg)
{
  std::lock_guard<std::mutex> lk(g_mtx);
  updateImu(g_elbow, msg, cbAlpha());
}
static void cb_wrist(const sensor_msgs::ImuConstPtr& msg)
{
  std::lock_guard<std::mutex> lk(g_mtx);
  updateImu(g_wrist, msg, cbAlpha());
}
static void cb_hand(const sensor_msgs::ImuConstPtr& msg)
{
  std::lock_guard<std::mutex> lk(g_mtx);
  updateImu(g_hand, msg, cbAlpha());
}

// ------------------------ main ------------------------
int main(int argc, char** argv)
{
  ros::init(argc, argv, "xsens_to_kinova_converter_simpleloop_full_linear");
  ros::NodeHandle nh("~");

  // Params
  double loop_hz = 100.0;
  double dt_nominal = 0.01;  // used for filter alpha; velocity uses measured dt
  int window_size = 5;
  double quat_tau = 0.08;

  bool enable_freshness_check = false;
  double freshness_timeout = 0.25;

  bool use_incremental_rotation = true;
  std::vector<double> kinova_init_rpy_deg_v(3, 0.0);

  nh.param("loop_hz", loop_hz, loop_hz);
  nh.param("dt", dt_nominal, dt_nominal);
  nh.param("window_size", window_size, window_size);
  nh.param("quat_tau", quat_tau, quat_tau);

  nh.param("enable_freshness_check", enable_freshness_check, enable_freshness_check);
  nh.param("freshness_timeout", freshness_timeout, freshness_timeout);

  nh.param("use_incremental_rotation", use_incremental_rotation, use_incremental_rotation);
  nh.param("kinova_init_rpy_deg", kinova_init_rpy_deg_v, kinova_init_rpy_deg_v);

  if (dt_nominal <= 1e-9) dt_nominal = 1.0 / std::max(1.0, loop_hz);

  const Eigen::Vector3d kinova_init_rpy_deg(kinova_init_rpy_deg_v[0], kinova_init_rpy_deg_v[1], kinova_init_rpy_deg_v[2]);
  const Eigen::Matrix3d R_MB_init = rpyDegToRotmZYX(kinova_init_rpy_deg);

  // Body link lengths (m)
  Eigen::VectorXd body_size(5);
  body_size << 0.10, 0.20, 0.23, 0.27, 0.06;

  // Chest(thorax) -> Kinova base mapping
  Eigen::Matrix3d R_c_MB;
  R_c_MB <<
    0, 0, 1,
    0, 1, 0,
   -1, 0, 0;

  // Subscribers
  ros::Subscriber sub_th = nh.subscribe("/xsens/thorax_quat", 1, cb_thorax);
  ros::Subscriber sub_el = nh.subscribe("/xsens/elbow_quat",  1, cb_elbow);
  ros::Subscriber sub_wr = nh.subscribe("/xsens/wrist_quat",  1, cb_wrist);
  ros::Subscriber sub_ha = nh.subscribe("/xsens/hand_quat",   1, cb_hand);

  // Publishers
  ros::Publisher pub = nh.advertise<xsens_mtw_driver::xsens2kinova>("/xsens2kinova", 1);
  ros::Publisher pub_pose = nh.advertise<geometry_msgs::PoseStamped>("/kinova_target_pose", 1);

  // Moving average queues
  std::deque<double> pos_q[3], vel_pos_q[3], vel_att_q[3];

  // State: incremental rotation & Euler continuity
  bool have_rel0 = false;
  Eigen::Matrix3d R_CH0 = Eigen::Matrix3d::Identity();

  bool have_prev_euler = false;
  Eigen::Vector3d prev_euler_deg = Eigen::Vector3d::Zero();

  // State: velocities
  bool initialized = false;
  Eigen::Vector3d prev_pos = Eigen::Vector3d::Zero();
  Eigen::Matrix3d prev_R_des = Eigen::Matrix3d::Identity();
  ros::Time prev_time;

  ROS_INFO("Xsens->Kinova started.");
  ROS_INFO("use_incremental_rotation=%s, freshness_check=%s (timeout=%.3f), loop_hz=%.1f",
           use_incremental_rotation ? "true" : "false",
           enable_freshness_check ? "true" : "false",
           freshness_timeout, loop_hz);

  ros::Rate rate(loop_hz);

  while (ros::ok())
  {
    // Update alpha for callbacks
    cbAlpha() = alphaFromTau(dt_nominal, quat_tau);

    ros::spinOnce();

    // Copy IMU states atomically
    ImuState thorax, elbow, wrist, hand;
    {
      std::lock_guard<std::mutex> lk(g_mtx);
      thorax = g_thorax;
      elbow  = g_elbow;
      wrist  = g_wrist;
      hand   = g_hand;
    }

    // For linear part, we require all 4 IMUs
    if (!(thorax.has && elbow.has && wrist.has && hand.has))
    {
      ROS_WARN_THROTTLE(1.0, "[xsens2kinova] waiting IMUs: thorax=%d elbow=%d wrist=%d hand=%d",
                        (int)thorax.has, (int)elbow.has, (int)wrist.has, (int)hand.has);
      rate.sleep();
      continue;
    }

    const ros::Time now = ros::Time::now();

    // Optional freshness check
    if (enable_freshness_check)
    {
      const double age_th = (now - thorax.stamp).toSec();
      const double age_el = (now - elbow.stamp ).toSec();
      const double age_wr = (now - wrist.stamp ).toSec();
      const double age_ha = (now - hand.stamp  ).toSec();

      if (age_th > freshness_timeout || age_el > freshness_timeout ||
          age_wr > freshness_timeout || age_ha > freshness_timeout)
      {
        ROS_WARN_THROTTLE(1.0, "[xsens2kinova] STALE: th=%.3f el=%.3f wr=%.3f ha=%.3f (timeout=%.3f)",
                          age_th, age_el, age_wr, age_ha, freshness_timeout);
        rate.sleep();
        continue;
      }
    }

    // Effective dt for velocity (measured)
    double dt_eff = dt_nominal;
    if (!initialized)
    {
      prev_time = now;
    }
    else
    {
      const double dt_meas = (now - prev_time).toSec();
      // guard against large jumps / zeros
      if (dt_meas > 1e-4 && dt_meas < 0.2) dt_eff = dt_meas;
      prev_time = now;
    }

    // Rotation matrices from filtered quaternions
    const Eigen::Matrix3d R_th = thorax.q_filt.toRotationMatrix();
    const Eigen::Matrix3d R_el = elbow.q_filt.toRotationMatrix();
    const Eigen::Matrix3d R_wr = wrist.q_filt.toRotationMatrix();
    const Eigen::Matrix3d R_ha = hand.q_filt.toRotationMatrix();

    // ---------------- Linear position (4 IMUs) ----------------
    const Eigen::Vector3d shoulder(-body_size(0), -body_size(1), 0.0);
    const Eigen::Vector3d upperarm = R_th.transpose() * R_el * Eigen::Vector3d(body_size(2), 0, 0);
    const Eigen::Vector3d forearm  = R_th.transpose() * R_wr * Eigen::Vector3d(body_size(3), 0, 0);
    const Eigen::Vector3d hand_vec = R_th.transpose() * R_ha * Eigen::Vector3d(body_size(4), 0, 0);

    const Eigen::Vector3d pos_chest = shoulder + upperarm + forearm + hand_vec;
    const Eigen::Vector3d pos_kinova = R_c_MB * pos_chest;

    // ---------------- Orientation (same as your current “good” behavior) ----------------
    const Eigen::Matrix3d R_CH = R_th.transpose() * R_ha; // hand w.r.t thorax (in thorax frame)

    Eigen::Matrix3d R_use = R_CH;
    if (use_incremental_rotation)
    {
      if (!have_rel0)
      {
        R_CH0 = R_CH;
        have_rel0 = true;
      }
      R_use = R_CH * R_CH0.transpose(); // delta in thorax frame
    }

    const Eigen::Matrix3d R_delta_MB = R_c_MB * R_use * R_c_MB.transpose(); // proper basis change
    const Eigen::Matrix3d R_des = R_MB_init * R_delta_MB;

    const Eigen::Vector3d rpy_deg = rotmToEulerZYX_continuous_deg(R_des, have_prev_euler, prev_euler_deg);

    // ---------------- Velocities ----------------
    Eigen::Vector3d vel_pos = Eigen::Vector3d::Zero();
    Eigen::Vector3d vel_att_deg_s = Eigen::Vector3d::Zero();

    if (!initialized)
    {
      prev_pos = pos_kinova;
      prev_R_des = R_des;
      initialized = true;
      // prev_time was set above
    }
    else
    {
      vel_pos = (pos_kinova - prev_pos) / dt_eff;
      vel_att_deg_s = angularVelocityDegFromR(prev_R_des, R_des, dt_eff);

      prev_pos = pos_kinova;
      prev_R_des = R_des;
    }

    // ---------------- Publish xsens2kinova ----------------
    xsens_mtw_driver::xsens2kinova msg;
    for (int i = 0; i < 3; ++i)
    {
      msg.position[i]     = movingAverage(pos_q[i],     pos_kinova(i), window_size);
      msg.attitude[i]     = rpy_deg(i); // DO NOT average Euler angles
      msg.velocity_pos[i] = movingAverage(vel_pos_q[i], vel_pos(i), window_size);
      msg.velocity_att[i] = movingAverage(vel_att_q[i], vel_att_deg_s(i), window_size);
    }
    pub.publish(msg);

    // ---------------- Publish PoseStamped (quaternion) ----------------
    geometry_msgs::PoseStamped ps;
    ps.header.stamp = now;
    ps.header.frame_id = "kinova_base";
    ps.pose.position.x = pos_kinova.x();
    ps.pose.position.y = pos_kinova.y();
    ps.pose.position.z = pos_kinova.z();

    Eigen::Quaterniond q_des(R_des);
    q_des.normalize();
    ps.pose.orientation.w = q_des.w();
    ps.pose.orientation.x = q_des.x();
    ps.pose.orientation.y = q_des.y();
    ps.pose.orientation.z = q_des.z();

    pub_pose.publish(ps);

    rate.sleep();
  }

  return 0;
}
