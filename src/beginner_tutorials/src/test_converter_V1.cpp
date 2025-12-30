/**
 * Xsens to Kinova Converter (Robust 100Hz Fixed, Standalone)
 *
 * Improvements vs your version:
 * 1) Quaternion-domain low-pass filtering (SLERP) for each IMU (no Euler averaging).
 * 2) Euler extraction kept as: R.eulerAngles(2,1,0) -> [yaw, pitch, roll], then reordered to [roll, pitch, yaw].
 * 3) Angular velocity computed from rotation matrices (AngleAxis), NOT Euler differencing (prevents wrap spikes).
 * 4) Basic IMU freshness check to avoid mixing very stale updates.
 *
 * Notes:
 * - "Extrinsic X-Y-Z" for (theta_x,theta_y,theta_z) corresponds to R = Rz(theta_z)*Ry(theta_y)*Rx(theta_x).
 * - Eigen: eulerAngles(2,1,0) returns angles [Z,Y,X] such that R = Rz(ea0)*Ry(ea1)*Rx(ea2).
 */

#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <deque>
#include <vector>
#include <cmath>
#include <mutex>

#include "xsens_mtw_driver/xsens2kinova.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

class XsensToKinovaConverter
{
public:
  XsensToKinovaConverter()
  : nh_("~"),
    window_size_(5),
    dt_(0.01),
    loop_hz_(100.0),
    quat_tau_(0.08),              // time constant [s] for quaternion low-pass
    freshness_timeout_(0.05),      // [s] IMU data older than this is considered stale
    initialized_(false)
  {
    // Optional params
    nh_.param("window_size", window_size_, window_size_);
    nh_.param("dt", dt_, dt_);
    nh_.param("loop_hz", loop_hz_, loop_hz_);
    nh_.param("quat_tau", quat_tau_, quat_tau_);
    nh_.param("freshness_timeout", freshness_timeout_, freshness_timeout_);

    // [Body parameters] (m)
    body_size_.resize(5);
    body_size_ << 0.10, 0.20, 0.23, 0.27, 0.06;

    // Thorax -> Kinova base transform (keep your setting; default Identity)
    // thorax_to_kinova_base_.setIdentity();
    thorax_to_kinova_base_ << 0, 0, 1,
                            0, 1, 0,
                            -1, 0, 0;

    // Queues for moving average (position + velocities only)
    for (int i = 0; i < 3; ++i)
    {
      pos_queues_[i]     = std::deque<double>(window_size_, 0.0);
      vel_pos_queues_[i] = std::deque<double>(window_size_, 0.0);
      vel_att_queues_[i] = std::deque<double>(window_size_, 0.0);
    }

    sub_thorax_ = nh_.subscribe("/xsens/thorax_quat", 1, &XsensToKinovaConverter::cb_thorax, this);
    sub_elbow_  = nh_.subscribe("/xsens/elbow_quat",  1, &XsensToKinovaConverter::cb_elbow,  this);
    sub_wrist_  = nh_.subscribe("/xsens/wrist_quat",  1, &XsensToKinovaConverter::cb_wrist,  this);
    sub_hand_   = nh_.subscribe("/xsens/hand_quat",   1, &XsensToKinovaConverter::cb_hand,   this);

    pub_ = nh_.advertise<xsens_mtw_driver::xsens2kinova>("/xsens2kinova", 1);

    ROS_INFO("Xsens Converter Ready (Robust 100Hz).");
    ROS_INFO("Euler: [theta_x,theta_y,theta_z]=[Roll,Pitch,Yaw] deg, via Eigen eulerAngles(2,1,0) reorder.");
    ROS_INFO("Filtering: Quaternion SLERP low-pass (tau=%.3f s), Freshness timeout=%.3f s.", quat_tau_, freshness_timeout_);
  }

  void process_and_publish()
  {
    // Copy filtered quaternions atomically
    ImuState thorax, elbow, wrist, hand;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      thorax = thorax_;
      elbow  = elbow_;
      wrist  = wrist_;
      hand   = hand_;
    }

    if (!(thorax.has && elbow.has && wrist.has && hand.has))
      return;

    const ros::Time now = ros::Time::now();
    if ((now - thorax.stamp).toSec() > freshness_timeout_ ||
        (now - elbow.stamp ).toSec() > freshness_timeout_ ||
        (now - wrist.stamp ).toSec() > freshness_timeout_ ||
        (now - hand.stamp  ).toSec() > freshness_timeout_)
    {
      // Skip publish if any IMU is too stale (prevents mixing old+new)
      return;
    }

    // Rotation matrices from filtered quaternions
    const Eigen::Matrix3d R_thorax = thorax.q_filt.toRotationMatrix();
    const Eigen::Matrix3d R_elbow  = elbow.q_filt.toRotationMatrix();
    const Eigen::Matrix3d R_wrist  = wrist.q_filt.toRotationMatrix();
    const Eigen::Matrix3d R_hand   = hand.q_filt.toRotationMatrix();

    // --- 1) Position (same as your original structure) ---
    const Eigen::Vector3d shoulder(-body_size_(0), -body_size_(1), 0.0);
    const Eigen::Vector3d upperarm = R_thorax.transpose() * R_elbow * Eigen::Vector3d(body_size_(2), 0, 0);
    const Eigen::Vector3d forearm  = R_thorax.transpose() * R_wrist * Eigen::Vector3d(body_size_(3), 0, 0);
    const Eigen::Vector3d hand_vec = R_thorax.transpose() * R_hand  * Eigen::Vector3d(body_size_(4), 0, 0);

    const Eigen::Vector3d position_thorax = shoulder + upperarm + forearm + hand_vec;
    const Eigen::Vector3d position_kinova = thorax_to_kinova_base_ * position_thorax;

    // --- 2) Orientation matrix in Kinova base ---
    const Eigen::Matrix3d A = thorax_to_kinova_base_ * (R_thorax.transpose() * R_hand);

    // Euler angles (deg): Eigen returns [yaw(Z), pitch(Y), roll(X)] for (2,1,0)
    const Eigen::Vector3d rpy_deg = rotm2rpy_deg(A);   // [roll, pitch, yaw] deg
    const Eigen::Vector3d rpy_wrapped_deg = wrap_rpy_deg(rpy_deg);

    // --- 3) Velocities ---
    Eigen::Vector3d velocity_pos = Eigen::Vector3d::Zero();
    Eigen::Vector3d velocity_att_deg_s = Eigen::Vector3d::Zero(); // angular velocity vector [deg/s], expressed in prev frame

    if (!initialized_)
    {
      prev_position_ = position_kinova;
      prev_A_ = A;
      initialized_ = true;
    }
    else
    {
      velocity_pos = (position_kinova - prev_position_) / dt_;
      prev_position_ = position_kinova;

      // Angular velocity from rotation increment (no Euler differencing)
      velocity_att_deg_s = angularVelocityDegFromR(prev_A_, A, dt_);
      prev_A_ = A;
    }

    // --- 4) Publish with moving average on position + velocities ---
    xsens_mtw_driver::xsens2kinova msg;
    for (int i = 0; i < 3; ++i)
    {
      msg.position[i]     = movingAverage(pos_queues_[i],     position_kinova(i));
      msg.attitude[i]     = rpy_wrapped_deg(i); // DO NOT average Euler angles
      msg.velocity_pos[i] = movingAverage(vel_pos_queues_[i], velocity_pos(i));
      msg.velocity_att[i] = movingAverage(vel_att_queues_[i], velocity_att_deg_s(i));
    }

    pub_.publish(msg);
  }

private:
  struct ImuState
  {
    Eigen::Quaterniond q_filt = Eigen::Quaterniond::Identity();
    ros::Time stamp;
    bool has = false;
  };

  ros::NodeHandle nh_;
  ros::Subscriber sub_thorax_, sub_elbow_, sub_wrist_, sub_hand_;
  ros::Publisher pub_;

  std::mutex mtx_;
  ImuState thorax_, elbow_, wrist_, hand_;

  Eigen::VectorXd body_size_;
  Eigen::Matrix3d thorax_to_kinova_base_;

  std::deque<double> pos_queues_[3], vel_pos_queues_[3], vel_att_queues_[3];
  int window_size_;
  double dt_;
  double loop_hz_;
  double quat_tau_;
  double freshness_timeout_;

  Eigen::Vector3d prev_position_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d prev_A_ = Eigen::Matrix3d::Identity();
  bool initialized_;

  // ---------- Utility ----------
  static Eigen::Quaterniond msgQuatToEigen(const geometry_msgs::Quaternion& q)
  {
    Eigen::Quaterniond e(q.w, q.x, q.y, q.z);
    if (e.norm() == 0.0) return Eigen::Quaterniond::Identity();
    return e.normalized();
  }

  // Ensure shortest path interpolation (handle q and -q equivalence)
  static Eigen::Quaterniond slerpShortest(const Eigen::Quaterniond& q_from,
                                         Eigen::Quaterniond q_to,
                                         double alpha)
  {
    alpha = std::min(1.0, std::max(0.0, alpha));
    if (q_from.dot(q_to) < 0.0) q_to.coeffs() *= -1.0; // flip sign for shortest path
    Eigen::Quaterniond q = q_from.slerp(alpha, q_to);
    return q.normalized();
  }

  double alphaFromTau(double dt, double tau) const
  {
    if (tau <= 1e-6) return 1.0;
    return dt / (tau + dt);
  }

  // Extract [roll, pitch, yaw] degrees consistent with R = Rz(yaw)*Ry(pitch)*Rx(roll)
  static Eigen::Vector3d rotm2rpy_deg(const Eigen::Matrix3d& R)
  {
    Eigen::Vector3d ea = R.eulerAngles(2, 1, 0); // [yaw(Z), pitch(Y), roll(X)] in rad
    Eigen::Vector3d rpy_rad(ea[2], ea[1], ea[0]); // [roll, pitch, yaw]
    return rpy_rad * (180.0 / M_PI);
  }

  static double wrap180(double deg)
  {
    // Wrap to (-180, 180]
    while (deg <= -180.0) deg += 360.0;
    while (deg >   180.0) deg -= 360.0;
    return deg;
  }

  static Eigen::Vector3d wrap_rpy_deg(const Eigen::Vector3d& rpy_deg)
  {
    return Eigen::Vector3d(wrap180(rpy_deg(0)), wrap180(rpy_deg(1)), wrap180(rpy_deg(2)));
  }

  // Angular velocity from rotation matrices:
  // R_prev^T * R_curr = exp([w]*dt). Returns w (deg/s) expressed in prev frame.
  static Eigen::Vector3d angularVelocityDegFromR(const Eigen::Matrix3d& R_prev,
                                                 const Eigen::Matrix3d& R_curr,
                                                 double dt)
  {
    if (dt <= 1e-9) return Eigen::Vector3d::Zero();
    Eigen::Matrix3d R_err = R_prev.transpose() * R_curr;
    Eigen::AngleAxisd aa(R_err);
    double angle = aa.angle();
    Eigen::Vector3d axis = aa.axis();

    if (!std::isfinite(angle) || !axis.allFinite())
      return Eigen::Vector3d::Zero();

    // Normalize angle to [-pi, pi] for continuity
    if (angle > M_PI) angle -= 2.0 * M_PI;

    Eigen::Vector3d omega_rad_s = axis * (angle / dt);
    return omega_rad_s * (180.0 / M_PI);
  }

  double movingAverage(std::deque<double>& q, double val)
  {
    q.push_back(val);
    if ((int)q.size() > window_size_) q.pop_front();
    double sum = 0.0;
    for (double v : q) sum += v;
    return sum / std::max<size_t>(1, q.size());
  }

  // ---------- Callbacks ----------
  void updateImu(ImuState& st, const sensor_msgs::ImuConstPtr& msg)
  {
    const Eigen::Quaterniond q_meas = msgQuatToEigen(msg->orientation);
    const double alpha = alphaFromTau(dt_, quat_tau_);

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

  void cb_thorax(const sensor_msgs::ImuConstPtr& msg)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    updateImu(thorax_, msg);
  }
  void cb_elbow(const sensor_msgs::ImuConstPtr& msg)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    updateImu(elbow_, msg);
  }
  void cb_wrist(const sensor_msgs::ImuConstPtr& msg)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    updateImu(wrist_, msg);
  }
  void cb_hand(const sensor_msgs::ImuConstPtr& msg)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    updateImu(hand_, msg);
  }
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "xsens_to_kinova_converter_robust_100hz");
  XsensToKinovaConverter converter;

  ros::NodeHandle pnh("~");
  double loop_hz = 100.0;
  pnh.param("loop_hz", loop_hz, loop_hz);

  ros::Rate rate(loop_hz);
  while (ros::ok())
  {
    ros::spinOnce();
    converter.process_and_publish();
    rate.sleep();
  }
  return 0;
}
