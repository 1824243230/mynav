#include <car_msgs/CarCmd.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/Twist.h>
#include <std_msgs/Bool.h>
#include <nodelet/nodelet.h>
#include <ros/ros.h>
#include <Eigen/Geometry>
#include "car_mpc.hpp"
using std::vector;
using fast_planner::NonUniformBspline;
namespace car_mpc {
class Nodelet : public nodelet::Nodelet {
 private:
  std::shared_ptr<CarMpc> mpcPtr_;
  ros::Timer mpcplan_timer_;
  static constexpr double dt_sim_ = 0.01;
  ros::Subscriber bspline_sub_, replan_sub_, odom_sub_;
  ros::Subscriber mpc_pause_sub_, hold_sub_, applied_sub_;
  ros::Publisher cmd_pub_, cmd_ros_pub_;
  VectorX state_ = VectorX::Zero();
  bool init_odom_ = false;
  bool mpc_ready_ = false;
  bool mpc_pause = false;
  bool Diff_Model = false;
  HoldGate hold_;
  double last_delta_ = 0.0;
  double actual_delta_ = 0.0;
  ros::Time last_command_, actual_stamp_, odom_stamp_;
  vector<NonUniformBspline> traj_;
  double traj_duration_ = 0.0;
  ros::Time start_time_;
  double delta_max_, ddelta_max_, wheel_base_, vel_max_, acc_max_, dt_;

  void holdCallback(const std_msgs::Bool::ConstPtr& msg) {
    hold_.set(msg->data, ros::Time::now().toSec());
  }

  void appliedCallback(const car_msgs::CarCmd::ConstPtr& msg) {
    if (std::isfinite(msg->delta) && !msg->header.stamp.isZero() &&
        msg->header.stamp <= ros::Time::now() + ros::Duration(0.02) &&
        msg->header.stamp >= actual_stamp_) {
      actual_delta_ = msg->delta;
      actual_stamp_ = msg->header.stamp;
    }
  }

  void appliedTwistCallback(const geometry_msgs::Twist::ConstPtr& msg) {
    if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->angular.z)) return;
    actual_delta_ = steeringReference(msg->linear.x, msg->angular.z, wheel_base_, delta_max_);
    actual_stamp_ = ros::Time::now();
  }

  SteeringRange steeringRange(const ros::Time& now) const {
    const double age = (now - actual_stamp_).toSec();
    const bool feedback = !actual_stamp_.isZero() && age >= 0.0 && age <= 0.1;
    const double dt = feedback ? age :
        (last_command_.isZero() ? dt_sim_ : (now - last_command_).toSec());
    return reachableSteering(feedback ? actual_delta_ : last_delta_, std::min(dt, 0.1),
                             delta_max_, ddelta_max_);
  }

  void mpcplan_timer_callback(const ros::TimerEvent&) {
    // A simulator reset pauses tracking. Keep issuing braking commands if the
    // planner is holding the vehicle, even before its first trajectory.
    if (!init_odom_ || ((mpc_pause || !mpc_ready_) && !hold_.braking())) return;
    const auto now = ros::Time::now();
    const double odom_age = (now - odom_stamp_).toSec();
    if (odom_stamp_.isZero() || odom_age > 0.3 || odom_age < -0.02) {
      // Avoid integrating an acceleration repeatedly without speed feedback.
      cmd_ros_pub_.publish(geometry_msgs::Twist());
      ROS_WARN_THROTTLE(1.0, "MPC withholding acceleration without fresh odometry");
      return;
    }

    const double elapsed = (now - start_time_).toSec();
    const double t_cur = std::min(traj_duration_, elapsed + dt_ + 0.05);
    bool tracking = !mpc_pause && mpc_ready_ &&
                    hold_.canTrack(start_time_.toSec(), traj_duration_, now.toSec());
    VectorU command = VectorU::Zero();
    if (tracking) {
      const int ret = mpcPtr_->solveQP(state_, t_cur, steeringRange(now));
      if (ret == OSQP_SOLVED) {
        VectorX predicted;
        mpcPtr_->getPredictXU(0, predicted, command);
      } else {
        ROS_WARN_THROTTLE(1.0, "MPC solve failed (%d), braking", ret);
        tracking = false;
      }
    }
    if (!tracking) command(0) = brakingAcceleration(state_(3), dt_sim_, acc_max_);

    car_msgs::CarCmd msg;
    msg.header.frame_id = "world";
    msg.header.stamp = ros::Time::now();
    msg.a = std::clamp(command(0), -acc_max_, acc_max_);
    msg.delta = steeringRange(msg.header.stamp).limit(command(1));
    last_delta_ = msg.delta;
    last_command_ = msg.header.stamp;
    cmd_pub_.publish(msg);

    geometry_msgs::Twist twist;
    twist.linear.x = std::clamp(state_(3) + dt_sim_ * msg.a, -vel_max_, vel_max_);
    twist.angular.z = twist.linear.x * std::tan(msg.delta) / wheel_base_;
    cmd_ros_pub_.publish(twist);
    if (tracking) mpcPtr_->visualization(t_cur);
  }

  void odomCallbck(const nav_msgs::Odometry::ConstPtr& msg) {
    odom_stamp_ = ros::Time();
    if (msg->header.frame_id != "world" && msg->header.frame_id != "/world") return;
    const auto& pose = msg->pose.pose;
    const auto& q = pose.orientation;
    const auto& v = msg->twist.twist.linear;
    Eigen::Quaterniond orientation(q.w, q.x, q.y, q.z);
    if (!std::isfinite(orientation.squaredNorm()) || orientation.squaredNorm() < 1e-8) return;
    const Eigen::Vector3d axis = orientation.normalized().toRotationMatrix().col(0);
    const double yaw = std::atan2(axis.y(), axis.x());
    // Both TGH odometry publishers supply world-frame velocity components.
    const VectorX measured(pose.position.x, pose.position.y, yaw,
                           v.x * std::cos(yaw) + v.y * std::sin(yaw));
    if (!measured.allFinite()) return;
    state_ = measured;
    odom_stamp_ = msg->header.stamp;
    init_odom_ = true;
  }

  void bsplineCallback(const plan_manage::BsplineConstPtr &msg)
  {
    if (msg->order != 3 || msg->pos_pts.size() < 4 || msg->yaw_pts.size() < 4 ||
        msg->knots.size() != msg->pos_pts.size() + 4 ||
        !std::isfinite(msg->yaw_dt) || msg->yaw_dt <= 0 || msg->start_time < start_time_) {
      ROS_WARN_THROTTLE(1.0, "MPC ignored malformed or reordered trajectory");
      return;
    }
    // parse pos traj
    Eigen::MatrixXd pos_pts(msg->pos_pts.size(), 3);
    Eigen::VectorXd knots(msg->knots.size());
    for (int i = 0; i < msg->knots.size(); ++i) {
      knots(i) = msg->knots[i];
      if (!std::isfinite(knots(i)) || (i > 0 && knots(i) <= knots(i-1))) return;
    }
    for (int i = 0; i < msg->pos_pts.size(); ++i) {
      pos_pts(i, 0) = msg->pos_pts[i].x;
      pos_pts(i, 1) = msg->pos_pts[i].y;
      pos_pts(i, 2) = msg->pos_pts[i].z;
    }

    //这里的0.1是节点的internal，是随便给的，setKnot会将这里设置的0.1替换
    NonUniformBspline pos_traj(pos_pts, msg->order, 0.1);
    pos_traj.setKnot(knots);

    // parse yaw traj
    Eigen::MatrixXd yaw_pts(msg->yaw_pts.size(), 1);
    for (int i = 0; i < msg->yaw_pts.size(); ++i) {
      yaw_pts(i, 0) = msg->yaw_pts[i];
    }
    if (!pos_pts.allFinite() || !yaw_pts.allFinite()) return;
    NonUniformBspline yaw_traj(yaw_pts, msg->order, msg->yaw_dt);

    start_time_ = msg->start_time;
    hold_.received(start_time_.toSec());

    traj_.clear();
    traj_.push_back(pos_traj);
    traj_.push_back(traj_[0].getDerivative());
    traj_.push_back(traj_[1].getDerivative());
    traj_.push_back(yaw_traj);
    traj_.push_back(yaw_traj.getDerivative());

    traj_duration_ = traj_[0].getTimeSum();
    mpcPtr_->setBsplineTraj(traj_);
    mpc_ready_ = true;
    mpc_pause = false;
  }

  //收到replan信号之后，通过更改traj_duration_结束对当前轨迹的跟踪
  void replanCallback(std_msgs::Empty msg) 
  {
    if (!mpc_ready_ || hold_.braking()) return;
    const double time_out = 0.1;
    ros::Time time_now = ros::Time::now();
    double t_stop = (time_now - start_time_).toSec() + time_out;
    traj_duration_ = min(t_stop, traj_duration_);
    mpcPtr_->setTrajDuration(traj_duration_);
  }
  void pauseCallback(std_msgs::Empty msg) 
  {
    mpc_pause = true;
    ROS_WARN("Now mpc pause, waiting ...");
  }

 public:
  void onInit(void) {
    ros::NodeHandle nh(getPrivateNodeHandle());
    std::cout << "now init Car Mpc" << std::endl;
    mpcPtr_ = std::make_shared<CarMpc>(nh);
    nh.getParam("car_mpc/dt", dt_);
    nh.getParam("car_mpc/delta_max", delta_max_);
    nh.getParam("car_mpc/wheel_base", wheel_base_);
    nh.getParam("car_mpc/v_max", vel_max_);
    nh.getParam("car_mpc/a_max", acc_max_);
    nh.getParam("car_mpc/ddelta_max", ddelta_max_);
    nh.getParam("car_mpc/Diff_Model", Diff_Model);
    delta_max_ *= M_PI / 180.0;
    const auto hints = ros::TransportHints().tcpNoDelay();
    hold_sub_ = nh.subscribe("/planning/dynamic_hold", 10, &Nodelet::holdCallback, this, hints);
    if (Diff_Model)
      applied_sub_ = nh.subscribe("/cmd_vel", 1, &Nodelet::appliedTwistCallback, this, hints);
    else
      applied_sub_ = nh.subscribe("/car/cmd", 1, &Nodelet::appliedCallback, this, hints);

    mpcplan_timer_ = nh.createTimer(ros::Duration(dt_sim_), &Nodelet::mpcplan_timer_callback, this);

    odom_sub_ = nh.subscribe<nav_msgs::Odometry>("odometry", 1, &Nodelet::odomCallbck, this, hints);
    cmd_pub_ = nh.advertise<car_msgs::CarCmd>("cmd", 1);
    cmd_ros_pub_ = nh.advertise<geometry_msgs::Twist>("cmd_ros", 1);
    bspline_sub_ = nh.subscribe<plan_manage::Bspline>("/planning/bspline",10, 
                   &Nodelet::bsplineCallback, this, ros::TransportHints().tcpNoDelay());
    replan_sub_  = nh.subscribe<std_msgs::Empty>("/planning/replan",10, 
                   &Nodelet::replanCallback, this, ros::TransportHints().tcpNoDelay());
    mpc_pause_sub_ = nh.subscribe<std_msgs::Empty>("/car_simulator/mpc_pause",10, 
                   &Nodelet::pauseCallback, this, ros::TransportHints().tcpNoDelay()); 
    std::cout << "car mpc init success!-----" << std::endl;        
  }
};
}  // namespace car_mpc

#include <pluginlib/class_list_macros.h>
PLUGINLIB_EXPORT_CLASS(car_mpc::Nodelet, nodelet::Nodelet);
