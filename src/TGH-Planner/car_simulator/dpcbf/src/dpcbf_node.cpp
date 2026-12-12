#include <dpcbf/core.hpp>
#include <dpcbf/FilterStatus.h>

#include <car_msgs/CarCmd.h>
#include <dpcbf/ObstacleArray.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <visualization_msgs/MarkerArray.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace dpcbf {
namespace {
bool worldFrame(const std_msgs::Header& h) {
  return h.frame_id == "world" || h.frame_id == "/world";
}

bool fresh(const ros::Time& stamp, const ros::Time& now, double timeout) {
  const double age = (now - stamp).toSec();
  return !stamp.isZero() && age >= -0.02 && age <= timeout;
}

double bounded(double value, double limit) {
  return std::clamp(value, -limit, limit);
}
}  // namespace

class FilterNode {
 public:
  FilterNode() {
    ros::NodeHandle nh("~");
    limits_.bicycle = nh.param("bicycle", true);
    auto positive = [&](const char* name, double value) {
      const double v = nh.param(name, value);
      if (!std::isfinite(v) || v <= 0) throw std::invalid_argument(name);
      return v;
    };
    p_.robot_radius = positive("robot_radius", p_.robot_radius);
    p_.safety_scale = positive("safety_scale", p_.safety_scale);
    p_.k_lambda = positive("k_lambda", p_.k_lambda);
    p_.k_mu = positive("k_mu", p_.k_mu);
    p_.alpha = positive("alpha", p_.alpha);
    p_.yaw_rate_weight = positive("yaw_rate_weight", p_.yaw_rate_weight);
    p_.eps_d = positive("eps_d", p_.eps_d);
    p_.eps_v = positive("eps_v", p_.eps_v);
    timeout_ = positive("timeout", 0.3);
    dt_ = positive("control_period", 0.01);
    limits_.max_vel = positive("max_vel", 1.9);
    limits_.max_acc = positive("max_acc", 1.5);
    limits_.wheel_base = positive("wheel_base", 0.5);
    limits_.max_steering = positive("max_steering_deg", 45.0) * M_PI / 180.0;
    limits_.max_yaw_rate = positive("max_yaw_rate", 1.05);
    limits_.max_steering_rate = positive("max_steering_rate", limits_.max_steering_rate);
    budget_ = nh.param("correction_budget", 1.0);
    if (!std::isfinite(budget_) || budget_ < 0.0)
      throw std::invalid_argument("correction_budget");
    if (p_.safety_scale <= 1.0 || limits_.max_steering >= M_PI / 2)
      throw std::invalid_argument("require safety_scale > 1 and max_steering_deg < 90");

    const auto hints = ros::TransportHints().tcpNoDelay();
    odom_sub_ = nh.subscribe("/car_odom", 1, &FilterNode::odometry, this, hints);
    obs_sub_ = nh.subscribe("/dynamic/obstacles", 1, &FilterNode::obstacles, this, hints);
    markers_ = nh.advertise<visualization_msgs::MarkerArray>("/dpcbf/markers", 1);
    active_ = nh.advertise<std_msgs::Bool>("/dpcbf/active", 1);
    status_pub_ = nh.advertise<FilterStatus>("/dpcbf/status", 1);
    hold_sub_ = nh.subscribe("/planning/dynamic_hold", 1, &FilterNode::hold, this, hints);
    if (limits_.bicycle) {
      cmd_sub_ = nh.subscribe("/dpcbf/nominal_car_cmd", 1, &FilterNode::car, this, hints);
      output_ = nh.advertise<car_msgs::CarCmd>("/car/cmd", 1);
    } else {
      cmd_sub_ = nh.subscribe("/dpcbf/nominal_cmd_vel", 1, &FilterNode::twist, this, hints);
      output_ = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 1);
      watchdog_ = nh.createTimer(ros::Duration(0.02), &FilterNode::checkCommand, this);
    }
    ROS_INFO("DPCBF filtering %s using %s", output_.getTopic().c_str(), obs_sub_.getTopic().c_str());
  }

 private:
  void odometry(const nav_msgs::Odometry::ConstPtr& msg) {
    const auto& pos = msg->pose.pose.position;
    const auto& q = msg->pose.pose.orientation;
    const auto& v = msg->twist.twist.linear;
    const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
    odom_stamp_ = ros::Time();
    if (!worldFrame(msg->header) || !std::isfinite(norm) || norm < 1e-8) return;
    const double yaw = std::atan2(2 * (q.w*q.z + q.x*q.y), norm - 2 * (q.y*q.y + q.z*q.z));
    // Both TGH odometry publishers give linear velocity in world coordinates.
    state_ = {{pos.x, pos.y}, yaw, v.x * std::cos(yaw) + v.y * std::sin(yaw)};
    odom_yaw_rate_ = msg->twist.twist.angular.z;
    if (state_.position.allFinite() && std::isfinite(state_.speed) && std::isfinite(odom_yaw_rate_))
      odom_stamp_ = msg->header.stamp;
  }

  void obstacles(const ObstacleArray::ConstPtr& msg) {
    obs_stamp_ = ros::Time();
    if (!worldFrame(msg->header)) return;
    tracks_.clear();
    for (const auto& o : msg->obstacles) {
      Track track{{o.x, o.y}, {o.vx, o.vy}, o.radius};
      if (!track.position.allFinite() || !track.velocity.allFinite() ||
          !std::isfinite(o.radius) || o.radius <= 0) return;
      tracks_.push_back(track);
    }
    obs_stamp_ = msg->header.stamp;
    if (markers_.getNumSubscribers() && fresh(obs_stamp_, ros::Time::now(), timeout_))
      visualize(msg->header);
  }

  size_t visible_tracks_ = 0;

  void visualize(const std_msgs::Header& header) {
    using Marker = visualization_msgs::Marker;
    visualization_msgs::MarkerArray array;
    array.markers.reserve(3 * std::max(visible_tracks_, tracks_.size()));
    for (size_t i = 0; i < tracks_.size(); ++i) {
      const auto& track = tracks_[i];
      const double speed = track.velocity.norm();
      const bool stopped = speed < 1e-4;
      Marker marker;
      marker.header = header;
      marker.id = i;  // Each layer has its own namespace and uses the snapshot index.
      marker.ns = "obstacles";
      marker.type = Marker::CYLINDER;
      marker.pose.position.x = track.position.x();
      marker.pose.position.y = track.position.y();
      marker.pose.position.z = 0.4;
      marker.pose.orientation.w = 1;
      marker.scale.x = marker.scale.y = 2 * track.radius;
      marker.scale.z = 0.8;
      const auto color = [&](float r, float g, float b) {
        marker.color.r = r;
        marker.color.g = g;
        marker.color.b = b;
        marker.color.a = 1;
      };
      if (stopped) color(0.45, 0.50, 0.55);
      else if (speed < 0.65) color(0.0, 0.72, 0.82);
      else if (speed < 1.1) color(1.0, 0.52, 0.05);
      else color(0.94, 0.12, 0.16);
      marker.lifetime = ros::Duration(timeout_);
      array.markers.push_back(marker);

      marker.ns = "speed_labels";
      marker.type = Marker::TEXT_VIEW_FACING;
      marker.pose.position.z = 1.9;
      marker.scale.z = 0.37;
      color(0.06, 0.12, 0.25);
      char label[32];
      std::snprintf(label, sizeof(label), "%.2f m/s", speed);
      marker.text = label;
      array.markers.push_back(marker);

      marker.ns = "velocity";
      marker.type = Marker::ARROW;
      marker.text.clear();
      marker.action = stopped ? Marker::DELETE : Marker::ADD;
      marker.scale.x = speed;  // one second of travel
      marker.scale.y = marker.scale.z = 0.15;
      marker.pose.position.z = 0.85;
      const double angle = std::atan2(track.velocity.y(), track.velocity.x());
      marker.pose.orientation.z = std::sin(angle / 2);
      marker.pose.orientation.w = std::cos(angle / 2);
      color(1.0, 0.85, 0.0);
      array.markers.push_back(marker);
    }
    // Remove obsolete slots immediately, including on an empty snapshot.
    for (size_t i = tracks_.size(); i < visible_tracks_; ++i) {
      Marker removed;
      removed.header = header;
      removed.id = i;
      removed.action = Marker::DELETE;
      for (const char* layer : {"obstacles", "speed_labels", "velocity"}) {
        removed.ns = layer;
        array.markers.push_back(removed);
      }
    }
    visible_tracks_ = tracks_.size();
    markers_.publish(array);
  }

  void hold(const std_msgs::Bool::ConstPtr& msg) { holding_ = msg->data; }

  void status(const StepResult& result, bool active, bool braking) {
    std_msgs::Bool msg;
    msg.data = active;
    active_.publish(msg);
    FilterStatus report;
    report.header.stamp = ros::Time::now();
    report.header.frame_id = "world";
    report.active = active;
    report.feasible = result.feasible;
    report.braking = braking;
    report.reason = result.reason;
    report.cost = result.cost;
    report.margin = result.margin;
    report.budget_margin = result.budget_margin;
    report.applied_margin = result.applied_margin;
    report.min_h = result.min_h;
    report.min_clearance = result.min_clearance;
    report.steering = result.steering;
    report.acceleration = result.control.x();
    report.yaw_rate = result.control.y();
    status_pub_.publish(report);
  }

  void checkCommand(const ros::TimerEvent&) {
    if (!last_twist_.isZero() && !fresh(last_twist_, ros::Time::now(), 0.1)) {
      output_.publish(geometry_msgs::Twist());
      StepResult timeout;
      timeout.reason = "command_timeout";
      status(timeout, true, true);
      last_twist_ = ros::Time();
    }
  }

  double steeringPeriod(const ros::Time& now) const {
    // A burst of queued commands must not turn the wheels several nominal
    // steps at once. After a gap allow at most one nominal increment.
    if (last_car_.isZero() || now < last_car_) return dt_;
    return std::min(dt_, (now - last_car_).toSec());
  }

  StepResult solve(const Vec& ref, const ros::Time& now,
                   double delta = std::numeric_limits<double>::quiet_NaN()) const {
    // Align both the vehicle and the tracks at the command timestamp.
    const double lag = (now - odom_stamp_).toSec();
    const State vehicle = advanceArc(state_, state_.speed * lag, odom_yaw_rate_ * lag);
    const double age = (now - obs_stamp_).toSec();
    auto predicted = tracks_;
    for (auto& track : predicted) track.position += age * track.velocity;
    auto limits = limits_;
    if (limits.bicycle) limits.max_steering_rate *= steeringPeriod(now) / dt_;
    return preview(p_, limits, vehicle, predicted, ref, last_steering_, dt_, budget_, delta);
  }

  void car(const car_msgs::CarCmd::ConstPtr& msg) {
    const auto now = ros::Time::now();
    StepResult result;
    if (!fresh(odom_stamp_, now, timeout_)) {
      // A held acceleration with no speed feedback can reverse the vehicle.
      // The simulator brakes locally on command timeout in this mode.
      ROS_WARN_THROTTLE(1, "DPCBF: no valid world odometry, withholding CarCmd");
      result.reason = "stale_odometry";
      status(result, true, true);
      return;
    }
    const double v = state_.speed;
    if (holding_) {
      result.reason = "hold";
    } else if (!fresh(obs_stamp_, now, timeout_)) {
      result.reason = "stale_obstacles";
    } else if (!fresh(msg->header.stamp, now, timeout_)) {
      result.reason = "stale_command";
    } else if (std::isfinite(msg->a) && std::isfinite(msg->delta)) {
      const double delta = bounded(msg->delta, limits_.max_steering);
      result = solve({msg->a, v * std::tan(delta) / limits_.wheel_base}, now, delta);
    }
    if (!result.feasible) {
      if (!holding_) ROS_WARN_THROTTLE(1, "DPCBF: %s, braking", result.reason);
      // The fallback must obey the same wheel slew limit as a projected command.
      const double slew = limits_.max_steering_rate * steeringPeriod(now);
      result.steering = last_steering_ - bounded(last_steering_, slew);
      result.control = {bounded(-v / dt_, limits_.max_acc),
                        v * std::tan(result.steering) / limits_.wheel_base};
    }
    car_msgs::CarCmd out;
    out.header.stamp = now;
    out.header.frame_id = "world";
    out.a = result.control.x();
    out.delta = result.steering;
    last_car_ = now;
    last_steering_ = out.delta;
    output_.publish(out);
    status(result, !result.feasible || result.cost > 1e-12, !result.feasible || v * out.a < 0.0);
  }

  void twist(const geometry_msgs::Twist::ConstPtr& msg) {
    const auto now = ros::Time::now();
    last_twist_ = now;
    const double target = msg->linear.x;
    const double omega = msg->angular.z;
    geometry_msgs::Twist out;
    StepResult result;
    if (holding_) {
      result.reason = "hold";
    } else if (!fresh(odom_stamp_, now, timeout_)) {
      result.reason = "stale_odometry";
    } else if (!fresh(obs_stamp_, now, timeout_)) {
      result.reason = "stale_obstacles";
    } else if (std::isfinite(target) && std::isfinite(omega)) {
      const double speed = bounded(target, limits_.max_vel);
      const Vec ref((speed - state_.speed) / dt_, bounded(omega, limits_.max_yaw_rate));
      if (target != 0.0 && !tracks_.empty()) {
        result = solve(ref, now);
        if (result.feasible) {
          out.linear.x = result.next.speed;
          out.angular.z = result.control.y();
        }
      } else {
        // Preserve explicit stops, turns in place and clear-scene Twist commands.
        result.reason = target == 0.0 ? "stop" : "nominal";
        result.feasible = true;
        result.cost = 0.0;
        result.control = ref;
        if (tracks_.empty()) {
          result.margin = result.budget_margin = result.applied_margin =
              result.min_h = result.min_clearance = std::numeric_limits<double>::infinity();
        }
        out.linear.x = speed;
        out.angular.z = ref.y();
      }
    }
    if (!result.feasible && !holding_)
      ROS_WARN_THROTTLE(1, "DPCBF: %s, stopping", result.reason);
    output_.publish(out);
    status(result, !result.feasible || result.cost > 1e-12,
           !result.feasible || state_.speed * result.control.x() < 0.0);
  }

  Parameters p_;
  Limits limits_;
  bool holding_ = false;
  double timeout_, dt_, budget_;
  double odom_yaw_rate_ = 0.0;
  double last_steering_ = 0.0;
  ros::Timer watchdog_;
  ros::Subscriber odom_sub_, obs_sub_, cmd_sub_, hold_sub_;
  ros::Publisher output_, active_, status_pub_, markers_;
  ros::Time odom_stamp_, obs_stamp_, last_twist_, last_car_;
  State state_{};
  std::vector<Track> tracks_;
};
}  // namespace dpcbf

int main(int argc, char** argv) {
  ros::init(argc, argv, "dpcbf");
  try {
    dpcbf::FilterNode node;
    ros::spin();
  } catch (const std::exception& ex) {
    ROS_FATAL("DPCBF: %s", ex.what());
    return 1;
  }
  return 0;
}
