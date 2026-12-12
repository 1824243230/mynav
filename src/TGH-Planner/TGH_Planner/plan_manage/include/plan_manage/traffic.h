#pragma once
#include <plan_manage/spacetime.h>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <dpcbf/ObstacleArray.h>
#include <dpcbf/Forecast.h>
#include <dpcbf/FilterStatus.h>
#include <nav_msgs/Odometry.h>
#include <map>
#include <deque>

namespace fast_planner {
namespace spacetime { struct TimingRequest; struct Timing; }
class NonUniformBspline;
struct LocalTrajData;

// Dedicated callbacks can be drained before committing, even during a long
// solve. Never spin the planner's own callbacks inside a planning attempt.
class Traffic {
 public:
  spacetime::Settings cfg;
  bool enabled() const { return cfg.level>0; }
  bool adaptive() const { return cfg.level>=4; }
  bool allowUpdate(bool holding,bool clearing,bool parked) const {
    return adaptive() && !holding && !clearing && !parked;
  }
  double brakeBudget(LocalTrajData& plan,double prefix=.12) const;
  bool canFinishAt(const spacetime::Vec& goal,double radius) const;
  uint64_t committedId() const {return committed_id_;}
  const std::vector<Eigen::Vector3d>& scoredGuide(uint64_t id) const {
    static const std::vector<Eigen::Vector3d> missing;
    const auto it=guides_.find(id);
    return it==guides_.end()?missing:it->second;
  }
  const std::vector<Eigen::Vector3d>& committedGuide() const {return committed_guide_;}
  double brakeTime() const { return std::abs(state_.speed)/cfg.limits.max_acc; }
  bool recertify(LocalTrajData& plan);
  void init(ros::NodeHandle& nh, spacetime::Clearance clearance, spacetime::Clearance local = {});
  bool refresh();
  bool waitClear() const;
  bool watchParked() const { return adaptive() && watch_parked_; }
  bool occupiedSoon(const spacetime::Vec& position, double seconds) const;
  bool unsafeArrival(const spacetime::Vec& goal) const;
  bool exitSafe(LocalTrajData& plan,double elapsed);
  void begin();
  double score(uint64_t path, const std::vector<Eigen::Vector3d>& pts);
  bool retime(NonUniformBspline& spline, uint64_t id,
              const std::function<bool(NonUniformBspline&)>& validate);
  bool verify(LocalTrajData& plan);
  bool clearCrossing(LocalTrajData& plan, const spacetime::Vec& goal,bool parked=false);
  double turnAdvantage(const spacetime::Vec& goal,double radius) const;
  bool canRetryTurn(const spacetime::Vec& origin) {
    return adaptive() && !cfg.should_stop && refresh() && std::abs(state_.speed)<=.05 &&
           (state_.position-origin).norm()<=.04 && waitClear();
  }
  bool verifyRemaining(LocalTrajData& plan, double elapsed);
  void report(const LocalTrajData& plan, double solve_ms);
  // Return an event, or an empty string while the committed prefix is valid.
  std::string inspect(LocalTrajData& plan, double elapsed);
  double acceleration() const;
  const std::string& reason() const {return result_.reason;}
  double observationTime() const {return frame_.stamp;}
  double freshUntil() const {return std::min(frame_.stamp,state_stamp_)+cfg.timeout;}
  double controlPeriod() const {return command_period_;}
 private:
  ros::CallbackQueue input_;
  ros::Subscriber obstacles_, status_, odom_, forecast_sub_;
  ros::Publisher decision_;
  spacetime::Frame frame_;
  spacetime::Frame guard_;
  std::shared_ptr<const spacetime::Forecast> forecast_;
  double wait_horizon_=5.5;
  bool watch_parked_=false;
  std::deque<spacetime::Frame> history_;
  spacetime::State state_{spacetime::Vec::Zero(),0,0};
  spacetime::State measured_{spacetime::Vec::Zero(),0,0};
  double yaw_rate_=0;
  spacetime::Clearance esdf_;
  spacetime::Clearance local_;
  double state_stamp_=-1, epoch_=0, steering_=0;
  double command_period_=0.01, failure_since_=-1, saturation_since_=-1;
  dpcbf::FilterStatus control_;
  uint64_t path_id_=0;
  uint64_t committed_id_=0;
  using Guide = std::vector<Eigen::Vector3d>;
  std::map<uint64_t,Guide> guides_;
  Guide committed_guide_;
  spacetime::Result committed_result_;
  bool timing_restricted_=false;
  std::map<uint64_t,spacetime::Result> selected_;
  spacetime::Result result_;
  std::shared_ptr<const spacetime::TimingRequest> pending_timing_;
  void observe(const dpcbf::ObstacleArray::ConstPtr& msg);
  void forecast(const dpcbf::Forecast::ConstPtr& msg);
  void feedback(const dpcbf::FilterStatus::ConstPtr& msg);
  void odom(const nav_msgs::Odometry::ConstPtr& msg);
  spacetime::Result check(LocalTrajData& plan, double elapsed, bool final,
                          bool escape=false, bool both=false,
                          const spacetime::Timing* timing=nullptr);
};
}  // namespace fast_planner
