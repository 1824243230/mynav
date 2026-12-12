#pragma once
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <limits>
#include <mutex>
#include <string>
#include <thread>

namespace fast_planner {

// Single-owner state. Only a new, published spline can replenish the retry.
struct RollingUpdate {
  using Goal = std::uint64_t;
  static double wall() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  static bool monitored(const std::string& cause) {
    return cause=="HORIZON" || cause=="APPROACH" || cause=="CONTINUE";
  }
  static bool retryReady(double now,double retry,bool held,double speed,double limit) {
    return now>=retry && (!held || std::abs(speed)<=limit);
  }
  static double retryAfterFailure(double begin,double failed,double delay,bool adaptive) {
    // A long solve cannot consume the hold interval. Preserve lower levels.
    return (adaptive?failed:begin)+delay;
  }

  void committed(Goal goal,int id,double until) {
    owner_=goal;
    active_id_=id;
    valid_until=until;
    retry_at_=-1.;
  }
  bool canContinue(Goal goal,int id,double now,double interval,double brake) const {
    return retry_at_<0 && id>0 && owner_==goal && active_id_==id &&
           valid_until>now+interval+.12+brake;
  }
  void resume(double now,double interval) {
    retry_at_=now+interval;
    retry_wall_=wall_start+interval+.12;
    pending=false;
  }
  bool retryDue(double now) const {return retry_at_>=0 && now>=retry_at_;}
  bool retryPending() const {return retry_at_>=0;}
  bool interruptsRetry(const std::string& cause) const {
    return retryPending() && !monitored(cause);
  }
  // Subtracting Unix timestamps can make an intact 120 ms budget
  // appear short by more than 1e-8 s.
  bool fullBudget() const {return deadline>=began+.12;}
  double retryCutoff() const {return retry_at_+.12;}

  void start(Goal goal,int id,double now,double steady,double allowance) {
    request_goal_=goal;
    request_id_=id;
    began=now;
    wall_start=steady;
    deadline=now+std::clamp(allowance,0.,.12);
    if (retryPending())
      deadline=std::min({deadline,retryCutoff(),now+(retry_wall_-steady)});
    pending=true;
  }
  bool permits(double now,double steady,double reserve) const {
    return pending && now>=began && steady>=wall_start && reserve>=0. &&
        std::max(now-began,steady-wall_start)+reserve+.012 < deadline-began;
  }
  template<class Probe>
  bool assess(double now,double steady,Probe probe) {
    if (!permits(now,steady,.033)) return false;
    const double prefix=probe();
    deadline=std::min(deadline,began+std::clamp(prefix,0.,.12));
    return std::isfinite(prefix) && prefix>0.;
  }
  // Include time spent establishing the brake budget. An unbounded step
  // passes infinity. Only defer final validation if the callback queue fits.
  template<class RosClock,class SteadyClock,class Work,class Emergency>
  bool dispatch(RosClock now,SteadyClock steady,Work work,Emergency emergency,
                double entry_reserve=.033) {
    if (permits(now(),steady(),entry_reserve)) {
      work([this,now,steady] {return !permits(now(),steady(),.015);});
      if (permits(now(),steady(),.03)) return true;
    }
    emergency();
    return false;
  }
  bool current(Goal goal,int id) const {
    return pending && request_goal_==goal && request_id_==id;
  }
  template<class Commit>
  bool submit(Goal goal,int id,double now,double steady,bool verified,Commit commit) {
    if (!verified || !current(goal,id) || !permits(now,steady,.003)) return false;
    const bool accepted=commit();
    pending=false;
    return accepted;
  }
  template<class Hold> void brake(Hold hold) {
    pending=false;
    retry_at_=-1.;
    valid_until=0.;
    hold();
  }

  bool pending=false;
  double began=0., wall_start=0., deadline=0., valid_until=0.;
 private:
  Goal owner_=0, request_goal_=0;
  int active_id_=0, request_id_=0;
  double retry_at_=-1., retry_wall_=-1.;
};

// The main spinner can be inside a third-party solver or serving queued
// callbacks. This thread may only request a hold. It never releases one,
// writes planner state or touches the controller's trajectory publisher.
class BrakeWatchdog {
 public:
  ~BrakeWatchdog() {disarm();}
  template<class Clock, class Publish>
  void arm(const RollingUpdate& cycle,Clock now,Publish publish,
           double max_wait=std::numeric_limits<double>::infinity()) {
    disarm();
    cancelled_=false;
    sent_.store(-1.);
    const double begin=cycle.began;
    const double delay=std::min(cycle.deadline-begin-.012,max_wait);
    const double deadline=begin+delay, wall_limit=cycle.wall_start+delay;
    worker_=std::thread([this,deadline,begin,wall_limit,now,publish] {
      std::unique_lock<std::mutex> lock(mutex_);
      while (!cancelled_) {
        const double current=now();
        if (current<begin || current>=deadline || RollingUpdate::wall()>=wall_limit) {
          publish();
          sent_.store(now());
          return;
        }
        changed_.wait_for(lock,std::chrono::milliseconds(1));
      }
    });
  }
  bool fired() const {return sent_.load()>=0.;}
  double disarm() {
    if (worker_.joinable()) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        cancelled_=true;
      }
      changed_.notify_one();
      worker_.join();
    }
    return sent_.exchange(-1.);
  }
 private:
  std::thread worker_;
  std::mutex mutex_;
  std::condition_variable changed_;
  bool cancelled_=false;
  std::atomic<double> sent_{-1.};
};
}  // namespace fast_planner
