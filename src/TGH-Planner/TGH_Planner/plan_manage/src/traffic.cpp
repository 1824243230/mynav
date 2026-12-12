#include <plan_manage/traffic.h>
#include "passage.hpp"
#include <plan_manage/TimePlan.h>
#include <plan_manage/plan_container.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace fast_planner {
using namespace spacetime;
namespace {
bool world(const std_msgs::Header& h) {
  return !h.stamp.isZero() && (h.frame_id=="world" || h.frame_id=="/world");
}
double now() {return ros::Time::now().toSec();}
void stretch(NonUniformBspline& curve, double scale, double transition=1.) {
  if (scale==1.) return;
  auto knots=curve.getKnot();
  // Leave the first cubic support unchanged so the initial position,
  // velocity and acceleration do not jump on every traffic update.
  for (int i=knots.size()-1;i>5;--i) {
    const double t=knots[i]-knots[5];
    const double ramp=std::min(1.,t/transition);
    knots[i]+=(1./scale-1.)*(t*ramp-0.5*transition*ramp*ramp);
  }
  curve.setKnot(knots);
}
}  // namespace

void Traffic::init(ros::NodeHandle& nh, Clearance clearance, Clearance local) {
  cfg.level=nh.param("traffic/level",0);
  if (cfg.level<0) throw std::invalid_argument("traffic/level");
  if (!enabled()) return;
  esdf_=std::move(clearance);
  local_=local?std::move(local):esdf_;
  watch_parked_=nh.param("traffic/watch_parked",false);
  auto positive=[&](const std::string& key,double& x) {
    nh.param(key,x,x);
    if (!std::isfinite(x) || x<=0) throw std::invalid_argument(key);
  };
  auto nonnegative=[&](const std::string& key,double& x) {
    nh.param(key,x,x);
    if (!std::isfinite(x) || x<0) throw std::invalid_argument(key);
  };
  auto& l=cfg.limits;
  auto& p=cfg.barrier;
  positive("/dpcbf/max_vel",l.max_vel);
  positive("/dpcbf/max_acc",l.max_acc);
  positive("/dpcbf/wheel_base",l.wheel_base);
  positive("/dpcbf/max_steering_rate",l.max_steering_rate);
  positive("/dpcbf/max_yaw_rate",l.max_yaw_rate);
  double degrees=45;
  positive("/dpcbf/max_steering_deg",degrees);
  l.max_steering=degrees*M_PI/180.;
  l.bicycle=nh.param("/dpcbf/bicycle",true);
  positive("/dpcbf/robot_radius",p.robot_radius);
  positive("/dpcbf/safety_scale",p.safety_scale);
  positive("/dpcbf/eps_v",p.eps_v);
  positive("/dpcbf/eps_d",p.eps_d);
  positive("/dpcbf/k_mu",p.k_mu);
  positive("/dpcbf/k_lambda",p.k_lambda);
  positive("/dpcbf/alpha",p.alpha);
  positive("/dpcbf/yaw_rate_weight",p.yaw_rate_weight);
  positive("/dpcbf/control_period",command_period_);
  positive("/dpcbf/timeout",cfg.timeout);
  nonnegative("/dpcbf/correction_budget",cfg.budget);
  positive("traffic/horizon",cfg.horizon);
  positive("traffic/wait_horizon",wait_horizon_);
  if (wait_horizon_>10.) throw std::invalid_argument("traffic/wait_horizon");
  positive("traffic/step",cfg.step);
  positive("traffic/recheck",cfg.recheck);
  positive("traffic/retry",cfg.retry);
  positive("traffic/static_clearance",cfg.static_clearance);
  positive("risk_aware_graph/nominal_speed",cfg.nominal_speed);
  nonnegative("traffic/uncertainty",cfg.uncertainty);
  nonnegative("traffic/safety_time",cfg.safety_time);
  nonnegative("traffic/reserve",cfg.reserve);
  nonnegative("traffic/effort_weight",cfg.effort_weight);
  nonnegative("traffic/reserve_weight",cfg.reserve_weight);
  cfg.max_candidates=nh.param("traffic/max_candidates",3);
  if (cfg.level>4 || cfg.max_candidates<1 || cfg.horizon>10. || cfg.step>cfg.horizon ||
      cfg.step<0.005 || command_period_<0.001 || degrees>=90 || p.safety_scale<=1)
    throw std::invalid_argument("Invalid traffic planning configuration");
  ros::NodeHandle input(nh);
  input.setCallbackQueue(&input_);
  const auto hints=ros::TransportHints().tcpNoDelay();
  obstacles_=input.subscribe("/dynamic/obstacles",2,&Traffic::observe,this,hints);
  if (adaptive() && nh.param("traffic/use_forecast",false))
    forecast_sub_=input.subscribe("/dynamic/forecast",1,&Traffic::forecast,this,hints);
  status_=input.subscribe("/dpcbf/status",4,&Traffic::feedback,this,hints);
  odom_=input.subscribe("/odom_world",1,&Traffic::odom,this,hints);
  decision_=nh.advertise<plan_manage::TimePlan>("/planning/time_plan",4);
  ROS_INFO("[Traffic] level=%d horizon=%.2fs step=%.3fs candidates=%d",cfg.level,
           cfg.horizon,cfg.step,cfg.max_candidates);
}

void Traffic::forecast(const dpcbf::Forecast::ConstPtr& msg) {
  forecast_.reset();
  if (!world(msg->header) || !msg->count || !(msg->step>=0.01 && msg->step<=0.2) ||
      msg->samples.size()%msg->count || msg->samples.size()/msg->count<2) return;
  auto grid=std::make_shared<Forecast>();
  grid->stamp=msg->header.stamp.toSec();
  grid->step=msg->step;
  grid->count=msg->count;
  grid->samples.reserve(msg->samples.size());
  for (const auto& o:msg->samples) {
    if (!std::isfinite(o.x+o.y+o.vx+o.vy+o.radius) || o.radius<=0.) return;
    grid->samples.push_back({{o.x,o.y},{o.vx,o.vy},o.radius});
  }
  forecast_=std::move(grid);
}

void Traffic::observe(const dpcbf::ObstacleArray::ConstPtr& msg) {
  if (!world(msg->header)) {frame_={};return;}
  const double t=msg->header.stamp.toSec();
  if (t<frame_.stamp && frame_.fresh(now(),cfg.timeout)) return;
  std::vector<Track> tracks;
  for (const auto& o:msg->obstacles) {
    if (!std::isfinite(o.x+o.y+o.vx+o.vy+o.radius) || o.radius<=0) {
      frame_={};return;
    }
    tracks.push_back({{o.x,o.y},{o.vx,o.vy},o.radius});
  }
  frame_=spacetime::observe(t,std::move(tracks),frame_);
  if (!history_.empty() && (t<history_.back().stamp || t-history_.back().stamp>cfg.timeout))
    history_.clear();
  // Keep enough of a patrol to notice that a currently empty place is
  // a turnaround. These observations influence ranking only.
  while (!history_.empty() && t-history_.front().stamp>15.) history_.pop_front();
  if (history_.empty() || t-history_.back().stamp>=0.08) history_.push_back(frame_);
}

void Traffic::feedback(const dpcbf::FilterStatus::ConstPtr& msg) {
  control_=*msg;
  if (std::isfinite(msg->steering)) steering_=msg->steering;
  const double t=msg->header.stamp.toSec();
  auto update=[t](bool on, double& since) {
    if (!on) since=-1;
    else if (since<0 || since>t) since=t;
  };
  update(!msg->feasible && msg->reason!="hold",failure_since_);
  update(msg->feasible && (msg->cost>cfg.budget || msg->budget_margin<cfg.reserve),
         saturation_since_);
}

void Traffic::odom(const nav_msgs::Odometry::ConstPtr& msg) {
  const auto& p=msg->pose.pose.position;
  const auto& q=msg->pose.pose.orientation;
  const auto& v=msg->twist.twist.linear;
  if (!world(msg->header) || !std::isfinite(p.x+p.y+q.x+q.y+q.z+q.w+v.x+v.y+msg->twist.twist.angular.z) ||
      std::abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.)>0.02) {
    state_stamp_=-1; return;
  }
  state_stamp_=msg->header.stamp.toSec();
  const double yaw=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
  measured_={{p.x,p.y},yaw,v.x*std::cos(yaw)+v.y*std::sin(yaw)};
  yaw_rate_=msg->twist.twist.angular.z;
}

bool Traffic::refresh() {
  if (!enabled()) return true;
  input_.callAvailable(ros::WallDuration(0));
  epoch_=now();
  const double lag=epoch_-state_stamp_;
  if (frame_.fresh(epoch_,cfg.timeout) && state_stamp_>=0 && lag>=-0.02 && lag<=cfg.timeout) {
    state_=dpcbf::advanceArc(measured_,measured_.speed*lag,yaw_rate_*lag);
    guard_=frame_;
    // Only a recent prediction consistent with the current world snapshot
    // may supplement sensing. Missing or reordered input falls back to the
    // measured kinematics; the forecast can never replace stale sensors.
    if (forecast_ && forecast_->count==frame_.tracks.size() &&
        epoch_>=forecast_->stamp && epoch_-forecast_->stamp<=cfg.timeout) {
      std::vector<Track> predicted, sensed;
      const double t=std::max(frame_.stamp,forecast_->stamp);
      frame_.predict(t,sensed);
      if (forecast_->sample(epoch_+wait_horizon_,predicted) && forecast_->sample(t,predicted) &&
          std::equal(predicted.begin(),predicted.end(),sensed.begin(),[](const Track& a,const Track& b) {
            return std::abs(a.radius-b.radius)<0.001 && (a.position-b.position).norm()<0.05 &&
                   (a.velocity-b.velocity).norm()<0.18;
          })) guard_.forecast=forecast_;
    }
    return true;
  }
  result_.reason="stale";
  return false;
}

double Traffic::acceleration() const {
  return std::abs(now()-control_.header.stamp.toSec())<=cfg.timeout &&
      std::isfinite(control_.acceleration) ? control_.acceleration : 0.;
}

bool Traffic::waitClear() const {
  Settings c=cfg;
  if (adaptive()) c.horizon=wait_horizon_;
  return canWait(c,guard_,epoch_,state_,steering_,esdf_);
}

bool Traffic::occupiedSoon(const Vec& p,double seconds) const {
  Settings c=cfg;
  c.horizon=seconds;
  return !canWait(c,guard_,epoch_,{p,0.,0.},0.,{});
}

bool Traffic::canFinishAt(const Vec& goal,double radius) const {
  // A short remaining path can turn into a full turn on the next Dubins
  // search. Only enter terminal braking if the measured stopping arc ends
  // inside the original goal, with room for steering slew and control lag.
  if (!adaptive() || state_.speed<=.05 ||
      (state_.position-goal).norm()>radius+.5*brakeTime()*state_.speed) return false;
  Settings stop=cfg;
  stop.horizon=wait_horizon_;
  Vec rest;
  return canWait(stop,frame_,epoch_,state_,steering_,esdf_,0.,&rest) &&
         (rest-goal).norm()+.04+2.*command_period_*state_.speed<radius &&
         (!guard_.forecast || canWait(stop,guard_,epoch_,state_,steering_,esdf_));
}

bool Traffic::unsafeArrival(const Vec& goal) const {
  if (!adaptive() || !guard_.forecast || !waitClear()) return false;
  const double distance=(goal-state_.position).norm();
  const double braking=cfg.limits.max_vel/cfg.limits.max_acc+cfg.recheck;
  // A stationary car can screen the full waiting interval before giving
  // up its refuge. A moving car keeps its existing lookahead.
  const bool restarting=std::abs(state_.speed)<=.05;
  const double lookahead=restarting?std::max(wait_horizon_,cfg.horizon+braking)
                                   :cfg.horizon+braking;
  if (distance>lookahead*cfg.limits.max_vel) return false;
  const double earliest=distance/cfg.limits.max_vel;
  const auto& forecast=*guard_.forecast;
  const double available=forecast.stamp-epoch_+
      forecast.step*(forecast.samples.size()/forecast.count-1);
  Settings rest=cfg;
  rest.horizon=std::min(available,10.)-earliest;
  if (rest.horizon<=0.) return false;
  if (!canWait(rest,guard_,epoch_,{goal,0.,0.},0.,{},earliest)) return true;
  // A distant reversal needs a new approach after turning. If the goal
  // is unreachable even by accelerating straight ahead for a full
  // preview, leave the speculative acceleration test to that approach.
  // Forecast occupancy and the braking interval below remain mandatory.
  const Vec forward(std::cos(state_.yaw),std::sin(state_.yaw));
  const double speed0=std::abs(state_.speed);
  const double ramp=std::clamp((cfg.limits.max_vel-speed0)/cfg.limits.max_acc,0.,cfg.horizon);
  const double reach=(speed0+.5*cfg.limits.max_acc*ramp)*ramp+
      cfg.limits.max_vel*(cfg.horizon-ramp);
  const bool distant_turn=(goal-state_.position).dot(forward)<-.8*distance && distance>reach;
  // A patrol may be approaching the goal at the forecast boundary.
  // Reject a departure from a refuge if a return is already within one
  // braking interval. This trend never grants a window or extends a plan.
  const size_t last=forecast.samples.size()-forecast.count;
  for (size_t i=last;i<forecast.samples.size();++i) {
    const auto& o=forecast.samples[i];
    if ((goal-o.position).dot(o.velocity)<=0.) continue;
    const double radius=cfg.barrier.safety_scale*(cfg.barrier.robot_radius+o.radius)
        +cfg.uncertainty*(available+braking)+cfg.safety_time*o.velocity.norm();
    if (occupied(goal,o,radius,braking)) return true;
    // Just after a turnaround the final velocity can be small. At rest,
    // also screen a further rolling preview plus one restart retry. Project
    // only increasing speed along the last segment of this same forecast.
    // The mean speed sweeps the entire straight segment, never granting
    // extra time to execute a plan.
    const double speed=o.velocity.norm();
    if (!restarting || distant_turn || speed<=.035) continue;
    const auto& prev=forecast.samples[i-forecast.count];
    if (prev.velocity.dot(o.velocity)<=0.) continue;
    const double rise=(speed-prev.velocity.norm())/forecast.step;
    if (rise<=0.) continue;
    const double span=std::max(braking,cfg.horizon+cfg.retry);
    const double dv=std::min(rise,2.5)*span;
    Track returning=o;
    returning.velocity*=1.+.5*dv/speed;
    const double buffer=radius+cfg.uncertainty*(span-braking)+cfg.safety_time*dv;
    if (occupied(goal,returning,buffer,span)) return true;
  }
  return false;
}

void Traffic::begin() {
  selected_.clear();
  guides_.clear();
  result_={};
  refresh();
}

double Traffic::score(uint64_t id,const std::vector<Eigen::Vector3d>& pts) {
  if (cfg.should_stop && cfg.should_stop()) return kNoLimit;
  if (adaptive()) guides_[id]=pts;
  if (frame_.tracks.empty() && frame_.fresh(epoch_,cfg.timeout)) return 0;
  auto& r=selected_[id];
  r=guide(cfg,frame_,epoch_,state_,steering_,pts,esdf_);
  // Penalize only the remaining lost progress. The reference lag is already
  // in r.seconds. Backward travel must not earn progress on a curved route.
  if (adaptive() && r.valid && !pts.empty()) {
    const double direct=(pts.back().head<2>()-state_.position).norm();
    const double advance=std::max(0.,direct-(pts.back().head<2>()-r.end).norm());
    const double target=std::min(cfg.horizon*std::min(cfg.nominal_speed,cfg.limits.max_vel),direct);
    const double loss=std::max(0.,target-advance)/cfg.nominal_speed;
    const double accounted=std::max(0.,target-r.distance)/cfg.nominal_speed+r.delay;
    r.seconds+=std::max(0.,loss-accounted);
  }
  if (!r.valid) result_=r;
  return r.seconds;
}

bool Traffic::retime(NonUniformBspline& pos,uint64_t id,
                     const std::function<bool(NonUniformBspline&)>& validate) {
  if (!refresh()) return false;
  path_id_=id;
  pending_timing_.reset();
  const double preferred=selected_.count(id)?selected_.at(id).scale:1.;
  struct Candidate { Result result; NonUniformBspline spline; Timing timing; };
  std::vector<Candidate> candidates;
  auto reference=[&](NonUniformBspline& curve)->Reference {
    return [curve,velocity=curve.getDerivative(),duration=curve.getTimeSum(),this]
        (double t) mutable ->Pose {
      const auto q=curve.evaluateDeBoorT(std::min(t,duration));
      Vec v=velocity.evaluateDeBoorT(std::min(t,duration)).head<2>();
      const double yaw=v.norm()>1.e-4?std::atan2(v.y(),v.x()):state_.yaw;
      return {q.head<2>(),yaw,t<duration?v.norm():0.};
    };
  };
  if (frame_.tracks.empty()) {
    if (adaptive()) pending_timing_=std::make_shared<TimingRequest>(
        TimingRequest{reference(pos),false,{}});
    result_={};
    return validate(pos);
  }
  // A one-second transition can accelerate a slow car into the crossing
  // before the new cruise speed takes effect. Start the stretch sooner
  // when the unscaled path intersects it, preserving the entry support.
  const bool early=adaptive() && state_.speed>.05 && state_.speed<.8 &&
      approaching(cfg,frame_,epoch_,state_,reference(pos),cfg.horizon);
  auto scaled=[&](double scale) {
    auto candidate=pos;
    stretch(candidate,scale,early?.25:1.);
    if (early && !candidate.checkFeasibility(false)) {
      candidate=pos;
      stretch(candidate,scale);
    }
    return candidate;
  };
  auto schedule=[&](double scale) {
    auto candidate=scaled(scale);
    return reference(candidate);
  };
  for (const auto& timing:timings(cfg,frame_,epoch_,state_,schedule,cfg.horizon)) {
    if (cfg.should_stop && cfg.should_stop()) {result_.reason="deadline"; return false;}
    const double scale=timing.scale;
    auto candidate=scaled(scale);
    if (!candidate.checkFeasibility(false)) continue;
    const auto ref=reference(candidate);
    const double horizon=std::min(cfg.horizon,candidate.getTimeSum()+0.25);
    Settings nominal=cfg;
    nominal.level=1;
    const bool extra=scale!=1. && scale!=.68 && scale!=.4;
    auto preview=[&](const Frame& observations) {
      auto r=evaluateTiming(nominal,observations,epoch_,state_,steering_,ref,esdf_,horizon,
                            cfg.step,false,.25,timing);
      if (r.valid && cfg.level>=2)
        r=evaluateTiming(cfg,observations,epoch_,state_,steering_,ref,esdf_,horizon,
                         std::min(0.02,cfg.step),extra,.25,timing);
      return r;
    };
    auto r=checkedPreview(frame_,guard_,extra,preview);
    if (!r.valid) {result_=r; continue;}
    r.scale=scale;
    const double delayed=(pos.evaluateDeBoorT(std::min(horizon,pos.getTimeSum())).head<2>()
                            -ref(horizon).position).norm()/cfg.nominal_speed;
    r.seconds+=delayed+0.1*std::abs(preferred-scale);
    candidates.push_back({r,std::move(candidate),timing});
  }
  std::sort(candidates.begin(),candidates.end(),[](const auto& a,const auto& b){
    return a.result.seconds<b.result.seconds;
  });
  for (auto& item:candidates) {
    if (cfg.should_stop && cfg.should_stop()) {result_.reason="deadline"; return false;}
    result_=item.result;
    if (adaptive()) pending_timing_=std::make_shared<TimingRequest>(
        TimingRequest{reference(pos),item.timing.leader>=0,
                      item.timing.crossing,item.timing.stop_limit});
    if (validate(item.spline)) return true;
  }
  pending_timing_.reset();
  return false;
}

Result Traffic::check(LocalTrajData& plan,double elapsed,bool final,bool escape,bool both,
                      const Timing* timing) {
  const double horizon=escape?plan.duration_-elapsed:std::min(cfg.horizon,plan.duration_-elapsed+0.25);
  // The end of a rolling preview is usually not a parking location.
  // Use the longer prediction when the trajectory actually ends here.
  const bool parking=adaptive() && plan.duration_-elapsed<=cfg.horizon;
  const auto& map=escape?local_:esdf_;
  auto reference=[&](double dt)->Pose {
    const double t=std::clamp(elapsed+dt,0.,plan.duration_);
    const double yaw=plan.yaw_traj_.evaluateDeBoorT(t)[0];
    const Vec v=plan.velocity_traj_.evaluateDeBoorT(t).head<2>();
    double speed=v.norm();
    if (escape && v.dot(Vec(std::cos(yaw),std::sin(yaw)))<0.) speed=-speed;
    return {plan.position_traj_.evaluateDeBoorT(t).head<2>(),yaw,t<plan.duration_?speed:0.};
  };
  Settings nominal=cfg;
  nominal.level=1;
  // Keep a fixed end of the checked dwell interval while executing. A
  // rolling end used to abort a valid escape and stop in the crossing.
  const bool leaving_refuge=parking && !escape && final && !frame_.tracks.empty() && waitClear();
  const double dwell=escape?std::max(0.5,wait_horizon_-plan.duration_):
      (leaving_refuge?std::max(0.25,wait_horizon_-horizon):0.25);
  Timing constraints=timing?*timing:Timing{1.};
  // During execution and local time repair the old leader index is no
  // longer meaningful. Reassociate against this snapshot, even at pace.
  if (adaptive() && !escape && !timing && !frame_.tracks.empty()) {
    const auto current=rebuildTiming(cfg,frame_,epoch_,state_,{reference,false,{}});
    if (!current) {Result r; r.reason="stale"; return r;}
    constraints.leader=current->leader;
  }
  auto preview=[&](const Frame& observations) {
    auto r=evaluateTiming(nominal,observations,epoch_,state_,steering_,reference,map,
                          horizon,cfg.step,escape,dwell,constraints);
    if (!r.valid || cfg.level<2) return r;
    const double dt=final?command_period_:std::min(0.02,cfg.step);
    return evaluateTiming(cfg,observations,epoch_,state_,steering_,reference,map,
                          horizon,dt,final,dwell,constraints);
  };
  if (escape) return preview(guard_);
  return checkedPreview(frame_,guard_,parking || both,preview);
}

bool Traffic::verify(LocalTrajData& plan) {
  if (!refresh()) return false;
  const auto it=guides_.find(path_id_);
  if (it!=guides_.end() && !it->second.empty() &&
      unsafeArrival(it->second.back().head<2>())) {
    result_.reason="occupied_goal";
    return false;
  }
  const double scale=result_.scale;
  const bool extra=adaptive() && scale!=1. && scale!=.68 && scale!=.4;
  std::optional<Timing> timing;
  if (adaptive() && pending_timing_) {
    timing=rebuildTiming(cfg,frame_,epoch_,state_,*pending_timing_);
    if (!timing) {
      result_.reason="passage_changed";
      return false;
    }
    if (timing->leader>=0 && !pending_timing_->following) {
      auto request=std::make_shared<TimingRequest>(*pending_timing_);
      request->following=true;
      pending_timing_=std::move(request);
    }
  }
  result_=check(plan,0.,true,false,extra,timing?&*timing:nullptr);
  result_.scale=scale;
  // Twist can correct yaw independently of longitudinal speed. During
  // restart an exhausted correction budget can amplify steering feedback
  // as speed tends to zero. Try other timings while a safe refuge exists.
  if (adaptive() && !cfg.limits.bicycle && std::abs(state_.speed)<=.05 &&
      result_.valid && result_.min_budget<0. && waitClear()) {
    result_.valid=false;
    result_.reason="restart_reserve";
    return false;
  }
  if (now()-epoch_>std::min(cfg.timeout,0.12)) {
    result_.reason="deadline"; return false;
  }
  plan.start_time_=ros::Time(epoch_);
  return result_.valid;
}

double Traffic::turnAdvantage(const Vec& goal,double radius) const {
  if (!adaptive() || !guard_.forecast || std::abs(state_.speed)>.05 ||
      !frame_.fresh(now(),cfg.timeout) || !(radius>0.)) return 0.;
  const Vec direction(std::cos(state_.yaw),std::sin(state_.yaw));
  const Vec delta=goal-state_.position;
  if (delta.dot(direction)>=-.8*delta.norm()) return 0.;
  // Rank the two possible exits of a half-turn. Patrol history and the
  // forecast are hints only. The chosen curve must pass all normal checks.
  const Vec offset=2.*radius*Vec(-direction.y(),direction.x());
  auto clearance=[&](const Vec& point) {
    double gap=2.*radius;
    auto consider=[&](const Track& o) {
      gap=std::min(gap,(point-o.position).norm()-cfg.barrier.safety_scale*
                   (cfg.barrier.robot_radius+o.radius));
    };
    for (const auto& past:history_) for (const auto& o:past.tracks) consider(o);
    for (const auto& o:guard_.forecast->samples) consider(o);
    return gap;
  };
  return clearance(state_.position+offset)-clearance(state_.position-offset);
}

bool Traffic::clearCrossing(LocalTrajData& plan,const Vec& goal,bool parked) {
  // Check the actual stopping point, independently of goal changes or the
  // age of the previous spline. Starting a new route may take much longer
  // than clearing a single crossing.
  if (!adaptive() || !refresh() || std::abs(state_.speed)>0.05 ||
      !local_ || frame_.tracks.empty()) return false;
  const Vec start=state_.position;
  const Vec forward(std::cos(state_.yaw),std::sin(state_.yaw));
  const double projection=(goal-start).dot(forward);
  const bool threatened=!waitClear();
  double needed=0.;
  if (!threatened) {
    // A historical lane alone is only a hint, never authority to back up
    // or leave the previous corridor.
    if (projection<1. || plan.traj_id_<=0 || guard_.forecast) return false;
    for (const auto& past:history_)
      needed=std::max(needed,crossingExit(cfg,past,frame_,state_));
    if (needed<=0.) return false;
  }
  std::vector<Vec> corridor;
  if (!threatened) {
    for (double t=0.;t<=plan.duration_;t+=0.04)
      corridor.push_back(plan.position_traj_.evaluateDeBoorT(t).head<2>());
  }
  // Near the goal prefer backing up so the subsequent approach remains
  // forward. Test both directions even when the goal is very close.
  const double first=projection<0.35?-1.:1.;
  const State origin=state_;
  struct Exit { double length, dir, turn, score; };
  std::vector<Exit> exits;
  std::vector<std::vector<Track>> future;
  for (double t=0.;t<=wait_horizon_+0.75;t+=0.1) {
    future.emplace_back();
    guard_.predict(epoch_+t,future.back());
  }
  for (double length:{0.35,0.60,0.85,1.10,1.40,1.75,2.10}) {
    for (double dir:{first,-first}) {
      if (length<needed || (!threatened && dir<0.)) continue;
      // When the vehicle is facing along a lane a straight move may
      // never clear it. Try bounded turns on either side.
      for (double turn:{0.,-0.9,0.9,-1.25,1.25,-1.65,1.65,-2.15,2.15}) {
        if (turn!=0. && (!threatened || length<1.1 ||
            std::abs(turn)/length>0.8*std::tan(cfg.limits.max_steering)/cfg.limits.wheel_base)) continue;
        const Vec p=dpcbf::advanceArc(origin,dir*length,turn).position;
        double gap=kNoLimit;
        for (const auto& tracks:future)
          for (const auto& o:tracks)
            gap=std::min(gap,(o.position-p).norm()-cfg.barrier.safety_scale*
                         (cfg.barrier.robot_radius+o.radius));
        double past_gap=kNoLimit;
        if (threatened) {
          for (const auto& past:history_)
            for (const auto& o:past.tracks)
              past_gap=std::min(past_gap,(o.position-p).norm()-cfg.barrier.safety_scale*
                                (cfg.barrier.robot_radius+o.radius));
        }
        const double risk=5.*std::max(0.,0.45-gap)+3.*std::max(0.,0.25-past_gap);
        const double return_cost=parked?(p-goal).norm()+cfg.limits.wheel_base*std::abs(turn):0.;
        exits.push_back({length,dir,turn,length+(dir==first?0.:0.1)+0.25*std::abs(turn)+
            (threatened?risk:0.)+return_cost});
      }
    }
  }
  std::stable_sort(exits.begin(),exits.end(),[](const Exit& a,const Exit& b){
    return a.score<b.score;
  });
  // C2 rest-to-rest splines. The distance between adjacent control
  // points bounds both velocity and acceleration after knot scaling.
  const double search_start=now();
  for (const auto& exit:exits) {
      if (now()-search_start>0.08) {result_.reason="deadline"; break;}
      const double length=exit.length, dir=exit.dir;
      const Vec destination=dpcbf::advanceArc(origin,dir*length,exit.turn).position;
      if (!threatened) {
        bool covered=true;
        for (double d=0.;d<=length+1.e-6;d+=0.05) {
          const Vec p=start+d*forward;
          if (std::none_of(corridor.begin(),corridor.end(),
                           [&](const Vec& q){return (p-q).norm()<0.18;})) {
            covered=false;
            break;
          }
        }
        if (!covered) continue;
      }
      const int n=int(std::ceil(length/(exit.turn==0.?0.70:0.35)));
      const double spacing=length/n;
      const double dt=std::max({0.42,std::sqrt(spacing/cfg.limits.max_acc),
                                spacing/cfg.limits.max_vel,
                                std::abs(exit.turn)/(n*cfg.limits.max_yaw_rate)});
      if ((n+2)*dt+0.5>wait_horizon_) continue;
      Eigen::MatrixXd pts(n+5,3), yaw(n+5,1);
      for (int i=0;i<pts.rows();++i) {
        const double u=double(std::clamp(i-2,0,n))/n;
        pts.row(i).head<2>()=dpcbf::advanceArc(origin,u*dir*length,u*exit.turn).position.transpose();
        yaw(i,0)=origin.yaw+u*exit.turn;
        pts(i,2)=plan.traj_id_>0 ? plan.start_pos_.z() : 0.1;
      }
      LocalTrajData trial;
      trial.position_traj_=NonUniformBspline(pts,3,dt);
      trial.position_traj_.setPhysicalLimits(cfg.limits.max_vel,cfg.limits.max_acc);
      if (!trial.position_traj_.checkFeasibility(false)) continue;
      trial.velocity_traj_=trial.position_traj_.getDerivative();
      trial.acceleration_traj_=trial.velocity_traj_.getDerivative();
      trial.position_traj_tmp_=trial.position_traj_;
      trial.start_pos_=trial.position_traj_.evaluateDeBoorT(0.);
      trial.duration_=trial.position_traj_.getTimeSum();
      trial.traj_id_=plan.traj_id_+1;
      trial.yaw_traj_=NonUniformBspline(yaw,3,dt);
      trial.yawdot_traj_=trial.yaw_traj_.getDerivative();
      trial.yawdotdot_traj_=trial.yawdot_traj_.getDerivative();
      if (!refresh() || (state_.position-start).norm()>0.04 || std::abs(state_.speed)>0.05)
        return false;
      result_=check(trial,0.,true,true);
      if (!result_.valid) continue;
      // Strong filtering can shorten the move. In that case require
      // all intermediate stopping positions to be valid too, instead
      // of accepting either endpoint on its own.
      const double error=(result_.end-destination).norm();
      bool settled=error<=0.18;
      if (!settled && threatened && error<=0.45) {
        Settings rest=cfg;
        rest.horizon=wait_horizon_-trial.duration_;
        const int steps=int(std::ceil(error/0.04));
        settled=true;
        for (int i=0;i<=steps && settled;++i) {
          const Vec p=destination+(double(i)/steps)*(result_.end-destination);
          settled=canWait(rest,guard_,epoch_,{p,0.,0.},0.,local_,trial.duration_);
        }
      }
      if (!settled || (needed>0. && (result_.end-start).dot(forward)<needed)) {
        result_.reason="tracking";
        continue;
      }
      if (now()-epoch_>std::min(0.12,cfg.timeout)) {result_.reason="deadline";continue;}
      trial.start_time_=ros::Time(epoch_);
      plan=std::move(trial);
      path_id_=0;
      ROS_WARN("[Traffic] clearing waiting point at (%.2f, %.2f) by %.2f m, turn=%.2f, forecast=%d",
               start.x(),start.y(),dir*length,exit.turn,bool(guard_.forecast));
      return true;
  }
  if (threatened)
    ROS_WARN_THROTTLE(0.5,"[Traffic] waiting point (%.2f,%.2f) yaw=%.2f threatened, no verified exit (%s)",
                      start.x(),start.y(),state_.yaw,result_.reason.c_str());
  return false;
}

bool Traffic::exitSafe(LocalTrajData& plan,double elapsed) {
  if (!refresh()) return false;
  const double t=std::max(elapsed,epoch_-plan.start_time_.toSec());
  if (t>=plan.duration_) return false;
  const auto r=check(plan,t,true,true);
  if (!r.valid) ROS_WARN("[Traffic] exit recheck failed at %.2fs (%s, conflict in %.2fs)",
                         t,r.reason.c_str(),r.first_conflict);
  return r.valid;
}

bool Traffic::verifyRemaining(LocalTrajData& plan,double elapsed) {
  if (result_.scale<0.65 || !refresh()) return false;
  if (!committed_guide_.empty() && unsafeArrival(committed_guide_.back().head<2>())) return false;
  const double offset=std::max(elapsed,epoch_-plan.start_time_.toSec());
  auto checked=check(plan,offset,true);
  if (!checked.valid || now()-epoch_>0.12) return false;
  checked.scale=result_.scale/1.45;
  result_=checked;
  return true;
}

double Traffic::brakeBudget(LocalTrajData& plan,double prefix) const {
  // Bound how long a moving car can wait for computation. Never skip across
  // an unsafe stopping position, even if a later position would be free.
  // A longer prefix is a prediction for one retry, never a licence to
  // keep computing on stale data. Each solve has its own freshness cap.
  double available=prefix>.12?prefix:std::min({prefix,cfg.timeout-(epoch_-frame_.stamp),
                                              cfg.timeout-(epoch_-state_stamp_)});
  if (available<=0.) return 0.;
  Settings stop=cfg;
  stop.horizon=wait_horizon_;
  const double offset=epoch_-plan.start_time_.toSec();
  if (offset<0. || offset>=plan.duration_ ||
      !canWait(stop,frame_,epoch_,state_,steering_,esdf_) ||
      (guard_.forecast && !canWait(stop,guard_,epoch_,state_,steering_,esdf_))) return 0.;
  auto ref=[&](double dt)->Pose {
    const double t=std::min(plan.duration_,offset+dt);
    return {plan.position_traj_.evaluateDeBoorT(t).head<2>(),plan.yaw_traj_.evaluateDeBoorT(t)[0],
            plan.velocity_traj_.evaluateDeBoorT(t).head<2>().norm()};
  };
  double safe=0.;
  while (safe+1.e-8<available) {
    const double dt=std::min(available,safe+command_period_);
    auto clear=[&](const Frame& observations) {
      return evaluate(cfg,observations,epoch_,state_,steering_,ref,esdf_,dt,
                      command_period_,true,wait_horizon_-dt).valid;
    };
    if (!clear(frame_) || (guard_.forecast && !clear(guard_))) break;
    safe=dt;
  }
  return safe;
}

bool Traffic::recertify(LocalTrajData& plan) {
  if (!adaptive() || timing_restricted_ || !refresh() || state_.speed<=.05 || !committed_id_)
    return false;
  auto guide=guides_.find(committed_id_);
  if (guide==guides_.end() || committed_guide_.size()<2 || guide->second.size()<2) return false;
  // A safe short prefix must not override a newly occupied destination.
  if (unsafeArrival(committed_guide_.back().head<2>())) {
    result_.reason="occupied_goal";
    return false;
  }
  // A moving start can trim a guide. Only accept its unchanged suffix.
  const auto& pts=guide->second;
  if (pts.size()>committed_guide_.size()) return false;
  for (size_t i=1;i<pts.size();++i)
    if (!pts[i].isApprox(committed_guide_[committed_guide_.size()-pts.size()+i],1.e-6))
      return false;
  const double offset=epoch_-plan.start_time_.toSec();
  if (offset<0 || offset+cfg.recheck+.12+brakeTime()>=plan.duration_ ||
      !plan.position_traj_.checkFeasibility(false)) return false;
  const auto event=inspect(plan,offset);
  if (!event.empty()) return false;
  const double elapsed=epoch_-plan.start_time_.toSec();
  for (double t=elapsed;t<plan.duration_+.02;t+=.02) {
    if (cfg.should_stop && cfg.should_stop()) return false;
    const Vec point=plan.position_traj_.evaluateDeBoorT(std::min(t,plan.duration_)).head<2>();
    if (!point.allFinite() || !esdf_) return false;
    const double gap=esdf_(point);
    if (!std::isfinite(gap) || gap<cfg.static_clearance) return false;
  }
  if (!check(plan,elapsed,true,false,true).valid) return false;
  // Every command up to and including the retry's cutoff must still have
  // a stopping tail. Do not bridge an unsafe interval between two refuges.
  const double through_retry=cfg.recheck+.12;
  if (brakeBudget(plan,through_retry)+1.e-8<through_retry) return false;
  path_id_=committed_id_;
  result_=committed_result_;
  return true;
}

void Traffic::report(const LocalTrajData& plan,double solve_ms) {
  if (adaptive()) {
    committed_id_=path_id_;
    // A gap or following decision is local to its original time origin.
    // Require a new solve rather than reusing its old gate on a suffix.
    timing_restricted_=pending_timing_ && (pending_timing_->following ||
        pending_timing_->crossing || std::isfinite(pending_timing_->stop_limit));
    committed_result_=result_;
    const auto guide=guides_.find(path_id_);
    committed_guide_=guide==guides_.end()?Guide{}:guide->second;
  }
  plan_manage::TimePlan msg;
  msg.header.frame_id="world";
  msg.header.stamp=ros::Time(epoch_);
  msg.traj_id=plan.traj_id_;
  msg.path_id=path_id_;
  msg.speed_scale=result_.scale;
  msg.level=cfg.level;
  // The exit rollout ends at the actual spline endpoint. Its stationary
  // dwell is a safety check and does not advance the reported pose.
  const double remaining=plan.duration_-(epoch_-plan.start_time_.toSec());
  msg.horizon=path_id_==0?remaining:std::min(cfg.horizon,remaining+0.25);
  msg.min_predicted_gap=result_.min_gap;
  msg.min_budget_margin=result_.min_budget;
  msg.correction_integral=result_.effort;
  msg.low_reserve_time=result_.low_reserve;
  msg.predicted_delay=result_.delay;
  msg.predicted_end.x=result_.end.x();
  msg.predicted_end.y=result_.end.y();
  msg.solve_ms=solve_ms;
  decision_.publish(msg);
  ROS_INFO("[Traffic] trajectory=%d path=%lu scale=%.2f gap=%.3f correction=%.3f reserve=%.3f wall_ms=%.2f",
           plan.traj_id_,static_cast<unsigned long>(path_id_),result_.scale,result_.min_gap,
           result_.effort,result_.min_budget,solve_ms);
}

std::string Traffic::inspect(LocalTrajData& plan,double elapsed) {
  if (!refresh()) return "STALE";
  if (!adaptive()) return {};
  constexpr double deviation_limit=.4;
  if (!cfg.limits.bicycle && elapsed>=0. && elapsed<plan.duration_ && state_.speed>.05) {
    // An independent Twist yaw correction can turn a restarting vehicle
    // well before its position leaves the tracking corridor. Compare to
    // the planned turn so a bend or a recovering heading need not stop.
    const double dt=std::min(cfg.recheck,plan.duration_-elapsed);
    const double yaw=plan.yaw_traj_.evaluateDeBoorT(elapsed)[0];
    const double next=plan.yaw_traj_.evaluateDeBoorT(elapsed+dt)[0];
    const double error=std::remainder(state_.yaw-yaw,2.*M_PI);
    const double drift=yaw_rate_*dt-std::remainder(next-yaw,2.*M_PI);
    const double limit=std::atan2(deviation_limit,cfg.limits.max_vel*cfg.horizon);
    if (std::abs(error)>limit && error*drift>0. && waitClear()) return "YIELD";
  }
  if (!guard_.tracks.empty() && std::abs(state_.speed)>0.05) {
    // Look one monitoring period ahead. Brake while there is still a
    // stationary refuge, instead of discovering the crossing after braking.
    const double dt=cfg.recheck+0.10;
    const double a=std::clamp(acceleration(),0.,cfg.limits.max_acc);
    const double v=state_.speed;
    const double dv=std::copysign(a*dt,v);
    const double ds=(v+0.5*dv)*dt;
    State later=dpcbf::advanceArc(state_,ds,cfg.limits.bicycle?ds*std::tan(steering_)/cfg.limits.wheel_base:yaw_rate_*dt);
    later.speed+=dv;
    Settings stop=cfg;
    stop.horizon=std::max(0.25,wait_horizon_-dt);
    if (waitClear() && !canWait(stop,guard_,epoch_,later,steering_,{},dt)) {
      auto transit=check(plan,elapsed,true);
      const double arrival=std::min(cfg.horizon,plan.duration_-elapsed);
      stop.horizon=std::max(.25,wait_horizon_-arrival);
      if (!transit.valid || !canWait(stop,guard_,epoch_,{transit.end,0.,0.},0.,{},arrival))
        return "YIELD";
    }
  }
  const double age=epoch_-control_.header.stamp.toSec();
  if (age<=cfg.timeout && failure_since_>=0 && epoch_-failure_since_>0.08) return "INFEASIBLE";
  if (age<=cfg.timeout && saturation_since_>=0 && elapsed>0.55 && epoch_-saturation_since_>0.5) return "RESERVE";
  if (elapsed>=plan.duration_) return "EXPIRED";
  // Project onto a local segment, so a crossing of this same path cannot
  // advance progress to a distant branch.
  double best=kNoLimit, progress=elapsed;
  for (double t=std::max(0.,elapsed-1.5);t<=std::min(elapsed+0.45,plan.duration_);t+=0.04) {
    const double d=(plan.position_traj_.evaluateDeBoorT(t).head<2>()-state_.position).norm();
    if (d<best) {best=d; progress=t;}
  }
  if (best>deviation_limit) return "DEVIATION";
  if (elapsed-progress>0.45 && (plan.position_traj_.evaluateDeBoorT(elapsed).head<2>()
      -state_.position).norm()>0.22) return "LATE";
  if (!frame_.tracks.empty()) {
    const auto r=check(plan,elapsed,false);
    if (!r.valid) return r.reason=="static" ? "STATIC" : "WINDOW";
    if (state_.speed>.05 && elapsed>=2.*cfg.recheck && waitClear()) {
      auto ref=[&](double dt)->Pose {
        const double t=std::min(plan.duration_,elapsed+dt);
        return {plan.position_traj_.evaluateDeBoorT(t).head<2>(),plan.yaw_traj_.evaluateDeBoorT(t)[0],
                plan.velocity_traj_.evaluateDeBoorT(t).head<2>().norm()};
      };
      const double look=std::min(plan.duration_-elapsed,cfg.horizon+cfg.recheck);
      if (approaching(cfg,frame_,epoch_,state_,ref,look) ||
          (guard_.forecast && approaching(cfg,guard_,epoch_,state_,ref,look))) return "APPROACH";
    }
  }
  return {};
}
}  // namespace fast_planner
