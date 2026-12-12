#include "passage.hpp"
#include <algorithm>
#include <cmath>

namespace fast_planner::spacetime {
namespace {
Vec direction(double yaw) { return {std::cos(yaw), std::sin(yaw)}; }
double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }
double radius(const Settings& c, const Track& t, double age) {
  return c.barrier.safety_scale * (c.barrier.robot_radius + t.radius)
       + c.uncertainty * std::max(0.0, age) + c.safety_time * t.velocity.norm();
}

// Relative linear sweep between adjacent predicted states. The quadratic
// gate gives the first blocked time, including crossings between samples.
bool swept(const Settings& c, const Vec& x, const Vec& y, double t, double dt,
           const std::vector<Track>& a, const std::vector<Track>& b,
           const Clearance& esdf, Result& r) {
  if (esdf) {
    const int n = std::max(1, int(std::ceil((y-x).norm()/0.045)));
    for (int k=0; k<=n; ++k) {
      const double d = esdf(x + (double(k)/n)*(y-x));
      if (!std::isfinite(d) || d < c.static_clearance) {
        r.reason = "static"; return false;
      }
    }
  }
  for (size_t i=0; i<a.size(); ++i) {
    const Vec p = a[i].position - x, delta = b[i].position-y-p;
    const double f = std::clamp(-p.dot(delta)/std::max(1e-15, delta.squaredNorm()), 0., 1.);
    const double R = std::max(radius(c, a[i], t), radius(c, b[i], t+dt));
    const double gap = (p+f*delta).norm()-R;
    r.min_gap = std::min(r.min_gap, gap);
    if (gap <= 0) {
      auto window = occupied(Vec::Zero(), {p, delta/dt, a[i].radius}, R, dt);
      r.first_conflict = t + (window ? window->enter : f*dt);
      r.reason = "window"; return false;
    }
  }
  return true;
}

// Roll a feasible deceleration and a stationary dwell. A stopped car is
// still an occupied point, including during subsequent lateral crossings.
bool brakingTail(const Settings& cfg, const Frame& frame, double epoch, State s,
                 double delta, const Clearance& map, double dwell, Vec* stopped) {
  const auto& l = cfg.limits;
  const double brake = std::abs(s.speed)/l.max_acc;
  const double T = brake+dwell;
  std::vector<Track> a,b;
  frame.predict(epoch,a);
  Result r;
  for (double t=0; t+1e-8<T;) {
    if (cfg.should_stop && cfg.should_stop()) return false;
    const double dt=std::min(0.05,T-t);
    const double new_speed = std::copysign(std::max(0.,std::abs(s.speed)-dt*l.max_acc),s.speed);
    const double ds=0.5*(s.speed+new_speed)*dt;
    delta=std::copysign(std::max(0.,std::abs(delta)-l.max_steering_rate*dt),delta);
    const double turn=l.bicycle ? ds*std::tan(delta)/l.wheel_base : 0.;
    const Vec next=s.position+ds*direction(s.yaw+0.5*turn);
    frame.predict(epoch+t+dt,b);
    if (!swept(cfg,s.position,next,epoch-frame.stamp+t,dt,a,b,map,r)) return false;
    s={next,s.yaw+turn,new_speed};
    a.swap(b);
    t+=dt;
  }
  if (stopped) *stopped=s.position;
  return true;
}

bool stopTail(const Settings& cfg, const Frame& frame, double epoch, State s,
              double delta, const Clearance& map, double dwell, Vec* stopped=nullptr) {
  // The Twist simulator applies a zero command immediately. Retain the
  // deceleration envelope too, but report the actual hold location.
  if (cfg.level==4 && !cfg.limits.bicycle && s.speed!=0.) {
    if (!brakingTail(cfg,frame,epoch,s,delta,map,dwell,nullptr)) return false;
    s.speed=0.;
  }
  return brakingTail(cfg,frame,epoch,s,delta,map,dwell,stopped);
}
}  // namespace

std::optional<Interval> occupied(const Vec& point, const Track& track,
                                 double radius, double horizon) {
  const Vec d=track.position-point;
  const double a=track.velocity.squaredNorm(), b=d.dot(track.velocity);
  const double c=d.squaredNorm()-radius*radius;
  if (a<1e-12) {
    if (c<=0) return Interval{0,horizon};
    return {};
  }
  const double disc=b*b-a*c;
  if (disc<0) return {};
  const double root=std::sqrt(disc);
  Interval range{std::max(0.,(-b-root)/a),std::min(horizon,(-b+root)/a)};
  if (range.leave<range.enter) return {};
  return range;
}

bool Frame::fresh(double now, double timeout) const {
  return stamp>=0 && now-stamp>=-0.02 && now-stamp<=timeout;
}

Frame observe(double stamp, std::vector<Track> tracks, const Frame& previous) {
  Frame f{stamp,std::move(tracks),{}};
  f.accelerations.assign(f.tracks.size(), Vec::Zero());
  f.matched.assign(f.tracks.size(),false);
  const double dt=stamp-previous.stamp;
  if (dt<0.01 || dt>0.25) return f;
  std::vector<int> match(f.tracks.size(),-1), hits(previous.tracks.size());
  for (size_t i=0;i<f.tracks.size();++i) {
    const auto& cur=f.tracks[i];
    for (size_t j=0;j<previous.tracks.size();++j) {
      const auto& old=previous.tracks[j];
      if (std::abs(old.radius-cur.radius)>0.04 ||
          (old.position+dt*old.velocity-cur.position).norm()>0.12 ||
          (old.velocity-cur.velocity).norm()>2.5*dt) continue;
      ++hits[j];
      match[i]=match[i]==-1 ? int(j) : -2;
    }
  }
  for (size_t i=0;i<match.size();++i) {
    const int j=match[i];
    if (j<0 || hits[j]!=1) continue;
    f.matched[i]=true;
    const Vec acc=(f.tracks[i].velocity-previous.tracks[j].velocity)/dt;
    f.accelerations[i]=j<int(previous.accelerations.size()) ?
        0.55*acc+0.45*previous.accelerations[j] : acc;
  }
  return f;
}

bool Forecast::sample(double time, std::vector<Track>& out) const {
  if (!count || samples.size()%count || samples.size()/count<2 || !(step>0.)) return false;
  const double k=(time-stamp)/step;
  const size_t last=samples.size()/count-1;
  if (!std::isfinite(k) || k<0 || k>last) return false;
  const size_t i=std::min(size_t(k),last-1);
  const double u=k-i;
  out.resize(count);
  for (size_t j=0;j<count;++j) {
    const auto& a=samples[i*count+j];
    const auto& b=samples[(i+1)*count+j];
    out[j]={(1-u)*a.position+u*b.position,(1-u)*a.velocity+u*b.velocity,
            std::max(a.radius,b.radius)};
  }
  return true;
}

void Frame::predict(double time, std::vector<Track>& out) const {
  if (forecast && forecast->count==tracks.size() && forecast->sample(time,out)) return;
  const double t=std::max(0.,time-stamp);
  out=tracks;
  for (size_t i=0;i<out.size();++i) {
    auto& o=out[i];
    // Short constant-acceleration prefix, then constant velocity. On a
    // predicted stop don't extrapolate a fictitious reversal.
    double h=std::min(t,0.6);
    Vec a=Vec::Zero();
    if (i<accelerations.size() && o.velocity.norm()>0.035) a=accelerations[i];
    const double dec=-a.dot(o.velocity);
    if (dec>1e-8) h=std::min(h,o.velocity.squaredNorm()/dec);
    o.position+=t*o.velocity+h*(t-0.5*h)*a;
    o.velocity+=h*a;
  }
}

double crossingExit(const Settings& cfg,const Frame& past,const Frame& now,State car) {
  const double age=now.stamp-past.stamp;
  if (age<0.5 || age>6.0) return 0.;
  const Vec forward=direction(car.yaw);
  double advance=0.;
  for (const auto& track:past.tracks) {
    if (track.velocity.norm()<0.35) continue;
    const Vec tangent=track.velocity.normalized();
    const Vec normal(tangent.y(),-tangent.x());
    const double slope=forward.dot(normal);
    const Vec offset=car.position-track.position;
    const double side=offset.dot(normal);
    const double buffer=cfg.barrier.safety_scale*(cfg.barrier.robot_radius+track.radius)+0.08;
    // Only consider a lane just crossed, with the vehicle already leaving it.
    if (std::abs(offset.dot(tangent))>0.18 || std::abs(slope)<0.7 ||
        side*slope<0 || std::abs(side)>=buffer) continue;
    for (const auto& current:now.tracks) {
      const Vec travelled=current.position-track.position;
      if (std::abs(track.radius-current.radius)>0.03 || current.velocity.norm()>0.45 ||
          std::abs(travelled.dot(normal))>0.2 || travelled.dot(tangent)<0.6 ||
          travelled.norm()>4.0) continue;
      advance=std::max(advance,(buffer-std::abs(side))/std::abs(slope));
    }
  }
  return advance;
}

bool canWait(const Settings& cfg, const Frame& frame, double epoch, State s,
             double steering, const Clearance& esdf, double offset, Vec* stopped) {
  return offset>=0. && frame.fresh(epoch,cfg.timeout) &&
      stopTail(cfg,frame,epoch+offset,s,steering,esdf,cfg.horizon,stopped);
}

// Only intervals at one arc location may be combined. A tangent or a
// zero-duration contact closes the interval boundary.
std::vector<Interval> openings(std::vector<Interval> blocked, double horizon,
                               double duration) {
  std::sort(blocked.begin(), blocked.end(),
            [](Interval a, Interval b) { return a.enter < b.enter; });
  std::vector<Interval> gaps;
  double left=0;
  for (const auto& b:blocked) {
    if (b.enter-left>duration+1e-9) gaps.push_back({left,b.enter});
    left=std::max(left,b.leave);
  }
  if (horizon-left>duration+1e-9) gaps.push_back({left,horizon});
  return gaps;
}

namespace {
// Find a transverse crossing on the current branch. Retain its arc coordinate
// so a later visit to the same position cannot be used to infer the entry time.
std::optional<Gate> crossing(const Settings& cfg, const Frame& frame, double epoch,
                             const State& start, const Reference& ref, double horizon) {
  std::vector<Track> a,b;
  frame.predict(epoch,a);
  Vec x=start.position;
  double arc=0;
  for (double t=0; t+1e-8<horizon;) {
    if (cfg.should_stop && cfg.should_stop()) return {};
    const double dt=std::min(cfg.step,horizon-t);
    const Vec y=ref(t+dt).position;
    const double length=(y-x).norm();
    frame.predict(epoch+t+dt,b);
    if (length>1e-6) {
      const Vec e=(y-x)/length, n(-e.y(),e.x());
      for (size_t i=0;i<a.size();++i) {
        const Vec v=(b[i].position-a[i].position)/dt;
        if (std::abs(n.dot(v))<std::max(0.04,0.3*v.norm())) continue;
        const double age=epoch-frame.stamp+t;
        const double R=std::max(radius(cfg,a[i],age),radius(cfg,b[i],age+dt));
        const Vec r=a[i].position-x;
        const auto hit=occupied(Vec::Zero(),{r,v-(y-x)/dt,a[i].radius},R,dt);
        if (!hit) continue;
        const double tau=-n.dot(r)/n.dot(v);
        const double ds=e.dot(r+v*tau);
        const double half=cfg.barrier.robot_radius*cfg.barrier.safety_scale;
        if (t+tau<=0. || t+tau>horizon+cfg.recheck || arc+ds<=half || ds < -R) continue;
        return Gate{x+ds*e,e,half,arc+ds,{0.,horizon},
                    arc+ds-R-cfg.uncertainty*(horizon-t)};
      }
    }
    arc+=length;
    x=y;
    t+=dt;
    a.swap(b);
  }
  return {};
}

std::vector<Interval> freeTimes(const Settings& cfg, const Frame& frame, double epoch,
                                const Gate& gate, double horizon) {
  std::vector<Track> a,b;
  frame.predict(epoch,a);
  std::vector<Interval> blocked;
  for (double t=0; t+1e-8<horizon;) {
    if (cfg.should_stop && cfg.should_stop()) return {};
    const double dt=std::min(cfg.step,horizon-t);
    frame.predict(epoch+t+dt,b);
    for (size_t i=0;i<a.size();++i) {
      const double age=epoch-frame.stamp+t;
      // The car's radius is accounted for in the entry/exit times.
      const double R=std::max(radius(cfg,a[i],age),radius(cfg,b[i],age+dt))-gate.half;
      const Track segment{a[i].position,(b[i].position-a[i].position)/dt,a[i].radius};
      const auto occ=occupied(gate.center,segment,R,dt);
      if (occ) blocked.push_back({t+occ->enter,t+occ->leave});
    }
    t+=dt;
    a.swap(b);
  }
  return openings(std::move(blocked),horizon,2.*gate.half/cfg.limits.max_vel);
}

// The selected index belongs only to the current snapshot. observe() marks
// tracks with a unique continuation; reordered or ambiguous input cannot
// silently transfer a following decision to another object.
int leader(const Settings& cfg, const Frame& frame, double epoch, const State& start,
           const Reference& ref, double horizon) {
  if (start.speed<=.05 || frame.matched.size()!=frame.tracks.size()) return -1;
  const Vec e=direction(start.yaw), n(-e.y(),e.x());
  const Pose q=ref(horizon);
  if (direction(q.yaw).dot(e)<.97) return -1;
  std::vector<Track> now, future;
  frame.predict(epoch,now);
  frame.predict(epoch+horizon,future);
  double nearest=kNoLimit;
  int result=-1;
  for (size_t i=0;i<now.size();++i) {
    if (!frame.matched[i]) continue;
    const double gap=(now[i].position-start.position).dot(e);
    const double v=future[i].velocity.dot(e);
    const double R=radius(cfg,future[i],epoch-frame.stamp+horizon);
    if (gap<=0. || gap>=nearest || v<=.05 || now[i].velocity.dot(e)<=.05 ||
        v>q.speed+.02 || std::abs(now[i].velocity.dot(n))>.15*v ||
        std::abs(future[i].velocity.dot(n))>.15*v ||
        std::abs((now[i].position-start.position).dot(n))>R ||
        std::abs((future[i].position-q.position).dot(n))>R ||
        (future[i].position-q.position).dot(e)>R+q.speed*cfg.recheck+
            .5*q.speed*q.speed/cfg.limits.max_acc) continue;
    result=int(i);
    nearest=gap;
  }
  return result;
}

bool canFollow(const Settings& cfg, const Track& o, const State& state, double age) {
  const double v=std::max(state.speed,0.);
  const double stop=v*cfg.recheck+.5*v*v/cfg.limits.max_acc;
  return (o.position-state.position).dot(direction(state.yaw))>radius(cfg,o,age)+stop;
}

// Fit the requested arc distance at the entry time. Each trial actually
// stretches the curve or uses the ramped guide speed. Only position is fitted;
// safety need not vary monotonically with the scale.
double progress(const Settings& cfg, const Reference& ref, double end) {
  Vec x=ref(0).position;
  double s=0.;
  for (double t=0;t+1e-8<end;) {
    if (cfg.should_stop && cfg.should_stop()) return kNoLimit;
    t=std::min(t+cfg.step,end);
    const Vec y=ref(t).position;
    s+=(y-x).norm();
    x=y;
  }
  return s;
}
}  // namespace

bool approaching(const Settings& cfg, const Frame& frame, double epoch, const State& start,
                 const Reference& ref, double horizon) {
  if (cfg.level!=4 || frame.tracks.empty() || !frame.fresh(epoch,cfg.timeout) ||
      !ref || start.speed<0.) return false;
  return leader(cfg,frame,epoch,start,ref,horizon)>=0 ||
      crossing(cfg,frame,epoch,start,ref,horizon).has_value();
}

std::vector<Timing> timings(const Settings& cfg, const Frame& frame, double epoch,
                            const State& start, const Schedule& schedule, double horizon) {
  std::vector<Timing> result{{1.},{0.68},{0.4}};
  if (cfg.level!=4 || frame.tracks.empty() || !frame.fresh(epoch,cfg.timeout) ||
      start.speed<0.) return result;
  const auto full=schedule(1.);
  const int front=leader(cfg,frame,epoch,start,full,horizon);
  if (front>=0) {
    for (auto& option:result) option.leader=front;
    std::vector<Track> future;
    frame.predict(epoch+horizon,future);
    const double speed=direction(start.yaw).dot(future[front].velocity);
    const double scale=std::clamp((speed-.02)/full(horizon).speed,.4,1.);
    if (scale>.405 && scale<.995 && std::abs(scale-.68)>.005)
      result.push_back({scale,{},front});
  }
  auto gate=crossing(cfg,frame,epoch,start,full,horizon);
  if (!gate) return result;
  const double target=gate->arc-gate->half;
  double nominal=0., arc=0.;
  Vec x=full(0.).position;
  while (arc<target && nominal+1e-8<horizon) {
    if (cfg.should_stop && cfg.should_stop()) return result;
    const double dt=std::min(cfg.step,horizon-nominal);
    const Vec y=full(nominal+dt).position;
    const double ds=(y-x).norm();
    nominal+=ds>target-arc ? dt*(target-arc)/ds : dt;
    arc+=ds;
    x=y;
  }
  if (arc<target) return result;
  auto add=[&](double desired, bool approach) {
    double lo=.4, hi=1.;
    double probe=std::clamp(nominal/desired,lo,hi);
    double error=kNoLimit, chosen=1.;
    double prev=probe, last=kNoLimit;
    for (int k=0;k<4;++k) {
      if (cfg.should_stop && cfg.should_stop()) return;
      const auto path=schedule(probe);
      double diff=progress(cfg,path,desired)-target;
      if (approach) {
        // Aim to retain enough distance to stop clear of the entire lane.
        // The real filtered stop is still swept against all other objects.
        const double v=path(desired).speed;
        diff+=target-gate->stop_limit+.5*v*v/cfg.limits.max_acc+.02;
      }
      if (std::abs(diff)<error) { chosen=probe; error=std::abs(diff); }
      if (diff>0) hi=probe;
      else lo=probe;
      const double secant=diff!=last ? probe-diff*(probe-prev)/(diff-last) : lo;
      prev=probe;
      last=diff;
      probe=secant>lo && secant<hi ? secant : .5*(lo+hi);
    }
    if (std::none_of(result.begin(),result.end(),[&](const Timing& p){
          return std::abs(p.scale-chosen)<.005;
        })) {
      if (approach) result.push_back({chosen,{},front,gate->stop_limit});
      else result.push_back({chosen,gate,front});
    }
  };
  for (const Interval gap:freeTimes(cfg,frame,epoch,*gate,horizon)) {
    if (gap.enter<nominal) continue;
    gate->gap=gap;
    add(gap.enter+std::min(cfg.recheck,.25*(gap.leave-gap.enter)),false);
    if (result.size()==5) break;
  }
  if (result.size()<5 && gate->stop_limit>0.) add(horizon,true);
  return result;
}

std::optional<Timing> rebuildTiming(const Settings& cfg, const Frame& frame, double epoch,
                                    const State& start, const TimingRequest& request) {
  if (!request.full || !frame.fresh(epoch,cfg.timeout)) return {};
  Timing current{1.};
  current.leader=leader(cfg,frame,epoch,start,request.full,cfg.horizon);
  if (request.following && current.leader<0) return {};
  if (!request.crossing && !std::isfinite(request.stop_limit)) return current;
  auto gate=crossing(cfg,frame,epoch,start,request.full,cfg.horizon);
  if (!gate) return {};
  if (!request.crossing) {
    current.stop_limit=std::min(gate->stop_limit,request.stop_limit);
    return current;
  }
  const auto& original=*request.crossing;
  if (gate->tangent.dot(original.tangent)<.9 ||
      std::abs(gate->arc-original.arc)>2.*gate->half ||
      (gate->center-original.center).norm()>2.*gate->half) return {};
  // Keep the intended opening on this branch. A fresh obstruction can split
  // it. Both rollouts must fit the same uninterrupted opening.
  double overlap=0.;
  for (const auto& gap:freeTimes(cfg,frame,epoch,*gate,cfg.horizon)) {
    const double common=std::min(original.gap.leave,gap.leave)-
                        std::max(original.gap.enter,gap.enter);
    if (common<=overlap) continue;
    overlap=common;
    gate->gap=gap;
    current.crossing=gate;
  }
  if (!current.crossing) return {};
  return current;
}

Result evaluate(const Settings& cfg, const Frame& frame, double epoch, State state,
                double steering, const Reference& target, const Clearance& esdf,
                double horizon, double step, bool verify_stop, double dwell) {
  return evaluateTiming(cfg,frame,epoch,state,steering,target,esdf,horizon,step,verify_stop,dwell,{1.});
}

Result evaluateTiming(const Settings& cfg, const Frame& frame, double epoch, State state,
                      double steering, const Reference& target, const Clearance& esdf,
                      double horizon, double step, bool verify_stop, double dwell,
                      const Timing& timing) {
  Result r;
  if (!frame.fresh(epoch,cfg.timeout)) {r.reason="stale";return r;}
  if (!(step>0 && horizon>0) || !target) return r;
  const auto& l=cfg.limits;
  std::vector<Track> a,b;
  frame.predict(epoch,a);
  double next_margin=0, ref_distance=0;
  Pose last=target(0);
  const bool filtered=cfg.level>=2;
  const auto front=timing.leader;
  if (front>=0 && (size_t(front)>=a.size() || !canFollow(cfg,a[front],state,epoch-frame.stamp))) {
    r.reason="following_gap"; return r;
  }
  bool cleared=false;
  bool following_stable=false;
  double travelled=0.;
  for (double t=0; t+1e-8<horizon;) {
    if (cfg.should_stop && cfg.should_stop()) {r.reason="deadline"; return r;}
    const double dt=std::min(step,horizon-t);
    const Pose q=target(t+dt);
    if (!q.position.allFinite() || !std::isfinite(q.yaw+q.speed)) return r;
    ref_distance+=(q.position-last.position).norm();
    frame.predict(epoch+t+dt,b);
    State next{q.position,q.yaw,q.speed};
    if (filtered) {
      // Lightweight feedback tracker for scoring, never a second command source.
      const Vec e=direction(state.yaw), err=q.position-state.position;
      const double lateral=e.x()*err.y()-e.y()*err.x();
      const double accel=std::clamp(3.*(q.speed-state.speed)+1.2*err.dot(e),
                                    -l.max_acc,l.max_acc);
      const bool reverse=q.speed<0. || (q.speed==0. && state.speed<0.);
      const double omega=wrap(q.yaw-last.yaw)/dt+2.*wrap(q.yaw-state.yaw)
                         +(reverse?-1.5:1.5)*lateral;
      const double signed_v=std::copysign(std::max(0.15,std::abs(state.speed)),
                                         std::abs(state.speed)<0.01?q.speed:state.speed);
      const double nominal=std::atan(l.wheel_base*omega/signed_v);
      const bool margins=cfg.level>=3 && t+1e-8>=next_margin;
      const auto u=dpcbf::preview(cfg.barrier,l,state,a,{accel,omega},steering,dt,
                                  cfg.budget,nominal,margins);
      if (!u.feasible) { r.reason=u.reason; r.first_conflict=t; return r; }
      next=u.next;
      steering=u.steering;
      r.effort+=dt*u.cost;
      if (margins) {
        r.min_budget=std::min(r.min_budget,u.budget_margin);
        next_margin=t+std::max(0.16,step);
        if (u.budget_margin<cfg.reserve) r.low_reserve+=std::min(next_margin,horizon)-t;
      }
    }
    if (!swept(cfg,state.position,next.position,epoch-frame.stamp+t,dt,a,b,esdf,r)) return r;
    travelled+=(next.position-state.position).norm();
    if (front>=0) {
      const double before=(a[front].position-state.position).dot(direction(state.yaw));
      const double after=(b[front].position-next.position).dot(direction(next.yaw));
      const bool closing=next.speed>b[front].velocity.dot(direction(next.yaw))+1.e-8;
      if (!canFollow(cfg,b[front],next,epoch-frame.stamp+t+dt) ||
          (following_stable && (closing || after+1.e-8<before)) ||
          (t+dt+1e-8>=horizon && closing)) {
        r.reason="following_gap"; return r;
      }
      if (!closing) following_stable=true;
    }
    if (timing.crossing && !cleared) {
      const auto& g=*timing.crossing;
      // Reject an early entry or a delayed exit, even when only the filtered
      // rollout misses the gap. Restrict the gate to the relevant arc branch.
      const double before=(state.position-g.center).dot(g.tangent);
      const double after=(next.position-g.center).dot(g.tangent);
      if (ref_distance+2.*g.half>=g.arc && after>=-g.half) {
        const double ds=after-before;
        const double entry=ds>0 ? t+dt*std::max(0.,(-g.half-before)/ds) : t;
        cleared=after>=g.half;
        const double exit=cleared && ds>0 ? t+dt*(g.half-before)/ds : t+dt;
        if (entry<=g.gap.enter || exit>=g.gap.leave) {r.reason="missed_gap"; return r;}
      }
    }
    state=next;
    last=q;
    a.swap(b);
    t+=dt;
  }
  if (timing.crossing && !cleared) {r.reason="incomplete_passage"; return r;}
  if (travelled+.5*state.speed*state.speed/l.max_acc>=timing.stop_limit) {
    r.reason="approach_overrun"; return r;
  }
  if (verify_stop && !stopTail(cfg,frame,epoch+horizon,state,steering,esdf,dwell)) {
    r.reason=cfg.should_stop && cfg.should_stop() ? "deadline" : "no_stop_tail"; return r;
  }
  r.end=state.position;
  r.distance=ref_distance;
  r.delay=(last.position-state.position).norm()/cfg.nominal_speed;
  r.seconds=r.delay+cfg.effort_weight*r.effort/(l.max_acc*l.max_acc)
            +cfg.reserve_weight*r.low_reserve;
  r.valid=true;
  r.reason="ok";
  return r;
}

Result guide(const Settings& cfg, const Frame& frame, double epoch, const State& start,
             double steering, const std::vector<Eigen::Vector3d>& path, const Clearance& esdf) {
  Result best;
  std::vector<Vec> points{start.position};
  std::vector<double> s{0.};
  for (const auto& p:path) {
    const double ds=(p.head<2>()-points.back()).norm();
    if (ds<1e-5) continue;
    points.push_back(p.head<2>());
    s.push_back(s.back()+ds);
  }
  if (points.size()<2) return best;
  const double cruise=std::min(cfg.limits.max_vel,cfg.nominal_speed);
  auto schedule=[&](double scale) -> Reference {
    return [&,scale](double t) -> Pose {
      const double dif=scale*cruise-start.speed;
      const double h=std::min(t,std::abs(dif)/cfg.limits.max_acc);
      const double v=start.speed+std::copysign(h*cfg.limits.max_acc,dif);
      const double distance=std::clamp(h*(start.speed+v)*0.5+(t-h)*v,0.,s.back());
      const size_t j=std::min<size_t>(s.size()-1,std::upper_bound(s.begin(),s.end(),distance)-s.begin());
      const Vec d=points[j]-points[j-1];
      return {points[j-1]+d*((distance-s[j-1])/(s[j]-s[j-1])),
              std::atan2(d.y(),d.x()),distance>=s.back()?0.:v};
    };
  };
  for (const Timing& timing:timings(cfg,frame,epoch,start,schedule,cfg.horizon)) {
    if (cfg.should_stop && cfg.should_stop()) {Result r; r.reason="deadline"; return r;}
    const double scale=timing.scale;
    const auto reference=schedule(scale);
    // Common hard gate. A filtered path must also have a legal nominal
    // timetable. Coarse steering increments overestimate reachable yaw.
    Settings nominal=cfg;
    nominal.level=1;
    auto r=evaluateTiming(nominal,frame,epoch,start,steering,reference,esdf,cfg.horizon,
                          cfg.step,false,.25,timing);
    if (r.valid && cfg.level>=2)
      r=evaluateTiming(cfg,frame,epoch,start,steering,reference,esdf,cfg.horizon,
                       std::min(0.02,cfg.step),true,.25,timing);
    if (!r.valid) {if (!best.valid) best=r;continue;}
    r.seconds+=std::max(0.,std::min(s.back(),cruise*cfg.horizon)-r.distance)/cruise;
    r.scale=scale;
    if (r.seconds<best.seconds) best=r;
  }
  return best;
}
}  // namespace fast_planner::spacetime
