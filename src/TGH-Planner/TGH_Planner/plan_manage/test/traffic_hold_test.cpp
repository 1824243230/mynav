#include <gtest/gtest.h>
#include <plan_manage/traffic.h>
#include <plan_manage/TimePlan.h>
#include <plan_manage/plan_container.hpp>
#include <plan_manage/planning_deadline.hpp>
#include <path_searching/risk_aware_path_selector.h>
#include <path_searching/kinodynamic_astar_2D.h>
#include <std_msgs/Bool.h>

namespace fast_planner {
TEST(TrafficHold, RetimingPreservesEntrySpeed) {
  ros::NodeHandle nh("~");
  Traffic traffic;
  traffic.init(nh,[](const spacetime::Vec&) {return 2.;});
  auto& c=traffic.cfg;
  c.uncertainty=c.safety_time=0.;
  c.barrier.k_mu=10.;
  c.barrier.alpha=40.;
  c.barrier.eps_d=.001;
  c.barrier.robot_radius=.04;
  auto obs=nh.advertise<dpcbf::ObstacleArray>("/dynamic/obstacles",1,true);
  auto odom=nh.advertise<nav_msgs::Odometry>("/odom_world",1,true);
  ros::Time::setNow(ros::Time(5.));
  nav_msgs::Odometry car;
  car.header.frame_id="world";
  car.header.stamp=ros::Time::now();
  car.pose.pose.orientation.w=1.;
  car.twist.twist.linear.x=1.;
  dpcbf::ObstacleArray tracks;
  tracks.header=car.header;
  tracks.obstacles.resize(2);
  for (auto& o:tracks.obstacles) {o.x=1.2; o.vy=1.; o.radius=.04;}
  tracks.obstacles[0].y=-1.2;
  tracks.obstacles[1].y=-2.1;
  odom.publish(car);
  obs.publish(tracks);
  for (int i=0;i<250 && !traffic.refresh();++i) ros::WallDuration(.005).sleep();
  ASSERT_TRUE(traffic.refresh());
  // At 1 m/s with 1.5 m/s² available the car stops around x=.33.
  c.limits.max_acc=1.5;
  EXPECT_TRUE(traffic.canFinishAt({.45,0.},.35));
  EXPECT_FALSE(traffic.canFinishAt({.9,0.},.35));
  EXPECT_FALSE(traffic.canFinishAt({.45,.4},.35));
  Eigen::MatrixXd pts=Eigen::MatrixXd::Zero(50,3);
  for (int i=0;i<50;++i) pts(i,0)=.1*(i-1);
  NonUniformBspline pos(pts,3,.1);
  pos.setPhysicalLimits(1.9,1.5);
  int accepted=0;
  auto validate=[&](NonUniformBspline& curve) {
    EXPECT_NEAR(curve.getDerivative().evaluateDeBoorT(0.).x(),1.,1.e-8);
    ++accepted;
    return true;
  };
  c.level=3;
  EXPECT_FALSE(traffic.retime(pos,1,validate));
  c.level=4;
  EXPECT_TRUE(traffic.retime(pos,1,validate));
  EXPECT_EQ(accepted,1);
}

TEST(TrafficHold, SelectVerifiedDetour) {
  ros::NodeHandle nh("~");
  Traffic traffic;
  traffic.init(nh,[](const spacetime::Vec&) {return 2.;});
  auto obs=nh.advertise<dpcbf::ObstacleArray>("/dynamic/obstacles",1,true);
  auto odom=nh.advertise<nav_msgs::Odometry>("/odom_world",1,true);
  auto update=[&](double stamp,double distance) {
    ros::Time::setNow(ros::Time(stamp));
    nav_msgs::Odometry car;
    car.header.frame_id="world";
    car.header.stamp=ros::Time::now();
    car.pose.pose.orientation.w=1.;
    car.twist.twist.linear.x=.3;
    dpcbf::ObstacleArray frame;
    frame.header=car.header;
    frame.obstacles.resize(1);
    frame.obstacles.front().x=distance;
    frame.obstacles.front().radius=.25;
    odom.publish(car);
    obs.publish(frame);
    for (int i=0;i<250;++i) {
      if (traffic.refresh() && traffic.observationTime()==stamp) break;
      ros::WallDuration(.005).sleep();
    }
    traffic.begin();
    ASSERT_EQ(traffic.observationTime(),stamp);
  };
  RiskAwarePathSelector selector;
  std::vector<PathSelectionCandidate> routes(4);
  for (size_t i=0;i<routes.size();++i) {
    auto& c=routes[i];
    c.path={{0,0,0},{2.,double(i),0},{4.,0,0}};
    c.topology_id=i+1;
    c.length=4.+i;
    c.risk=0.;
    c.is_keep=i==0;
  }
  int evaluations=0;
  update(10.,1.);
  selector.setTemporalEvaluator([&](uint64_t id,const auto& pts) {
    ++evaluations;
    // The short route intersects the object, the wider detour stays clear.
    return traffic.score(id,pts);
  },3);
  EXPECT_FALSE(selector.selectGuidePath(routes,0.,true).success);
  EXPECT_EQ(evaluations,3);
  update(11.,1.3);  // Enough room to steer into the wider detour.
  evaluations=0;
  selector.beginCycle();
  auto selected=selector.selectGuidePath(routes,0.,true);
  EXPECT_TRUE(selected.success);
  EXPECT_EQ(selected.best_index,2u);
  EXPECT_EQ(evaluations,3);

  // Take just the blocked route and the verified detour through the
  // same admission gate. Observe the real decision topic, including any
  // duplicate notification on a repeated submission.
  ros::CallbackQueue queue;
  nh.setCallbackQueue(&queue);
  std::vector<plan_manage::TimePlan> decisions;
  auto subscriber=nh.subscribe<plan_manage::TimePlan>("/planning/time_plan",8,
      [&](const plan_manage::TimePlan::ConstPtr& msg) {decisions.push_back(*msg);});
  for (int i=0;i<200 && !subscriber.getNumPublishers();++i) ros::WallDuration(.005).sleep();
  ASSERT_GT(subscriber.getNumPublishers(),0u);
  std::vector<PathSelectionCandidate> pair{routes[0],routes[2]};
  selector.beginCycle();
  const auto choice=selector.selectGuidePath(pair,0.,true);
  ASSERT_TRUE(choice.success);
  ASSERT_EQ(choice.best_index,1u);
  const auto& detour=pair[choice.best_index];
  Eigen::MatrixXd pts(23,3);
  for (int i=0;i<pts.rows();++i)
    pts.row(i)=(detour.path[1]*((i-1)/20.)).transpose();
  NonUniformBspline spline(pts,3,.2);
  spline.setPhysicalLimits(1.9,1.5);
  LocalTrajData candidate;
  candidate.traj_id_=10;
  ASSERT_TRUE(traffic.retime(spline,detour.topology_id,[&](auto& curve) {
    candidate.position_traj_=curve;
    candidate.duration_=curve.getTimeSum();
    candidate.velocity_traj_=curve.getDerivative();
    candidate.yaw_traj_=NonUniformBspline(Eigen::MatrixXd::Constant(23,1,M_PI/4.),3,.2);
    return traffic.verify(candidate);
  })) << traffic.reason();
  RollingUpdate gate;
  gate.start(1,9,11.,20.,.12);
  auto submit=[&] {
    if (!gate.submit(1,9,11.,20.01,traffic.verify(candidate),[] {return true;})) return false;
    traffic.report(candidate,10.);
    return true;
  };
  ASSERT_TRUE(submit());
  EXPECT_FALSE(submit());
  for (int i=0;i<20;++i) queue.callAvailable(ros::WallDuration(.005));
  ASSERT_EQ(decisions.size(),1u);
  EXPECT_EQ(decisions.front().path_id,detour.topology_id);
  EXPECT_EQ(decisions.front().traj_id,candidate.traj_id_);
}

TEST(TrafficHold, CommitOnlyValidatedPlan) {
  RollingUpdate gate;
  gate.start(3,9,10.,20.,.12);
  int commits=0;
  auto accept=[&] { ++commits; return true; };
  EXPECT_FALSE(gate.submit(3,9,10.02,20.02,false,accept));
  EXPECT_EQ(commits,0);
  gate.start(3,9,10.,20.,.12);
  EXPECT_TRUE(gate.submit(3,9,10.02,20.02,true,accept));
  EXPECT_FALSE(gate.submit(3,9,10.02,20.02,true,accept));
  EXPECT_EQ(commits,1);
}

TEST(TrafficHold, BrakeBeforeSearchDeadline) {
  struct SlowInput : ros::CallbackInterface {
    CallResult call() override {
      ros::Time::setNow(ros::Time::now()+ros::Duration(.050));
      return Success;
    }
  };
  ros::CallbackQueue queue;
  ros::NodeHandle nh("~deadline");
  nh.setCallbackQueue(&queue);
  std::vector<bool> received;
  auto subscriber=nh.subscribe<std_msgs::Bool>("dynamic_hold",16,
      [&](const std_msgs::Bool::ConstPtr& msg) { received.push_back(msg->data); });
  auto publisher=nh.advertise<std_msgs::Bool>("dynamic_hold",16,true);
  const auto until=ros::WallTime::now()+ros::WallDuration(2.);
  while (!publisher.getNumSubscribers() && ros::WallTime::now()<until)
    ros::WallDuration(.005).sleep();
  ASSERT_GT(publisher.getNumSubscribers(),0u);

  KinodynamicAstar2D planner;
  std::vector<Eigen::Vector3d> guide;
  for (int i=0;i<1024;++i) guide.emplace_back(.01*i,0.,0.);
  const auto now=[] {return ros::Time::now().toSec();};
  int run=0;
  for (const std::string event: {"HORIZON","APPROACH","CONTINUE"}) {
    ASSERT_TRUE(RollingUpdate::monitored(event));
    for (const std::string delay: {"unbounded","entry","search","paused","backlog"}) {
      SCOPED_TRACE(event+" "+delay);
      ros::Time::setNow(ros::Time(7.+run++));
      const double begin=now(), last_safe=begin+.075;
      double steady=11.;
      auto advance=[&](double dt) {
        steady+=dt;
        if (delay!="paused") ros::Time::setNow(ros::Time::now()+ros::Duration(dt));
      };
      RollingUpdate gate;
      gate.committed(1,2,begin+2.);
      if (event=="CONTINUE") {
        gate.start(1,2,begin-.2,steady-.2,.12);
        gate.resume(begin-.2,.2);
        ASSERT_TRUE(gate.retryDue(begin));
      }
      gate.start(1,2,begin,steady,.075);
      if (delay=="entry") advance(.032);  // Budget assessment consumed the entry reserve.
      int searches=0, polls=0, commits=0;
      auto work=[&](auto stop) {
        ++searches;
        if (delay=="backlog") {
          queue.addCallback(ros::CallbackInterfacePtr(new SlowInput));
          advance(.035);
          EXPECT_FALSE(stop());  // Search can finish, but queued callbacks cannot.
          return;
        }
        planner.reset();
        planner.setGuidePath(guide);
        const Eigen::Vector3d zero=Eigen::Vector3d::Zero();
        const int status=planner.searchUntil(zero,zero,zero,0.,guide.back(),zero,0.,true,[&] {
          ++polls;
          advance(.005);
          return stop();
        });
        EXPECT_EQ(status,KinodynamicAstar2D::TIMED_OUT);
        EXPECT_GT(polls,1);
      };
      double issued=-1.;
      auto emergency=[&] {
        gate.brake([&] {
          std_msgs::Bool hold;
          hold.data=true;
          publisher.publish(hold);
          issued=now();
        });
      };
      const auto wall=[&] {return steady;};
      const bool deferred=delay=="unbounded" ?
          gate.dispatch(now,wall,work,emergency,std::numeric_limits<double>::infinity()) :
          gate.dispatch(now,wall,work,emergency);
      EXPECT_FALSE(deferred);
      EXPECT_EQ(searches,delay=="unbounded" || delay=="entry" ? 0 : 1);
      EXPECT_FALSE(gate.pending);
      EXPECT_FALSE(gate.canContinue(1,2,now(),.2,.4));
      EXPECT_FALSE(gate.submit(1,2,now(),steady,true,[&] {++commits; return true;}));
      EXPECT_EQ(commits,0);
      EXPECT_GE(issued,begin);
      EXPECT_LE(issued,last_safe);
      EXPECT_LE(steady-11.,.075);
      RecordProperty(event+"_"+delay,"issued="+std::to_string(issued)+
                                     " deadline="+std::to_string(last_safe));
      // A queued input can delay receipt beyond the deadline. Time publication.
      const auto timeout=ros::WallTime::now()+ros::WallDuration(.5);
      while (received.size()<size_t(run) && ros::WallTime::now()<timeout)
        queue.callAvailable(ros::WallDuration(.01));
      ASSERT_EQ(received.size(),size_t(run));
      EXPECT_TRUE(received.back());
      if (delay=="backlog") { EXPECT_GT(now(),last_safe); }
    }
  }
}

TEST(TrafficHold, DispatchDefersCommitForFreshInput) {
  RollingUpdate gate;
  gate.start(1,2,7.,11.,.075);
  int searches=0, commits=0;
  ASSERT_TRUE(gate.dispatch([] {return 7.01;},[] {return 11.01;},[&](auto stop) {
    ++searches;
    EXPECT_FALSE(stop());
  },[] {FAIL()<<"unexpected hold";}));
  EXPECT_EQ(searches,1);
  ASSERT_TRUE(gate.pending);
  auto commit=[&] {++commits; return true;};
  EXPECT_FALSE(gate.submit(2,2,7.02,11.02,true,commit));
  EXPECT_FALSE(gate.submit(1,2,7.02,11.02,false,commit));
  EXPECT_EQ(commits,0);
  EXPECT_TRUE(gate.submit(1,2,7.02,11.02,true,commit));
  EXPECT_EQ(commits,1);
}

TEST(TrafficHold, CallbackBacklogCannotPostponeBraking) {
  // Return after 30 ms of a 75 ms budget. The next main-queue callback
  // would arrive too late. An independent monitor must request braking.
  RollingUpdate cycle;
  BrakeWatchdog watch;
  const auto clock=[] {return RollingUpdate::wall();};
  const double begin=clock();
  cycle.start(1,2,begin,begin,.075);
  std::atomic<int> holds{0};
  watch.arm(cycle,clock,[&] {++holds;});
  const bool queued=cycle.dispatch(clock,clock,[](auto) {
    ros::WallDuration(.030).sleep();
  },[] {});
  EXPECT_TRUE(queued);
  ros::WallDuration(.060).sleep();
  const auto issued=watch.disarm();
  EXPECT_EQ(holds,1);
  EXPECT_GT(issued,begin);
  EXPECT_LE(issued,cycle.deadline);
  EXPECT_FALSE(cycle.submit(1,2,clock(),clock(),true,[] {return true;}));
  cycle.start(1,2,clock(),clock(),.075);
  watch.arm(cycle,clock,[&] {++holds;});
  EXPECT_LT(watch.disarm(),0.);
  EXPECT_EQ(holds,1);
}

TEST(TrafficHold, GuardBeforeBrakeAssessment) {
  RollingUpdate gate;
  double t=1797060610.249499;
  gate.start(1,2,t,10.,.010);
  int probes=0;
  EXPECT_FALSE(gate.assess(t,10.,[&] {++probes; return .12;}));
  EXPECT_EQ(probes,0);
  gate.start(1,2,t,10.,.12);
  EXPECT_TRUE(gate.assess(t,10.,[] {return .12;}));
  EXPECT_TRUE(gate.fullBudget());
  gate.resume(t,.2);
  EXPECT_TRUE(gate.interruptsRetry("SAFETY"));
  EXPECT_TRUE(gate.interruptsRetry("TRG_INVALID"));
  EXPECT_FALSE(gate.interruptsRetry("CONTINUE"));
  gate.brake([] {});
  EXPECT_FALSE(gate.interruptsRetry("SAFETY"));

  BrakeWatchdog watch;
  const auto clock=[] {return RollingUpdate::wall();};
  const double start=clock();
  gate.start(1,2,start,start,.12);
  std::atomic<int> holds{0};
  ASSERT_TRUE(gate.assess(clock(),clock(),[&] {
    watch.arm(gate,clock,[&] {++holds;},.008);
    ros::WallDuration(.045).sleep();
    return .030;
  }));
  EXPECT_EQ(holds,1);
  EXPECT_LE(watch.disarm(),gate.deadline);
  EXPECT_FALSE(gate.fullBudget());
}

TEST(TrafficHold, RejectObsoleteOrLatePlan) {
  for (int test=0;test<5;++test) {
    RollingUpdate gate;
    gate.start(4,30,10.,80.,.12);
    bool called=false;
    EXPECT_FALSE(gate.submit(test==0?5:4,test==1?31:30,
        test==2?10.13:test==3?9.9:10.05,test==4?80.14:80.05,
        true,[&] {called=true; return true;}));
    EXPECT_FALSE(called);
  }
}

TEST(TrafficHold, RecertifyOnce) {
  RollingUpdate gate;
  gate.committed(4,30,12.);
  EXPECT_FALSE(gate.canContinue(4,30,11.8,.2,.4));
  EXPECT_FALSE(gate.canContinue(5,30,10.,.2,.4));
  EXPECT_FALSE(gate.canContinue(4,31,10.,.2,.4));
  ASSERT_TRUE(gate.canContinue(4,30,10.,.2,.4));
  gate.start(4,30,10.,80.,.12);
  gate.resume(10.,.2);
  EXPECT_TRUE(gate.retryPending());
  EXPECT_NEAR(gate.retryCutoff(),10.32,1e-8);
  gate.start(4,30,10.23,80.23,.12);
  EXPECT_NEAR(gate.deadline,10.32,1e-8);
  EXPECT_FALSE(gate.retryDue(10.19));
  EXPECT_TRUE(gate.retryDue(10.20));
  EXPECT_FALSE(gate.canContinue(4,30,10.2,.2,.4));
  gate.start(4,30,10.2,80.27,.12);
  EXPECT_FALSE(gate.permits(10.22,80.34,0.));
  EXPECT_LE(gate.deadline,10.25+1e-8);
  gate.committed(4,31,12.4);
  EXPECT_FALSE(gate.retryDue(10.40));
  EXPECT_TRUE(gate.canContinue(4,31,10.4,.2,.4));
}

TEST(TrafficHold, BrakeAndWaitBeforeRetry) {
  const auto next=RollingUpdate::retryAfterFailure(10.,10.04,.25,true);
  EXPECT_FALSE(RollingUpdate::retryReady(10.25,next,true,0.,.05));
  EXPECT_TRUE(RollingUpdate::retryReady(10.29,next,true,0.,.05));
  EXPECT_DOUBLE_EQ(RollingUpdate::retryAfterFailure(10.,10.04,.25,false),10.25);
  EXPECT_FALSE(RollingUpdate::retryReady(10.249,10.25,true,.01,.05));
  EXPECT_FALSE(RollingUpdate::retryReady(10.25,10.25,true,.051,.05));
  EXPECT_TRUE(RollingUpdate::retryReady(10.25,10.25,true,.05,.05));
}

TEST(TrafficHold, YieldWithoutDelay) {
  EXPECT_FALSE(RollingUpdate::monitored("YIELD"));
  EXPECT_FALSE(RollingUpdate::monitored("WINDOW"));
  EXPECT_FALSE(RollingUpdate::monitored("INFEASIBLE"));
  EXPECT_FALSE(RollingUpdate::monitored("RESERVE"));
  RollingUpdate gate;
  gate.start(2,3,4.,6.,.12);
  gate.brake([]{});
  EXPECT_FALSE(gate.submit(2,3,4.01,6.01,true,[] {return true;}));
}

TEST(TrafficHold, StaleOverridesForecast) {
  ros::NodeHandle nh("~");
  Traffic traffic;
  traffic.init(nh,[](const spacetime::Vec&) {return 2.;});
  LocalTrajData empty;
  empty.duration_=0.;
  EXPECT_EQ(traffic.inspect(empty,.1),"STALE");
  auto obs=nh.advertise<dpcbf::ObstacleArray>("/dynamic/obstacles",1,true);
  auto odom=nh.advertise<nav_msgs::Odometry>("/odom_world",1,true);
  auto forecast=nh.advertise<dpcbf::Forecast>("/dynamic/forecast",1,true);
  nav_msgs::Odometry car;
  car.header.frame_id="world";
  car.pose.pose.orientation.w=1.;
  dpcbf::ObstacleArray objects;
  objects.obstacles.resize(1);
  auto& track=objects.obstacles.front();
  track.x=3.;
  track.radius=.3;
  dpcbf::Forecast future;
  future.count=1;
  future.step=.1;
  future.samples.resize(66,track);
  for (int step=0;step<=4;++step) {
    ros::Time::setNow(ros::Time(40.+step));
    car.header.stamp=ros::Time::now();
    future.header=objects.header=car.header;
    // A return in the script confirms that it was actually consumed.
    for (int i=0;i<=65;++i) future.samples[i].x=3.-std::min(i,30)*.1;
    forecast.publish(future);
    if (step!=1) odom.publish(car);
    if (step!=3) obs.publish(objects);
    if (step%2==0) {
      for (int j=0;j<200;++j) {
        ros::WallDuration(.003).sleep();
        if (traffic.refresh() && !traffic.waitClear()) break;
      }
      ASSERT_TRUE(traffic.refresh());
      EXPECT_FALSE(traffic.waitClear());
      continue;
    }
    ros::WallDuration(.03).sleep();
    EXPECT_EQ(traffic.inspect(empty,0.),"STALE");
    RollingUpdate cycle;
    cycle.start(1,2,40.+step,20.,.1);
    bool published=false,held=false;
    if (!cycle.submit(1,2,40.+step,20.,traffic.verify(empty),
                      [&] {published=true;return true;}))
      cycle.brake([&] {held=true;});
    EXPECT_FALSE(published);
    EXPECT_TRUE(held);
  }
}

TEST(TrafficHold, RecertificationRequiresLiveMapAndIdentity) {
  ros::NodeHandle nh("~");
  Traffic traffic;
  double obstacle=20.;
  traffic.init(nh,[&](const spacetime::Vec& p) {return p.x()<obstacle?3.:0.;});
  auto odom=nh.advertise<nav_msgs::Odometry>("/odom_world",1,true);
  auto obs=nh.advertise<dpcbf::ObstacleArray>("/dynamic/obstacles",1,true);
  ros::Time::setNow(ros::Time(30.));
  nav_msgs::Odometry car;
  car.header.frame_id="world";
  car.header.stamp=ros::Time::now();
  car.pose.pose.orientation.w=1.;
  car.twist.twist.linear.x=1.;
  dpcbf::ObstacleArray snapshot;
  snapshot.header=car.header;
  odom.publish(car);
  obs.publish(snapshot);
  for (int i=0;i<250 && !traffic.refresh();++i) ros::WallDuration(.005).sleep();
  ASSERT_TRUE(traffic.refresh());
  Eigen::MatrixXd pts=Eigen::MatrixXd::Zero(44,3);
  for (int i=0;i<44;++i) pts(i,0)=.1*(i-1);
  LocalTrajData plan;
  plan.traj_id_=4;
  plan.position_traj_=NonUniformBspline(pts,3,.1);
  plan.position_traj_.setPhysicalLimits(1.9,1.5);
  plan.duration_=plan.position_traj_.getTimeSum();
  plan.start_time_=car.header.stamp;
  plan.velocity_traj_=plan.position_traj_.getDerivative();
  Eigen::MatrixXd yaw=Eigen::MatrixXd::Zero(44,1);
  plan.yaw_traj_=NonUniformBspline(yaw,3,.1);
  const std::vector<Eigen::Vector3d> route{{0,0,0},{4.,0,0}};
  traffic.begin();
  traffic.score(7,route);
  ASSERT_TRUE(traffic.retime(plan.position_traj_,7,[&](auto&) {return traffic.verify(plan);}));
  traffic.report(plan,1.);
  ASSERT_TRUE(traffic.recertify(plan));
  EXPECT_DOUBLE_EQ(traffic.brakeBudget(plan),.12);
  // The same submit gate used by the FSM must not release on a rejected
  // candidate. First obstruct only its braking tail, then its geometry.
  int publications=0, releases=0;
  auto submit=[&](double wall) {
    obstacle=wall;
    LocalTrajData candidate=plan;
    candidate.traj_id_=5;
    RollingUpdate cycle;
    cycle.start(1,plan.traj_id_,30.,20.,.12);
    return cycle.submit(1,plan.traj_id_,30.01,20.01,traffic.verify(candidate),[&] {
      ++publications;
      ++releases;
      return true;
    });
  };
  EXPECT_FALSE(submit(2.55));
  EXPECT_EQ(traffic.reason(),"no_stop_tail");
  EXPECT_FALSE(submit(.4));
  EXPECT_EQ(traffic.reason(),"static");
  EXPECT_EQ(publications,0);
  EXPECT_EQ(releases,0);
  EXPECT_TRUE(submit(20.));
  EXPECT_EQ(publications,1);
  EXPECT_EQ(releases,1);
  // A fresh empty dynamic snapshot must not bypass a static wall.
  obstacle=.39;
  EXPECT_GT(traffic.brakeBudget(plan),0.);
  EXPECT_LT(traffic.brakeBudget(plan),.08);
  EXPECT_FALSE(traffic.recertify(plan));
  obstacle=20.;
  traffic.begin();
  traffic.score(8,route);
  EXPECT_FALSE(traffic.recertify(plan));
  traffic.score(7,{{0,0,0},{4.,.4,0}});
  EXPECT_FALSE(traffic.recertify(plan));
  EXPECT_EQ(traffic.committedGuide(),route);
  traffic.score(7,route);
  ASSERT_TRUE(traffic.recertify(plan));
  EXPECT_EQ(plan.traj_id_,4);
  EXPECT_EQ(plan.start_time_,car.header.stamp);
  plan.start_time_=ros::Time(26.5);
  EXPECT_FALSE(traffic.recertify(plan));
  plan.start_time_=ros::Time(29.);
  EXPECT_EQ(traffic.inspect(plan,1.),"LATE");
  EXPECT_FALSE(traffic.recertify(plan));
  plan.start_time_=ros::Time(30.);
  // Current braking stops near x=.33, the next braking position x=.63
  // intersects this crossing. A moving transit also intersects it.
  snapshot.obstacles.resize(1);
  auto& track=snapshot.obstacles.front();
  track.x=1.3;
  track.y=-2.;
  track.vy=1.1;
  track.radius=.3;
  obs.publish(snapshot);
  for (int i=0;i<100;++i) {
    ros::WallDuration(.002).sleep();
    if (traffic.inspect(plan,0.)=="YIELD") break;
  }
  EXPECT_TRUE(traffic.waitClear());
  EXPECT_EQ(traffic.inspect(plan,0.),"YIELD");
  EXPECT_FALSE(traffic.recertify(plan));
  // The rolling prefix remains clear but a delayed crossing at the goal
  // rules out both a new departure and renewal of the old trajectory.
  auto forecast=nh.advertise<dpcbf::Forecast>("/dynamic/forecast",1,true);
  track.x=4.;
  track.y=-3.;
  track.vy=0.;
  dpcbf::Forecast future;
  future.header=snapshot.header;
  future.count=1;
  future.step=.1;
  for (int i=0;i<=65;++i) {
    auto o=track;
    o.y+=std::max(0.,.1*i-3.);
    o.vy=i>30?1.:0.;
    future.samples.push_back(o);
  }
  obs.publish(snapshot);
  forecast.publish(future);
  for (int i=0;i<250;++i) {
    ros::WallDuration(.002).sleep();
    if (traffic.refresh() && traffic.unsafeArrival({4.,0.})) break;
  }
  ASSERT_TRUE(traffic.unsafeArrival({4.,0.}));
  ASSERT_TRUE(traffic.inspect(plan,0.).empty());
  EXPECT_FALSE(traffic.recertify(plan));
  EXPECT_EQ(traffic.reason(),"occupied_goal");
  ros::Time::setNow(ros::Time(31.));
  EXPECT_FALSE(traffic.recertify(plan));
}

TEST(TrafficHold, PreserveGuardAndLowerLevels) {
  Traffic traffic;
  for (int level=0;level<=4;++level) {
    traffic.cfg.level=level;
    EXPECT_EQ(traffic.allowUpdate(false,false,false),level==4);
    EXPECT_FALSE(traffic.allowUpdate(true,false,false));
    EXPECT_FALSE(traffic.allowUpdate(false,true,false));
    EXPECT_FALSE(traffic.allowUpdate(false,false,true));
  }
}

TEST(TrafficHold, DifferentialRestartNeedsControlReserve) {
  ros::NodeHandle nh("~");
  Traffic traffic;
  traffic.init(nh,[](const spacetime::Vec&) {return 3.;});
  traffic.cfg.limits.bicycle=false;
  traffic.cfg.barrier.yaw_rate_weight=100.;
  auto odom=nh.advertise<nav_msgs::Odometry>("/odom_world",1,true);
  auto obs=nh.advertise<dpcbf::ObstacleArray>("/dynamic/obstacles",1,true);
  nav_msgs::Odometry car;
  car.header.frame_id="world";
  car.pose.pose.orientation.w=1.;
  dpcbf::ObstacleArray objects;
  auto update=[&](double stamp) {
    ros::Time::setNow(ros::Time(stamp));
    objects.header=car.header;
    objects.header.stamp=car.header.stamp=ros::Time::now();
    obs.publish(objects);
    odom.publish(car);
    for (int i=0;i<200;++i) {
      if (traffic.refresh() && traffic.observationTime()==stamp) return;
      ros::WallDuration(.005).sleep();
    }
    FAIL() << "No fresh snapshot";
  };
  objects.obstacles.resize(1);
  objects.obstacles.front().x=1.5;
  objects.obstacles.front().y=-1.;
  objects.obstacles.front().radius=.3;
  update(55.);
  ASSERT_TRUE(traffic.waitClear());
  // x=.35 t², starting at rest on a clear straight segment. This object
  // is outside the swept circle but exhausts the filter correction budget.
  Eigen::MatrixXd points=Eigen::MatrixXd::Zero(29,3);
  for (int i=0;i<29;++i) points(i,0)=.0035*((i-1)*(i-1)-1./3.);
  LocalTrajData trial;
  trial.position_traj_=NonUniformBspline(points,3,.1);
  trial.velocity_traj_=trial.position_traj_.getDerivative();
  trial.duration_=trial.position_traj_.getTimeSum();
  Eigen::MatrixXd yaw=Eigen::MatrixXd::Zero(29,1);
  trial.yaw_traj_=NonUniformBspline(yaw,3,.1);
  traffic.cfg.level=3;
  ASSERT_TRUE(traffic.verify(trial));
  traffic.cfg.level=4;
  EXPECT_FALSE(traffic.verify(trial));
  EXPECT_EQ(traffic.reason(),"restart_reserve");
  objects.obstacles.clear();
  update(56.);
  EXPECT_TRUE(traffic.verify(trial));

  // A Twist restart diverged by 0.57 rad before the position check
  // noticed. Exercise the earlier part of the divergence on a straight.
  const double yaw_error=.12;
  car.pose.pose.orientation.w=std::cos(yaw_error/2.);
  car.pose.pose.orientation.z=std::sin(yaw_error/2.);
  car.pose.pose.position.x=.35*.9*.9;
  car.twist.twist.linear.x=.63*std::cos(yaw_error);
  car.twist.twist.linear.y=.63*std::sin(yaw_error);
  car.twist.twist.angular.z=.7;
  update(57.);
  EXPECT_EQ(traffic.inspect(trial,.9),"YIELD");
  traffic.cfg.limits.bicycle=true;
  EXPECT_TRUE(traffic.inspect(trial,.9).empty());
  traffic.cfg.limits.bicycle=false;
  car.twist.twist.angular.z=-.5;
  update(58.);
  EXPECT_TRUE(traffic.inspect(trial,.9).empty());
}

TEST(TrafficHold, TwistHoldProtectsImmediateAndBrakingPositions) {
  spacetime::Settings c;
  c.level=4;
  c.limits.max_acc=1.5;
  c.limits.bicycle=false;
  spacetime::Frame f;
  f.stamp=60.;
  const spacetime::State moving{{0.,0.},0.,1.8};
  f.tracks.push_back({{0.,-2.},{0.,1.},.25});
  // At t=2 the coast would be clear, but a held Twist is already zero.
  EXPECT_FALSE(spacetime::canWait(c,f,60.,moving,0.,{}));
  c.level=3;
  EXPECT_TRUE(spacetime::canWait(c,f,60.,moving,0.,{}));
  c.level=4;
  f.tracks.front().position.x()=1.08;
  EXPECT_FALSE(spacetime::canWait(c,f,60.,moving,0.,{}));
  f.tracks.clear();
  spacetime::Vec stopped;
  ASSERT_TRUE(spacetime::canWait(c,f,60.,moving,0.,{},0.,&stopped));
  EXPECT_NEAR(stopped.norm(),0.,1e-9);
}

TEST(TrafficHold, RestartScreensNextCrossingAndAcceleratingReturn) {
  ros::NodeHandle nh("~");
  Traffic traffic;
  traffic.init(nh,[](const spacetime::Vec&) {return 3.;});
  traffic.cfg.limits.max_vel=1.9;
  traffic.cfg.limits.max_acc=1.5;
  auto obs=nh.advertise<dpcbf::ObstacleArray>("/dynamic/obstacles",1,true);
  auto odom=nh.advertise<nav_msgs::Odometry>("/odom_world",1,true);
  auto forecast=nh.advertise<dpcbf::Forecast>("/dynamic/forecast",1,true);
  ros::Time::setNow(ros::Time(58.));
  nav_msgs::Odometry car;
  car.header.frame_id="world";
  car.header.stamp=ros::Time::now();
  car.pose.pose.orientation.w=1.;
  dpcbf::ObstacleArray tracks;
  tracks.header=car.header;
  tracks.obstacles.resize(2);
  for (auto& o:tracks.obstacles) {o.radius=.3; o.y=-3.;}
  tracks.obstacles[0].x=4.;
  tracks.obstacles[1].x=8.;
  dpcbf::Forecast future;
  future.header=car.header;
  future.step=.1;
  future.count=2;
  for (int i=0;i<=65;++i) {
    auto returning=tracks.obstacles[0], crossing=tracks.obstacles[1];
    const double t=std::max(0.,.1*i-6.);
    returning.y+=.125*t*t;
    returning.vy=.25*t;
    crossing.y+=std::max(0.,.1*i-2.);
    crossing.vy=i>20?1.:0.;
    future.samples.push_back(returning);
    future.samples.push_back(crossing);
  }
  obs.publish(tracks);
  odom.publish(car);
  forecast.publish(future);
  for (int i=0;i<250;++i) {
    ros::WallDuration(.002).sleep();
    if (traffic.refresh() && traffic.occupiedSoon({8.,0.},5.5)) break;
  }
  ASSERT_TRUE(traffic.refresh());
  ASSERT_TRUE(traffic.waitClear());
  ASSERT_TRUE(traffic.occupiedSoon({8.,0.},5.5));
  EXPECT_TRUE(traffic.unsafeArrival({8.,0.}));
  EXPECT_TRUE(traffic.unsafeArrival({4.,-.9}));
  // The remote return falls beyond a full rolling preview plus a
  // retry. Do not extrapolate acceleration indefinitely.
  EXPECT_FALSE(traffic.unsafeArrival({4.,0.}));
  EXPECT_FALSE(traffic.unsafeArrival({6.,0.}));
  EXPECT_FALSE(traffic.unsafeArrival({4.,-5.}));
  // Reversing direction to a distant goal requires a new approach. Do
  // not infer a conflict solely from extrapolation beyond the forecast.
  // Actual predicted occupancy and nearby return legs still veto it.
  car.pose.pose.orientation.w=0.;
  car.pose.pose.orientation.z=1.;
  odom.publish(car);
  for (int i=0;i<100;++i) {
    ros::WallDuration(.002).sleep();
    if (traffic.refresh() && !traffic.unsafeArrival({4.,-.9})) break;
  }
  ASSERT_TRUE(traffic.refresh());
  EXPECT_FALSE(traffic.unsafeArrival({4.,-.9}));
  EXPECT_TRUE(traffic.unsafeArrival({8.,0.}));
  car.pose.pose.position.x=1.5;
  odom.publish(car);
  for (int i=0;i<100;++i) {
    ros::WallDuration(.002).sleep();
    if (traffic.refresh() && traffic.unsafeArrival({4.,-.9})) break;
  }
  EXPECT_TRUE(traffic.unsafeArrival({4.,-.9}));
}

TEST(TrafficHold, ReversalComparesExistingDubinsTurns) {
  double start[3]={0.,0.,0.}, end[3]={-4.,-.05,M_PI};
  DubinsPath::DubinsPath route;
  ASSERT_EQ(DubinsPath::dubins_init(start,end,.5,&route),EDUBOK);
  const double shortest=DubinsPath::dubins_path_length(&route);
  ASSERT_TRUE(route.type==RSR || route.type==RSL);
  EXPECT_FALSE(KinodynamicAstar2D::preferTurn(route,{-4.,-.05,M_PI},0.));
  EXPECT_FALSE(KinodynamicAstar2D::preferTurn(route,{-4.,-.05,M_PI},-.5));
  ASSERT_TRUE(KinodynamicAstar2D::preferTurn(route,{-4.,-.05,M_PI},.5));
  EXPECT_TRUE(route.type==LSL || route.type==LSR);
  const double length=DubinsPath::dubins_path_length(&route);
  EXPECT_LE(length,shortest+.5);
  double actual[3];
  ASSERT_EQ(DubinsPath::dubins_path_sample(&route,length-1e-7,actual),EDUBOK);
  for (int j=0;j<3;++j) EXPECT_NEAR(actual[j],end[j],1.e-5);
}

TEST(TrafficHold, ExitNeedsObservedCrossingAndFreeCorridor) {
  ros::NodeHandle nh("~");
  Traffic traffic;
  bool blocked=false;
  traffic.init(nh,[&](const spacetime::Vec& p){return blocked && p.x()>11.2 ? 0. : 3.;});
  auto obs=nh.advertise<dpcbf::ObstacleArray>("/dynamic/obstacles",1);
  auto odom=nh.advertise<nav_msgs::Odometry>("/odom_world",1);
  auto forecast=nh.advertise<dpcbf::Forecast>("/dynamic/forecast",1);
  auto deadline=ros::WallTime::now()+ros::WallDuration(5.);
  while ((!obs.getNumSubscribers() || !odom.getNumSubscribers() || !forecast.getNumSubscribers())
         && ros::WallTime::now()<deadline)
    ros::WallDuration(.01).sleep();
  ASSERT_TRUE(obs.getNumSubscribers() && odom.getNumSubscribers());
  nav_msgs::Odometry car;
  car.pose.pose.orientation.w=1.;
  car.pose.pose.position.x=10.99;
  car.pose.pose.position.y=.03;
  dpcbf::ObstacleArray objects;
  objects.header.frame_id="world";
  objects.obstacles.resize(1);
  auto& track=objects.obstacles.front();
  track.radius=.3;
  // One observed diagonal pass, followed by a pause. A new observation
  // every 100 ms keeps the rolling history valid under simulated time.
  for (int i=0;i<=48;++i) {
    ros::Time::setNow(ros::Time(10.+.1*i));
    objects.header.stamp=ros::Time::now();
    car.header=objects.header;
    track.x=10.4+.7*std::min(1.,i/32.);
    track.y=-.1*std::min(i,32);
    track.vx=i<32?.21875:0.;
    track.vy=i<32?-1.:0.;
    odom.publish(car);
    obs.publish(objects);
    for (int j=0;j<100;++j) {
      ros::WallDuration(.002).sleep();
      if (traffic.refresh() && traffic.observationTime()==objects.header.stamp.toSec()) break;
    }
    ASSERT_DOUBLE_EQ(traffic.observationTime(),objects.header.stamp.toSec());
  }
  LocalTrajData plan;
  plan.traj_id_=5;
  plan.start_time_=ros::Time(13.);
  Eigen::MatrixXd pts(12,3);
  for (int i=0;i<pts.rows();++i) pts.row(i)<<9.+.5*i,.03,.1;
  plan.position_traj_=NonUniformBspline(pts,3,.5);
  plan.start_pos_=plan.position_traj_.evaluateDeBoorT(0.);
  plan.duration_=plan.position_traj_.getTimeSum();
  const spacetime::Vec goal(19,0);
  ASSERT_TRUE(traffic.waitClear());  // The instantaneous prediction alone misses a return.
  EXPECT_FALSE(traffic.clearCrossing(plan,{7,0}));
  blocked=true;
  EXPECT_FALSE(traffic.clearCrossing(plan,goal));
  EXPECT_EQ(plan.traj_id_,5);
  blocked=false;
  ASSERT_TRUE(traffic.clearCrossing(plan,goal));
  EXPECT_EQ(plan.traj_id_,6);
  EXPECT_EQ(plan.start_time_,ros::Time::now());
  EXPECT_NEAR(plan.start_pos_.x(),10.99,1.e-6);
  EXPECT_NEAR(plan.position_traj_.evaluateDeBoorT(plan.duration_).x(),11.34,1.e-6);
  EXPECT_NEAR(plan.velocity_traj_.evaluateDeBoorT(plan.duration_).norm(),0.,1.e-6);
  ros::Time::setNow(ros::Time(16.));
  EXPECT_FALSE(traffic.clearCrossing(plan,goal));

  // A subsequent goal replaced the old route. Stopping here will become
  // unsafe after the ordinary 2.4 s horizon. Only reverse is free.
  LocalTrajData no_route;
  blocked=true;
  track.x=10.99;
  track.y=-3.;
  dpcbf::Forecast prediction;
  prediction.step=0.1;
  prediction.count=1;
  prediction.header=objects.header;
  prediction.header.stamp=ros::Time::now();
  for (int i=0;i<=65;++i) {
    auto o=track;
    o.y+=std::max(0.,0.1*i-2.);
    o.vy=i>20?1.:0.;
    prediction.samples.push_back(o);
  }
  objects.header=car.header=prediction.header;
  odom.publish(car);
  obs.publish(objects);
  forecast.publish(prediction);
  for (int i=0;i<100;++i) {
    ros::WallDuration(.002).sleep();
    if (traffic.refresh() && !traffic.waitClear()) break;
  }
  ASSERT_TRUE(traffic.refresh());
  ASSERT_FALSE(traffic.waitClear());
  EXPECT_TRUE(traffic.occupiedSoon({10.99,.03},5.5));
  EXPECT_FALSE(traffic.canFinishAt({10.99,.03},.35));
  ASSERT_TRUE(traffic.clearCrossing(no_route,{10.99,0.03}));
  EXPECT_TRUE(traffic.exitSafe(no_route,0.));
  EXPECT_LT(no_route.position_traj_.evaluateDeBoorT(no_route.duration_).x(),10.);
  EXPECT_NEAR(no_route.yaw_traj_.evaluateDeBoorT(0.5).x(),0.,1e-6);
  EXPECT_LT(no_route.velocity_traj_.evaluateDeBoorT(0.6).x(),0.);
  ros::Time::setNow(ros::Time(16.35));
  LocalTrajData stale;
  EXPECT_EQ(traffic.inspect(stale,0.),"STALE");
  // The car is now clear but a short approach would end on a return leg.
  blocked=false;
  track.x=12.39;
  for (auto& o:prediction.samples) o.x=track.x;
  prediction.header.stamp=objects.header.stamp=car.header.stamp=ros::Time::now();
  odom.publish(car);
  obs.publish(objects);
  forecast.publish(prediction);
  for (int i=0;i<100;++i) {
    ros::WallDuration(.002).sleep();
    if (traffic.refresh() && traffic.unsafeArrival({12.39,.03})) break;
  }
  ASSERT_TRUE(traffic.waitClear());
  EXPECT_TRUE(traffic.unsafeArrival({12.39,.03}));
  EXPECT_FALSE(traffic.unsafeArrival({10.,.03}));
  // The crossing starts just beyond the last forecast sample, still
  // within one reaction and braking interval of a moving vehicle.
  ros::Time::setNow(ros::Time(16.45));
  track.x=14.99;
  for (int i=0;i<=65;++i) {
    auto& o=prediction.samples[i];
    o.x=track.x;
    o.y=-3.+std::max(0.,.1*i-5.);
    o.vy=i>50?1.:0.;
  }
  prediction.header.stamp=objects.header.stamp=car.header.stamp=ros::Time::now();
  odom.publish(car);
  obs.publish(objects);
  forecast.publish(prediction);
  for (int i=0;i<100;++i) {
    ros::WallDuration(.002).sleep();
    if (traffic.refresh() && traffic.unsafeArrival({14.99,.03})) break;
  }
  EXPECT_TRUE(traffic.unsafeArrival({14.99,.03}));
  EXPECT_FALSE(traffic.unsafeArrival({12.39,.03}));
  // A stale forecast must not take precedence over a newer live snapshot.
  ros::Time::setNow(ros::Time(16.85));
  track.x=10.99;
  blocked=true;
  objects.header.stamp=car.header.stamp=ros::Time::now();
  odom.publish(car);
  obs.publish(objects);
  for (int i=0;i<100 && !traffic.refresh();++i) ros::WallDuration(.002).sleep();
  ASSERT_TRUE(traffic.refresh());
  EXPECT_TRUE(traffic.waitClear());

  // A vehicle catching up from behind sweeps every straight refuge. A
  // turn can clear the lane even without the simulator forecast.
  ros::Time::setNow(ros::Time(18.));
  objects.header.stamp=car.header.stamp=ros::Time::now();
  track.x=7.99;
  track.y=.03;
  track.vx=1.;
  track.vy=0.;
  blocked=false;
  odom.publish(car);
  obs.publish(objects);
  for (int i=0;i<100;++i) {
    ros::WallDuration(.002).sleep();
    if (traffic.refresh() && traffic.observationTime()==18.) break;
  }
  ASSERT_DOUBLE_EQ(traffic.observationTime(),18.);
  ASSERT_FALSE(traffic.waitClear());
  ASSERT_TRUE(traffic.clearCrossing(no_route,goal));
  const auto end=no_route.position_traj_.evaluateDeBoorT(no_route.duration_);
  EXPECT_GT(std::abs(end.y()-.03),.9);
  EXPECT_TRUE(traffic.exitSafe(no_route,0.));

  // A newly occupied part of a committed exit must invalidate it, even
  // though the original navigation goal has not changed.
  blocked=true;
  EXPECT_FALSE(traffic.exitSafe(no_route,0.));
  blocked=false;
  ros::Time::setNow(ros::Time(18.5));
  EXPECT_FALSE(traffic.exitSafe(no_route,0.5));

  // The short forward exit would land on a recently observed turnaround.
  // Both directions are open now. Prefer the less exposed rear position.
  for (int i=0;i<2;++i) {
    ros::Time::setNow(ros::Time(20.+.1*i));
    objects.header.stamp=car.header.stamp=ros::Time::now();
    track.x=i?10.99:12.09;
    track.y=i?-3.:.03;
    track.vx=0.;
    track.vy=i?0.55:0.;
    odom.publish(car);
    obs.publish(objects);
    for (int j=0;j<100;++j) {
      ros::WallDuration(.002).sleep();
      if (traffic.refresh() && traffic.observationTime()==objects.header.stamp.toSec()) break;
    }
    ASSERT_DOUBLE_EQ(traffic.observationTime(),objects.header.stamp.toSec());
  }
  ASSERT_FALSE(traffic.waitClear());
  ASSERT_TRUE(traffic.clearCrossing(no_route,goal));
  EXPECT_LT(no_route.position_traj_.evaluateDeBoorT(no_route.duration_).x(),10.0);
}
}  // namespace fast_planner

int main(int argc,char** argv) {
  testing::InitGoogleTest(&argc,argv);
  ros::init(argc,argv,"traffic_hold_test");
  return RUN_ALL_TESTS();
}
