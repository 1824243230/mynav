#include <std_msgs/Bool.h>
/**
* This file is part of Fast-Planner.
*
* Copyright 2019 Boyu Zhou, Aerial Robotics Group, Hong Kong University of Science and Technology, <uav.ust.hk>
* Developed by Boyu Zhou <bzhouai at connect dot ust dot hk>, <uv dot boyuzhou at gmail dot com>
* for more information see <https://github.com/HKUST-Aerial-Robotics/Fast-Planner>.
* If you use this code, please cite the respective publications as
* listed on the above website.
*
* Fast-Planner is free software: you can redistribute it and/or modify
* it under the terms of the GNU Lesser General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* Fast-Planner is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU Lesser General Public License
* along with Fast-Planner. If not, see <http://www.gnu.org/licenses/>.
*/




#include <plan_manage/kino_replan_fsm.h>
#include "passage.hpp"
#include <stdexcept>

namespace fast_planner {

void KinoReplanFSM::init(ros::NodeHandle& nh) {
  current_wp_  = 0;
  exec_state_  = FSM_EXEC_STATE::INIT;
  trigger_     = false;
  have_target_ = false;
  have_odom_   = false;
  last_plan_time_ = 0.0;

  /*  fsm param  */
  nh.param("fsm/flight_type", target_type_, -1);
  nh.param("fsm/thresh_replan", replan_thresh_, -1.0);      //
  nh.param("fsm/thresh_no_replan", no_replan_thresh_, -1.0);//

  nh.param("fsm/waypoint_num", waypoint_num_, -1);
  if (waypoint_num_ < 0 || waypoint_num_ > 50) {
    ROS_WARN("Invalid waypoint count %d; preset goals are disabled.", waypoint_num_);
    waypoint_num_ = 0;
  }
  nh.param("fsm/B_Spline_LocalPlanner", use_kino_replan_, true);
  bool use_topo_path = false;
  bool use_kinodynamic_path = false;
  bool use_optimization = false;
  nh.param("manager/use_topo_path", use_topo_path, false);
  nh.param("manager/use_kinodynamic_path", use_kinodynamic_path, false);
  nh.param("manager/use_optimization", use_optimization, false);
  if (!use_topo_path ||
      (use_kino_replan_ && (!use_kinodynamic_path || !use_optimization))) {
    ROS_FATAL("Kino planner requires topology; B-spline mode also requires "
              "kinodynamic search and optimization modules.");
    throw std::runtime_error("Invalid Kino planner module configuration");
  }
  for (int i = 0; i < waypoint_num_; i++) {
    nh.param("fsm/waypoint" + to_string(i) + "_x", waypoints_[i][0], -1.0);
    nh.param("fsm/waypoint" + to_string(i) + "_y", waypoints_[i][1], -1.0);
    nh.param("fsm/waypoint" + to_string(i) + "_z", waypoints_[i][2], -1.0);
  }


  /* initialize main modules */
  planner_manager_.reset(new FastPlannerManager);
  planner_manager_->initPlanModules(nh);
  visualization_.reset(new PlanningVisualization(nh));
  nh.param("fsm/arrival_radius",arrival_radius_,0.35);
  nh.param("fsm/arrival_speed",arrival_speed_,0.05);
  nh.param("fsm/arrival_dwell",arrival_dwell_,1.0);
  if (planner_manager_->traffic_.enabled()) {
    hold_pub_=nh.advertise<std_msgs::Bool>("/planning/dynamic_hold",1,true);
  }

  /* callback */
  exec_timer_   = nh.createTimer(ros::Duration(use_kino_replan_ ? 0.01 : 0.1), &KinoReplanFSM::execFSMCallback, this);
  safety_timer_ = nh.createTimer(ros::Duration(0.05), &KinoReplanFSM::checkCollisionCallback, this);
  odom_record_timer_ = nh.createTimer(ros::Duration(0.1), &KinoReplanFSM::odomRecordCallback, this);
  topo_update_timer_ = nh.createTimer(ros::Duration(0.1), &KinoReplanFSM::TopoContainerUpdate, this);

  waypoint_sub_ =
      nh.subscribe("/waypoint_generator/waypoints", 1, &KinoReplanFSM::waypointCallback, this);
  odom_sub_ = nh.subscribe("/odom_world", 1, &KinoReplanFSM::odometryCallback, this);

  replan_pub_  = nh.advertise<std_msgs::Empty>("/planning/replan", 10);
  new_pub_     = nh.advertise<std_msgs::Empty>("/planning/new", 10);
  bspline_pub_ = nh.advertise<plan_manage::Bspline>("/planning/bspline", 10);
  reset_srv_ = nh.advertiseService("/planning/reset_env", &fast_planner::KinoReplanFSM::reset_env, this);
  waypoint_pub_ = nh.advertise<geometry_msgs::PointStamped>("/path_execution_node/look_ahead_goal", 10);
}

void KinoReplanFSM::waypointCallback(const nav_msgs::PathConstPtr& msg) {
  if (!msg || msg->poses.empty()) {
    ROS_WARN_THROTTLE(1.0, "Ignore empty waypoint path.");
    return;
  }
  if (msg->poses[0].pose.position.z < -0.1) return;
  if (target_type_ != TARGET_TYPE::MANUAL_TARGET &&
      target_type_ != TARGET_TYPE::PRESET_TARGET) {
    ROS_ERROR_THROTTLE(1.0, "Unsupported Kino target type: %d", target_type_);
    return;
  }
  if (target_type_ == TARGET_TYPE::PRESET_TARGET && waypoint_num_ == 0) {
    ROS_ERROR_THROTTLE(1.0, "Preset target has no valid waypoints.");
    return;
  }

  cout << "Triggered!" << endl;

  // 将终点存起来
  if (target_type_ == TARGET_TYPE::MANUAL_TARGET) {
    end_pt_ << msg->poses[0].pose.position.x, msg->poses[0].pose.position.y, 1.0;
    end_yaw_ << tf::getYaw(msg->poses[0].pose.orientation), 0.0, 0.0;

  } 
  //相当于这里，即使设置了一系列waypoints，但是终点的切换还是手动完成的
  else if (target_type_ == TARGET_TYPE::PRESET_TARGET) {
    end_pt_(0)  = waypoints_[current_wp_][0];
    end_pt_(1)  = waypoints_[current_wp_][1];
    end_pt_(2)  = waypoints_[current_wp_][2];
    current_wp_ = (current_wp_ + 1) % waypoint_num_;
  }
  visualization_->drawGoal(end_pt_, 0.3, Eigen::Vector4d(1, 0, 0, 1.0));
  end_vel_.setZero();
  have_target_ = true;
  ++goal_generation_;
  trigger_ = true;
  parked_=false;
  next_guard_=0.;
  stable_time_=-1.;
  retry_time_=0.;
  retry_local_=false;

  planner_manager_->resetTopoPathContainer();
  if (rolling_.retryPending() && !rolling_.pending) {
    rolling_.brake([&] {cancelBrakeWatch();setHold(true);});
    changeFSMExecState(GEN_NEW_TRAJ,"TRIG");
    return;
  }
  if (clearing_) return;  // Finish the validated exit, then plan to the latest goal.
  auto& traffic=planner_manager_->traffic_;
  if (traffic.adaptive() && exec_state_==EXEC_TRAJ && have_odom_ && !holding_) {
    const Eigen::Vector2d to_goal=(end_pt_-odom_pos_).head<2>();
    // A moving U-turn can sweep far beyond the corridor. If we can
    // safely stop, start a reversal from rest at that verified location.
    if (to_goal.dot(odom_vel_.head<2>()) < -0.8*to_goal.norm()*odom_vel_.head<2>().norm()
        && traffic.refresh() && traffic.waitClear()) {
      setHold(true);
      changeFSMExecState(GEN_NEW_TRAJ,"REVERSE_GOAL");
      return;
    }
  }
  if (exec_state_ == WAIT_TARGET)
    changeFSMExecState(GEN_NEW_TRAJ, "TRIG");//TRIG是指指定了终点
  else if (exec_state_ == EXEC_TRAJ)
    changeFSMExecState(REPLAN_TRAJ, "TRIG");
}

void KinoReplanFSM::odometryCallback(const nav_msgs::OdometryConstPtr& msg) {
  odom_pos_(0) = msg->pose.pose.position.x;
  odom_pos_(1) = msg->pose.pose.position.y;
  odom_pos_(2) = msg->pose.pose.position.z;

  odom_vel_(0) = msg->twist.twist.linear.x;
  odom_vel_(1) = msg->twist.twist.linear.y;
  odom_vel_(2) = msg->twist.twist.linear.z;

  odom_orient_.w() = msg->pose.pose.orientation.w;
  odom_orient_.x() = msg->pose.pose.orientation.x;
  odom_orient_.y() = msg->pose.pose.orientation.y;
  odom_orient_.z() = msg->pose.pose.orientation.z;

  odom_stamp_=msg->header.stamp.toSec();
  odom_yaw_rate_=msg->twist.twist.angular.z;
  have_odom_=odom_pos_.allFinite() && odom_vel_.allFinite() &&
             std::isfinite(odom_yaw_rate_) && odom_orient_.coeffs().allFinite() &&
             odom_orient_.norm()>1e-6;
}

void KinoReplanFSM::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call) {
  if (new_state==REPLAN_TRAJ) {
    replan_cause_=pos_call;
    // A map invalidation must not enter an unmonitored synchronous solve
    // while the previous trajectory's retry watchdog is still active.
    if (rolling_.interruptsRetry(pos_call)) {
      finishUpdate(false);
      return;
    }
  }
  string state_str[6] = { "INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "REPLAN_NEW" };
  int    pre_s        = int(exec_state_);
  exec_state_         = new_state;
  cout << "[" + pos_call + "]: from " + state_str[pre_s] + " to " + state_str[int(new_state)] << endl;
}

void KinoReplanFSM::printFSMExecState() {
  string state_str[6] = { "INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "REPLAN_NEW" };

  cout << "[FSM]: state: " + state_str[int(exec_state_)] << endl;
}

void KinoReplanFSM::setHold(bool hold) {
  if (hold && rolling_.retryPending() && !rolling_.pending)
    rolling_.brake([&] {cancelBrakeWatch();});
  if (!planner_manager_->traffic_.enabled() || holding_==hold) return;
  holding_=hold;
  std_msgs::Bool msg;
  msg.data=hold;
  hold_pub_.publish(msg);
  issued_=ros::Time::now().toSec();
  ROS_INFO("[Traffic] %s",hold?"brake and hold":"release on fresh trajectory");
}

void KinoReplanFSM::recordUpdate(const char* action) const {
  ROS_INFO("[Rolling] %s deadline=%.9f issued=%.9f wall_ms=%.3f cause=%s reason=%s",
           action,rolling_.deadline,issued_,1000.*(RollingUpdate::wall()-rolling_.wall_start),
           replan_cause_.c_str(),planner_manager_->traffic_.reason().c_str());
}

bool KinoReplanFSM::cancelBrakeWatch() {
  const double stamp=brake_watch_.disarm();
  if (stamp<0.) return true;
  if (!holding_) issued_=stamp;
  holding_=true;
  ROS_WARN("[Traffic] brake and hold (deadline)");
  return false;
}

void KinoReplanFSM::finishUpdate(bool fresh) {
  auto& manager=*planner_manager_;
  auto& traffic=manager.traffic_;
  auto& active=manager.local_data_;
  const double now=ros::Time::now().toSec();
  const auto permitted=[&](double reserve) {
    return rolling_.permits(ros::Time::now().toSec(),RollingUpdate::wall(),reserve);
  };
  bool valid=fresh && !brake_watch_.fired() && have_target_ && exec_state_==REPLAN_TRAJ &&
      traffic.allowUpdate(holding_,clearing_,parked_) &&
      rolling_.current(goal_generation_,active.traj_id_) && permitted(.009);
  if (valid) {
    const auto event=traffic.inspect(active,now-active.start_time_.toSec());
    valid=event!="YIELD" && event!="STALE" && event!="EXPIRED" &&
          event!="STATIC" && event!="DEVIATION" && event!="INFEASIBLE";
  }
  if (valid && manager.candidate_plan_.planning_success) {
    if (rolling_.submit(goal_generation_,active.traj_id_,ros::Time::now().toSec(),
                        RollingUpdate::wall(),true,[&] {
                          return manager.commitRolling([&] {
                            return cancelBrakeWatch() && permitted(.003);
                          });
                        })) {
      manager.discardRolling();
      last_plan_time_=0.;
      last_check_=ros::Time::now().toSec();
      publishPlan(update_begin_);
      recordUpdate("commit");
      changeFSMExecState(EXEC_TRAJ,"ROLLING");
      drawPlan();
      return;
    }
  } else if (valid && permitted(.012) &&
             rolling_.fullBudget() &&
             rolling_.canContinue(goal_generation_,active.traj_id_,now,traffic.cfg.recheck,
                                  traffic.brakeTime()) &&
             (!manager.graphManagementEnabled() || !manager.updateGraphManagement(odom_pos_)) &&
             manager.committedRoutePresent() && traffic.recertify(active) &&
             cancelBrakeWatch() && permitted(.002)) {
    manager.discardRolling();
    issued_=ros::Time::now().toSec();
    rolling_.resume(rolling_.began,traffic.cfg.recheck);
    recordUpdate("continue");
    // The main queue may also stall *between* the two decisions. Keep the
    // original ROS and steady start times until the retry takes ownership.
    rolling_.deadline=rolling_.retryCutoff();
    brake_watch_.arm(rolling_,[] {return ros::Time::now().toSec();},[pub=hold_pub_] {
      std_msgs::Bool hold;
      hold.data=true;
      pub.publish(hold);
    });
    changeFSMExecState(EXEC_TRAJ,"RECERTIFIED");
    return;
  }
  cancelBrakeWatch();
  rolling_.brake([&] {setHold(true);});
  recordUpdate("hold");
  manager.discardRolling();
  retry_local_=false;
  retry_time_=ros::Time::now().toSec()+traffic.cfg.retry;
  changeFSMExecState(GEN_NEW_TRAJ,"RETRY");
}

void KinoReplanFSM::execFSMCallback(const ros::TimerEvent& e) {
  static int fsm_num = 0;
  fsm_num++;
  if (fsm_num == 100) {
    printFSMExecState();
    if (!have_odom_) cout << "no odom." << endl;
    if (!trigger_) cout << "wait for goal." << endl;
    fsm_num = 0;
  }

  auto& traffic=planner_manager_->traffic_;
  const double now=ros::Time::now().toSec();
  const bool measured=have_odom_ && now-odom_stamp_>=-0.02 && now-odom_stamp_<0.30;
  if (rolling_.pending) {
    finishUpdate(measured && traffic.refresh());
    return;
  }
  if (rolling_.retryPending() && brake_watch_.fired()) {
    finishUpdate(false);
    return;
  }
  // Monitor the location, not the route generation. A new goal, an expired
  // spline or a pending global retry must not turn off crossing protection.
  if (use_kino_replan_ && traffic.enabled() && (have_target_ || parked_ || clearing_)) {
    if (!measured || !traffic.refresh()) {
      clearing_=false;
      setHold(true);
      retry_local_=false;
      stable_time_=-1.;
      if (have_target_ && exec_state_!=GEN_NEW_TRAJ)
        changeFSMExecState(GEN_NEW_TRAJ,"TRAFFIC_STALE");
      retry_time_=now+traffic.cfg.retry;
      return;
    }
    if (clearing_) {
      auto& plan=planner_manager_->local_data_;
      const double elapsed=now-plan.start_time_.toSec();
      if (elapsed>=0. && elapsed<plan.duration_ && (now<next_exit_check_ ||
          traffic.exitSafe(plan,elapsed))) {
        if (now>=next_exit_check_) next_exit_check_=now+0.08;
        return;
      }
      clearing_=false;
      setHold(true);
      next_guard_=0.;
      retry_time_=now+traffic.cfg.retry;
      changeFSMExecState(have_target_?GEN_NEW_TRAJ:WAIT_TARGET,"END_CLEARANCE");
      return;
    }
    if (traffic.adaptive() && holding_ && now>=next_guard_ &&
        odom_vel_.head<2>().norm()<=0.05 && (have_target_ || !traffic.waitClear())) {
      next_guard_=now+0.05;
      const auto begin=ros::WallTime::now();
      if (traffic.clearCrossing(planner_manager_->local_data_,end_pt_.head<2>(),parked_)) {
        clearing_=true;
        next_exit_check_=now+0.08;
        stable_time_=-1.;
        retry_local_=false;
        publishPlan(begin);
        return;
      }
    }
    if (!have_target_) return;
  }
  if (use_kino_replan_ && have_target_) {
    // Only fresh odometry can finish a goal. The vehicle may have waited
    // while the reference clock advanced past the end of its B-spline.
    if (measured && (odom_pos_-end_pt_).head<2>().norm()<=arrival_radius_ &&
        odom_vel_.head<2>().norm()<=arrival_speed_ && std::abs(odom_yaw_rate_)<=0.1) {
      if (stable_time_<0 || stable_time_>odom_stamp_) {
        stable_time_=odom_stamp_;
        setHold(true);
      }
      if (odom_stamp_-stable_time_>=arrival_dwell_ &&
          (!traffic.adaptive() || traffic.waitClear())) {
        parked_=traffic.watchParked();
        have_target_=false;
        changeFSMExecState(WAIT_TARGET,"ODOM_ARRIVED");
      }
      return;
    }
    if (stable_time_>=0 && holding_) changeFSMExecState(GEN_NEW_TRAJ,"LEFT_GOAL");
    stable_time_=-1.;
    if (traffic.enabled()) {
      if (!holding_ && exec_state_==EXEC_TRAJ && measured &&
          traffic.canFinishAt(end_pt_.head<2>(),arrival_radius_)) {
        setHold(true);
        retry_time_=now+traffic.cfg.retry;
        retry_local_=false;
        changeFSMExecState(GEN_NEW_TRAJ,"GOAL_BRAKE");
        return;
      }
      if (!RollingUpdate::retryReady(now,retry_time_,holding_,
                                     odom_vel_.head<2>().norm(),arrival_speed_)) return;
      // Do not immediately drive back onto a crossing we have just cleared.
      if (traffic.adaptive() && holding_ && traffic.waitClear() &&
          (end_pt_-odom_pos_).head<2>().norm()<2.0 &&
          traffic.occupiedSoon(end_pt_.head<2>(),3.0)) {
        retry_time_=now+traffic.cfg.retry;
        return;
      }
    } else if (now<retry_time_) return;
  }
  auto failed=[&]() {
    if (traffic.enabled()) {
      if (!traffic.waitClear())
        ROS_WARN_THROTTLE(0.5,"[Traffic] no verified stopping tail, emergency fallback");
      setHold(true);
    }
    retry_local_=false;
    retry_time_=RollingUpdate::retryAfterFailure(now,ros::Time::now().toSec(),
        traffic.enabled()?traffic.cfg.retry:0.2,traffic.adaptive());
    if (exec_state_!=GEN_NEW_TRAJ) changeFSMExecState(GEN_NEW_TRAJ,"RETRY");
  };
  switch (exec_state_) {
    case INIT: {
      if (!have_odom_) {
        return;
      }
      if (!trigger_) {
        return;
      }
      changeFSMExecState(WAIT_TARGET, "FSM");
      break;
    }

    case WAIT_TARGET: {
      if (!have_target_)
        return;
      else {
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      }
      break;
    }

    case GEN_NEW_TRAJ: {
      start_pt_  = odom_pos_;
      start_vel_ = odom_vel_;
      start_acc_.setZero();

      Eigen::Vector3d rot_x = odom_orient_.toRotationMatrix().block(0, 0, 3, 1);
      start_yaw_(0)         = atan2(rot_x(1), rot_x(0));
      start_yaw_(1) = start_yaw_(2) = 0.0;

      bool success = callKinodynamicReplan();
      if (success) {
        last_plan_time_ = 0.0;
        changeFSMExecState(EXEC_TRAJ, "FSM");
      } else {
        failed();
      }
      break;
    }

    case EXEC_TRAJ: {
      /* determine if need to replan */
      LocalTrajData* info     = &planner_manager_->local_data_;
      ros::Time      time_now = ros::Time::now();
      double         t_cur    = (time_now - info->start_time_).toSec();
      t_cur                   = min(info->duration_, t_cur);

      // 为什么要计算这个pos？这是当前时间的轨迹的位置，也就是期望的？为什么不向前计算一点？
      // 因为轨迹就是带时间的，只要每个周期都执行好当前的就可以了。
      // 注意看，这个pos是轨迹上随着时间取的，而不是真正的位置
      // 所以在仿真中，即使机器人没动，这个pos也是一直在往前走。触发重规划
      if (!use_kino_replan_) 
      {
        changeFSMExecState(REPLAN_TRAJ, "FSM");//如果是cmu_planner，就直接周期性地重规划
        return;
      }
      
      const double remaining=info->duration_-t_cur;
      const double goal_error=(end_pt_-odom_pos_).head<2>().norm();
      if (remaining<1e-2) {
        if (goal_error<=arrival_radius_) {
          setHold(true);
          return;
        }
        changeFSMExecState(REPLAN_TRAJ,"UNFINISHED");
        return;
      }
      const bool due=rolling_.retryDue(now);
      if (traffic.adaptive() && (due || now-last_check_>=traffic.cfg.recheck)) {
        last_check_=now;
        const auto reason=traffic.inspect(*info,t_cur);
        if (reason=="YIELD" || reason=="STALE") {
          setHold(true);
          retry_local_=false;
          retry_time_=now+traffic.cfg.retry;
          changeFSMExecState(GEN_NEW_TRAJ,reason);
          return;
        }
        if (rolling_.retryPending() && !reason.empty() && reason!="APPROACH") {
          finishUpdate(false);
          return;
        }
        if (due || !reason.empty()) {
          // At most one local stretch per newly optimized trajectory.
          retry_local_=last_plan_time_==0. && (reason=="WINDOW" || reason=="RESERVE");
          changeFSMExecState(REPLAN_TRAJ,due?"CONTINUE":reason);
          return;
        }
        // A validated transit may have no long-term refuge in the middle
        // of a crossing. Never start optional work that might stop us there.
        if (!traffic.waitClear() && rolling_.valid_until>now+traffic.cfg.recheck+.12)
          return;
      }
      if (planner_manager_->graphManagementEnabled()) {
        if (planner_manager_->updateGraphManagement(odom_pos_))
          changeFSMExecState(REPLAN_TRAJ,"TRG_INVALID");
        else if (remaining<0.3 && goal_error>no_replan_thresh_)
          changeFSMExecState(REPLAN_TRAJ,"TRG_HORIZON");
        if (exec_state_==GEN_NEW_TRAJ) return;
        if (!traffic.enabled()) return;
      }
      // Never execute beyond the checked horizon, including near a goal.
      const double interval=traffic.adaptive()?std::min(1.2,0.5*traffic.cfg.horizon):0.8;
      if ((traffic.enabled() && remaining>0.3 && goal_error>arrival_radius_ &&
           (remaining>traffic.cfg.horizon-interval || goal_error>no_replan_thresh_) &&
           t_cur-last_plan_time_>=interval && (!traffic.adaptive() ||
              rolling_.valid_until<=now+traffic.cfg.recheck+.12 || traffic.waitClear())) ||
          (!traffic.enabled() && goal_error>no_replan_thresh_ &&
           (t_cur>=interval || (info->start_pos_-odom_pos_).head<2>().norm()>=replan_thresh_))) {
        changeFSMExecState(REPLAN_TRAJ,"HORIZON");
      }
      break;
    }

    case REPLAN_TRAJ: {
      LocalTrajData* info     = &planner_manager_->local_data_;
      ros::Time      time_now = ros::Time::now();
      double         t_cur    = (time_now - info->start_time_).toSec();

      if(planner_manager_->only2D())
      {
        start_pt_  = odom_pos_;
        start_vel_ = odom_vel_;
        if (traffic.enabled())
          start_acc_ = traffic.acceleration()*odom_orient_.toRotationMatrix().col(0);
        else if(use_kino_replan_) start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);
        else start_acc_ = Eigen::Vector3d::Zero();

        Eigen::Vector3d rot_x = odom_orient_.toRotationMatrix().block(0, 0, 3, 1);
        start_yaw_(0)         = atan2(rot_x(1), rot_x(0));
        start_yaw_(1) = start_yaw_(2) = 0.0;

      }
      else
      {
        start_pt_  = info->position_traj_.evaluateDeBoorT(t_cur);
        start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
        start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

        start_yaw_(0) = info->yaw_traj_.evaluateDeBoorT(t_cur)[0];
        start_yaw_(1) = info->yawdot_traj_.evaluateDeBoorT(t_cur)[0];
        start_yaw_(2) = info->yawdotdot_traj_.evaluateDeBoorT(t_cur)[0];        
      }


      std_msgs::Empty replan_msg;
      if (!traffic.enabled()) replan_pub_.publish(replan_msg);

      if (traffic.allowUpdate(holding_,clearing_,parked_) &&
          RollingUpdate::monitored(replan_cause_) && rolling_.valid_until>0.) {
        update_begin_=ros::WallTime::now();
        const double steady=RollingUpdate::wall();
        const double allowance=std::min(rolling_.valid_until,traffic.freshUntil())-now;
        rolling_.start(goal_generation_,info->traj_id_,now,steady,allowance);
        const auto clock=[] {return ros::Time::now().toSec();};
        const auto hold=[pub=hold_pub_] {
          std_msgs::Bool msg;
          msg.data=true;
          pub.publish(msg);
        };
        // Reject insufficient input lifetime before touching the map. Even
        // the first clearance query can stall. Until the braking prefix is
        // known, give the probe less than one controller period.
        if (!cancelBrakeWatch() ||
            !rolling_.assess(clock(),RollingUpdate::wall(),[&] {
              brake_watch_.arm(rolling_,clock,hold,.8*traffic.controlPeriod());
              traffic.cfg.should_stop=[&] {return brake_watch_.fired();};
              const double prefix=traffic.brakeBudget(*info);
              traffic.cfg.should_stop={};
              if (brake_watch_.fired())
                ROS_WARN("[Rolling] brake assessment interrupted, no additional prefix authorized");
              return prefix;
            }) || !cancelBrakeWatch()) {
          finishUpdate(false);
          return;
        }
        if (rolling_.permits(ros::Time::now().toSec(),RollingUpdate::wall(),.033))
          brake_watch_.arm(rolling_,clock,hold);
        // The same cutoff applies before starting, during search and while
        // yielding to queued goal, odometry and map callbacks.
        rolling_.dispatch([] {return ros::Time::now().toSec();},
            [] {return RollingUpdate::wall();},[&](auto stop) {
              traffic.cfg.should_stop=stop;
              retry_local_=false;
              callKinodynamicReplan();
            },[&] {finishUpdate(false);});
        return;
      }
      if (callKinodynamicReplan()) {
        changeFSMExecState(EXEC_TRAJ, "FSM");
      } else {
        failed();
      }
      break;
    }
    case REPLAN_NEW: {
      // This legacy state has no distinct planning path in the kino FSM.
      // Recover through the normal new-trajectory state instead of indexing
      // state tables or leaving the state machine stalled.
      changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      break;
    }
  }
}

void KinoReplanFSM::odomRecordCallback(const ros::TimerEvent& e)
{
  if(!have_odom_) return;
  // 这个只能是-0.5，和topo路径搜索时的z轴一致
  Eigen::Vector3d odom_pos(odom_pos_.x(), odom_pos_.y(), -0.5);
  if(start_change_.empty())
    start_change_.emplace_back(odom_pos);
  else if((start_change_.back() - odom_pos).squaredNorm() > 0.01)
    start_change_.emplace_back(odom_pos);
}

void KinoReplanFSM::TopoContainerUpdate(const ros::TimerEvent& e)
{
  // Defer the 10 Hz guide re-sampling while a candidate is in flight.
  // Map and safety callbacks still run. Both the raw guide and the spline
  // are checked on the newest map before replacing the committed plan.
  if (rolling_.pending) return;
  // ROS_WARN("Update TopoPath Container!");
  planner_manager_->topoUpdate(start_change_);
  start_change_.resize(0);
}

//当前的轨迹和新观察到的障碍物碰撞了
void KinoReplanFSM::checkCollisionCallback(const ros::TimerEvent& e) {
  // The temporary exit has its own local map + traffic recheck. A blocked
  // navigation goal must not stop the car halfway out of a crossing.
  if (clearing_) return;
  LocalTrajData* info = &planner_manager_->local_data_;

  if (have_target_) {
    auto edt_env = planner_manager_->edt_environment_;
    auto only2D = planner_manager_->only2D();
    auto obj_predictor = planner_manager_->obj_predictor_;
    // DYNAMIC
    if(planner_manager_->pp_.dynamic_)
    {
      edt_env->setObjPrediction(obj_predictor->getPredictionTraj());
      edt_env->setObjScale(obj_predictor->getObjScale());
    }
    double dist = planner_manager_->pp_.dynamic_ ?
        edt_env->evaluateCoarseEDT(end_pt_, /* time to program start + */ info->duration_, only2D) :
        edt_env->evaluateCoarseEDT(end_pt_, -1.0, only2D);

    //当前的end_pt_！发生了碰撞，那么就在终点附近重新找一个最好的无碰撞的end_pt_
    if (dist <= 0.3) {
      if (planner_manager_->traffic_.enabled()) {
        // Preserve the requested goal. Never report success at a substitute.
        setHold(true);
        retry_local_=false;
        retry_time_=ros::Time::now().toSec()+planner_manager_->traffic_.cfg.retry;
        if (exec_state_!=GEN_NEW_TRAJ)
          changeFSMExecState(GEN_NEW_TRAJ,"BLOCKED_GOAL");
        return;
      }
      /* try to find a max distance goal around */
      bool            new_goal = false;
      const double    dr = 0.5, dtheta = 30, dz = 0.3;
      double          new_x, new_y, new_z, max_dist = -1.0;
      Eigen::Vector3d goal;

      for (double r = dr; r <= 5 * dr + 1e-3; r += dr) {
        for (double theta = -90; theta <= 270; theta += dtheta) {
          for (double nz = 1 * dz; nz >= -1 * dz; nz -= dz) {

            new_x = end_pt_(0) + r * cos(theta / 57.3);
            new_y = end_pt_(1) + r * sin(theta / 57.3);
            new_z = end_pt_(2) + nz;

            Eigen::Vector3d new_pt(new_x, new_y, new_z);
            dist = planner_manager_->pp_.dynamic_ ?
                edt_env->evaluateCoarseEDT(new_pt, /* time to program start+ */ info->duration_, only2D) :
                edt_env->evaluateCoarseEDT(new_pt, -1.0, only2D);

            if (dist > max_dist) {
              /* reset end_pt_ */
              goal(0)  = new_x;
              goal(1)  = new_y;
              goal(2)  = new_z;
              max_dist = dist;
            }
          }
        }
      }

      if (max_dist > 0.3) {
        cout << "change goal, replan." << endl;
        end_pt_      = goal;
        have_target_ = true;
        end_vel_.setZero();

        if (exec_state_ == EXEC_TRAJ) {
          changeFSMExecState(REPLAN_TRAJ, "SAFETY");
        }

        visualization_->drawGoal(end_pt_, 0.3, Eigen::Vector4d(1, 0, 0, 1.0));
      } else {
        // have_target_ = false;
        // cout << "Goal near collision, stop." << endl;
        // changeFSMExecState(WAIT_TARGET, "SAFETY");
        cout << "goal near collision, keep retry" << endl;
        changeFSMExecState(REPLAN_TRAJ, "FSM");

        std_msgs::Empty emt;
        replan_pub_.publish(emt);
      }
    }
  }

  /* ---------- check trajectory ---------- */
  // 如果是轨迹发生了碰撞，那么就立即重新规划一条轨迹
  // 如果use_kino_replan_为false，说明用的是cmu_planner，这个planner不检查轨迹碰撞
  if (exec_state_ == FSM_EXEC_STATE::EXEC_TRAJ && use_kino_replan_) {
    double dist;
    bool   safe = planner_manager_->checkTrajCollision(dist);

    if (!safe) {
      // cout << "current traj in collision." << endl;
      ROS_WARN("current traj in collision.");
      changeFSMExecState(REPLAN_TRAJ, "SAFETY");
    }
  }
}

void KinoReplanFSM::publishPlan(const ros::WallTime& replanning_begin) {
    auto& traffic=planner_manager_->traffic_;
    auto info=&planner_manager_->local_data_;
    plan_manage::Bspline bspline;
    bspline.order      = 3;
    bspline.start_time = info->start_time_;
    bspline.traj_id    = info->traj_id_;

    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();

    for (int i = 0; i < pos_pts.rows(); ++i) {
      geometry_msgs::Point pt;
      pt.x = pos_pts(i, 0);
      pt.y = pos_pts(i, 1);
      pt.z = pos_pts(i, 2);
      bspline.pos_pts.push_back(pt);
    }

    Eigen::VectorXd knots = info->position_traj_.getKnot();
    for (int i = 0; i < knots.rows(); ++i) {
      bspline.knots.push_back(knots(i));
    }

    Eigen::MatrixXd yaw_pts = info->yaw_traj_.getControlPoint();
    for (int i = 0; i < yaw_pts.rows(); ++i) {
      double yaw = yaw_pts(i, 0);
      bspline.yaw_pts.push_back(yaw);
    }
    bspline.yaw_dt = info->yaw_traj_.getInterval();
    // std::cout << "position crt_pt size: " << bspline.pos_pts.size() << ", yaw crt_pt size: " << yaw_pts.rows() << std::endl;
    bspline_pub_.publish(bspline);
    issued_=ros::Time::now().toSec();
    if (traffic.adaptive())
      rolling_.committed(goal_generation_,info->traj_id_,
                         std::min(info->start_time_.toSec()+info->duration_,
                                  traffic.observationTime()+traffic.cfg.horizon));
    if (traffic.enabled()) {
      traffic.report(*info,(ros::WallTime::now()-replanning_begin).toSec()*1000.);
      if (traffic.adaptive()) planner_manager_->reportSwitches();
      setHold(false);
    }
    ROS_WARN("Pub New Traj!!");
}

bool KinoReplanFSM::callKinodynamicReplan() {

  auto& traffic=planner_manager_->traffic_;
  const ros::WallTime replanning_begin = ros::WallTime::now();

  const bool repaired=retry_local_ && !holding_ && planner_manager_->repairTiming(
      (ros::Time::now()-planner_manager_->local_data_.start_time_).toSec());
  retry_local_=false;
  if (!repaired) {
    planner_manager_->TopoPathReplan(start_pt_, end_pt_, start_yaw_, start_change_);
    if (planner_manager_->plan_data_.topo_guide_path_.empty()) {
      if (traffic.adaptive())
        ROS_INFO("[Traffic] failed=guide wall_ms=%.3f",
                 (ros::WallTime::now()-replanning_begin).toSec()*1000.);
      return false;
    }
  }

  if (!use_kino_replan_)
  {
    auto plan_data = &planner_manager_->plan_data_;
    visualization_->drawGuidePath(plan_data->topo_guide_path_, 0.075, Eigen::Vector4d(0.5, 0.5, 0.0, 1.0));
    visualization_->drawTopoGraph(plan_data->topo_graph_, 0.2, 0.05, Eigen::Vector4d(1.0, 0, 0.0, 1.0), 
                                  Eigen::Vector4d(0.0, 1, 0.0, 1.0), Eigen::Vector4d(0.0, 1, 0.0, 1.0));
    visualization_->drawTopoPathsPhase1(plan_data->topo_filtered_paths_, 0.07);
    visualization_->drawTopoPathsPhase2(plan_data->topo_select_paths_, 0.15);

    visualization_->drawTopoVoronoiPaths(plan_data->voronoi_paths_, 0.2);

    // // 将waypoint发出去
    // if (plan_data->waypoint_.z() != -1000)
    // {
    //   geometry_msgs::PointStamped wp_msg;
    //   wp_msg.header.stamp = ros::Time::now();
    //   wp_msg.header.frame_id = "world";
    //   wp_msg.point.x = plan_data->waypoint_(0);
    //   wp_msg.point.y = plan_data->waypoint_(1);
    //   wp_msg.point.z = plan_data->waypoint_(2);
    //   waypoint_pub_.publish(wp_msg);    
    // }

    if (!planner_manager_->commitTopoGuidePath(plan_data->topo_guide_path_)) {
      planner_manager_->rejectPendingTopoPath();
      return false;
    }
    ROS_DEBUG_STREAM("[IncrementalTopo] total_replanning_time="
                     << (ros::WallTime::now() - replanning_begin).toSec() * 1000.0 << "ms");
    return true;
  }


  const auto plan_route=[&] {
    return spacetime::tryTurn([&](bool* changed) {
      return planner_manager_->kinodynamicReplan(start_pt_, start_vel_, start_acc_,
          end_pt_, end_vel_, start_yaw_, end_yaw_, start_change_,changed);
    },[&] {return traffic.canRetryTurn(start_pt_.head<2>());});
  };
  bool plan_success = repaired || plan_route();
  while (!plan_success && (!traffic.cfg.should_stop || !traffic.cfg.should_stop()) &&
         planner_manager_->rejectPendingTopoPath() &&
         planner_manager_->selectNextTopoGuidePath(start_pt_, start_yaw_)) {
    // Retry another feasible TCBS candidate from this cycle. Each failed
    // proposal is excluded, so the loop terminates when candidates run out.
    plan_success = plan_route();
  }
  start_change_.resize(0);
  if (!plan_success) {
    planner_manager_->rejectPendingTopoPath();
    if (traffic.adaptive())
      ROS_INFO("[Traffic] failed=trajectory wall_ms=%.3f",
               (ros::WallTime::now()-replanning_begin).toSec()*1000.);
  }
  if (rolling_.pending) return plan_success;
  if (plan_success) {
    last_check_=ros::Time::now().toSec();
    last_plan_time_=repaired ? last_check_-planner_manager_->local_data_.start_time_.toSec() : 0.;

    publishPlan(replanning_begin);
    drawPlan();
  } else {
    cout << "generate new traj fail." << endl;
  }
  ROS_DEBUG_STREAM("[IncrementalTopo] total_replanning_time="
                   << (ros::WallTime::now() - replanning_begin).toSec() * 1000.0 << "ms");
  return plan_success;
}

void KinoReplanFSM::drawPlan() {
    auto info = &planner_manager_->local_data_;
    auto plan_data = &planner_manager_->plan_data_;
    visualization_->drawGeometricPath(plan_data->kino_path_, 0.09, Eigen::Vector4d(1, 0.8, 0.2, 0.9));
    visualization_->drawBspline(info->position_traj_, 0.08, Eigen::Vector4d(1.0, 0, 0.0, 1), true, 0.2,
                                Eigen::Vector4d(1, 0, 0, 1));
    visualization_->drawGuidePath(plan_data->topo_guide_path_, 0.075, Eigen::Vector4d(0.5, 0.5, 0.0, 1.0));

    visualization_->drawYawTraj(info->position_traj_, info->yaw_traj_, plan_data->dt_yaw_);
    visualization_->drawVisitedNodes(plan_data->visited_nodes);
    visualization_->drawSearchTree(plan_data->search_tree, -0.5, Eigen::Vector4d(0.0, 0.0, 0.0, 1.0));
    // // //画出时间优化前的B样条曲线，看看
    visualization_->drawBspline(info->position_traj_tmp_, 0.08, Eigen::Vector4d(0.0, 0, 0.0, 0.7), true, 0.2,
                                Eigen::Vector4d(0, 0, 0, 0.7), 1, 1, 1);
    visualization_->drawTopoGraph(plan_data->topo_graph_, 0.2, 0.05, Eigen::Vector4d(1.0, 0, 0.0, 1.0), 
                                  Eigen::Vector4d(0.0, 1, 0.0, 1.0), Eigen::Vector4d(0.0, 1, 0.0, 1.0));
    visualization_->drawTopoPathsPhase1(plan_data->topo_filtered_paths_, 0.07);
    visualization_->drawTopoPathsPhase2(plan_data->topo_select_paths_, 0.15);

    visualization_->drawTopoVoronoiPaths(plan_data->voronoi_paths_, 0.2);

    // visualization_->drawTopoSampleArea(plan_data->topo_sample_area_, 0.05, Eigen::Vector4d(0.5, 0.5, 0.5, 0.5));
    visualization_->drawPerceptionInfo(plan_data->block_pts_, 0.3);
}

bool KinoReplanFSM::reset_env(common_srvs::reset_env::Request &req, common_srvs::reset_env::Response &res)
{
  ROS_WARN("Receive Service Call!");
  this->planner_manager_->edt_environment_->sdf_map_->resetBuffer();
  std_msgs::Empty emt;
  this->new_pub_.publish(emt);
  res.success = true;
  return true;
}


// KinoReplanFSM::
}  // namespace fast_planner
