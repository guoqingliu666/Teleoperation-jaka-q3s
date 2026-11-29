/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2019, Los Alamos National Security, LLC
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * * Redistributions of source code must retain the above copyright notice, this
 *   list of conditions and the following disclaimer.
 *
 * * Redistributions in binary form must reproduce the above copyright notice,
 *   this list of conditions and the following disclaimer in the documentation
 *   and/or other materials provided with the distribution.
 *
 * * Neither the name of the copyright holder nor the names of its
 *   contributors may be used to endorse or promote products derived from
 *   this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *******************************************************************************/


/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2024, Andrew Zelenak
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of PickNik Inc. nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

// Transport adapter for MoveIt Servo 2.12.4 and JTC 4.40.1.
// Retains MoveIt IK, collision/singularity scaling and joint bounds. The native
// Ruckig target rule below follows MoveIt's BSD-licensed ruckig_filter.cpp;
// errors are rejected instead of forwarding an unfiltered target.
//
// A controller_state header denotes its reference tick; output.positions is
// the actual position command at header + 8 ms in SmoothTrajectoryController.
// Controller stamps, never callback arrival times, define this target grid.
// The 32 ms queued horizon is explicit command latency, not a physical stop
// guarantee. Physical deadlines, tracking and final command Guard are separate.
//
// 阅读顺序：on_state() → next_interval() → validate_interval_and_stop() → publish_window()。
// 数据分工：pose_ 是允许执行的 TCP 目标；tail_/window_ 是不可回写的已排队指令；
// measured_q_ 是实测关节反馈。分区实验只读配对的原始请求以检查绝对姿态容差。
// 仿真和实机共用这条算法链；区别由 ros2_control 后端提供，不在这里写两套跟随逻辑。
#include "v3_moveit/decision_diagnostics.hpp"
#include "v3_moveit/joint_stop_profile.hpp"
#include <thread>
#include <cstring>
#include "v3_moveit/following_governor.hpp"
#include "v3_moveit/joint_limit_governor.hpp"
#include "v3_moveit/singularity_guard.hpp"
#include "v3_moveit/partitioned_task.hpp"
#include "v3_moveit/partitioned_model.hpp"
#include "v3_moveit/servo_interval.hpp"
#include "v3_moveit/sampled_robot_state.hpp"
#include "v3_moveit/servo_scene_validation.hpp"
#include <v3_servo/servo.hpp>
#include <v3_servo/utils/common.hpp>
#include <v3_servo/utils/command.hpp>
#include <Eigen/SVD>
#include <control_msgs/msg/joint_trajectory_controller_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit_msgs/msg/servo_status.hpp>
#include <moveit_msgs/srv/servo_command_type.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <csignal>
#include <deque>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace v3_moveit {
class FixedServoNode {
 public:
  explicit FixedServoNode(const rclcpp::Node::SharedPtr& node):node_(node) {
    velocity_tracking_=node_->get_parameter_or<bool>("velocity_tracking",false);
    governor_enabled_=node_->get_parameter_or<bool>("following_governor",true);
    const auto mode=node_->get_parameter_or<std::string>("runtime_mode","");
    if(mode!="fake"&&mode!="hardware")throw std::runtime_error("runtime_mode must be fake or hardware");
    task_method_=node_->get_parameter_or<std::string>("singularity_method","legacy");
    if(task_method_!="legacy"&&task_method_!="partitioned"&&task_method_!="partitioned_tr")
      throw std::runtime_error("unknown singularity method");
    task_enabled_=task_method_!="legacy";
    if(task_enabled_&&mode!="fake")throw std::runtime_error("partitioned method is a fake-only experiment");
    if(task_enabled_&&!velocity_tracking_)throw std::runtime_error("partitioned method requires continuous velocity tracking");
    PartitionedConfig tc;tc.reconstruction=task_method_=="partitioned_tr";
    tc.allow_relaxation=node_->get_parameter_or<bool>("partitioned.allow_relaxation",true);
    if(node_->get_parameter_or<std::string>("partitioned.direction_rule","effective_rotation_weak_axis")!="effective_rotation_weak_axis")
      throw std::runtime_error("unsupported relaxation direction rule");
#define TASK_PARAM(field) tc.field=node_->get_parameter_or<double>("partitioned." #field,tc.field)
    TASK_PARAM(max_orientation_error);TASK_PARAM(strict_orientation_error);TASK_PARAM(retained_orientation_error);
    TASK_PARAM(relaxation_rate);TASK_PARAM(recovery_rate);TASK_PARAM(path_tolerance);TASK_PARAM(characteristic_length);
    TASK_PARAM(position_sigma_floor);TASK_PARAM(retained_sigma_floor);TASK_PARAM(weak_drop);TASK_PARAM(weak_full);
    TASK_PARAM(weak_exit);TASK_PARAM(weak_gap);TASK_PARAM(wrist_angle);TASK_PARAM(position_boundary);
    TASK_PARAM(position_width);TASK_PARAM(rotation_boundary);TASK_PARAM(rotation_width);
    TASK_PARAM(elbow_floor);TASK_PARAM(shoulder_floor);
#undef TASK_PARAM
    tc.exit_cycles=node_->get_parameter_or<int>("partitioned.exit_cycles",tc.exit_cycles);
    tc.validate();task_solver_=PartitionedTask(tc);
    task_parameters_=node_->add_on_set_parameters_callback([](const std::vector<rclcpp::Parameter>& parameters){
      rcl_interfaces::msg::SetParametersResult result;result.successful=true;
      for(const auto& p:parameters)if(p.get_name()=="singularity_method"||p.get_name().rfind("partitioned.",0)==0){
        result.successful=false;result.reason="startup-only task policy; stop, confirm commanded/measured rest, then relaunch";break;
      }return result;
    });
    if(mode=="hardware"&&!governor_enabled_)throw std::runtime_error("feedback governor cannot be disabled on hardware");
    const auto tcp_mm_s=node_->get_parameter_or<int64_t>("follow_tcp_mm_s",Guard::baseline_tcp_mm_s);
    generated_guard_.set_follow_speed(tcp_mm_s);
    const double tcp_m_s=tcp_mm_s/1000.;
    // For the same displacement, a jerk-limited ramp's time scale is
    // proportional to jerk^(-1/3). Preserve the original 240 ms at baseline.
    const double jerk_ratio=generated_guard_.max_jerk/(160.*Guard::radians_per_degree);
    const double response_s=.24/std::cbrt(jerk_ratio);
    follow_fraction_=.008/response_s;
    brake_weight_=std::clamp(jerk_ratio-1.,0.,1.);
    listener_=std::make_shared<servo::ParamListener>(node_,"moveit_servo");
    params_=listener_->get_params();
    if(std::abs(params_.scale.linear-tcp_m_s)>1e-9)
      throw std::runtime_error("MoveIt TCP speed differs from the selected follow profile");
    if(tcp_mm_s>Guard::baseline_tcp_mm_s)tcp_speed_limit_=tcp_m_s;
    if(std::abs(params_.publish_period-.008)>1e-12||std::abs(params_.max_expected_latency-.032)>1e-12||
       params_.use_smoothing||!params_.check_collisions||params_.move_group_name!="arm"||
       params_.command_out_type!="trajectory_msgs/JointTrajectory"||
       !params_.publish_joint_positions||!params_.publish_joint_velocities||!params_.publish_joint_accelerations)
      throw std::runtime_error("fixed Servo requires arm, 8 ms / 32 ms, collision checks, full q/v/a and internal smoothing disabled");
    scene_=v3_servo::createPlanningSceneMonitor(node_,params_);
    servo_=std::make_unique<v3_servo::Servo>(node_,listener_,scene_);
    servo_->setCommandType(v3_servo::CommandType::POSE);
    group_=scene_->getRobotModel()->getJointModelGroup(params_.move_group_name);
    if(!group_||group_->getVariableCount()!=6)throw std::runtime_error("fixed Servo requires six joints");
    names_=group_->getVariableNames();
    for(size_t i=0;i<6;++i){
      if(names_[i]!="joint_"+std::to_string(i+1))throw std::runtime_error("unexpected Servo joint order");
      const auto& b=scene_->getRobotModel()->getVariableBounds(names_[i]);
      if(!b.position_bounded_||!b.velocity_bounded_||!b.acceleration_bounded_||!b.jerk_bounded_)
        throw std::runtime_error("Servo model requires bounded position, velocity, acceleration and jerk");
      vmax_[i]=std::min(-b.min_velocity_,b.max_velocity_);
      amax_[i]=std::min(-b.min_acceleration_,b.max_acceleration_);
      jmax_[i]=std::min(-b.min_jerk_,b.max_jerk_);
      generated_guard_.lower[i]=b.min_position_;generated_guard_.upper[i]=b.max_position_;
    }
    joint_governor_.configure(generated_guard_.lower,generated_guard_.upper,params_.joint_limit_margins);
    if(!JointStopProfile::limits_match_contract(vmax_,amax_,jmax_,JointStopProfile::validated_max_duration,generated_guard_))
      throw std::runtime_error("Servo model dynamic limits differ from fixed Guard / stop contract");
    input_.max_velocity=vmax_;input_.max_acceleration=amax_;input_.max_jerk=jmax_;
    input_.synchronization=ruckig::Synchronization::Phase;
    if(velocity_tracking_){
      input_.control_interface=ruckig::ControlInterface::Velocity;
      input_.synchronization=ruckig::Synchronization::Time;
    }
    input_.target_acceleration.fill(0.);
    robot_state_=scene_->getStateMonitor()->getCurrentState();
    tcp_link_=robot_state_->getRobotModel()->getLinkModel("tcp");
    if(!tcp_link_)throw std::runtime_error("TCP link missing from the Servo model");
    trajectory_pub_=node_->create_publisher<trajectory_msgs::msg::JointTrajectory>(params_.command_out_topic,1);
    status_pub_=node_->create_publisher<moveit_msgs::msg::ServoStatus>(params_.status_topic,1);
    fault_pub_=node_->create_publisher<std_msgs::msg::String>("/v3/controller_fault",rclcpp::QoS(1).reliable().transient_local());
    governor_pub_=node_->create_publisher<std_msgs::msg::String>("/v3/follow_governor",1);
    diagnostics_enabled_=node_->get_parameter_or<bool>("decision_diagnostics",true);
    if(diagnostics_enabled_){
      decision_pub_=node_->create_publisher<std_msgs::msg::String>("/v3/decision_diagnostics",rclcpp::QoS(8).best_effort());
      diagnostic_worker_=std::thread([this]{
        DecisionFrame f;
        while(!diagnostic_exit_.load()){
          if(diagnostic_ring_.pop(f)){
            try{std_msgs::msg::String message;message.data=decision_json(f,diagnostic_ring_.dropped());decision_pub_->publish(message);}
            catch(...){diagnostic_publish_failures_.fetch_add(1);}
          }else std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
      });
    }
    state_sub_=node_->create_subscription<control_msgs::msg::JointTrajectoryControllerState>(
      "/arm_controller/controller_state",rclcpp::QoS(16).reliable(),[this](const StateMessage::ConstSharedPtr msg){on_state(*msg);});
    pose_sub_=node_->create_subscription<geometry_msgs::msg::PoseStamped>(params_.pose_command_in_topic,1,
      [this](const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg){if(!failed_&&!paused_){pose_=*msg;pose_receipt_=Clock::now();}});
    if(task_enabled_)raw_pose_sub_=node_->create_subscription<geometry_msgs::msg::PoseStamped>("/v3/hand_requested_target",32,
      [this](const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg){
        if(!failed_&&!paused_){raw_poses_.push_back(*msg);while(raw_poses_.size()>32)raw_poses_.pop_front();}
      });
    switch_service_=node_->create_service<moveit_msgs::srv::ServoCommandType>("~/switch_command_type",
      [this](const std::shared_ptr<moveit_msgs::srv::ServoCommandType::Request> request,
             std::shared_ptr<moveit_msgs::srv::ServoCommandType::Response> response){
        response->success=!failed_&&request->command_type==static_cast<int8_t>(v3_servo::CommandType::POSE);
      });
    pause_service_=node_->create_service<std_srvs::srv::SetBool>("~/pause_servo",
      [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
             std::shared_ptr<std_srvs::srv::SetBool::Response> response){pause(request->data,*response);});
    watchdog_=node_->create_wall_timer(std::chrono::milliseconds(8),[this]{
      if(initialized_&&!paused_&&!failed_&&seconds(Clock::now()-state_receipt_)>=.024)
        fail("controller command feedback expired; queued motion must be stopped by the hardware lease");
      publish_status();
    });
    RCLCPP_INFO(node_->get_logger(),"Fixed Servo target grid: 8 ms, queued horizon 32 ms; waiting for stationary command feedback");
  }
  ~FixedServoNode(){
    // The caller keeps the ROS context valid until all upstream worker threads
    // have joined. Servo::~Servo stops and joins CollisionMonitor; the scene
    // destructor then stops its monitor/publishing threads.
    watchdog_.reset();state_sub_.reset();pose_sub_.reset();
    diagnostic_exit_=true;if(diagnostic_worker_.joinable())diagnostic_worker_.join();
    servo_.reset();robot_state_.reset();scene_.reset();
  }
 private:
  using Clock=std::chrono::steady_clock;
  using StateMessage=control_msgs::msg::JointTrajectoryControllerState;
  using Point=ServoIntervalPoint;
  static constexpr int64_t tick_ns=8000000,horizon_ns=32000000;
  static double seconds(Clock::duration dt){return std::chrono::duration<double>(dt).count();}
  static int64_t stamp_ns(const builtin_interfaces::msg::Time& stamp){return int64_t(stamp.sec)*1000000000+stamp.nanosec;}
  static bool stationary(const Point& p){
    for(size_t i=0;i<6;++i)if(std::abs(p.velocity[i])>1e-8||std::abs(p.acceleration[i])>1e-8)return false;
    return true;
  }
  static std::vector<double> vector(const Joints& a){return {a.begin(),a.end()};}
  static double max_difference(const Joints& a,const Joints& b){
    double d=0.;for(size_t i=0;i<6;++i)d=std::max(d,std::abs(a[i]-b[i]));return d;
  }
  bool command_ready()const{
    if(!have_state_||!quiet_since_||seconds(Clock::now()-state_receipt_)>=.024||
       seconds(Clock::now()-*quiet_since_)<.08)return false;
    const double age=(node_->now().nanoseconds()-state_stamp_)*1e-9;
    return age>=-.024&&age<=.024;
  }
  bool future_stationary()const{
    if(!initialized_)return true;
    if(!stationary(tail_)||stopping_)return false;
    for(const auto& p:window_)if(p.time_ns>=state_stamp_+tick_ns &&
        (!stationary(p)||max_difference(p.position,command_q_)>1e-10))return false;
    return true;
  }
  void parse_state(const StateMessage& msg){
    if(msg.joint_names.size()!=6||msg.output.positions.size()!=6||msg.reference.positions.size()!=6||
       msg.reference.velocities.size()!=6||msg.reference.accelerations.size()!=6||
       msg.feedback.positions.size()!=6||msg.feedback.velocities.size()!=6)
      throw std::runtime_error("incomplete controller command/reference/measured state");
    std::array<size_t,6> indices{};
    for(size_t i=0;i<6;++i){
      const auto first=std::find(msg.joint_names.begin(),msg.joint_names.end(),names_[i]);
      if(first==msg.joint_names.end()||std::count(msg.joint_names.begin(),msg.joint_names.end(),names_[i])!=1)
        throw std::runtime_error("ambiguous controller joint names");
      indices[i]=std::distance(msg.joint_names.begin(),first);
    }
    const auto now=Clock::now();const int64_t stamp=stamp_ns(msg.header.stamp);
    const double age=(node_->now().nanoseconds()-stamp)*1e-9;
    if(age<-.024||age>.024||stamp<=state_stamp_)
      throw std::runtime_error("stale/replayed controller target timestamp");
    if(initialized_&&!paused_&&stamp-state_stamp_!=tick_ns)
      throw std::runtime_error("controller target clock skipped a tick; targets are never relabeled or caught up");
    const bool continuous=have_state_&&seconds(now-state_receipt_)<.024;
    bool quiet=true;Joints q{};
    for(size_t i=0;i<6;++i){
      const auto n=indices[i];q[i]=msg.output.positions[n];
      const double reference=msg.reference.positions[n],v=msg.reference.velocities[n],a=msg.reference.accelerations[n];
      const double measured=msg.feedback.positions[n],measured_v=msg.feedback.velocities[n];
      if(!std::isfinite(q[i])||!std::isfinite(reference)||!std::isfinite(v)||!std::isfinite(a)||
         !std::isfinite(measured)||!std::isfinite(measured_v)||std::abs(q[i]-measured)>generated_guard_.tracking_error)
        throw std::runtime_error("invalid controller state or following error");
      measured_q_[i]=measured;measured_v_[i]=measured_v;command_v_[i]=v;
      quiet=quiet&&std::abs(q[i]-reference)<=1e-10&&std::abs(v)<=1e-8&&std::abs(a)<=1e-8&&std::abs(measured_v)<.002;
    }
    if(quiet){
      if(!continuous||!quiet_since_||max_difference(q,quiet_q_)>1e-10){quiet_since_=now;quiet_q_=q;}
    }else quiet_since_.reset();
    command_q_=q;state_stamp_=stamp;state_receipt_=now;have_state_=true;
  }
  void on_state(const StateMessage& msg){
    if(failed_)return;
    const auto diagnostic_begin=Clock::now();
    decision_=DecisionFrame{};decision_.cycle=++diagnostic_cycle_;
    decision_.callback_period_us=last_diagnostic_cycle_?seconds(diagnostic_begin-*last_diagnostic_cycle_)*1e6:0.;
    last_diagnostic_cycle_=diagnostic_begin;
    decision_.before_q=tail_.position;decision_.before_v=tail_.velocity;
    try{
      parse_state(msg);
      if(paused_){publish_status();record_decision(diagnostic_begin);return;}
      if(!initialized_){if(command_ready())initialize();publish_status();record_decision(diagnostic_begin);return;}
      const auto begin=Clock::now();
      cycle_begin_=begin;generation_us_=validation_us_=0.;scene_checks_=0;
      const auto expected=std::find_if(window_.begin(),window_.end(),[this](const Point& p){return p.time_ns==state_stamp_+tick_ns;});
      if(expected==window_.end()||max_difference(expected->position,command_q_)>1e-10)
        throw std::runtime_error("controller output differs from immutable Servo target sequence");
      auto interval=next_interval();
      generation_us_=seconds(Clock::now()-begin)*1e6;
      const auto& candidate=interval.back();
      Guard next_guard=generated_guard_;decision_.guard_ok=0;
      next_guard.check(candidate.position,candidate.position,.008);decision_.guard_ok=1;
      validate_interval_and_stop(interval,begin);
      validation_us_=seconds(Clock::now()-begin)*1e6-generation_us_;
      if(seconds(Clock::now()-begin)>.006)
        throw std::runtime_error("Servo generation/scene validation exceeded 6 ms; no target submitted");
      append_interval(interval);
      generated_guard_=next_guard;
      publish_window();decision_.submitted=true;publish_status();
    }catch(const std::exception& error){
      if(cycle_begin_)validation_us_=std::max(0.,seconds(Clock::now()-*cycle_begin_)*1e6-generation_us_);
      std::strncpy(decision_.reason.data(),error.what(),decision_.reason.size()-1);
      fail(error.what());
    }
    record_decision(diagnostic_begin);
    cycle_begin_.reset();
  }
  void record_decision(const Clock::time_point& begin){
    if(!diagnostics_enabled_)return;
    const auto start=Clock::now();
    decision_.monotonic=seconds(start.time_since_epoch());decision_.cycle_us=seconds(start-begin)*1e6;
    decision_.enqueue_us_previous=diagnostic_enqueue_us_;
    decision_.command_stamp_ns=state_stamp_;decision_.target_stamp_ns=pose_?stamp_ns(pose_->header.stamp):decision_.target_stamp_ns;
    decision_.controller_state_age_ms=(node_->now().nanoseconds()-state_stamp_)*1e-6;
    decision_.following_scale=feedback_scale_;decision_.tracking_error=tracking_error_;decision_.stop_error=stop_error_;
    decision_.condition=condition_;decision_.status=static_cast<int>(status_);decision_.stopping=stopping_;
    decision_.after_q=tail_.position;decision_.after_v=tail_.velocity;decision_.after_a=tail_.acceleration;
    decision_.measured_q=measured_q_;decision_.command_q=command_q_;
    decision_.partitioned=task_enabled_;
    if(task_enabled_){
      std::strncpy(decision_.task_reason.data(),task_reason(task_reason_),decision_.task_reason.size()-1);
      const auto& t=task_solution_;const auto& d=t.partition;
      decision_.position_sigma=d.position_sigma;decision_.retained_sigma=d.retained_sigma;decision_.weak_sigma=d.weak_sigma;
      decision_.scaled_condition=d.scaled_condition;decision_.task_low_weight=t.low_weight;decision_.task_weak_trend=t.weak_trend;
      decision_.task_m1=d.m1;decision_.task_m2=d.m2;decision_.task_weak_gap=d.gap;
      decision_.task_elbow_sine=d.elbow_sine;decision_.task_shoulder_distance=d.shoulder_distance;
      decision_.task_position_correction=t.position_correction;decision_.task_rotation_correction=t.rotation_correction;
      decision_.task_active=t.active;decision_.task_recovering=t.recovering;decision_.task_transitions=t.transitions;
      for(int i=0;i<3;++i)decision_.relaxation_axis[i]=d.weak[i];
      if(task_raw_&&pose_){
        auto pack=[](const Eigen::Isometry3d& p){const Eigen::Quaterniond r(p.linear());
          return std::array<double,7>{p.translation().x(),p.translation().y(),p.translation().z(),r.x(),r.y(),r.z(),r.w()};};
        const auto actual=task_sample(measured_q_).pose;
        const auto reference=v3_servo::poseFromPoseStamped(*pose_).pose;
        decision_.raw_pose=pack(*task_raw_);decision_.execution_reference=pack(reference);decision_.actual_tcp=pack(actual);
        decision_.accepted_tcp=pack(task_sample(tail_.position).pose);
        decision_.solver_reference=pack(task_solver_reference_);
        const Eigen::Vector3d error=task_log(task_raw_->linear()*actual.linear().transpose());
        decision_.raw_actual_error_rad=error.norm();decision_.raw_actual_error_m=(task_raw_->translation()-actual.translation()).norm();
        decision_.raw_reference_error_rad=task_log(task_raw_->linear()*reference.linear().transpose()).norm();
        decision_.relaxed_error_rad=d.weak.dot(error);set_robot_state();
      }
    }
    decision_.vmax=vmax_;decision_.amax=amax_;decision_.jmax=jmax_;
    for(size_t i=0;i<64;++i){v3_servo::CollisionObservation next;
      if(!servo_->popCollisionObservation(next))break;collision_observation_=next;}
    const auto& observation=collision_observation_;
    decision_.collision_sequence=observation.sequence;
    decision_.collision_dropped=servo_->droppedCollisionObservations();
    if(observation.sequence){
      decision_.collision_observed_at=observation.monotonic;decision_.collision_query_scale=observation.scale;
      decision_.self_collision=observation.self_collision;decision_.world_collision=observation.world_collision;
      decision_.self_distance=observation.self_distance;decision_.world_distance=observation.world_distance;
      decision_.self_a=observation.self_a;decision_.self_b=observation.self_b;
      decision_.world_a=observation.world_a;decision_.world_b=observation.world_b;
    }
    diagnostic_ring_.push(decision_);
    diagnostic_enqueue_us_=seconds(Clock::now()-start)*1e6;
  }
  void initialize(){
    if(!command_ready())throw std::runtime_error("stationary commanded anchor is not fresh for 80 ms");
    tail_=Point{};tail_.position=command_q_;tail_.time_ns=state_stamp_+tick_ns;
    brake_terminal_=command_q_;
    window_.clear();
    // An exact stationary bridge on the controller's grid, not a measured-q
    // reset and not a zero-header replay of old moving samples.
    for(int i=-1;i<=4;++i){auto p=tail_;p.time_ns+=i*tick_ns;window_.push_back(p);}
    tail_=window_.back();generated_guard_.reset(command_q_);
    following_governor_=FollowingGovernor{};
    task_solver_.reset();task_solution_=TaskSolution{};task_reason_=TaskReason::None;
    reset_ruckig(tail_);stopping_=false;initialized_=true;
    publish_window();
  }
  void reset_ruckig(const Point& state){
    ruckig_.reset();output_=ruckig::OutputParameter<6>();
    input_.current_position=state.position;input_.current_velocity=state.velocity;input_.current_acceleration=state.acceleration;
    input_.target_position=state.position;input_.target_velocity.fill(0.);input_.target_acceleration.fill(0.);
  }
  void set_robot_state(){
    robot_state_->setJointGroupPositions(group_,tail_.position.data());
    robot_state_->setJointGroupVelocities(group_,tail_.velocity.data());
    robot_state_->setJointGroupAccelerations(group_,tail_.acceleration.data());robot_state_->update();
  }
  bool pose_fresh()const{
    if(!pose_||seconds(Clock::now()-pose_receipt_)>=params_.incoming_command_timeout)return false;
    const double age=(node_->now().nanoseconds()-stamp_ns(pose_->header.stamp))*1e-9;
    return age>=-.04&&age<params_.incoming_command_timeout;
  }
  double approach_fraction(const Eigen::Vector3d& error,const Eigen::Vector3d& travel_to_rest,double weight)const{
    const double squared=error.squaredNorm();
    if(squared<=1e-18)return 0.;
    // 以已排队指令的尾部为起点比较：目标还剩多远、现在刹车还会走多远。
    // 进入两倍停车距离后减速；预计恰好停到目标时，请求速度降到零。
    const double remaining_fraction=1.-travel_to_rest.dot(error)/squared;
    const double taper=std::clamp(2.*remaining_fraction,0.,1.);
    return follow_fraction_*(1.-weight*(1.-taper));
  }
  double condition(const Joints& q){
    return singularity_condition(*robot_state_,group_,q);
  }
  TaskSample task_sample(const TaskQ& q){
    return s5_task_sample(*robot_state_,group_,q);
  }
  TaskSample task_sample(const Joints& q){return task_sample(TaskQ(Eigen::Map<const TaskQ>(q.data())));}
  bool pair_raw_target(){
    task_raw_.reset();
    if(!pose_fresh()||pose_->header.frame_id!="base_link")return false;
    for(auto it=raw_poses_.rbegin();it!=raw_poses_.rend();++it){
      if(stamp_ns(it->header.stamp)!=stamp_ns(pose_->header.stamp))continue;
      auto raw=v3_servo::poseFromPoseStamped(*it);
      if(raw.frame_id!="base_link"||!v3_servo::isValidCommand(raw))return false;
      task_raw_=raw.pose;return true;
    }return false;
  }
  v3_servo::KinematicState task_command(const v3_servo::PoseCommand& command){
    const auto begin=Clock::now();task_anchor_=task_sample(tail_.position);
    TaskQ step;step.head<3>()=command.pose.translation()-task_anchor_.pose.translation();
    step.tail<3>()=task_log(command.pose.linear()*task_anchor_.pose.linear().transpose());
    // Separate physical units, then a common joint-rate scale preserves the
    // hierarchy. Upstream JOINT_JOG still owns collision and joint limiting.
    step.head<3>()*=std::min(1.,params_.scale.linear*.008/std::max(step.head<3>().norm(),1e-12));
    step.tail<3>()*=std::min(1.,params_.scale.rotational*.008/std::max(step.tail<3>().norm(),1e-12));
    task_solution_=task_solver_.solve(Eigen::Map<const TaskQ>(tail_.position.data()),step,.008,
      [this](const TaskQ& q){return task_sample(q);},task_log(task_raw_->linear()*task_anchor_.pose.linear().transpose()).norm());
    task_reason_=task_solution_.reason;
    if(task_reason_==TaskReason::None){
      const auto& cfg=task_solver_.config();
      task_reason_=task_pose_check(task_sample(measured_q_),*task_raw_,task_anchor_,task_solution_.partition,cfg,0.,false,false);
      // Also check the bridge's executable reference against the raw target.
      TaskSample reference;reference.pose=v3_servo::poseFromPoseStamped(*pose_).pose;
      if(task_reason_==TaskReason::None)task_reason_=task_pose_check(reference,*task_raw_,task_anchor_,task_solution_.partition,cfg,0.,false);
    }
    std::vector<double> velocity(6,0.);
    if(task_reason_==TaskReason::None){
      double scale=1.;for(size_t i=0;i<6;++i)scale=std::min(scale,vmax_[i]*.008/std::max(std::abs(task_solution_.delta[i]),1e-12));
      for(size_t i=0;i<6;++i)velocity[i]=scale*task_solution_.delta[i]/.008;
      task_solver_reference_=task_sample(TaskQ(Eigen::Map<const TaskQ>(tail_.position.data())+scale*task_solution_.delta)).pose;
    }
    set_robot_state();
    singular_limited_=task_solution_.low_weight<.999||task_reason_!=TaskReason::None;
    recovering_=task_solution_.recovering;
    decision_.task_solve_us=seconds(Clock::now()-begin)*1e6;
    servo_->setCommandType(v3_servo::CommandType::JOINT_JOG);
    auto raw=servo_->getNextJointState(robot_state_,v3_servo::JointJogCommand{names_,velocity});
    servo_->setCommandType(v3_servo::CommandType::POSE);return raw;
  }
  bool task_motion_allowed(const std::vector<Point>& interval,const JointStopProfile& stop){
    if(!task_raw_){task_reason_=TaskReason::RawTargetUnavailable;return false;}
    const auto& cfg=task_solver_.config();
    auto check=[&](const Joints& q,double t,bool path_check=true){
      const auto sample=task_sample(q);
      const auto d=task_margins(sample,cfg,task_solution_.partition);
      TaskReason reason=task_admission(d,cfg,cfg.allow_relaxation);
      if(reason==TaskReason::None)reason=task_pose_check(sample,*task_raw_,task_anchor_,task_solution_.partition,cfg,t,
        task_solution_.active||task_solution_.low_weight<1.,path_check);
      if(reason!=TaskReason::None){task_reason_=reason;return false;}return true;
    };
    bool ok=true;
    // The old queued horizon is immutable but rechecked against the current
    // goal. A changed goal can be infeasible; never relabel it as satisfied.
    for(const auto& p:window_)if(p.time_ns>=state_stamp_+tick_ns)ok=check(p.position,0.,false)&&ok;
    for(const auto& p:interval)ok=check(p.position,p.time_ns*1e-9)&&ok;
    for(double t:stop.validation_times()){
      Joints q,v,a;if(!stop.sample_at(t,q,v,a))throw std::runtime_error("invalid partitioned stop sample");
      ok=check(q,.008+t)&&ok;
    }
    set_robot_state();return ok;
  }
  JointStopProfile brake_from(const Point& p)const{
    JointStopProfile stop;
    if(!stop.start(vector(p.position),vector(p.velocity),vector(p.acceleration),vmax_,amax_,jmax_,1.5))
      throw std::runtime_error("governor cannot construct a bounded stop: "+stop.error());
    return stop;
  }
  bool singular_stop_allowed(const std::vector<Point>& interval,const JointStopProfile& stop){
    const auto& candidate=interval.back();
    const double ceiling=std::max(condition_,params_.hard_stop_singularity_threshold-1.);
    for(const auto& p:interval){
      if(condition(p.position)>ceiling+1e-6){set_robot_state();return false;}
      if(condition_>=params_.hard_stop_singularity_threshold){
        const double cap=2.*Guard::radians_per_degree;
        for(size_t i=0;i<6;++i){
          const double upper=p.velocity[i]+std::pow(std::max(p.acceleration[i],0.),2)/(2*jmax_[i]);
          const double lower=p.velocity[i]-std::pow(std::max(-p.acceleration[i],0.),2)/(2*jmax_[i]);
          if(upper>cap+1e-9||lower< -cap-1e-9){set_robot_state();return false;}
        }
      }
    }
    // Sample the complete commanded stop, not just the next IK solution. When
    // starting outside the normal region, every sample must avoid worsening it.
    const bool allowed=singularity_stop_allowed(condition_,params_.hard_stop_singularity_threshold,
      stop,!stationary(candidate),[this](const Joints& q){return condition(q);});
    set_robot_state();return allowed;
  }
  v3_servo::KinematicState directional_command(const v3_servo::PoseCommand& command){
    // KDL stays the IK solver. Above the warning threshold the native POSE
    // path cannot leave its hard zone. Admit only a locally improving KDL
    // direction there, via Servo JOINT_JOG (collision/limits remain active).
    const auto tip=v3_servo::getIKSolverTipFrame(robot_state_,params_.move_group_name);
    if(!tip||command.frame_id!="base_link")throw std::runtime_error("directional recovery requires base_link and a KDL tip");
    const Eigen::Isometry3d current=robot_state_->getGlobalLinkTransform("base_link").inverse()*robot_state_->getGlobalLinkTransform(*tip);
    Eigen::VectorXd delta(6);delta.head(3)=command.pose.translation()-current.translation();
    const Eigen::AngleAxisd rotation(command.pose.linear()*current.linear().transpose());
    delta.tail(3)=rotation.angle()*rotation.axis();
    const double step_scale=std::min({1.,.0005/std::max(delta.head(3).norm(),1e-12),.002/std::max(delta.tail(3).norm(),1e-12)});
    delta*=step_scale;
    v3_servo::JointNameToMoveGroupIndexMap ids;for(size_t i=0;i<6;++i)ids.emplace(names_[i],i);
    const auto [code,dq]=v3_servo::jointDeltaFromIK(delta,robot_state_,params_,ids);
    std::vector<double> velocity(6,0.);
    if(code==v3_servo::StatusCode::NO_WARNING&&dq.size()==6&&dq.allFinite()){
      Joints proposed=tail_.position;for(size_t i=0;i<6;++i)proposed[i]+=dq[i];
      const auto decision=singularity_direction(condition_,condition(proposed),params_.lower_singularity_threshold,
        params_.hard_stop_singularity_threshold,dq.cwiseAbs().maxCoeff());set_robot_state();
      for(size_t i=0;i<6;++i)velocity[i]=dq[i]*decision.scale/.008;
      decision_.direction_called=true;decision_.direction_scale=decision.scale;
      singular_limited_=decision.limited||decision.scale<.999;recovering_=decision.recovering;
    }else singular_limited_=true;
    servo_->setCommandType(v3_servo::CommandType::JOINT_JOG);
    auto raw=servo_->getNextJointState(robot_state_,v3_servo::JointJogCommand{names_,velocity});
    servo_->setCommandType(v3_servo::CommandType::POSE);return raw;
  }
  // 将完整的手柄目标变成“本周期想跟随多快”。这里不直接发送关节命令。
  // tail_ 是已排队指令的末端，不是实测位置。必须从它继续，才能保持 q/v/a 连续。
  // 速度档设置上限；误差比例、停车余量和后面的保护仍可能让实际速度更低。
  v3_servo::PoseCommand tracking_pose_command(){
    auto command=v3_servo::poseFromPoseStamped(*pose_);
    if(!v3_servo::isValidCommand(command))
      throw std::runtime_error("invalid Pose command");
    if(velocity_tracking_){
      // 位姿误差越大，请求速度越高；MoveIt 仍做逆解、速度限制、奇异及碰撞减速。
      // 先按响应时间取一小步，再让 Ruckig 平滑该步对应的速度。
      // 若把每个小步都当作必须停下的终点，就会反复加速/刹车，表现为爬行。
      const auto tip=v3_servo::getIKSolverTipFrame(robot_state_,params_.move_group_name);
      if(!tip||!robot_state_->knowsFrameTransform(command.frame_id))
        throw std::runtime_error("tracking requires a robot-model pose frame and IK tip");
      const Eigen::Isometry3d current=robot_state_->getGlobalLinkTransform(command.frame_id).inverse()*
          robot_state_->getGlobalLinkTransform(*tip);
      const Eigen::Vector3d translation=command.pose.translation()-current.translation();
      double linear_fraction=follow_fraction_,angular_fraction=follow_fraction_;
      if(stationary(tail_)){
        stroke_brake_weight_=brake_weight_;
      }else if(tcp_speed_limit_>0.){
        robot_state_->setJointGroupPositions(group_,brake_terminal_.data());
        const Eigen::Isometry3d stopped=robot_state_->getGlobalLinkTransform(command.frame_id).inverse()*
            robot_state_->getGlobalLinkTransform(*tip);
        set_robot_state();
        // 已经高速运动时，靠近目标也必须继续保留提前刹车权重。
        // 否则误差一变小就撤掉刹车，TCP 会反复冲过目标。停稳后才重置。
        const double requested_m_s=translation.norm()*follow_fraction_/.008;
        const double baseline_m_s=Guard::baseline_tcp_mm_s/1000.;
        stroke_brake_weight_=std::max(stroke_brake_weight_,std::clamp(requested_m_s/baseline_m_s-1.,0.,1.));
        for(double v:tail_.velocity)
          stroke_brake_weight_=std::max(stroke_brake_weight_,std::clamp(std::abs(v)/(10.*Guard::radians_per_degree)-1.,0.,1.));
        linear_fraction=approach_fraction(translation,stopped.translation()-current.translation(),stroke_brake_weight_);
        const Eigen::AngleAxisd desired_rotation(current.linear().transpose()*command.pose.linear());
        const Eigen::AngleAxisd brake_rotation(current.linear().transpose()*stopped.linear());
        angular_fraction=approach_fraction(desired_rotation.angle()*desired_rotation.axis(),
                                           brake_rotation.angle()*brake_rotation.axis(),stroke_brake_weight_);
      }
      decision_.linear_fraction=linear_fraction;decision_.angular_fraction=angular_fraction;
      command.pose.translation()=current.translation()+linear_fraction*translation;
      command.pose.linear()=Eigen::Quaterniond(current.linear()).slerp(angular_fraction,Eigen::Quaterniond(command.pose.linear())).toRotationMatrix();
    }
    return command;
  }

  // 分开计算两类量：当前实测跟随误差，以及“现在开始刹车”所需的指令余量。
  // 仿真反馈几乎不落后时，第二类量仍可要求减速；它不能标成当前实际误差。
  void update_following_risk(const JointStopProfile& initial_stop){
    decision_.following_evaluated=true;
    following_governor_.observe(tail_.position,tail_.velocity);
    tracking_error_=max_difference(command_q_,measured_q_);
    stop_error_=following_governor_.risk(initial_stop,measured_q_);
    for(const auto& p:window_){
      if(p.time_ns>=state_stamp_+tick_ns)
        stop_error_=std::max(stop_error_,max_difference(p.position,measured_q_));
    }
    if(governor_enabled_){
      const double growing_error=FollowingGovernor::growing_error(
        command_q_,command_v_,measured_q_,measured_v_);
      feedback_scale_=FollowingGovernor::scale(std::max(stop_error_,growing_error));
    }
  }

  // 此处只生成候选段。调用者还要核对关节行程、奇异点、完整停车轨迹和场景。
  // 使用原生 Ruckig 平滑速度，不把每 8 ms 的微小位移当成必须停车的终点。
  std::vector<Point> smooth_candidate(const v3_servo::KinematicState& raw,
                                      const JointStopProfile& initial_stop){
    if(raw.positions.size()!=6||!raw.positions.allFinite()||
       raw.velocities.size()!=6||!raw.velocities.allFinite())
      throw std::runtime_error("invalid MoveIt IK target");
    input_.current_position=tail_.position;
    input_.current_velocity=tail_.velocity;
    input_.current_acceleration=tail_.acceleration;
    Joints requested_velocity{};
    for(size_t i=0;i<6;++i)requested_velocity[i]=raw.velocities[i];
    const double joint_scale=joint_governor_.scale(tail_.position,requested_velocity,initial_stop);
    decision_.smoother_called=true;decision_.joint_scale=joint_scale;
    for(size_t i=0;i<6;++i){decision_.raw_q[i]=raw.positions[i];decision_.raw_v[i]=raw.velocities[i];}
    joint_limited_=joint_scale<.999;
    const double target_scale=std::min(feedback_scale_,joint_scale);
    for(size_t i=0;i<6;++i){
      input_.target_position[i]=tail_.position[i]+target_scale*(raw.positions[i]-tail_.position[i]);
      // 非连续跟随模式保留上游 RuckigFilterPlugin 的目标速度规则。
      input_.target_velocity[i]=target_scale*(velocity_tracking_?raw.velocities[i]:
        input_.current_velocity[i]+input_.current_acceleration[i]*.008);
      input_.target_acceleration[i]=0.;
    }
    decision_.target_q=input_.target_position;decision_.target_v=input_.target_velocity;
    const auto result=ruckig_.update(input_,output_);
    if(result!=ruckig::Result::Working&&result!=ruckig::Result::Finished)
      throw std::runtime_error("native Ruckig rejected Servo target: "+std::to_string(static_cast<int>(result)));
    auto interval=sample_servo_interval(output_.trajectory,output_.time-.008,output_.time);
    if(interval.empty()||max_difference(interval.front().position,tail_.position)>1e-10||
       max_difference(interval.front().velocity,tail_.velocity)>1e-8||
       max_difference(interval.front().acceleration,tail_.acceleration)>1e-8)
      throw std::runtime_error("native Ruckig interval does not begin at the last commanded q/v/a");
    return interval;
  }

  // 一次控制周期只做三件事：评估旧指令能否停下、提出新候选、接受或连续制动。
  // 已发布的 32 ms 指令队列不能改写；任何保护拒绝都从队尾继续刹车。
  std::vector<Point> next_interval(){
    candidate_stop_.reset();
    set_robot_state();
    decision_.fresh=pose_fresh();decision_.target_stamp_ns=pose_?stamp_ns(pose_->header.stamp):0;
    bool follow=decision_.fresh&&!stopping_;
    task_reason_=TaskReason::None;
    if(task_enabled_&&follow&&!pair_raw_target()){task_reason_=TaskReason::RawTargetUnavailable;follow=false;}
    condition_=condition(tail_.position);set_robot_state();
    singular_limited_=false;hard_limited_=false;recovering_=false;feedback_scale_=1.;
    joint_limited_=stopping_&&joint_limited_;
    const auto initial_stop=brake_from(tail_);
    update_following_risk(initial_stop);
    v3_servo::KinematicState raw;
    if(follow){
      servo_->setCommandType(v3_servo::CommandType::POSE);
      const auto command=tracking_pose_command();
      if(task_enabled_){raw=task_command(command);if(task_reason_!=TaskReason::None)follow=false;}
      else if(condition_>=params_.lower_singularity_threshold)raw=directional_command(command);
      else raw=servo_->getNextJointState(robot_state_,command);
    }else{
      // Query the same upstream collision/singularity/limit handling while
      // holding or stopping. This target is not sent to the native smoother.
      servo_->setCommandType(v3_servo::CommandType::JOINT_JOG);
      raw=servo_->getNextJointState(robot_state_,v3_servo::JointJogCommand{names_,std::vector<double>(6,0.)});
      servo_->setCommandType(v3_servo::CommandType::POSE);
    }
    status_=servo_->getStatus();
    const auto observation=servo_->observation();
    decision_.upstream_collision=observation.collision_scale;
    decision_.upstream_singularity=observation.singularity_scale;
    decision_.upstream_joint_velocity=observation.joint_velocity_scale;
    if(status_==v3_servo::StatusCode::INVALID)throw std::runtime_error("MoveIt Servo rejected the input");
    const bool hard=status_==v3_servo::StatusCode::HALT_FOR_COLLISION||
                    status_==v3_servo::StatusCode::HALT_FOR_SINGULARITY||status_==v3_servo::StatusCode::JOINT_BOUND;
    if(hard){
      hard_limited_=true;
      if(status_==v3_servo::StatusCode::JOINT_BOUND){
        // Reject this outward IK request and brake continuously. The interval
        // and complete stop still pass position, dynamics and scene validation.
        // Keep the native status visible; a new inward request can leave rest.
        joint_limited_=true;follow=false;
      }else{
        if(!future_stationary())throw std::runtime_error("MoveIt hard halt ("+
          v3_servo::SERVO_STATUS_CODE_MAP.at(status_)+") with queued motion; hardware stop required");
        return hold_interval();
      }
    }
    if(follow){
      auto interval=smooth_candidate(raw,initial_stop);
      decision_.candidate_q=interval.back().position;decision_.candidate_v=interval.back().velocity;decision_.candidate_a=interval.back().acceleration;
      const auto candidate_stop=brake_from(interval.back());
      const bool tracking_ok=!governor_enabled_||following_governor_.risk(candidate_stop,measured_q_)<=FollowingGovernor::budget;
      const bool joints_ok=joint_governor_.allows(interval,tail_.position)&&joint_governor_.allows(candidate_stop,tail_.position);
      const bool singular_ok=tracking_ok&&joints_ok?(task_enabled_?task_motion_allowed(interval,candidate_stop):
        singular_stop_allowed(interval,candidate_stop)):true;
      decision_.task_candidate_ok=task_enabled_&&tracking_ok&&joints_ok?int(singular_ok):-1;
      decision_.tracking_ok=tracking_ok;decision_.joints_ok=joints_ok;
      decision_.singular_ok=tracking_ok&&joints_ok?int(singular_ok):-1;
      if(tracking_ok&&joints_ok&&singular_ok){candidate_stop_.emplace(candidate_stop);return interval;}
      if(!tracking_ok)feedback_scale_=0.;
      if(!joints_ok)joint_limited_=true;
      if(!singular_ok)singular_limited_=true;
      // Reject only the new interval. The immutable queue is retained and a
      // native jerk-limited stop begins exactly at its tail, without q resets.
      follow=false;
    }
    if(!stopping_&&stationary(tail_))return hold_interval();
    if(!stopping_){
      if(!stop_.start(vector(tail_.position),vector(tail_.velocity),vector(tail_.acceleration),vmax_,amax_,jmax_,1.5))
        throw std::runtime_error("Servo stop unavailable: "+stop_.error());
      stop_knots_=stop_.validation_times();stopping_=true;
      RCLCPP_WARN(node_->get_logger(),"Servo input/constraint stop: native stop %.6f s after explicit 32 ms queued horizon",stop_.duration());
    }
    const double start=stop_.elapsed();
    if(!stop_.step(.008))throw std::runtime_error("Servo stop failed: "+stop_.error());
    std::vector<int64_t> ticks{0,tick_ns};
    for(double t:stop_knots_)if(t>start&&t<start+.008)ticks.push_back(std::llround((t-start)*1e9));
    std::sort(ticks.begin(),ticks.end());ticks.erase(std::unique(ticks.begin(),ticks.end()),ticks.end());
    std::vector<Point> points;
    for(auto ns:ticks){
      Point p;p.time_ns=ns;
      if(!stop_.sample_at(std::min(start+ns*1e-9,stop_.duration()),p.position,p.velocity,p.acceleration))
        throw std::runtime_error("invalid native stop knot");
      points.push_back(p);
    }
    // The terminal sample is part of this interval and is emitted before hold.
    if(stop_.finished()){stopping_=false;reset_ruckig(points.back());}
    return points;
  }
  std::vector<Point> hold_interval()const{
    auto first=tail_,last=tail_;first.time_ns=0;last.time_ns=tick_ns;return {first,last};
  }
  void validate_interval_and_stop(const std::vector<Point>& interval,const Clock::time_point& begin){
    if(interval.size()<2||interval.front().time_ns!=0||interval.back().time_ns!=tick_ns)
      throw std::runtime_error("incomplete Servo interval");
    const auto& candidate=interval.back();
    if(task_enabled_&&task_raw_){
      // Evaluate even the replacement brake. Task infeasibility cannot cancel
      // a continuous safety stop or reset the command queue. Such a submitted
      // brake has final_task_gate=0 and is never counted as task success.
      const auto task_stop=candidate_stop_?*candidate_stop_:brake_from(candidate);
      decision_.task_final_ok=task_motion_allowed(interval,task_stop)?1:0;
      if(decision_.task_candidate_ok==1&&decision_.task_final_ok!=1)
        throw std::runtime_error("accepted task candidate failed final validation");
    }
    for(const auto& p:interval)for(size_t i=0;i<6;++i)
      if(!std::isfinite(p.position[i])||!std::isfinite(p.velocity[i])||!std::isfinite(p.acceleration[i])||
         std::abs(p.velocity[i])>vmax_[i]+1e-8||std::abs(p.acceleration[i])>amax_[i]+1e-8)
        throw std::runtime_error("native Servo interval exceeded limits");
    // Collision at an already stationary command is reported to the supervisor
    // without inventing a move out of collision. A moving window fails above.
    if(stationary(candidate)&&future_stationary()&&max_difference(candidate.position,tail_.position)<=1e-10)return;
    // The admitted candidate already has this exact native stop. Do not solve
    // it again inside the same 6 ms generation/validation budget.
    if(!candidate_stop_)candidate_stop_.emplace(brake_from(candidate));
    const auto& stop=*candidate_stop_;
    for(size_t i=0;i<6;++i)brake_terminal_[i]=candidate.position[i]+stop.displacement()[i];
    for(size_t i=0;i<6;++i)if(stop.lower_position()[i]<generated_guard_.lower[i]||stop.upper_position()[i]>generated_guard_.upper[i])
      throw std::runtime_error("Servo stop envelope exceeds joint bounds");
    auto budget=[&]{if(seconds(Clock::now()-begin)>.006)throw std::runtime_error("Servo stop-envelope scene check exceeded 6 ms");};
    budget();
    // RO lock prevents a scene update midway through this discrete check. The
    // current measured scene (including attached bodies) is retained. This is
    // not continuous collision detection or a physical stopping proof.
    planning_scene_monitor::LockedPlanningSceneRO scene(scene_);
    std::vector<Point> samples;samples.reserve(128);
    // Recheck the already queued horizon against this same scene snapshot.
    // Supervisor additionally revokes the lease on a moving scene-epoch change.
    for(const auto& p:window_)if(p.time_ns>=state_stamp_+tick_ns)samples.push_back(p);
    samples.insert(samples.end(),interval.begin(),interval.end());
    for(double time:stop.validation_times()){
      Point p{};if(!stop.sample_at(time,p.position,p.velocity,p.acceleration))throw std::runtime_error("invalid Servo stop envelope sample");
      samples.push_back(p);
    }
    decision_.scene_ok=0;
    validate_servo_scene_samples(*scene.operator->(),group_,tcp_link_,vmax_,amax_,tcp_speed_limit_,samples,&scene_validator_,budget,scene_checks_);
    decision_.scene_ok=1;
  }
  void append_interval(const std::vector<Point>& interval){
    const auto start=tail_.time_ns;
    for(size_t i=1;i<interval.size();++i){auto p=interval[i];p.time_ns+=start;
      if(p.time_ns<=window_.back().time_ns)throw std::runtime_error("non-increasing Servo knots");window_.push_back(p);}
    tail_=window_.back();
    if(tail_.time_ns!=state_stamp_+tick_ns+horizon_ns)throw std::runtime_error("Servo horizon drifted from controller grid");
    while(window_.size()>2&&window_[1].time_ns<state_stamp_+tick_ns-horizon_ns)window_.pop_front();
    if(window_.size()>512)throw std::runtime_error("Servo rolling window exceeded 512 knots");
  }
  void publish_window(){
    if(failed_||paused_||window_.empty())return;
    trajectory_msgs::msg::JointTrajectory msg;msg.joint_names=names_;
    msg.header.stamp=rclcpp::Time(window_.front().time_ns,node_->get_clock()->get_clock_type());
    for(const auto& p:window_){trajectory_msgs::msg::JointTrajectoryPoint point;
      point.positions=vector(p.position);point.velocities=vector(p.velocity);point.accelerations=vector(p.acceleration);
      point.time_from_start=rclcpp::Duration::from_nanoseconds(p.time_ns-window_.front().time_ns);msg.points.push_back(std::move(point));}
    trajectory_pub_->publish(msg);
  }
  void pause(bool requested,std_srvs::srv::SetBool::Response& response){
    response.success=false;
    if(failed_){response.message="Servo failure is latched";return;}
    if(requested==paused_){response.success=true;response.message="Requested pause state already active";return;}
    if(!command_ready()||(requested&&!future_stationary())){
      response.message="Fresh commanded and measured rest for 80 ms and an empty moving horizon are required";return;
    }
    pose_.reset();
    raw_poses_.clear();task_raw_.reset();task_solver_.reset();
    if(requested){paused_=true;initialized_=false;window_.clear();}
    else{paused_=false;try{initialize();}catch(const std::exception& error){fail(error.what());response.message=error.what();return;}}
    // Collision monitoring remains active through pause; no blind resume gap.
    response.success=true;response.message=requested?"Servo paused at exact commanded rest":"Servo resumed from exact commanded rest";
  }
  bool constraint_discards_input()const{
    // 真正的运动约束与为切换到 OMPL 主动停车不同。后者仍要保留稳定规划目标。
    return tracking_error_>=FollowingGovernor::soft||joint_limited_||singular_limited_||hard_limited_||recovering_;
  }
  void publish_status(){
    moveit_msgs::msg::ServoStatus msg;
    msg.code=static_cast<int8_t>(failed_?v3_servo::StatusCode::INVALID:status_);
    msg.message=failed_?fault_reason_:v3_servo::SERVO_STATUS_CODE_MAP.at(status_);status_pub_->publish(msg);
    std_msgs::msg::String diagnostic;
    // Linux 下与 Python time.monotonic() 同源。保留产生时间，接收端不得把
    // 延迟到达的旧 ready 重标为“刚恢复”；此字段只用于恢复确认，不参与轨迹。
    const double emitted_monotonic=seconds(Clock::now().time_since_epoch());
    diagnostic.data="{\"emitted_monotonic\":"+std::to_string(emitted_monotonic)+
      ",\"tracking_error_rad\":"+std::to_string(tracking_error_)+
      ",\"stop_error_rad\":"+std::to_string(stop_error_)+",\"scale\":"+std::to_string(feedback_scale_)+
      ",\"condition\":"+std::to_string(condition_)+",\"limited\":"+
      ((feedback_scale_<.95||joint_limited_||singular_limited_||hard_limited_||recovering_)?"true":"false")+
      ",\"discard_input\":"+((constraint_discards_input()||stopping_)?"true":"false")+
      ",\"discard_input_due_to_constraint\":"+(constraint_discards_input()?"true":"false")+
      ",\"joint_limited\":"+(joint_limited_?"true":"false")+
      ",\"generation_us\":"+std::to_string(generation_us_)+",\"validation_us\":"+std::to_string(validation_us_)+
      ",\"scene_checks\":"+std::to_string(scene_checks_)+
      ",\"recovering\":"+(recovering_?"true":"false")+",\"singular_limited\":"+(singular_limited_?"true":"false")+
      ",\"stopping\":"+(stopping_?"true":"false")+",\"ready\":"+
      ((initialized_&&!paused_&&!failed_)?"true":"false")+
      ",\"singularity_method\":\""+task_method_+"\",\"task_state\":\""+
      (!task_enabled_?"legacy":task_reason_!=TaskReason::None?"task_infeasible":recovering_?"recovering":
        task_solution_.low_weight<.999?"orientation_limited":"normal_tracking")+
      "\",\"task_reason\":\""+task_reason(task_reason_)+"\",\"needs_configuration_or_planning\":"+
      ((task_enabled_&&task_needs_planning(task_reason_))?"true":"false")+
      ",\"planning_request_service\":\"/v3/planning_request\",\"automatic_request_sent\":false}";
    governor_pub_->publish(diagnostic);
  }
  void fail(const std::string& reason){
    if(failed_)return;failed_=true;fault_reason_=reason;pose_.reset();
    std_msgs::msg::String msg;msg.data="fixed Servo: "+reason+
      "; generation_us="+std::to_string(generation_us_)+", validation_us="+std::to_string(validation_us_)+
      ", scene_checks="+std::to_string(scene_checks_)+", native_status="+std::to_string(static_cast<int>(status_));
    fault_pub_->publish(msg);publish_status();
    RCLCPP_ERROR(node_->get_logger(),"%s; latched fault requires hardware lease revocation",msg.data.c_str());
  }
  DecisionFrame decision_;
  bool task_enabled_{false};std::string task_method_{"legacy"};PartitionedTask task_solver_;
  TaskSolution task_solution_;TaskReason task_reason_{TaskReason::None};TaskSample task_anchor_;
  Eigen::Isometry3d task_solver_reference_{Eigen::Isometry3d::Identity()};
  std::optional<Eigen::Isometry3d> task_raw_;
  std::deque<geometry_msgs::msg::PoseStamped> raw_poses_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr raw_pose_sub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr task_parameters_;
  v3_servo::CollisionObservation collision_observation_;
  DiagnosticRing<DecisionFrame,256> diagnostic_ring_;
  std::thread diagnostic_worker_;std::atomic<bool> diagnostic_exit_{false};
  std::atomic<uint64_t> diagnostic_publish_failures_{0};
  bool diagnostics_enabled_{false};uint64_t diagnostic_cycle_{};double diagnostic_enqueue_us_{};
  std::optional<Clock::time_point> last_diagnostic_cycle_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr decision_pub_;
  rclcpp::Node::SharedPtr node_;std::shared_ptr<servo::ParamListener> listener_;servo::Params params_;
  planning_scene_monitor::PlanningSceneMonitorPtr scene_;std::unique_ptr<v3_servo::Servo> servo_;
  moveit::core::RobotStatePtr robot_state_;const moveit::core::JointModelGroup* group_{};
  const moveit::core::LinkModel* tcp_link_{};
  double tcp_speed_limit_{0.};
  double follow_fraction_{};
  double brake_weight_{};
  double stroke_brake_weight_{};
  bool governor_enabled_{true},singular_limited_{false},hard_limited_{false},recovering_{false};
  double feedback_scale_{1.},tracking_error_{},stop_error_{},condition_{};
  Joints measured_q_{},measured_v_{},command_v_{};
  FollowingGovernor following_governor_;
  JointLimitGovernor joint_governor_;bool joint_limited_{false};
  std::optional<JointStopProfile> candidate_stop_;
  ParallelValidation scene_validator_;
  std::optional<Clock::time_point> cycle_begin_;
  double generation_us_{},validation_us_{};size_t scene_checks_{};
  std::vector<std::string> names_;Guard generated_guard_;Joints vmax_{},amax_{},jmax_{},command_q_{},quiet_q_{},brake_terminal_{};
  ruckig::Ruckig<6> ruckig_{.008};ruckig::InputParameter<6> input_;ruckig::OutputParameter<6> output_;
  JointStopProfile stop_;std::vector<double> stop_knots_;Point tail_{};std::deque<Point> window_;
  bool velocity_tracking_{false};
  bool failed_{false},paused_{false},initialized_{false},have_state_{false},stopping_{false};
  int64_t state_stamp_{0};Clock::time_point state_receipt_{},pose_receipt_{};std::optional<Clock::time_point> quiet_since_;
  std::optional<geometry_msgs::msg::PoseStamped> pose_;v3_servo::StatusCode status_{v3_servo::StatusCode::NO_WARNING};
  std::string fault_reason_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr trajectory_pub_;
  rclcpp::Publisher<moveit_msgs::msg::ServoStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr fault_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr governor_pub_;
  rclcpp::Subscription<StateMessage>::SharedPtr state_sub_;rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Service<moveit_msgs::srv::ServoCommandType>::SharedPtr switch_service_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr pause_service_;rclcpp::TimerBase::SharedPtr watchdog_;
};
} // namespace v3_moveit

namespace {
volatile std::sig_atomic_t fixed_servo_shutdown_requested=0;
extern "C" void request_fixed_servo_shutdown(int) noexcept {
  // Async-signal-safe: no ROS, locks, logging or object destruction here.
  fixed_servo_shutdown_requested=1;
}
}

int main(int argc,char** argv){
  int result=0;
  rclcpp::Node::SharedPtr node;
  std::unique_ptr<v3_moveit::FixedServoNode> adapter;
  try{
    // Upstream CollisionMonitor calls WallRate::sleep from its worker thread.
    // Its context must stay valid until Servo::~Servo has stopped/joined it.
    rclcpp::init(argc,argv,rclcpp::InitOptions(),rclcpp::SignalHandlerOptions::None);
    std::signal(SIGINT,request_fixed_servo_shutdown);
    std::signal(SIGTERM,request_fixed_servo_shutdown);
    node=std::make_shared<rclcpp::Node>("servo_node",rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
    adapter=std::make_unique<v3_moveit::FixedServoNode>(node);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while(!fixed_servo_shutdown_requested&&rclcpp::ok())
      executor.spin_once(std::chrono::milliseconds(1));
    executor.remove_node(node);
  }catch(const std::exception& error){
    RCLCPP_FATAL(rclcpp::get_logger("fixed_servo_node"),"%s",error.what());result=1;
  }
  // Both the normal signal path and exception path destroy the adapter before
  // invalidating the context. This cleanup is not a physical controlled stop.
  adapter.reset();node.reset();rclcpp::shutdown();return result;
}
