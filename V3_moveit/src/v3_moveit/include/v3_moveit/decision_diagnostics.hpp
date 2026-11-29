#pragma once
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <sstream>
#include <string>

namespace v3_moveit {
// Single executor producer, single diagnostic worker consumer. A full queue
// drops telemetry, never waits or changes a control decision.
template<class T, size_t N> class DiagnosticRing {
 public:
  bool push(const T& value) noexcept {
    const auto w=write_.load(std::memory_order_relaxed);
    if(w-read_.load(std::memory_order_acquire)>=N){dropped_.fetch_add(1);return false;}
    slots_[w%N]=value;write_.store(w+1,std::memory_order_release);return true;
  }
  bool pop(T& value) noexcept {
    const auto r=read_.load(std::memory_order_relaxed);
    if(r==write_.load(std::memory_order_acquire))return false;
    value=slots_[r%N];read_.store(r+1,std::memory_order_release);return true;
  }
  uint64_t dropped()const noexcept{return dropped_.load();}
 private:
  std::array<T,N> slots_{};
  std::atomic<uint64_t> write_{0},read_{0},dropped_{0};
};

struct DecisionFrame {
  using Six=std::array<double,6>;
  uint64_t cycle{};
  int64_t command_stamp_ns{},target_stamp_ns{};
  double monotonic{},cycle_us{},enqueue_us_previous{},callback_period_us{},controller_state_age_ms{};
  double following_scale{1},joint_scale{1},direction_scale{1};
  double linear_fraction{1},angular_fraction{1},tracking_error{},stop_error{},condition{};
  double upstream_collision{NAN},upstream_singularity{NAN},upstream_joint_velocity{NAN};
  double collision_observed_at{NAN},self_distance{NAN},world_distance{NAN};
  double collision_query_scale{NAN};bool self_collision{},world_collision{};
  uint64_t collision_sequence{},collision_dropped{};
  std::array<char,96> self_a{},self_b{},world_a{},world_b{};
  int status{},tracking_ok{-1},joints_ok{-1},singular_ok{-1},scene_ok{-1},guard_ok{-1};
  bool following_evaluated{},fresh{},submitted{},smoother_called{},direction_called{},stopping{};
  Six before_q{},before_v{},raw_q{},raw_v{},target_q{},target_v{},after_q{},after_v{},after_a{};
  Six measured_q{},command_q{},vmax{},amax{},jmax{};
  Six candidate_q{},candidate_v{},candidate_a{};
  bool partitioned{},task_active{},task_recovering{};
  int task_candidate_ok{-1},task_final_ok{-1},task_transitions{};
  double task_solve_us{},position_sigma{NAN},retained_sigma{NAN},weak_sigma{NAN},scaled_condition{NAN};
  double task_low_weight{NAN},task_weak_trend{NAN},task_position_correction{},task_rotation_correction{};
  double task_m1{NAN},task_m2{NAN},task_weak_gap{NAN},task_elbow_sine{NAN},task_shoulder_distance{NAN};
  double raw_actual_error_rad{NAN},raw_reference_error_rad{NAN},raw_actual_error_m{NAN},relaxed_error_rad{NAN};
  std::array<double,3> relaxation_axis{};
  std::array<double,7> raw_pose{},execution_reference{},solver_reference{},actual_tcp{},accepted_tcp{};
  std::array<char,96> task_reason{};
  std::array<char,192> reason{};
};

// All formatting and ROS publication happen on the worker, never the control
// executor. Unknown upstream factors are null, not inferred from a status code.
inline std::string decision_json(const DecisionFrame& f,uint64_t dropped){
  std::ostringstream o;o<<std::setprecision(17);
  auto number=[&](double v){if(std::isfinite(v))o<<v;else o<<"null";};
  auto scalar=[&](const char* key,double v){o<<",\""<<key<<"\":";number(v);};
  auto array=[&](const char* key,const auto& a){o<<",\""<<key<<"\":[";
    for(size_t i=0;i<a.size();++i){if(i)o<<',';number(a[i]);}o<<']';};
  o<<"{\"schema\":1,\"source\":\"fixed_servo_decision\",\"cycle\":"<<f.cycle
   <<",\"command_stamp_ns\":"<<f.command_stamp_ns<<",\"target_stamp_ns\":"<<f.target_stamp_ns
   <<",\"dropped\":"<<dropped;
  scalar("monotonic",f.monotonic);scalar("cycle_us",f.cycle_us);scalar("enqueue_us_previous",f.enqueue_us_previous);
  scalar("callback_period_us",f.callback_period_us);scalar("controller_state_age_ms",f.controller_state_age_ms);
  o<<",\"following_evaluated\":"<<(f.following_evaluated?"true":"false");
  scalar("following_scale",f.following_scale);scalar("joint_scale",f.joint_scale);scalar("direction_scale",f.direction_scale);
  scalar("linear_fraction",f.linear_fraction);scalar("angular_fraction",f.angular_fraction);
  scalar("following_error_rad",f.tracking_error);scalar("stop_envelope_error_rad",f.stop_error);scalar("condition",f.condition);
  o<<",\"servo_status\":"<<f.status<<",\"tracking_gate\":"<<f.tracking_ok
   <<",\"joint_gate\":"<<f.joints_ok<<",\"singularity_gate\":"<<f.singular_ok<<",\"scene_gate\":"<<f.scene_ok
   <<",\"generated_guard_gate\":"<<f.guard_ok
   <<",\"input_fresh\":"<<(f.fresh?"true":"false")<<",\"submitted\":"<<(f.submitted?"true":"false")
   <<",\"smoother_called\":"<<(f.smoother_called?"true":"false")
   <<",\"direction_called\":"<<(f.direction_called?"true":"false")<<",\"stopping\":"<<(f.stopping?"true":"false");
  array("before_q",f.before_q);array("before_v",f.before_v);array("raw_q",f.raw_q);array("raw_v",f.raw_v);
  array("ruckig_target_q",f.target_q);array("ruckig_target_v",f.target_v);
  array("after_q",f.after_q);array("after_v",f.after_v);array("after_a",f.after_a);
  array("measured_q",f.measured_q);array("command_q",f.command_q);
  array("velocity_limits",f.vmax);array("acceleration_limits",f.amax);array("jerk_limits",f.jmax);
  o<<",\"reason\":\"";
  const char* hex="0123456789abcdef";
  for(const unsigned char c:std::string(f.reason.data())){
    if(c=='"'||c=='\\')o<<'\\'<<c;
    else if(c<32)o<<"\\u00"<<hex[c>>4]<<hex[c&15];
    else o<<c;
  }
  o<<'"';
  scalar("upstream_collision_scale",f.upstream_collision);
  scalar("upstream_singularity_scale",f.upstream_singularity);
  scalar("upstream_joint_velocity_scale",f.upstream_joint_velocity);
  scalar("collision_observed_monotonic",f.collision_observed_at);
  scalar("self_distance_m",f.self_distance);scalar("world_distance_m",f.world_distance);
  scalar("collision_query_scale",f.collision_query_scale);
  o<<",\"self_collision\":"<<(f.self_collision?"true":"false")
   <<",\"world_collision\":"<<(f.world_collision?"true":"false");
  o<<",\"collision_sequence\":"<<f.collision_sequence<<",\"collision_dropped\":"<<f.collision_dropped;
  auto name=[&](const char* key,const auto& value) {
    o<<",\""<<key<<"\":";
    if(!value[0]){o<<"null";return;}
    o<<'"';for(const unsigned char c:std::string(value.data())) {
      if(c=='"'||c=='\\')o<<'\\'<<c;
      else if(c<32)o<<"\\u00"<<hex[c>>4]<<hex[c&15];else o<<c;
    }o<<'"';
  };
  name("self_pair_a",f.self_a);name("self_pair_b",f.self_b);
  name("world_pair_a",f.world_a);name("world_pair_b",f.world_b);
  o<<",\"partitioned\":"<<(f.partitioned?"true":"false")<<",\"task_candidate_gate\":"<<f.task_candidate_ok
   <<",\"final_task_gate\":"<<f.task_final_ok<<",\"task_active\":"<<(f.task_active?"true":"false")
   <<",\"task_recovering\":"<<(f.task_recovering?"true":"false")<<",\"task_transitions\":"<<f.task_transitions;
  name("task_reason",f.task_reason);scalar("task_solve_us",f.task_solve_us);
  scalar("position_sigma",f.position_sigma);scalar("retained_rotation_sigma",f.retained_sigma);
  scalar("weak_rotation_sigma",f.weak_sigma);scalar("scaled_condition",f.scaled_condition);
  scalar("low_priority_weight",f.task_low_weight);scalar("weak_sigma_per_s",f.task_weak_trend);
  scalar("position_manipulability",f.task_m1);scalar("retained_rotation_manipulability",f.task_m2);
  scalar("weak_spectral_gap",f.task_weak_gap);scalar("elbow_sine",f.task_elbow_sine);scalar("shoulder_distance_m",f.task_shoulder_distance);
  o<<",\"task_priority\":\"TCP position > effective retained rotation plane > effective weak rotation axis\"";
  scalar("position_reconstruction_m",f.task_position_correction);scalar("rotation_reconstruction_rad",f.task_rotation_correction);
  scalar("raw_actual_error_rad",f.raw_actual_error_rad);scalar("raw_actual_error_m",f.raw_actual_error_m);
  scalar("raw_reference_error_rad",f.raw_reference_error_rad);scalar("relaxed_axis_error_rad",f.relaxed_error_rad);
  array("relaxation_axis_base",f.relaxation_axis);
  array("post_ruckig_candidate_q",f.candidate_q);array("post_ruckig_candidate_v",f.candidate_v);array("post_ruckig_candidate_a",f.candidate_a);
  array("raw_pose_xyz_xyzw",f.raw_pose);array("execution_reference_xyz_xyzw",f.execution_reference);
  array("solver_reference_xyz_xyzw",f.solver_reference);array("actual_tcp_xyz_xyzw",f.actual_tcp);array("accepted_tcp_xyz_xyzw",f.accepted_tcp);
  o<<",\"upstream_detail_status\":\"consumed factors; collision pairs/distances from the asynchronous upstream collision query, identified by sequence/time; null factor means not evaluated\""
   <<",\"per_source_final_effect\":\"unavailable counterfactual; compare raw, Ruckig target, accepted q/v/a and gate outcomes; submitted is not final hardware write\""
   <<",\"effect_contract\":\"fractions then upstream; min(following,joint); Ruckig vector dynamics; gates override with stop/hold/reject\"}";
  return o.str();
}
}
