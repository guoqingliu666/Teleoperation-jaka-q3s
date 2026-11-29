#pragma once
#include "v3_moveit/decision_diagnostics.hpp"
#include <chrono>
#include <limits>

namespace v3_servo {
struct CollisionObservation {
  uint64_t sequence{};
  double monotonic{},self_distance{},world_distance{},scale{};
  bool self_collision{},world_collision{};
  std::array<char,96> self_a{},self_b{},world_a{},world_b{};
};
struct ServoObservation {
  double collision_scale{NAN},singularity_scale{NAN},joint_velocity_scale{NAN};
  bool called{},singularity_evaluated{};
};
// These functions are called only by the Servo owner. The collision worker
// hands over a fixed-size record via a separate bounded SPSC queue.
inline thread_local ServoObservation command_observation;
inline double observation_time() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
}
