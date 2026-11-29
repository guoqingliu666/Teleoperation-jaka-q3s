#pragma once
#include "v3_moveit/guard.hpp"
#include "v3_moveit/parallel_validation.hpp"
#include "v3_moveit/sampled_robot_state.hpp"
#include "v3_moveit/servo_interval.hpp"
#include <moveit/planning_scene/planning_scene.hpp>
#include <optional>

namespace v3_moveit {
// The caller holds one PlanningScene RO lock throughout this function. Each
// worker owns a RobotState, while the collision environment and ACM stay const.
// Every original queue/interval/stop sample is checked; no coarser sampling.
template<class Budget>
void validate_servo_scene_samples(const planning_scene::PlanningScene& scene,
    const moveit::core::JointModelGroup* group,const moveit::core::LinkModel* tcp,
    const Joints& vmax,const Joints& amax,double speed_limit,
    const std::vector<ServoIntervalPoint>& samples,ParallelValidation* parallel,
    Budget budget,size_t& checked){
  checked=0;
  if(samples.size()>512)throw std::runtime_error("Servo stop scene check exceeded 512 states");
  budget();
  // Copy once on the caller while the scene is locked; never read its mutable
  // current-state cache concurrently from the workers.
  const auto initial=scene.getCurrentState();
  std::array<size_t,2> counts{};
  auto range=[&](size_t begin,size_t end,size_t worker){
    auto probe=initial;Eigen::MatrixXd jacobian(6,6);
    std::optional<Joints> previous_geometry;
    for(size_t k=begin;k<end;++k){
      budget();++counts[worker];const auto& p=samples[k];
      if(!set_sampled_robot_state(probe,group,p.position,p.velocity,p.acceleration,vmax,amax))
        throw std::runtime_error("Servo interval/stop sample violates joint position/dynamic bounds");
      if(speed_limit>0.){
        if(!probe.getJacobian(group,tcp,Eigen::Vector3d::Zero(),jacobian))
          throw std::runtime_error("cannot verify TCP speed at the configured tool");
        const double speed=(jacobian.topRows(3)*Eigen::Map<const Eigen::Matrix<double,6,1>>(p.velocity.data())).norm();
        if(!std::isfinite(speed)||speed>speed_limit+1e-8)
          throw std::runtime_error("Servo interval/stop sample exceeds the selected TCP speed");
      }
      // Repeated exact q (e.g. interval end == stop start) has the same geometry
      // in this immutable scene. Dynamics above are still checked independently.
      if(!previous_geometry||*previous_geometry!=p.position){
        if(scene.isStateColliding(probe,group->getName()))
          throw std::runtime_error("Servo interval/stop envelope intersects scene");
        previous_geometry=p.position;
      }
      budget();
    }
  };
  try{
    if(parallel&&samples.size()>=16){
      const size_t split=samples.size()/2;
      parallel->run([&]{range(split,samples.size(),1);},[&]{range(0,split,0);});
    }else range(0,samples.size(),0);
  }catch(...){checked=counts[0]+counts[1];throw;}
  checked=counts[0]+counts[1];budget();
}
}
