#pragma once
#include "v3_moveit/joint_stop_profile.hpp"
#include <moveit/robot_state/robot_state.hpp>
#include <Eigen/SVD>

namespace v3_moveit {
inline double singularity_condition(moveit::core::RobotState& state,
                                    const moveit::core::JointModelGroup* group,const Joints& q){
  state.setJointGroupPositions(group,q.data());state.update();
  const Eigen::VectorXd s=Eigen::JacobiSVD<Eigen::MatrixXd>(state.getJacobian(group)).singularValues();
  if(s.size()!=6||!s.allFinite())throw std::runtime_error("invalid singularity Jacobian");
  return s[0]/std::max(s[5],1e-12);
}
template<class Condition>
bool singularity_stop_allowed(double current,double hard,const JointStopProfile& stop,
                              bool moving,Condition condition){
  const double ceiling=std::max(current,hard-1.);
  for(double t:stop.validation_times()){
    Joints q,v,a;if(!stop.sample_at(t,q,v,a))throw std::runtime_error("invalid singularity stop sample");
    if(condition(q)>ceiling+1e-6)return false;
  }
  if(current>=hard&&moving){
    Joints q,v,a;stop.sample_at(stop.duration(),q,v,a);
    if(condition(q)>=current-1e-8)return false;
  }
  return true;
}
struct SingularityDirection {double scale;bool limited,recovering;};
inline SingularityDirection singularity_direction(double current,double proposed,double lower,double hard,double max_delta){
  const bool leaving=proposed<current-1e-6;
  double scale=leaving?1.:std::clamp((hard-1.-current)/(hard-1.-lower),0.,1.);
  const double cap=(current>=hard?2.:10.)*Guard::radians_per_degree;
  scale*=std::min(1.,cap*.008/std::max(max_delta,1e-12));
  return {scale,!leaving,leaving&&current>=hard};
}
}
