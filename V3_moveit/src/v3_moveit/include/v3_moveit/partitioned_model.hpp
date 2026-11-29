#pragma once
#include "v3_moveit/partitioned_task.hpp"
#include <moveit/robot_state/robot_state.hpp>
#include <moveit/robot_model/revolute_joint_model.hpp>

namespace v3_moveit {
// Same model adapter for production and native verification. The base transform
// is not identity in this URDF; all geometric indicators explicitly use base_link.
inline TaskSample s5_task_sample(moveit::core::RobotState& state,
    const moveit::core::JointModelGroup* group,const TaskQ& q){
  state.setJointGroupPositions(group,q.data());state.update();
  const auto base=state.getGlobalLinkTransform("base_link").inverse();
  TaskSample sample;sample.pose=base*state.getGlobalLinkTransform("tcp");
  Eigen::MatrixXd j;
  if(!state.getJacobian(group,state.getRobotModel()->getLinkModel("tcp"),Eigen::Vector3d::Zero(),j)||j.rows()!=6||j.cols()!=6)
    throw std::runtime_error("configured TCP Jacobian unavailable");
  sample.jacobian=j;
  std::array<Eigen::Vector3d,6> p,z;
  for(size_t i=0;i<6;++i){
    const auto* joint=state.getRobotModel()->getJointModel("joint_"+std::to_string(i+1));
    if(!joint||joint->getType()!=moveit::core::JointModel::REVOLUTE)throw std::runtime_error("not the S5 revolute chain");
    const auto transform=base*state.getGlobalLinkTransform(joint->getChildLinkModel());
    p[i]=transform.translation();
    z[i]=transform.linear()*static_cast<const moveit::core::RevoluteJointModel*>(joint)->getAxis();
  }
  if(z[1].cross(z[2]).norm()>1e-5||z[1].cross(z[3]).norm()>1e-5)
    throw std::runtime_error("S5 parallel pitch-axis assumption changed");
  const Eigen::Vector3d a=(p[2]-p[1])-z[1]*z[1].dot(p[2]-p[1]);
  const Eigen::Vector3d b=(p[3]-p[2])-z[1]*z[1].dot(p[3]-p[2]);
  if(a.norm()<1e-6||b.norm()<1e-6)throw std::runtime_error("degenerate S5 arm links");
  sample.elbow_sine=std::abs(z[1].dot(a.cross(b)))/(a.norm()*b.norm());
  sample.shoulder_distance=std::abs((p[4]-p[0]).dot(z[1].cross(z[0]).normalized()));
  sample.wrist_line_distance=(p[5]-p[3]).cross(z[3]).norm();
  return sample;
}
}
