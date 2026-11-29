#pragma once
// S5 adaptation of Carignan & Marani, Robotics 14(5):60 (2025), §§2–3, App. D.
// This is a differential task solver, not KDL IK, not a trajectory owner.
// All vectors: base_link, at the configured TCP. No damped null projectors.
#include <Eigen/Geometry>
#include <Eigen/SVD>
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace v3_moveit {
using TaskQ = Eigen::Matrix<double,6,1>;
using TaskJ = Eigen::Matrix<double,6,6>;
struct TaskSample {
  Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()}; TaskJ jacobian{TaskJ::Zero()};
  // Geometric indicators for this calibrated S5, not MH250 wrist formulas.
  double elbow_sine{1.},shoulder_distance{1.},wrist_line_distance{};
};
struct PartitionedConfig {
  bool allow_relaxation{true},reconstruction{true};
  double max_orientation_error{0.08726646259971647},strict_orientation_error{.002};
  double retained_orientation_error{.01},relaxation_rate{.08},recovery_rate{.05},path_tolerance{.002};
  double characteristic_length{.5},position_sigma_floor{.03},retained_sigma_floor{.06};
  double weak_drop{.03},weak_full{.12},weak_exit{.16},weak_gap{.01},wrist_angle{.4};
  double position_boundary{.02},position_width{.02},rotation_boundary{.08},rotation_width{.08};
  double elbow_floor{.03},shoulder_floor{.015};
  int exit_cycles{10};
  void validate() const {
    for(double x:{max_orientation_error,strict_orientation_error,retained_orientation_error,
        relaxation_rate,recovery_rate,path_tolerance,characteristic_length,position_sigma_floor,
        retained_sigma_floor,weak_drop,weak_full,weak_exit,weak_gap,wrist_angle,
        position_boundary,position_width,rotation_boundary,rotation_width,elbow_floor,shoulder_floor})
      if(!std::isfinite(x)||x<=0.)throw std::invalid_argument("invalid partitioned configuration");
    if(!(weak_drop<weak_full&&weak_full<weak_exit)||exit_cycles<1||exit_cycles>1000||
       max_orientation_error>=.5||strict_orientation_error>max_orientation_error||wrist_angle>=1.57)
      throw std::invalid_argument("inconsistent partitioned thresholds");
  }
};
inline double task_shape(double x,double lo,double hi){
  if(!std::isfinite(x)||!(hi>lo))throw std::runtime_error("nonfinite task shape");
  const double t=std::clamp((x-lo)/(hi-lo),0.,1.);return t*t*(3.-2.*t);
}
inline Eigen::Vector3d task_log(const Eigen::Matrix3d& rotation){
  if(!rotation.allFinite()||(rotation.transpose()*rotation-Eigen::Matrix3d::Identity()).norm()>1e-6||
      std::abs(rotation.determinant()-1.)>1e-6)throw std::runtime_error("invalid SO(3) rotation");
  Eigen::Quaterniond q(rotation);q.normalize();
  if(q.w()<0.)q.coeffs()*=-1.;
  const double n=q.vec().norm();
  return n<1e-12?2.*q.vec():Eigen::Vector3d(2.*std::atan2(n,q.w())*q.vec()/n);
}
struct TaskInverse {
  Eigen::MatrixXd inverse,nullspace;Eigen::VectorXd singular;int rank{};
  explicit TaskInverse(const Eigen::MatrixXd& j){
    if(!j.allFinite()||j.rows()==0||j.cols()==0)throw std::runtime_error("nonfinite task Jacobian");
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(j,Eigen::ComputeThinU|Eigen::ComputeFullV);
    singular=svd.singularValues();
    if(!singular.allFinite())throw std::runtime_error("invalid task SVD");
    const double threshold=std::max(1e-10,singular[0]*1e-9);
    inverse=Eigen::MatrixXd::Zero(j.cols(),j.rows());
    for(int i=0;i<singular.size();++i)if(singular[i]>threshold){
      inverse.noalias()+=svd.matrixV().col(i)*svd.matrixU().col(i).transpose()/singular[i];++rank;
    }
    nullspace=svd.matrixV().rightCols(j.cols()-rank);
  }
};
enum class TaskReason { None, PositionRank, RetainedRank, MultipleWeak, NonWrist, Elbow, Shoulder, Compound, BasisJump,
  StrictUncontrollable, Numeric, OrientationBudget, RetainedError, PathError, RelaxationRate,
  RecoveryRate, RawTargetUnavailable, LowPriorityUnavailable };
inline const char* task_reason(TaskReason r){
  switch(r){
    case TaskReason::None:return "none";
    case TaskReason::PositionRank:return "position_task_degenerate_need_configuration_or_planning";
    case TaskReason::RetainedRank:return "retained_rotation_degenerate_need_configuration_or_planning";
    case TaskReason::MultipleWeak:return "multiple_weak_directions_need_configuration_or_planning";
    case TaskReason::NonWrist:return "non_wrist_or_compound_degeneracy_need_planning";
    case TaskReason::Elbow:return "elbow_degeneracy_need_configuration_or_planning";
    case TaskReason::Shoulder:return "shoulder_degeneracy_need_configuration_or_planning";
    case TaskReason::Compound:return "compound_arm_wrist_degeneracy_need_planning";
    case TaskReason::BasisJump:return "weak_subspace_discontinuous_need_planning";
    case TaskReason::StrictUncontrollable:return "strict_orientation_uncontrollable_need_planning";
    case TaskReason::Numeric:return "partitioned_numeric_failure";
    case TaskReason::OrientationBudget:return "raw_orientation_tolerance_exhausted_need_planning";
    case TaskReason::RetainedError:return "retained_orientation_error_need_planning";
    case TaskReason::PathError:return "position_path_tolerance_exhausted_need_planning";
    case TaskReason::RelaxationRate:return "orientation_relaxation_rate_limited";
    case TaskReason::RecoveryRate:return "orientation_recovery_rate_limited";
    case TaskReason::RawTargetUnavailable:return "paired_raw_target_unavailable";
    case TaskReason::LowPriorityUnavailable:return "low_priority_rotation_unavailable_need_configuration_or_planning";
  }return "unknown";
}
inline bool task_needs_planning(TaskReason r){
  return r!=TaskReason::None&&r!=TaskReason::Numeric&&r!=TaskReason::RawTargetUnavailable&&
    r!=TaskReason::RelaxationRate&&r!=TaskReason::RecoveryRate;
}
struct TaskPartition {
  Eigen::Matrix<double,3,6> jp{Eigen::Matrix<double,3,6>::Zero()},jw{Eigen::Matrix<double,3,6>::Zero()};
  Eigen::Matrix<double,2,6> j2{Eigen::Matrix<double,2,6>::Zero()};
  Eigen::Matrix<double,1,6> j3{Eigen::Matrix<double,1,6>::Zero()};
  TaskJ n1{TaskJ::Zero()},n2{TaskJ::Zero()};
  Eigen::Matrix<double,6,3> p1;
  Eigen::Matrix<double,6,2> p2;
  Eigen::Matrix<double,6,1> p3{TaskQ::Zero()};
  Eigen::Vector3d weak{Eigen::Vector3d::UnitX()};
  Eigen::Matrix<double,3,2> plane{Eigen::Matrix<double,3,2>::Zero()};
  double position_sigma{},retained_sigma{},weak_sigma{},gap{},m1{},m2{},condition{},scaled_condition{},wrist_angle{};
  double elbow_sine{},shoulder_distance{},wrist_line_distance{};
  int position_rank{},rotation_rank{};
  bool basis_frozen{};
};
// Recomputed orthonormal kernels from SVD. The matrix N=ZZ^T is an actual
// orthogonal projector (to numerical tolerance); no damping is used in N.
inline TaskPartition task_partition(const TaskSample& sample,const PartitionedConfig& cfg,
                                    const TaskPartition* previous=nullptr,bool freeze_basis=false){
  TaskPartition d;d.jp=sample.jacobian.topRows<3>();d.jw=sample.jacobian.bottomRows<3>();
  d.elbow_sine=sample.elbow_sine;d.shoulder_distance=sample.shoulder_distance;d.wrist_line_distance=sample.wrist_line_distance;
  TaskInverse pos(d.jp/cfg.characteristic_length);d.position_rank=pos.rank;
  d.position_sigma=pos.singular[2];d.m1=pos.singular.prod();d.p1=pos.inverse/cfg.characteristic_length;
  d.n1=pos.nullspace*pos.nullspace.transpose();
  const Eigen::Matrix<double,3,6> effective=d.jw*d.n1;
  Eigen::JacobiSVD<Eigen::Matrix<double,3,6>> rotation(effective,Eigen::ComputeFullU);
  const auto s=rotation.singularValues();
  if(!s.allFinite())throw std::runtime_error("nonfinite effective rotation SVD");
  d.rotation_rank=int((s.array()>std::max(1e-10,s[0]*1e-9)).count());
  d.retained_sigma=s[1];d.weak_sigma=s[2];d.gap=s[1]-s[2];d.weak=rotation.matrixU().col(2);
  if(freeze_basis&&previous){d.weak=previous->weak;d.basis_frozen=true;}
  if(previous){if(d.weak.dot(previous->weak)<0.)d.weak=-d.weak;}
  else {Eigen::Index i;d.weak.cwiseAbs().maxCoeff(&i);if(d.weak[i]<0.)d.weak=-d.weak;}
  // Transport the retained plane; do not use two unstable SVD vectors when
  // their singular values coincide. Sign of the weak vector is also aligned.
  Eigen::Vector3d tangent=previous?Eigen::Vector3d(previous->plane.col(0)):d.weak.unitOrthogonal();
  tangent-=d.weak*d.weak.dot(tangent);
  if(tangent.norm()<1e-8)tangent=d.weak.unitOrthogonal();
  d.plane.col(0)=tangent.normalized();d.plane.col(1)=d.weak.cross(d.plane.col(0)).normalized();
  d.j2=d.plane.transpose()*d.jw;d.j3=d.weak.transpose()*d.jw;
  TaskInverse second(d.j2*d.n1);d.p2=second.inverse;d.m2=second.singular.prod();d.retained_sigma=second.singular[1];
  Eigen::Matrix<double,5,6> retained;retained.topRows<3>()=d.jp/cfg.characteristic_length;retained.bottomRows<2>()=d.j2;
  TaskInverse retained_inv(retained);d.n2=retained_inv.nullspace*retained_inv.nullspace.transpose();
  const Eigen::Matrix<double,1,6> third=d.j3*d.n2;
  d.weak_sigma=third.norm();
  if(third.norm()>1e-10)d.p3=third.transpose()/third.squaredNorm();
  Eigen::JacobiSVD<TaskJ> full(sample.jacobian);const auto f=full.singularValues();
  d.condition=f[0]/std::max(f[5],1e-12);
  TaskJ scaled=sample.jacobian;scaled.topRows<3>()/=cfg.characteristic_length;
  Eigen::JacobiSVD<TaskJ> full_scaled(scaled);const auto fs=full_scaled.singularValues();
  d.scaled_condition=fs[0]/std::max(fs[5],1e-12);
  d.wrist_angle=std::acos(std::clamp(std::abs(d.jw.col(3).normalized().dot(d.jw.col(5).normalized())),0.,1.));
  return d;
}
inline TaskReason task_admission(const TaskPartition& d,const PartitionedConfig& c,bool relaxing){
  if(!std::isfinite(d.elbow_sine)||!std::isfinite(d.shoulder_distance))return TaskReason::Numeric;
  const bool elbow=d.elbow_sine<c.elbow_floor,shoulder=d.shoulder_distance<c.shoulder_floor;
  if((elbow||shoulder)&&d.wrist_angle<c.wrist_angle)return TaskReason::Compound;
  if(elbow)return TaskReason::Elbow;
  if(shoulder)return TaskReason::Shoulder;
  if(d.position_rank<3||d.position_sigma<c.position_sigma_floor)return TaskReason::PositionRank;
  if(d.rotation_rank<2||d.retained_sigma<c.retained_sigma_floor)return TaskReason::RetainedRank;
  if(relaxing&&d.weak_sigma<c.weak_full){
    if(d.gap<c.weak_gap)return TaskReason::MultipleWeak;
    if(d.wrist_angle>c.wrist_angle)return TaskReason::NonWrist;
  }
  return TaskReason::None;
}
// Post-smoothing checks need margins, not inverses or nullspace commands. Use
// two small SVDs and explicitly test the *chosen* retained plane, rather than
// silently replacing that task with a different, better-conditioned plane.
inline TaskPartition task_margins(const TaskSample& sample,const PartitionedConfig& c,const TaskPartition& chosen){
  if(!sample.jacobian.allFinite())throw std::runtime_error("nonfinite candidate Jacobian");
  TaskPartition d;d.elbow_sine=sample.elbow_sine;d.shoulder_distance=sample.shoulder_distance;
  d.wrist_line_distance=sample.wrist_line_distance;
  const Eigen::Matrix<double,3,6> jp=sample.jacobian.topRows<3>()/c.characteristic_length,jw=sample.jacobian.bottomRows<3>();
  Eigen::JacobiSVD<Eigen::Matrix<double,3,6>> p(jp,Eigen::ComputeFullV);
  const auto sp=p.singularValues();d.position_sigma=sp[2];d.m1=sp.prod();
  d.position_rank=int((sp.array()>std::max(1e-10,sp[0]*1e-9)).count());
  if(d.position_rank<3)return d;
  const Eigen::Matrix3d effective=jw*p.matrixV().rightCols<3>();
  const Eigen::JacobiSVD<Eigen::Matrix3d> rotation(effective);const auto sr=rotation.singularValues();
  d.rotation_rank=int((sr.array()>std::max(1e-10,sr[0]*1e-9)).count());d.weak_sigma=sr[2];d.gap=sr[1]-sr[2];
  const Eigen::Matrix<double,2,3> retained=chosen.plane.transpose()*effective;
  const Eigen::JacobiSVD<Eigen::Matrix<double,2,3>> plane(retained);d.retained_sigma=plane.singularValues()[1];d.m2=plane.singularValues().prod();
  d.wrist_angle=std::acos(std::clamp(std::abs(jw.col(3).normalized().dot(jw.col(5).normalized())),0.,1.));
  return d;
}
// A22, with explicit dimensional gain on k2. Zero normals and nonfinite data
// are handled before division; the soft norm prevents amplification at zero.
inline Eigen::VectorXd task_reconstruct(const Eigen::VectorXd& delta,const Eigen::VectorXd& normal,
    double m,double boundary,double width,double recovery_step,double& correction){
  if(!delta.allFinite()||!normal.allFinite())throw std::runtime_error("nonfinite reconstruction");
  const double n=normal.norm(),eps=1e-6,dm=delta.dot(normal);
  if(n<=eps||delta.norm()<1e-14){correction=0.;return delta;}
  const Eigen::VectorXd unit=normal/std::max(n,eps);
  const double k1=(1.-task_shape(m,boundary,boundary+width))*
    (1.-task_shape(dm,-2e-8,-1e-8))*task_shape(n,eps,2.*eps);
  const double k2=1.-task_shape(m,boundary*.5,boundary);
  const Eigen::VectorXd result=delta-k1*unit.dot(delta)*unit+k2*recovery_step*unit;
  correction=(result-delta).norm();return result;
}
struct TaskSolution {
  TaskQ delta{TaskQ::Zero()};TaskPartition partition;TaskReason reason{TaskReason::None};
  double low_weight{1.},position_correction{},rotation_correction{},weak_trend{};
  bool active{},recovering{};int transitions{};
};
class PartitionedTask {
 public:
  explicit PartitionedTask(PartitionedConfig config={}):config_(config){config_.validate();}
  const PartitionedConfig& config()const{return config_;}
  void reset(){have_previous_=active_=recovery_pending_=false;exit_count_=transitions_=0;}
  template<class Evaluate> TaskSolution solve(const TaskQ& q,const TaskQ& step,double dt,Evaluate evaluate,double raw_orientation_error=0.){
    TaskSolution out;
    if(!q.allFinite()||!step.allFinite()||!std::isfinite(dt)||dt<=0.||!std::isfinite(raw_orientation_error)||raw_orientation_error<0.){out.reason=TaskReason::Numeric;return out;}
    try{
      const auto sample=evaluate(q);
      out.partition=task_partition(sample,config_,have_previous_?&previous_:nullptr);
      auto& d=out.partition;
      if(have_previous_&&(active_||recovery_pending_)&&d.weak_sigma>=config_.weak_full&&
         (d.gap<config_.weak_gap||d.weak.dot(previous_.weak)<std::cos(.35)))
        d=task_partition(sample,config_,&previous_,true);
      out.weak_trend=have_previous_?(d.weak_sigma-previous_.weak_sigma)/dt:0.;
      out.reason=task_admission(d,config_,config_.allow_relaxation);
      if(out.reason!=TaskReason::None)return out;
      if(config_.allow_relaxation&&d.weak_sigma<config_.weak_full){
        if(have_previous_&&active_&&d.weak.dot(previous_.weak)<std::cos(.35)){
          out.reason=TaskReason::BasisJump;return out;
        }
        if(!active_)++transitions_;active_=true;exit_count_=0;
      }else if(active_){
        exit_count_=d.weak_sigma>config_.weak_exit?exit_count_+1:0;
        if(exit_count_>=config_.exit_cycles){active_=false;++transitions_;}
      }
      if(active_)recovery_pending_=true;
      else if(raw_orientation_error<=config_.strict_orientation_error)recovery_pending_=false;
      out.active=active_||recovery_pending_;
      out.recovering=out.active&&d.weak_sigma>=config_.weak_full;out.transitions=transitions_;
      out.low_weight=config_.allow_relaxation?task_shape(d.weak_sigma,config_.weak_drop,config_.weak_full):1.;
      Eigen::Vector3d x1=step.head<3>();Eigen::Vector2d x2=d.plane.transpose()*step.tail<3>();
      TaskQ g1=TaskQ::Zero(),g2=TaskQ::Zero();
      if(config_.reconstruction&&(d.m1<config_.position_boundary+config_.position_width||
                                 d.m2<config_.rotation_boundary+config_.rotation_width)){
        // Unlike MH250 closed forms, differentiation includes S5 TCP offsets,
        // exact position kernel, and the configuration-dependent weak plane.
        constexpr double h=1e-5;
        for(int i=0;i<6;++i){TaskQ a=q,b=q;a[i]+=h;b[i]-=h;
          const auto da=task_partition(evaluate(a),config_,&d,d.basis_frozen),db=task_partition(evaluate(b),config_,&d,d.basis_frozen);
          g1[i]=(da.m1-db.m1)/(2.*h);g2[i]=(da.m2-db.m2)/(2.*h);
        }
        x1=task_reconstruct(x1,d.p1.transpose()*g1,d.m1,config_.position_boundary,
          config_.position_width,.001*dt,out.position_correction);
      }
      TaskQ dq=d.p1*x1;
      x2-=d.j2*dq;
      if(config_.reconstruction)x2=task_reconstruct(x2,d.p2.transpose()*g2,d.m2,
        config_.rotation_boundary,config_.rotation_width,.01*dt,out.rotation_correction);
      dq.noalias()+=d.p2*x2;
      double residual=d.weak.dot(step.tail<3>())-(d.j3*dq)[0];
      if(!config_.allow_relaxation&&d.weak_sigma<1e-8&&std::abs(residual)>1e-10){
        out.reason=TaskReason::StrictUncontrollable;return out;
      }
      // Absolute raw-goal errors and post-Ruckig rates are checked separately.
      // The residual is recomputed every tick, never integrated into a backlog.
      if(out.active)residual=std::clamp(residual,-config_.recovery_rate*dt,config_.recovery_rate*dt);
      if(d.weak_sigma>1e-10&&out.low_weight>0.)dq.noalias()+=d.p3*(out.low_weight*residual);
      if(!dq.allFinite()){out.reason=TaskReason::Numeric;return out;}
      out.delta=dq;previous_=d;have_previous_=true;
      if(dq.norm()<1e-10&&step.norm()>1e-8&&out.low_weight==0.)out.reason=TaskReason::LowPriorityUnavailable;
    }catch(const std::exception&){out.reason=TaskReason::Numeric;}
    return out;
  }
 private:
  PartitionedConfig config_;TaskPartition previous_;bool have_previous_{false},active_{false},recovery_pending_{false};
  int exit_count_{},transitions_{};
};
// A finite *total* SO(3) tube around the immutable original operator goal.
// Plane is fixed for this candidate and stop check, so rotating a basis cannot
// make a retained-direction error disappear. This is a local sampled check.
inline TaskReason task_pose_check(const TaskSample& sample,const Eigen::Isometry3d& raw,
    const TaskSample& anchor,const TaskPartition& basis,const PartitionedConfig& c,double elapsed,bool rate_check,bool path_check=true){
  const auto error=task_log(raw.linear()*sample.pose.linear().transpose());
  const double cap=c.allow_relaxation?c.max_orientation_error:c.strict_orientation_error;
  if(error.norm()>cap+1e-9)return TaskReason::OrientationBudget;
  if((basis.plane.transpose()*error).norm()>c.retained_orientation_error+1e-9)return TaskReason::RetainedError;
  const Eigen::Vector3d path=raw.translation()-anchor.pose.translation(),travel=sample.pose.translation()-anchor.pose.translation();
  const double t=path.squaredNorm()>1e-18?std::clamp(travel.dot(path)/path.squaredNorm(),0.,1.):0.;
  if(path_check&&(travel-t*path).norm()>c.path_tolerance+1e-9)return TaskReason::PathError;
  if(rate_check&&elapsed>0.){
    const double start=task_log(raw.linear()*anchor.pose.linear().transpose()).norm();
    if(error.norm()-start>c.relaxation_rate*elapsed+1e-8)return TaskReason::RelaxationRate;
    if(start-error.norm()>c.recovery_rate*elapsed+1e-8)return TaskReason::RecoveryRate;
  }
  return TaskReason::None;
}
} // namespace v3_moveit
