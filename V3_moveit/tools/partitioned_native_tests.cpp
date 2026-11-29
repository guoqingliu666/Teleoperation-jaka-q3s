// No ROS node, DDS, controller, SDK or hardware connection. Native MoveIt model,
// FCL, production TPIK/TR, Ruckig, governors and Guard; synthetic input streams.
// A_policy uses the frozen old direction/stop policy with differential SVD IK.
// It is NOT the complete legacy KDL/Servo/DDS baseline; see report scope.
#include "v3_moveit/partitioned_model.hpp"
#include "v3_moveit/singularity_guard.hpp"
#include "v3_moveit/joint_limit_governor.hpp"
#include "v3_moveit/following_governor.hpp"
#include "v3_moveit/servo_scene_validation.hpp"
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <chrono>
#include <deque>
#include <map>
#include <numeric>
using namespace v3_moveit;
using Clock=std::chrono::steady_clock;
int checks=0;
void require(bool value,const std::string& why){++checks;if(!value)throw std::runtime_error(why);}
std::string read(const std::string& path){std::ifstream f(path);require(bool(f),"missing "+path);return {std::istreambuf_iterator<char>(f),{}};}
Joints joints(const TaskQ& q){Joints a;std::copy(q.data(),q.data()+6,a.begin());return a;}
std::vector<double> vec(const Joints& q){return {q.begin(),q.end()};}
TaskQ eigen(const Joints& q){return Eigen::Map<const TaskQ>(q.data());}
double percentile(std::vector<double> a,double f){std::sort(a.begin(),a.end());return a.at(std::min(a.size()-1,size_t(f*(a.size()-1))));}
struct Model {
  moveit::core::RobotModelPtr robot;
  std::unique_ptr<moveit::core::RobotState> state;
  std::unique_ptr<planning_scene::PlanningScene> scene;
  const moveit::core::JointModelGroup* group{};
  Guard guard;Joints vm,am,jm;TaskQ reference;
  explicit Model(const std::string& root){
    auto urdf=urdf::parseURDF(read(root+"/description/s5.urdf"));auto srdf=std::make_shared<srdf::Model>();
    require(urdf&&srdf->initString(*urdf,read(root+"/description/s5.srdf")),"invalid model");
    robot=std::make_shared<moveit::core::RobotModel>(urdf,srdf);group=robot->getJointModelGroup("arm");
    guard.set_follow_speed(100);vm.fill(guard.max_velocity);am.fill(guard.max_acceleration);jm.fill(guard.max_jerk);
    const auto meta=YAML::LoadFile(root+"/config/model_metadata.json");
    for(int i=0;i<6;++i){
      const std::string name="joint_"+std::to_string(i+1);auto b=robot->getVariableBounds(name);
      guard.lower[i]=b.min_position_;guard.upper[i]=b.max_position_;
      b.velocity_bounded_=b.acceleration_bounded_=b.jerk_bounded_=true;
      b.max_velocity_=vm[i];b.min_velocity_=-vm[i];b.max_acceleration_=am[i];b.min_acceleration_=-am[i];b.max_jerk_=jm[i];b.min_jerk_=-jm[i];
      robot->getJointModel(name)->setVariableBounds(name,b);reference[i]=meta["q_reference_rad"][i].as<double>();
    }
    state=std::make_unique<moveit::core::RobotState>(robot);state->setToDefaultValues();
    scene=std::make_unique<planning_scene::PlanningScene>(robot);
    // Load the declared s5_only scene, do not substitute an empty workcell.
    const auto objects=YAML::LoadFile(root+"/config/scenes.json")["s5_only"];
    require(objects.size()==1&&objects[0]["id"].as<std::string>()=="cabinet_floor_proxy","unexpected fixture scene");
    const auto obj=objects[0];const auto geometry=obj["geometry"].as<std::string>();
    const auto begin=geometry.find("size=\"");require(begin!=std::string::npos,"floor not a box");
    std::istringstream sizes(geometry.substr(begin+6));double x,y,z;sizes>>x>>y>>z;
    moveit_msgs::msg::CollisionObject floor;floor.id="cabinet_floor_proxy";floor.header.frame_id="world";
    shape_msgs::msg::SolidPrimitive box;box.type=box.BOX;box.dimensions={x,y,z};geometry_msgs::msg::Pose pose;
    pose.position.x=obj["xyz"][0].as<double>();pose.position.y=obj["xyz"][1].as<double>();pose.position.z=obj["xyz"][2].as<double>();
    pose.orientation.x=obj["xyzw"][0].as<double>();pose.orientation.y=obj["xyzw"][1].as<double>();pose.orientation.z=obj["xyzw"][2].as<double>();pose.orientation.w=obj["xyzw"][3].as<double>();
    floor.primitives.push_back(box);floor.primitive_poses.push_back(pose);require(scene->processCollisionObjectMsg(floor),"floor fixture");
  }
  TaskSample sample(const TaskQ& q){return s5_task_sample(*state,group,q);}
  double collision_scale(const TaskQ& q){
    sample(q);state->updateCollisionBodyTransforms();collision_detection::CollisionRequest req;req.distance=true;req.group_name="arm";
    collision_detection::CollisionResult self,world;
    scene->getCollisionEnvUnpadded()->checkSelfCollision(req,self,*state,scene->getAllowedCollisionMatrix());
    scene->getCollisionEnv()->checkRobotCollision(req,world,*state,scene->getAllowedCollisionMatrix());
    if(self.collision||world.collision)return 0.;
    return std::min(std::exp(-std::log(.001)*std::min(0.,self.distance-.02)/.02),
                    std::exp(-std::log(.001)*std::min(0.,world.distance-.05)/.05));
  }
};
void mathematics(Model& m,const std::string& out){
  PartitionedConfig cfg;std::ofstream audit(out+"/native_model.csv");
  audit<<"q5,condition,scaled_condition,position_sigma,retained_sigma,weak_sigma,elbow_sine,shoulder_distance,wrist_line_distance,collision_scale\n";
  for(double wrist:{-.12,-.00001,0.,.00001,.12,3.021592653589793,3.141592653589793,3.261592653589793}){
    TaskQ q=m.reference;q[4]=wrist;const auto sample=m.sample(q);const auto d=task_partition(sample,cfg);
    audit<<std::setprecision(17)<<wrist<<','<<d.condition<<','<<d.scaled_condition<<','<<d.position_sigma<<','<<d.retained_sigma<<','<<d.weak_sigma<<','<<d.elbow_sine<<','<<d.shoulder_distance<<','<<d.wrist_line_distance<<','<<m.collision_scale(q)<<'\n';
    require((d.jp*d.n1).norm()<1e-10,"position kernel residual");require((d.n1*d.n1-d.n1).norm()<1e-10,"position projector idempotence");
    require((d.j2*d.n2).norm()<1e-10&&(d.jp*d.n2).norm()<1e-10,"retained task kernel");
    require(task_admission(d,cfg,true)==TaskReason::None,"wrist-only fixture admission");
    const auto margins=task_margins(sample,cfg,d);
    require(std::abs(margins.retained_sigma-d.retained_sigma)<1e-9&&std::abs(margins.position_sigma-d.position_sigma)<1e-9,"fast final margins agree with solver partition");
    for(int k=0;k<6;++k){TaskQ a=q,b=q;a[k]+=1e-7;b[k]-=1e-7;const auto fa=m.sample(a).pose,fb=m.sample(b).pose;
      TaskQ derivative;derivative.head<3>()=(fa.translation()-fb.translation())/2e-7;
      derivative.tail<3>()=task_log(fa.linear()*fb.linear().transpose())/2e-7;
      require((derivative-sample.jacobian.col(k)).norm()<1e-7,"base/TCP analytic Jacobian vs FK derivative");
    }
    for(int axis=0;axis<5;++axis){PartitionedTask solver(cfg);TaskQ step=TaskQ::Zero();
      if(axis<3)step[axis]=1e-5;else step.tail<3>()=1e-5*d.plane.col(axis-3);
      auto s=solver.solve(q,step,.008,[&](const TaskQ& v){return m.sample(v);});
      require(s.reason==TaskReason::None,"retained direction solved");
      require((d.jp*s.delta-step.head<3>()).norm()<1e-9,"translation priority preserved");
      require((d.j2*s.delta-d.plane.transpose()*step.tail<3>()).norm()<1e-9,"retained rotation priority preserved");
    }
  }
  TaskQ q=m.reference;q[4]=0.;const auto d=task_partition(m.sample(q),cfg);TaskQ weak=TaskQ::Zero();weak.tail<3>()=.001*d.weak;
  auto strict=cfg;strict.allow_relaxation=false;PartitionedTask strict_solver(strict);
  require(strict_solver.solve(q,weak,.008,[&](const TaskQ& v){return m.sample(v);}).reason==TaskReason::StrictUncontrollable,"strict unachievable component");
  PartitionedTask relaxed(cfg);require(relaxed.solve(q,weak,.008,[&](const TaskQ& v){return m.sample(v);}).delta.norm()<1e-9,"unavailable rotation dropped");
  TaskQ invalid=q;invalid[1]=NAN;require(relaxed.solve(invalid,weak,.008,[&](const TaskQ& v){return m.sample(v);}).reason==TaskReason::Numeric,"NaN rejected");
  TaskSample rankless;require(task_admission(task_partition(rankless,cfg),cfg,true)==TaskReason::PositionRank,"position rank loss is not wrist");
  q=m.reference;q[2]=0.;require(task_admission(task_partition(m.sample(q),cfg),cfg,true)==TaskReason::Elbow,"elbow classification");
  q[4]=0.;require(task_admission(task_partition(m.sample(q),cfg),cfg,true)==TaskReason::Compound,"compound classification");
  TaskQ shoulder=m.reference;double nearest=1.;
  for(int i=0;i<=4000;++i){TaskQ candidate=m.reference;candidate[1]=-1.+i*.001;
    const auto sample=m.sample(candidate);if(sample.shoulder_distance<nearest){nearest=sample.shoulder_distance;shoulder=candidate;}}
  require(nearest<.001,"shoulder fixture found");require(task_admission(task_partition(m.sample(shoulder),cfg),cfg,true)==TaskReason::Shoulder,"shoulder classification");
  double correction=0.;Eigen::Vector3d step(-.01,0.,0.);
  require((task_reconstruct(step,Eigen::Vector3d::Zero(),.02,.02,.02,.000008,correction)-step).norm()==0.,"zero gradient handled");
  require(task_reconstruct(step,Eigen::Vector3d::UnitX(),.02,.02,.02,0.,correction).norm()<1e-12,"inward TR projection");
  require((task_reconstruct(-step,Eigen::Vector3d::UnitX(),.02,.02,.02,0.,correction)+step).norm()<1e-12,"outward TR unmodified");
  auto a=m.sample(m.reference);auto raw=a.pose;raw.linear()=Eigen::AngleAxisd(.1,d.weak).toRotationMatrix()*a.pose.linear();
  require(task_pose_check(a,raw,a,d,cfg,0.,false)==TaskReason::OrientationBudget,"total raw tolerance enforced");
  const auto f=task_log(Eigen::AngleAxisd(3.141592653589793-1e-8,Eigen::Vector3d::UnitY()).toRotationMatrix());
  require(f.allFinite()&&std::abs(f.norm()-3.141592643589793)<1e-7,"SO3 near pi");
  // Model-based TR ablation, with step chosen by the manipulability gradient,
  // before observing a rollout result. Retained directions still have margin.
  q=m.reference;q[1]=1.3;q[2]=.6;q[4]=.08;
  const auto pd=task_partition(m.sample(q),cfg);TaskQ gradient;
  for(int i=0;i<6;++i){auto u=q,v=q;u[i]+=1e-5;v[i]-=1e-5;
    gradient[i]=(task_partition(m.sample(u),cfg).m1-task_partition(m.sample(v),cfg).m1)/2e-5;}
  TaskQ inward=TaskQ::Zero();inward.head<3>()=-1e-5*(pd.p1.transpose()*gradient).normalized();
  auto no_tr=cfg;no_tr.reconstruction=false;PartitionedTask b(no_tr),c(cfg);
  auto sb=b.solve(q,inward,.008,[&](const TaskQ& v){return m.sample(v);});
  auto sc=c.solve(q,inward,.008,[&](const TaskQ& v){return m.sample(v);});
  require(sc.reason==TaskReason::None&&sb.reason==TaskReason::None,"TR fixture admitted");
  require(sc.position_correction>1e-8,"TR mechanism active on real S5 model");
  require(gradient.dot(sc.delta)>gradient.dot(sb.delta),"TR reduces inward manipulability change");
  std::ofstream tr(out+"/tr_ablation.txt");tr<<std::setprecision(17)<<"B_dm="<<gradient.dot(sb.delta)<<" C_dm="<<gradient.dot(sc.delta)<<" correction_m="<<sc.position_correction<<'\n';
  // A blocked stop cannot be hidden by scaling the pre-Ruckig proposal.
  auto initial=m.sample(m.reference);auto basis=task_partition(initial,cfg);auto rotated=initial;
  rotated.pose.linear()=Eigen::AngleAxisd(.09,basis.weak).toRotationMatrix()*initial.pose.linear();
  require(task_pose_check(rotated,initial.pose,initial,basis,cfg,1.,true)==TaskReason::OrientationBudget,"post-smoothing pose tube rejects accumulated error");
  PartitionedTask continuity(cfg);TaskPartition previous;bool have_previous=false;
  for(int i=0;i<201;++i){q=m.reference;q[4]=-.02+.0002*i;TaskQ s=TaskQ::Zero();s[0]=1e-6;
    auto result=continuity.solve(q,s,.008,[&](const TaskQ& v){return m.sample(v);});
    require(result.reason==TaskReason::None,"continuous wrist traversal partition");
    if(have_previous){require(result.partition.weak.dot(previous.weak)>.99,"no weak-axis sign flip");
      require((result.partition.plane*result.partition.plane.transpose()-previous.plane*previous.plane.transpose()).norm()<.01,"continuous retained subspace");}
    previous=result.partition;have_previous=true;
  }
  // Leaving the geometric band does not release the recovery speed bound while
  // a finite raw-target orientation error remains.
  TaskSolution recovered;
  for(int i=0;i<25;++i)recovered=continuity.solve(m.reference,TaskQ::Zero(),.008,[&](const TaskQ& v){return m.sample(v);},.03);
  require(recovered.active&&recovered.recovering,"raw error retains recovery state after hysteresis exit");
  recovered=continuity.solve(m.reference,TaskQ::Zero(),.008,[&](const TaskQ& v){return m.sample(v);},0.);
  require(!recovered.active,"recovery completes only within raw orientation tolerance");
  // Intersecting a retained task with a joint limit is still infeasible.
  JointLimitGovernor governor;governor.configure(m.guard.lower,m.guard.upper,{.034906585});
  auto boundary=joints(m.reference);boundary[0]=m.guard.upper[0]-.01;Joints velocity{};velocity[0]=.02;
  JointStopProfile rest;require(rest.start(vec(boundary),std::vector<double>(6,0.),std::vector<double>(6,0.),m.vm,m.am,m.jm,1.5),"limit rest");
  require(governor.scale(boundary,velocity,rest)==0.,"outward joint boundary remains blocked");velocity[0]=-.02;
  require(governor.scale(boundary,velocity,rest)>0.,"inward joint direction remains available");
  // Real FCL world collision in a wrist-singular posture; no task solver may
  // authorize that posture merely because the retained Jacobian is full rank.
  q=m.reference;q[4]=0.;m.sample(q);
  const auto world=m.state->getGlobalLinkTransform("Link_05");
  moveit_msgs::msg::CollisionObject obstacle;obstacle.id="partitioned_test_block";obstacle.header.frame_id="world";
  shape_msgs::msg::SolidPrimitive sphere;sphere.type=sphere.SPHERE;sphere.dimensions={.10};geometry_msgs::msg::Pose point;
  point.orientation.w=1.;point.position.x=world.translation().x();point.position.y=world.translation().y();point.position.z=world.translation().z();
  obstacle.primitives.push_back(sphere);obstacle.primitive_poses.push_back(point);require(m.scene->processCollisionObjectMsg(obstacle),"collision fixture insert");
  require(m.collision_scale(q)==0.,"collision overrides retained task controllability");
  obstacle.operation=obstacle.REMOVE;require(m.scene->processCollisionObjectMsg(obstacle),"collision fixture remove");
  std::cout<<"PASS native mathematical checks="<<checks<<" shoulder_q2="<<shoulder[1]<<'\n';
}
struct Case {std::string name;TaskQ q;std::string kind;double amount;bool strict{false};double ramp_s{4.},duration_s{8.};};
void simulate(Model& m,const Case& test,const std::string& method,const std::string& out,std::ofstream& summary){
  PartitionedConfig cfg;cfg.reconstruction=method=="C";cfg.allow_relaxation=!test.strict;PartitionedTask solver(cfg);
  const bool legacy=method=="A_policy";
  ParallelValidation parallel;
  ServoIntervalPoint tail{};tail.position=joints(test.q);Guard guard=m.guard;guard.reset(tail.position);
  JointLimitGovernor joints_guard;joints_guard.configure(guard.lower,guard.upper,{.034906585});FollowingGovernor following;
  std::deque<ServoIntervalPoint> queue(5,tail); // Explicit 32 ms command latency.
  ruckig::Ruckig<6> smooth(.008);ruckig::InputParameter<6> input;ruckig::OutputParameter<6> output;
  input.control_interface=ruckig::ControlInterface::Velocity;input.synchronization=ruckig::Synchronization::Time;
  input.max_velocity=m.vm;input.max_acceleration=m.am;input.max_jerk=m.jm;
  JointStopProfile stopping;bool stop_active=false;TaskSolution solution;
  auto brake=[&](const ServoIntervalPoint& p){JointStopProfile s;require(s.start(vec(p.position),vec(p.velocity),vec(p.acceleration),m.vm,m.am,m.jm,1.5),"bounded native stop");return s;};
  const auto origin=m.sample(test.q);const auto basis=task_partition(origin,cfg);
  std::ofstream trace(out+"/"+test.name+"_"+method+".csv");
  trace<<"t,q5,position_error,orientation_error,retained_error,weak_error,condition,position_sigma,retained_sigma,weak_sigma,weight,active,recovering,accepted,reason,cycle_us\n";
  std::vector<double> cycles;double max_position=0.,max_orientation=0.,max_retained=0.,max_v=0.,max_a=0.,max_j=0.,min_p=1e10,min_r=1e10;
  double max_q_continuity=0.,max_v_continuity=0.,max_a_continuity=0.;
  double stall=0.,longest_stall=0.,position_error=0.,orientation_error=0.;int accepted=0,rejected=0,tolerance_brakes=0,timeouts=0,transitions=0,crossings=0;
  const double wrist_boundary=test.q[4]>2.?3.141592653589793:0.;
  auto side_of=[&](double angle){return angle>wrist_boundary+.001?1:angle<wrist_boundary-.001?-1:0;};
  int last_side=side_of(test.q[4]);std::map<std::string,int> reasons;std::string failure;
  Eigen::Isometry3d raw=origin.pose;
  try{for(int tick=0;tick<int(std::llround(test.duration_s/.008));++tick){
    const auto begin=Clock::now();const double t=tick*.008,ramp=task_shape(t,0.,test.ramp_s);
    raw=origin.pose;
    if(test.kind=="cross"||test.kind=="reverse"){
      auto qref=test.q;
      const double phase=test.kind=="reverse"?std::sin(2.*3.141592653589793*t/8.):ramp;
      qref[4]+=test.amount*phase;raw=m.sample(qref).pose;
    }else if(test.kind=="weak")raw.linear()=Eigen::AngleAxisd(test.amount*ramp,basis.weak).toRotationMatrix()*raw.linear();
    else {
      raw.translation().x()+=test.amount*ramp;
      if(test.kind=="pose")raw.linear()=Eigen::AngleAxisd(test.amount*ramp,Eigen::Vector3d(1.,2.,3.).normalized()).toRotationMatrix()*raw.linear();
    }
    const auto anchor=m.sample(eigen(tail.position));const auto measured=m.sample(eigen(queue.front().position));
    const auto d=task_partition(anchor,cfg);min_p=std::min(min_p,d.position_sigma);min_r=std::min(min_r,d.retained_sigma);
    const auto initial_stop=brake(tail);following.observe(tail.position,tail.velocity);
    TaskQ step;step.head<3>()=(raw.translation()-anchor.pose.translation())*(.008/.24);
    step.tail<3>()=task_log(raw.linear()*anchor.pose.linear().transpose())*(.008/.24);
    bool active=!(test.kind=="release"&&t>2.&&t<3.)&&!stop_active;
    TaskQ dq=TaskQ::Zero();std::string reason="none";
    if(legacy){
      dq=TaskInverse(anchor.jacobian).inverse*step;
      if(d.condition>=17.){const auto next=task_partition(m.sample(eigen(tail.position)+dq),cfg);
        dq*=singularity_direction(d.condition,next.condition,17.,30.,dq.cwiseAbs().maxCoeff()).scale;}
    }else if(active){
      solution=solver.solve(eigen(tail.position),step,.008,[&](const TaskQ& q){return m.sample(q);},task_log(raw.linear()*anchor.pose.linear().transpose()).norm());dq=solution.delta;
      transitions=solution.transitions;
      if(solution.reason!=TaskReason::None){active=false;reason=task_reason(solution.reason);}
      const auto pose_reason=task_pose_check(measured,raw,anchor,solution.partition,cfg,0.,false,false);
      if(pose_reason!=TaskReason::None){active=false;reason=task_reason(pose_reason);}
    }
    double scale=m.collision_scale(eigen(queue.front().position));if(scale==0.){active=false;reason="collision";}
    for(int i=0;i<6;++i)scale=std::min(scale,m.vm[i]*.008/std::max(std::abs(dq[i]),1e-12));
    Joints v=joints(scale*dq/.008);scale=std::min(joints_guard.scale(tail.position,v,initial_stop),FollowingGovernor::scale(following.risk(initial_stop,queue.front().position)));
    for(int i=0;i<6;++i)v[i]*=scale;
    std::vector<ServoIntervalPoint> interval;
    bool took_candidate=false;
    if(active){
      input.current_position=tail.position;input.current_velocity=tail.velocity;input.current_acceleration=tail.acceleration;input.target_velocity=v;
      require(smooth.update(input,output)>=0,"native Ruckig target");interval=sample_servo_interval(output.trajectory,output.time-.008,output.time);
      const auto stop=brake(interval.back());
      bool ok=joints_guard.allows(interval,tail.position)&&joints_guard.allows(stop,tail.position)&&following.risk(stop,queue.front().position)<=FollowingGovernor::budget;
      if(!ok)reason="joint_or_following_envelope";
      auto task_check=[&](const Joints& q,double time){
        if(legacy){const double condition=task_partition(m.sample(eigen(q)),cfg).condition;return condition<=std::max(d.condition,29.)+1e-6;}
        const auto sample=m.sample(eigen(q));auto r=task_admission(task_margins(sample,cfg,solution.partition),cfg,cfg.allow_relaxation);
        if(r==TaskReason::None)r=task_pose_check(sample,raw,anchor,solution.partition,cfg,time,solution.active||solution.low_weight<1.);
        if(r!=TaskReason::None)reason=task_reason(r);return r==TaskReason::None;
      };
      for(const auto& p:interval)ok=task_check(p.position,p.time_ns*1e-9)&&ok;
      for(double time:stop.validation_times()){Joints q,vv,aa;stop.sample_at(time,q,vv,aa);ok=task_check(q,.008+time)&&ok;}
      if(legacy)ok=singularity_stop_allowed(d.condition,30.,stop,true,[&](const Joints& q){return task_partition(m.sample(eigen(q)),cfg).condition;})&&ok;
      if(ok){took_candidate=true;++accepted;}else {++rejected;active=false;if(reason=="none")reason="legacy_singularity_envelope";}
    }
    if(!took_candidate){
      ++reasons[reason];
      if(!stop_active){require(stopping.start(vec(tail.position),vec(tail.velocity),vec(tail.acceleration),m.vm,m.am,m.jm,1.5),"replacement continuous stop");stop_active=true;}
      const auto start=stopping.elapsed();require(stopping.step(.008),"continuous stop step");
      // Same represented-time rule as FixedServoNode: round and deduplicate
      // nanosecond knots first, then evaluate at their represented instants.
      // Sampling at the unrounded time invents jerk on near-coincident knots.
      std::vector<int64_t> ticks{0,8000000};
      for(double time:stopping.validation_times())if(time>start&&time<start+.008)ticks.push_back(std::llround((time-start)*1e9));
      std::sort(ticks.begin(),ticks.end());ticks.erase(std::unique(ticks.begin(),ticks.end()),ticks.end());interval.clear();
      for(auto ns:ticks){ServoIntervalPoint p{};p.time_ns=ns;
        require(stopping.sample_at(std::min(start+ns*1e-9,stopping.duration()),p.position,p.velocity,p.acceleration),"represented stop knot");interval.push_back(p);}
      if(stopping.finished()){stop_active=false;smooth.reset();output=ruckig::OutputParameter<6>();}
      if(!legacy&&task_pose_check(m.sample(eigen(interval.back().position)),raw,anchor,d,cfg,.008,false)!=TaskReason::None)++tolerance_brakes;
    }
    const auto final_stop=brake(interval.back());std::vector<ServoIntervalPoint> samples=interval;
    for(double time:final_stop.validation_times()){ServoIntervalPoint p;final_stop.sample_at(time,p.position,p.velocity,p.acceleration);samples.push_back(p);}
    size_t checked;validate_servo_scene_samples(*m.scene,m.group,m.robot->getLinkModel("tcp"),m.vm,m.am,0.,samples,&parallel,[]{},checked);
    // The feedback in this fixture is the delayed queue head, not the newly
    // generated command. Final following-error checks must see that delay too.
    const auto next=interval.back();guard.check(next.position,queue.front().position,.008);
    require(interval.front().time_ns==0&&interval.back().time_ns==8000000,"complete native interval");
    for(int i=0;i<6;++i){
      max_q_continuity=std::max(max_q_continuity,std::abs(interval.front().position[i]-tail.position[i]));
      max_v_continuity=std::max(max_v_continuity,std::abs(interval.front().velocity[i]-tail.velocity[i]));
      max_a_continuity=std::max(max_a_continuity,std::abs(interval.front().acceleration[i]-tail.acceleration[i]));
    }
    require(std::max({max_q_continuity,max_v_continuity,max_a_continuity})<=1e-8,"native q/v/a continuity");
    // Count sub-cycle extrema and jerk segments too. A short Ruckig velocity
    // transition can start and end with a=0 inside one 8 ms period.
    for(size_t k=0;k<interval.size();++k)for(int i=0;i<6;++i){
      max_v=std::max(max_v,std::abs(interval[k].velocity[i]));
      max_a=std::max(max_a,std::abs(interval[k].acceleration[i]));
      if(k&&interval[k].time_ns>interval[k-1].time_ns)
        max_j=std::max(max_j,std::abs(interval[k].acceleration[i]-interval[k-1].acceleration[i])/
          ((interval[k].time_ns-interval[k-1].time_ns)*1e-9));
    }
    require(max_v<=m.vm[0]+1e-8&&max_a<=m.am[0]+1e-8&&max_j<=m.jm[0]+1e-3,"native sub-cycle dynamics");
    const int side=side_of(next.position[4]);if(side&&last_side&&side!=last_side)++crossings;if(side)last_side=side;
    const double change=(m.sample(eigen(next.position)).pose.translation()-anchor.pose.translation()).norm();
    tail=next;queue.push_back(tail);queue.pop_front();
    const auto actual=m.sample(eigen(queue.front().position));const auto error=task_log(raw.linear()*actual.pose.linear().transpose());
    position_error=(raw.translation()-actual.pose.translation()).norm();orientation_error=error.norm();
    const double retained=(d.plane.transpose()*error).norm();max_position=std::max(max_position,position_error);max_orientation=std::max(max_orientation,orientation_error);max_retained=std::max(max_retained,retained);
    if(change<.0000005&&position_error>.002)stall+=.008;else stall=0.;longest_stall=std::max(longest_stall,stall);
    const double us=std::chrono::duration<double,std::micro>(Clock::now()-begin).count();cycles.push_back(us);if(us>6000.)++timeouts;
    trace<<std::setprecision(12)<<t<<','<<tail.position[4]<<','<<position_error<<','<<orientation_error<<','<<retained<<','<<d.weak.dot(error)<<','<<d.condition<<','<<d.position_sigma<<','<<d.retained_sigma<<','<<d.weak_sigma<<','<<solution.low_weight<<','<<solution.active<<','<<solution.recovering<<','<<took_candidate<<','<<reason<<','<<us<<'\n';
  }}catch(const std::exception& e){failure=e.what();}
  const double cap=cfg.allow_relaxation?cfg.max_orientation_error:.002;
  const bool full_pose_completion=test.name=="normal"||test.name=="normal_pose"||test.name=="exit_recovery_low_bandwidth";
  const bool complete=failure.empty()&&position_error<=.002&&orientation_error<=(full_pose_completion?.002:cap)&&
    (!full_pose_completion||!solution.active)&&max_orientation<=cap+1e-9&&max_retained<=cfg.retained_orientation_error+1e-9;
  summary<<test.name<<','<<method<<','<<complete<<','<<position_error<<','<<orientation_error<<','<<max_position<<','<<max_orientation<<','<<max_retained<<','<<accepted<<','<<rejected<<','<<tolerance_brakes<<','<<longest_stall<<','<<max_v<<','<<max_a<<','<<max_j<<','<<min_p<<','<<min_r<<','<<transitions<<','<<crossings<<','<<(cycles.empty()?0.:percentile(cycles,.95))<<','<<(cycles.empty()?0.:percentile(cycles,.99))<<','<<(cycles.empty()?0.:percentile(cycles,1.))<<','<<timeouts<<','<<max_q_continuity<<','<<max_v_continuity<<','<<max_a_continuity<<','<<failure<<'\n';summary.flush();
  std::ofstream events(out+"/"+test.name+"_"+method+"_reasons.txt");for(const auto& [why,count]:reasons)events<<why<<' '<<count<<'\n';
}
void recorded_snapshots(Model& model,const std::string& path,const std::string& output){
  const auto source=YAML::LoadFile(path);const auto rows=source["rows"];
  std::ofstream trace(output+"/snapshot_probe.csv");
  trace<<"index,monotonic,input_stamp,method,condition,raw_position_m,raw_orientation_rad,reference_orientation_rad,measured_position_m,measured_orientation_rad,raw_reference_orientation_rad,static_reason,delta_norm,solve_us\n";
  size_t index=0;
  for(const auto& row:rows){
    TaskQ q;for(int i=0;i<6;++i)q[i]=row["command_q_rad"][i].as<double>();
    auto pose=[](const YAML::Node& value){Eigen::Isometry3d p=Eigen::Isometry3d::Identity();
      for(int i=0;i<3;++i)p.translation()[i]=value["position_m"][i].as<double>();const auto r=value["quaternion_xyzw"];
      Eigen::Quaterniond quaternion(r[3].as<double>(),r[0].as<double>(),r[1].as<double>(),r[2].as<double>());
      require(std::abs(quaternion.norm()-1.)<1e-5,"recorded quaternion");p.linear()=quaternion.normalized().toRotationMatrix();return p;};
    const auto raw=pose(row["requested_target_base_link"]),reference=pose(row["target_base_link"]);
    const auto actual=model.sample(q);TaskQ measured_q;
    for(int i=0;i<6;++i)measured_q[i]=row["measured_q_rad"][i].as<double>();
    const auto measured=model.sample(measured_q);
    TaskQ step;step.head<3>()=(reference.translation()-actual.pose.translation())*(.008/.24);
    step.tail<3>()=task_log(reference.linear()*actual.pose.linear().transpose())*(.008/.24);
    const double raw_error=task_log(raw.linear()*actual.pose.linear().transpose()).norm();
    for(const auto& method:{"B","C"}){
      PartitionedConfig cfg;cfg.reconstruction=std::string(method)=="C";PartitionedTask solver(cfg);
      const auto begin=Clock::now();auto solved=solver.solve(q,step,.008,[&](const TaskQ& value){return model.sample(value);},raw_error);
      auto reason=solved.reason;if(reason==TaskReason::None)reason=task_pose_check(measured,raw,actual,solved.partition,cfg,0.,false,false);
      const double us=std::chrono::duration<double,std::micro>(Clock::now()-begin).count();
      trace<<std::setprecision(17)<<index<<','<<row["monotonic"].as<double>()<<','<<row["requested_target_base_link"]["source_stamp"].as<double>()<<','<<method<<','<<solved.partition.condition<<','
        <<(raw.translation()-actual.pose.translation()).norm()<<','<<raw_error<<','<<task_log(reference.linear()*actual.pose.linear().transpose()).norm()<<','
        <<(raw.translation()-measured.pose.translation()).norm()<<','<<task_log(raw.linear()*measured.pose.linear().transpose()).norm()<<','
        <<task_log(raw.linear()*reference.linear().transpose()).norm()<<','<<task_reason(reason)<<','<<solved.delta.norm()<<','<<us<<'\n';
    }++index;
  }
  std::cout<<"Re-evaluated "<<rows.size()<<" recorded target/q snapshots, B and C. Missing timestamps/velocities/identities are not reconstructed; no continuous replay or final-command acceptance claimed.\n";
}
int main(int argc,char** argv){try{
  require(argc==3||argc==4,"usage: package_source output_directory [recorded_snapshots.json]");Model model(argv[1]);
  if(argc==4){recorded_snapshots(model,argv[3],argv[2]);return 0;}
  mathematics(model,argv[2]);
  std::vector<Case> cases;auto q=model.reference;
  cases.push_back({"normal",q,"position",.01});
  cases.push_back({"normal_pose",q,"pose",.01,true});
  q[4]=-.06;cases.push_back({"zero_cross",q,"cross",.12});cases.push_back({"zero_reverse",q,"reverse",.12});
  q[4]=3.141592653589793-.06;cases.push_back({"pi_cross",q,"cross",.12});
  // Additional low-bandwidth experiment; original faster cases are retained
  // unchanged, including their failures. No tolerance or protection is widened.
  q[4]=-.015;cases.push_back({"zero_cross_low_bandwidth",q,"cross",.03});
  // Separate extended-band fixture, declared before running it: traverse from
  // -0.015 to +0.435 rad over 60 s, then hold 4 s. Same tolerances/limits; this
  // tests actual hysteresis exit and recovery, not just crossing q5=0.
  cases.push_back({"exit_recovery_low_bandwidth",q,"cross",.45,false,60.,64.});
  q[4]=3.141592653589793-.015;cases.push_back({"pi_cross_low_bandwidth",q,"cross",.03});
  q[4]=0.;cases.push_back({"retained_position",q,"position",.01});cases.push_back({"weak_exhaustion",q,"weak",.14});cases.push_back({"strict_weak",q,"weak",.02,true});
  q<<-2.3487772685998283,1.2398992460124507,-1.8182652405356021,.9044679783757222,3.008290013928831,-1.951073831049991;
  cases.push_back({"historical_pose_synthetic_input",q,"position",.01});cases.push_back({"release_resume",q,"release",.01});
  q=model.reference;q[1]=1.3;q[2]=.6;q[4]=.08;cases.push_back({"tr_boundary",q,"position",.005});
  std::ofstream summary(std::string(argv[2])+"/comparison.csv");summary<<std::setprecision(12)<<"case,method,complete,final_position_m,final_orientation_rad,max_position_m,max_orientation_rad,max_retained_rad,accepted,rejected,tolerance_brake_cycles,longest_stall_s,max_velocity,max_acceleration,max_jerk,min_position_sigma,min_retained_sigma,transitions,crossings,p95_us,p99_us,max_us,over_6ms,max_q_continuity_rad,max_v_continuity_rad_s,max_a_continuity_rad_s2,failure\n";
  for(const auto& c:cases)for(const auto& method:{"A_policy","B","C"})simulate(model,c,method,argv[2],summary);
  std::cout<<"Native comparison finished; mathematical checks="<<checks<<". Review CSV failures; not ROS or physical acceptance.\n";
}catch(const std::exception& e){std::cerr<<"FAIL "<<e.what()<<'\n';return 1;}}
