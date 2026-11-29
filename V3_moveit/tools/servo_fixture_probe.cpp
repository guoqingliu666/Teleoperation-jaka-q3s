// Read-only, single-process native KDL/FCL probe of recorded pose snapshots.
// The archive lacks every 8 ms q/v/a; this is NOT a timed session replay.
#include "v3_moveit/singularity_guard.hpp"
#include "v3_moveit/joint_limit_governor.hpp"
#include "v3_moveit/sampled_robot_state.hpp"
#include "v3_moveit/servo_scene_validation.hpp"
#include <moveit/kinematics_base/kinematics_base.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <pluginlib/class_loader.hpp>
#include <moveit_servo/utils/command.hpp>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <iostream>
#include <chrono>
#include <numeric>
using namespace v3_moveit;
using Clock=std::chrono::steady_clock;
void require(bool ok,const char* s){if(!ok)throw std::runtime_error(s);}
std::string read(const std::string& p){std::ifstream f(p);require(bool(f),"missing fixture");return {std::istreambuf_iterator<char>(f),{}};}
int main(int argc,char** argv){try{
  require(argc==2,"usage: archived fixture directory");const std::string dir=argv[1];
  pluginlib::ClassLoader<kinematics::KinematicsBase> loader("moveit_core","kinematics::KinematicsBase");
  rclcpp::init(0,nullptr);
  auto options=rclcpp::NodeOptions().start_parameter_services(false).start_parameter_event_publisher(false).enable_rosout(false);
  auto node=std::make_shared<rclcpp::Node>("servo_fixture_probe",options);
  const auto cases=YAML::LoadFile(dir+"/cases.json");
  for(const auto& item:cases){
    const auto session=item["session"].as<std::string>();
    auto urdf=urdf::parseURDF(read(dir+"/"+session+".urdf"));auto srdf=std::make_shared<srdf::Model>();
    require(urdf&&srdf->initString(*urdf,read(dir+"/"+session+".srdf")),"invalid archived model");
    auto model=std::make_shared<moveit::core::RobotModel>(urdf,srdf);auto* group=model->getJointModelGroup("arm");
    Guard limits;limits.set_follow_speed(1500);
    for(const auto& name:group->getVariableNames()){
      auto b=model->getVariableBounds(name);b.velocity_bounded_=b.acceleration_bounded_=b.jerk_bounded_=true;
      b.max_velocity_=limits.max_velocity;b.min_velocity_=-b.max_velocity_;
      b.max_acceleration_=limits.max_acceleration;b.min_acceleration_=-b.max_acceleration_;
      b.max_jerk_=limits.max_jerk;b.min_jerk_=-b.max_jerk_;
      model->getJointModel(name)->setVariableBounds(name,b);
    }
    auto kdl=loader.createSharedInstance("kdl_kinematics_plugin/KDLKinematicsPlugin");
    require(kdl->initialize(node,*model,"arm","base_link",{"tcp"},.005),"native KDL init failed");
    model->setKinematicsAllocators({{"arm",[kdl](const moveit::core::JointModelGroup*){return kdl;}}});
    auto state=std::make_shared<moveit::core::RobotState>(model);state->setToDefaultValues();
    servo::Params params;params.move_group_name="arm";params.publish_period=.008;params.command_in_type="speed_units";
    params.scale.linear=1.5;params.scale.rotational=.4;params.lower_singularity_threshold=17.;
    params.hard_stop_singularity_threshold=30.;params.leaving_singularity_threshold_multiplier=2.;
    params.pose_tracking.linear_tolerance=.001;params.pose_tracking.angular_tolerance=.002;
    moveit_servo::JointNameToMoveGroupIndexMap ids;for(size_t i=0;i<6;++i)ids.emplace(group->getVariableNames()[i],i);
    const auto rows=item["pre_fault"];const auto row=rows[rows.size()-1];
    const auto positions=row["command_q_rad"].as<std::vector<double>>();Joints q{};std::copy(positions.begin(),positions.end(),q.begin());
    const double condition=singularity_condition(*state,group,q);
    const Eigen::Isometry3d current=state->getGlobalLinkTransform("base_link").inverse()*state->getGlobalLinkTransform("tcp");
    auto p=row["target_base_link"]["position_m"].as<std::vector<double>>();
    auto quat=row["target_base_link"]["quaternion_xyzw"].as<std::vector<double>>();
    moveit_servo::PoseCommand command;command.frame_id="base_link";command.pose=Eigen::Isometry3d::Identity();
    const double fraction=.008/(.24/std::cbrt(limits.max_jerk/(160.*Guard::radians_per_degree)));
    command.pose.translation()=current.translation()+fraction*(Eigen::Vector3d(p[0],p[1],p[2])-current.translation());
    command.pose.linear()=Eigen::Quaterniond(current.linear()).slerp(fraction,Eigen::Quaterniond(quat[3],quat[0],quat[1],quat[2])).toRotationMatrix();
    for(bool bounded:{false,true}){
      std::vector<double> durations;int failed=0,halts=0;double peak_delta=0.;
      for(int k=0;k<200;++k){
        state->setJointGroupPositions(group,q.data());state->update();
        const auto begin=Clock::now();
        moveit_servo::JointDeltaResult result;
        if(bounded){
          Eigen::VectorXd delta(6);delta.head(3)=command.pose.translation()-current.translation();
          const Eigen::AngleAxisd r(command.pose.linear()*current.linear().transpose());delta.tail(3)=r.angle()*r.axis();
          delta*=std::min({1.,.0005/std::max(delta.head(3).norm(),1e-12),.002/std::max(delta.tail(3).norm(),1e-12)});
          result=moveit_servo::jointDeltaFromIK(delta,state,params,ids);
        }else result=moveit_servo::jointDeltaFromPose(command,state,params,"base_link","tcp",ids);
        durations.push_back(std::chrono::duration<double,std::micro>(Clock::now()-begin).count());
        const auto& [code,dq]=result;
        if(code==moveit_servo::StatusCode::INVALID||dq.size()!=6){++failed;continue;}
        peak_delta=std::max(peak_delta,dq.cwiseAbs().maxCoeff());
        Eigen::VectorXd velocity=dq/.008;
        velocity*=moveit_servo::jointLimitVelocityScalingFactor(velocity,group->getActiveJointModelsBounds(),0.);
        const Eigen::VectorXd proposed=Eigen::Map<const Eigen::Vector<double,6>>(q.data())+velocity*.008;
        if(!moveit_servo::jointVariablesToHalt(proposed,velocity,group->getActiveJointModelsBounds(),std::vector<double>(6,.034906585)).empty())++halts;
      }
      std::sort(durations.begin(),durations.end());
      std::cout<<"session="<<session<<" condition="<<condition<<" bounded="<<bounded<<" mean_us="
        <<std::accumulate(durations.begin(),durations.end(),0.)/durations.size()<<" p99_us="<<durations[197]
        <<" max_us="<<durations.back()<<" ik_fail="<<failed<<" native_joint_halt="<<halts<<" peak_delta="<<peak_delta<<'\n';
    }
    planning_scene::PlanningScene scene(model);
    moveit_msgs::msg::CollisionObject floor;floor.id="cabinet_floor_proxy";floor.header.frame_id="world";
    shape_msgs::msg::SolidPrimitive box;box.type=box.BOX;box.dimensions={3.64999991656,2.16000002622,.02};
    geometry_msgs::msg::Pose floor_pose;floor_pose.position.x=1.11197480559;floor_pose.position.y=.222725778818;
    floor_pose.position.z=.545000007153;floor_pose.orientation.w=1.;
    floor.primitives.push_back(box);floor.primitive_poses.push_back(floor_pose);
    require(scene.processCollisionObjectMsg(floor),"floor fixture failed");
    Joints vm,am,jm,zero{},velocity{};vm.fill(limits.max_velocity);am.fill(limits.max_acceleration);jm.fill(limits.max_jerk);
    // Sweep representative velocities because no 125 Hz q/v/a was recorded.
    for(double rate:{.1,.3,.5}){
      velocity.fill(rate);JointStopProfile stop;
      require(stop.start(positions,std::vector<double>(6,rate),std::vector<double>(6,0.),vm,am,jm,1.5),"probe stop failed");
      const auto samples=stop.validation_times();std::vector<double> durations;int collisions=0;
      for(int trial=0;trial<50;++trial){
        const auto begin=Clock::now();
        singularity_stop_allowed(condition,30.,stop,true,[&](const Joints& pos){return singularity_condition(*state,group,pos);});
        auto probe=scene.getCurrentState();Eigen::MatrixXd jacobian(6,6);
        for(double t:samples){
          Joints pos,v,a;stop.sample_at(t,pos,v,a);
          set_sampled_robot_state(probe,group,pos,v,a,vm,am);
          probe.getJacobian(group,model->getLinkModel("tcp"),Eigen::Vector3d::Zero(),jacobian);
          const double speed=(jacobian.topRows(3)*Eigen::Map<const Eigen::Vector<double,6>>(v.data())).norm();
          require(std::isfinite(speed),"bad speed");
          if(scene.isStateColliding(probe,"arm"))++collisions;
        }
        durations.push_back(std::chrono::duration<double,std::micro>(Clock::now()-begin).count());
      }
      std::sort(durations.begin(),durations.end());
      std::cout<<"scene_session="<<session<<" all_joint_velocity="<<rate<<" stop_samples="<<samples.size()
        <<" mean_us="<<std::accumulate(durations.begin(),durations.end(),0.)/durations.size()
        <<" max_us="<<durations.back()<<" collisions="<<collisions<<'\n';
    }
    ParallelValidation parallel;
    // Different axis speeds add their distinct jerk-switch/extremum samples.
    // Compare the exact production checker on the same complete sample set.
    std::vector<ServoIntervalPoint> samples;
    JointStopProfile mixed;std::vector<double> mixed_v{.30,-.15,.24,-.10,.08,.20};
    require(mixed.start(positions,mixed_v,std::vector<double>(6,0.),vm,am,jm,1.5),"mixed stop failed");
    for(double t:mixed.validation_times()){
      ServoIntervalPoint p{};mixed.sample_at(t,p.position,p.velocity,p.acceleration);samples.push_back(p);
    }
    for(bool threaded:{false,true}){
      std::vector<double> durations;size_t checks=0;
      for(int trial=0;trial<100;++trial){
        const auto begin=Clock::now();
        validate_servo_scene_samples(scene,group,model->getLinkModel("tcp"),vm,am,1.5,samples,
          threaded?&parallel:nullptr,[]{},checks);
        require(checks==samples.size(),"parallel validation skipped samples");
        durations.push_back(std::chrono::duration<double,std::micro>(Clock::now()-begin).count());
      }
      std::sort(durations.begin(),durations.end());
      std::cout<<"mixed_session="<<session<<" parallel="<<threaded<<" stop_samples="<<samples.size()
        <<" mean_us="<<std::accumulate(durations.begin(),durations.end(),0.)/durations.size()
        <<" p99_us="<<durations[98]<<" max_us="<<durations.back()<<'\n';
    }
    auto rejects=[&](const std::vector<ServoIntervalPoint>& poses,double speed){
      for(auto* worker:{static_cast<ParallelValidation*>(nullptr),&parallel}){
        size_t checks=0;bool rejected=false;
        try{validate_servo_scene_samples(scene,group,model->getLinkModel("tcp"),vm,am,speed,poses,worker,[]{},checks);}
        catch(const std::exception&){rejected=true;}
        require(rejected,"unsafe sample accepted");
      }
    };
    auto bad=samples;bad.back().velocity[0]=vm[0]*1.1;rejects(bad,1.5);
    bad=samples;bad.front().acceleration[1]=am[1]*1.1;rejects(bad,1.5);
    bad=samples;bad.back().position[2]=model->getVariableBounds("joint_3").max_position_+.001;rejects(bad,1.5);
    rejects(samples,.000001);
    // Exercise failure in either half, then confirm the worker can be reused.
    bool threw=false;size_t checks=0;
    try{validate_servo_scene_samples(scene,group,model->getLinkModel("tcp"),vm,am,1.5,samples,&parallel,
      []{throw std::runtime_error("injected deadline");},checks);}catch(const std::exception&){threw=true;}
    require(threw,"deadline failure lost");
    for(bool background:{false,true}){
      threw=false;
      auto fail=[] {throw std::runtime_error("injected worker failure");};auto ok=[]{};
      try{parallel.run(background?std::function<void()>(fail):ok,background?std::function<void()>(ok):fail);}
      catch(const std::exception&){threw=true;}
      require(threw,"worker error lost");parallel.run(ok,ok);
    }
    validate_servo_scene_samples(scene,group,model->getLinkModel("tcp"),vm,am,1.5,samples,&parallel,[]{},checks);
    require(checks==samples.size(),"worker did not recover after rejected candidate");
    // A collision introduced at the TCP must still be rejected in both modes.
    state->setJointGroupPositions(group,q.data());state->update();
    moveit_msgs::msg::CollisionObject obstacle;obstacle.id="validation_test_obstacle";obstacle.header.frame_id="world";
    shape_msgs::msg::SolidPrimitive sphere;sphere.type=sphere.SPHERE;sphere.dimensions={.15};
    geometry_msgs::msg::Pose obstacle_pose;const auto tcp_world=state->getGlobalLinkTransform("tcp");
    obstacle_pose.position.x=tcp_world.translation().x();obstacle_pose.position.y=tcp_world.translation().y();
    obstacle_pose.position.z=tcp_world.translation().z();obstacle_pose.orientation.w=1.;
    obstacle.primitives.push_back(sphere);obstacle.primitive_poses.push_back(obstacle_pose);
    require(scene.processCollisionObjectMsg(obstacle),"collision obstacle not inserted");rejects(samples,1.5);
    std::cout<<"PASS: native serial/parallel complete stop checks, collision, bounds, velocity, acceleration, TCP speed, exceptions and worker reuse for "<<session<<'\n';
  }
  node.reset();rclcpp::shutdown();
}catch(const std::exception& e){std::cerr<<"FAIL: "<<e.what()<<'\n';return 1;}}
