// Native KDL/model/Jacobian/stop regression. No controller, driver or SDK.
#include "v3_moveit/singularity_guard.hpp"
#include <moveit/kinematics_base/kinematics_base.hpp>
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
void require(bool ok,const char* s){if(!ok)throw std::runtime_error(s);}
std::string read(const std::string& p){std::ifstream f(p);require(bool(f),"missing fixture");return {std::istreambuf_iterator<char>(f),{}};}
std::vector<double> vec(const Joints& x){return {x.begin(),x.end()};}
int main(int argc,char** argv){try{
  require(argc==2,"usage: archived session directory");const std::string dir=argv[1];
  // Keep the loader alive longer than RobotModel's stored solver allocator.
  pluginlib::ClassLoader<kinematics::KinematicsBase> loader("moveit_core","kinematics::KinematicsBase");
  auto urdf=urdf::parseURDF(read(dir+"/session.urdf"));auto srdf=std::make_shared<srdf::Model>();
  require(urdf&&srdf->initString(*urdf,read(dir+"/session.srdf")),"invalid archived model");
  auto model=std::make_shared<moveit::core::RobotModel>(urdf,srdf);auto* group=model->getJointModelGroup("arm");
  rclcpp::init(0,nullptr);
  auto options=rclcpp::NodeOptions().start_parameter_services(false).start_parameter_event_publisher(false).enable_rosout(false);
  auto node=std::make_shared<rclcpp::Node>("singularity_math_test",options);
  auto kdl=loader.createSharedInstance("kdl_kinematics_plugin/KDLKinematicsPlugin");
  require(kdl->initialize(node,*model,"arm","base_link",{"tcp"},.005),"native KDL init failed");
  model->setKinematicsAllocators({{"arm",[kdl](const moveit::core::JointModelGroup*){return kdl;}}});
  auto state=std::make_shared<moveit::core::RobotState>(model);state->setToDefaultValues();Joints q{};
  servo::Params params;params.move_group_name="arm";params.publish_period=.008;
  params.scale.linear=.1;params.scale.rotational=.4;params.lower_singularity_threshold=17.;
  params.hard_stop_singularity_threshold=30.;params.leaving_singularity_threshold_multiplier=2.;
  moveit_servo::JointNameToMoveGroupIndexMap ids;
  for(size_t i=0;i<6;++i)ids.emplace(group->getVariableNames()[i],i);
  auto recorded=YAML::LoadFile(dir+"/telemetry.json")["position"].as<std::vector<double>>();
  require(recorded.size()==6,"invalid archived joints");std::copy(recorded.begin(),recorded.end(),q.begin());
  auto condition=[&](const Joints& p){return singularity_condition(*state,group,p);};
  const double initial=condition(q);require(initial>30.&&initial<31.,"fixture no longer reproduces singular halt");
  Guard limits;limits.set_follow_speed(1500);Joints vm,am,jm,zero{};
  vm.fill(limits.max_velocity);am.fill(limits.max_acceleration);jm.fill(limits.max_jerk);
  int leaving=0,blocked=0,admitted=0;
  // Exact installed MoveIt IK entry point and KDL plugin, followed by the
  // production direction/stop policy. This is not a ROS timing/scene test.
  for(int axis=0;axis<6;++axis)for(int sign:{-1,1}){
    condition(q);
    Eigen::VectorXd delta=Eigen::VectorXd::Zero(6);delta[axis]=sign*(axis<3?.0005:.001);
    const auto [code,dq]=moveit_servo::jointDeltaFromIK(delta,state,params,ids);
    require(code==moveit_servo::StatusCode::NO_WARNING&&dq.size()==6&&dq.allFinite(),"native KDL directional IK failed");
    Joints proposed=q;for(size_t i=0;i<6;++i)proposed[i]+=dq[i];
    const auto d=singularity_direction(initial,condition(proposed),17.,30.,dq.cwiseAbs().maxCoeff());
    if(d.recovering){++leaving;require(d.scale>0.,"leaving direction blocked");
      Joints v{};for(size_t i=0;i<6;++i)v[i]=dq[i]*d.scale/.008;
      for(double x:v)require(std::abs(x)<=2.*Guard::radians_per_degree+1e-9,"recovery speed cap failed");
      ruckig::Ruckig<6> solver(.008);ruckig::InputParameter<6> in;ruckig::OutputParameter<6> out;
      in.control_interface=ruckig::ControlInterface::Velocity;in.synchronization=ruckig::Synchronization::Time;
      in.current_position=q;in.current_velocity=zero;in.current_acceleration=zero;
      in.target_velocity=v;in.target_acceleration=zero;in.max_velocity=vm;in.max_acceleration=am;in.max_jerk=jm;
      require(solver.update(in,out)>=0,"native recovery ramp failed");
      JointStopProfile stop;require(stop.start(vec(out.new_position),vec(out.new_velocity),vec(out.new_acceleration),vm,am,jm,1.5),"recovery stop missing");
      if(singularity_stop_allowed(initial,30.,stop,true,condition))++admitted;
    }else{++blocked;require(d.scale==0.,"worsening hard-zone direction admitted");}
  }
  require(leaving==6&&blocked==6,"unexpected directional fixture split");
  require(admitted>0,"no bounded improving recovery direction was admitted");
  // A candidate may start below the threshold and still cross it while stopping.
  Joints gradient{};for(size_t i=0;i<6;++i){auto a=q,b=q;a[i]+=.00001;b[i]-=.00001;gradient[i]=(condition(a)-condition(b))/.00002;}
  const double norm=std::sqrt(std::inner_product(gradient.begin(),gradient.end(),gradient.begin(),0.));
  Joints inside=q;for(size_t i=0;i<6;++i)inside[i]-=.03*gradient[i]/norm;
  const double inside_condition=condition(inside);require(inside_condition<29.,"approach fixture is not below reserved boundary");
  Joints velocity{};for(size_t i=0;i<6;++i)velocity[i]=.4*gradient[i]/norm;
  JointStopProfile unsafe;require(unsafe.start(vec(inside),vec(velocity),vec(zero),vm,am,jm,1.5),"test stop failed");
  require(!singularity_stop_allowed(inside_condition,30.,unsafe,true,condition),"stop crossing singular boundary admitted");
  const auto start=std::chrono::steady_clock::now();for(int i=0;i<1000;++i)singularity_stop_allowed(inside_condition,30.,unsafe,true,condition);
  std::cout<<"initial_condition="<<initial<<" leaving="<<leaving<<" blocked="<<blocked<<" admitted_ramps="<<admitted<<" approach_condition="<<inside_condition
           <<" average_check_us="<<std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count()/1000.<<'\n';
  std::cout<<"PASS: recorded singular state, 12 native KDL directions, Ruckig recovery ramps, 2 deg/s cap, predictive stop boundary; no controller or robot\n";
  rclcpp::shutdown();
}catch(const std::exception& e){std::cerr<<"FAIL: "<<e.what()<<'\n';return 1;}}
