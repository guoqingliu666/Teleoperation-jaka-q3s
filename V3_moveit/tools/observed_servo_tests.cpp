// Differential test against the installed MoveIt Servo/FCL/KDL implementation.
// No controller, command publisher or SDK. Not an asynchronous whole-loop replay.
#include <v3_servo/utils/command.hpp>
#include <v3_servo/observations.hpp>
#include <moveit_servo/utils/command.hpp>
#include <moveit_servo/utils/common.hpp>
#include <v3_servo/utils/common.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <pluginlib/class_loader.hpp>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <iostream>

void require(bool condition,const char* why){if(!condition)throw std::runtime_error(why);}
std::string read(const std::string& file){std::ifstream stream(file);require(bool(stream),"fixture missing");return {std::istreambuf_iterator<char>(stream),{}};}
double scale(const collision_detection::CollisionResult& self,const collision_detection::CollisionResult& world){
  if(self.collision||world.collision)return 0.;
  return std::min({1.,std::exp(std::min(0.,-std::log(.001)/.02*(self.distance-.02))),
                    std::exp(std::min(0.,-std::log(.001)/.03*(world.distance-.03)))});
}
int main(int argc,char** argv){try{
  require(argc==2,"usage: package source directory");const std::string root=argv[1];
  rclcpp::init(0,nullptr);
  size_t cases=0,contacts=0;double maximum_delta=0.;
  {
    pluginlib::ClassLoader<kinematics::KinematicsBase> loader("moveit_core","kinematics::KinematicsBase");
    auto node=std::make_shared<rclcpp::Node>("observed_servo_test",rclcpp::NodeOptions().start_parameter_services(false).start_parameter_event_publisher(false).enable_rosout(false));
    auto urdf=urdf::parseURDF(read(root+"/description/s5.urdf"));auto srdf=std::make_shared<srdf::Model>();
    require(urdf&&srdf->initString(*urdf,read(root+"/description/s5.srdf")),"model parse");
    auto model=std::make_shared<moveit::core::RobotModel>(urdf,srdf);auto* group=model->getJointModelGroup("arm");
    auto kdl=loader.createSharedInstance("kdl_kinematics_plugin/KDLKinematicsPlugin");
    require(kdl->initialize(node,*model,"arm","base_link",{"tcp"},.005),"KDL init");
    model->setKinematicsAllocators({{"arm",[kdl](const auto*){return kdl;}}});
    const auto home=YAML::LoadFile(root+"/config/model_metadata.json")["q_reference_rad"].as<std::vector<double>>();
    servo::Params params;params.move_group_name="arm";params.publish_period=.008;params.command_in_type="speed_units";
    params.scale.linear=.1;params.scale.rotational=.4;params.lower_singularity_threshold=17.;
    params.hard_stop_singularity_threshold=30.;params.leaving_singularity_threshold_multiplier=2.;
    params.pose_tracking.linear_tolerance=.00001;params.pose_tracking.angular_tolerance=.00001;
    moveit_servo::JointNameToMoveGroupIndexMap ids;for(size_t i=0;i<6;++i)ids.emplace(group->getVariableNames()[i],i);
    planning_scene::PlanningScene scene(model);
    for(int trial=0;trial<240;++trial){
      auto q=home;for(size_t j=0;j<6;++j)q[j]+=.04*std::sin(trial*.13+j);
      auto state=std::make_shared<moveit::core::RobotState>(model);state->setToDefaultValues();state->setJointGroupPositions(group,q);state->update();
      const auto current=state->getGlobalLinkTransform("base_link").inverse()*state->getGlobalLinkTransform("tcp");
      moveit_servo::PoseCommand original;original.frame_id="base_link";original.pose=current;
      original.pose.translation()[trial%3]+=(trial%2?1.:-1.)*.00015;
      v3_servo::PoseCommand observed;observed.frame_id=original.frame_id;observed.pose=original.pose;
      auto before_state=std::make_shared<moveit::core::RobotState>(*state),after_state=std::make_shared<moveit::core::RobotState>(*state);
      const auto before=moveit_servo::jointDeltaFromPose(original,before_state,params,"base_link","tcp",ids);
      v3_servo::command_observation={};
      const auto after=v3_servo::jointDeltaFromPose(observed,after_state,params,"base_link","tcp",ids);
      require(int(before.first)==int(after.first)&&before.second.size()==after.second.size(),"observed IK/status differs from installed Servo");
      if(before.second.size())maximum_delta=std::max(maximum_delta,(before.second-after.second).cwiseAbs().maxCoeff());
      require(maximum_delta<1e-12,"diagnostic changed joint delta");
      if(before.first!=moveit_servo::StatusCode::INVALID)
        require(v3_servo::command_observation.singularity_evaluated&&std::isfinite(v3_servo::command_observation.singularity_scale),"singularity factor missing");
      Eigen::VectorXd velocity(6);for(size_t j=0;j<6;++j)velocity[j]=std::sin(trial+j)*.4;
      require(moveit_servo::jointLimitVelocityScalingFactor(velocity,group->getActiveJointModelsBounds(),0.)==
              v3_servo::jointLimitVelocityScalingFactor(velocity,group->getActiveJointModelsBounds(),0.),"joint factor differs");
      moveit_msgs::msg::CollisionObject object;object.id="test_sphere";object.header.frame_id="world";object.pose.orientation.w=1.;
      shape_msgs::msg::SolidPrimitive sphere;sphere.type=sphere.SPHERE;sphere.dimensions={.02};object.primitives={sphere};
      geometry_msgs::msg::Pose pose;pose.orientation.w=1.;const auto tcp=state->getGlobalLinkTransform("tcp").translation();
      pose.position.x=tcp.x()+.01*(trial%10);pose.position.y=tcp.y();pose.position.z=tcp.z();object.primitive_poses={pose};
      require(scene.processCollisionObjectMsg(object),"FCL fixture");
      collision_detection::CollisionRequest ordinary,detailed;ordinary.distance=true;ordinary.group_name="arm";detailed=ordinary;
      detailed.detailed_distance=true;detailed.contacts=true;
      collision_detection::CollisionResult old_self,old_world,new_self,new_world;
      scene.getCollisionEnvUnpadded()->checkSelfCollision(ordinary,old_self,*state,scene.getAllowedCollisionMatrix());
      scene.getCollisionEnv()->checkRobotCollision(ordinary,old_world,*state,scene.getAllowedCollisionMatrix());
      scene.getCollisionEnvUnpadded()->checkSelfCollision(detailed,new_self,*state,scene.getAllowedCollisionMatrix());
      scene.getCollisionEnv()->checkRobotCollision(detailed,new_world,*state,scene.getAllowedCollisionMatrix());
      require(old_self.collision==new_self.collision&&old_world.collision==new_world.collision,"detailed query changed collision decision");
      require(std::abs(scale(old_self,old_world)-scale(new_self,new_world))<1e-12,"detailed query changed collision scale");
      contacts+=new_self.contacts.size()+new_world.contacts.size();++cases;
    }
  }
  require(contacts>0,"contact-pair fixture missing");rclcpp::shutdown();
  std::cout<<"{\"passed\":true,\"cases\":"<<cases<<",\"contact_pairs\":"<<contacts<<",\"max_joint_delta_difference\":"<<maximum_delta
    <<",\"scope\":\"installed vs observed KDL/Servo math and FCL collision queries; excludes asynchronous full-loop timing\"}\n";
}catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}}
