#include "v3_moveit/joint_limit_governor.hpp"
#include <moveit_servo/utils/common.hpp>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <fstream>
#include <iostream>
using namespace v3_moveit;
using P=ServoIntervalPoint;
void require(bool value,const char* message){if(!value)throw std::runtime_error(message);}
std::vector<double> vec(const Joints& q){return {q.begin(),q.end()};}
std::string read(const std::string& p){std::ifstream f(p);require(bool(f),"missing model");return {std::istreambuf_iterator<char>(f),{}};}
int main(int argc,char** argv){try{
  require(argc==3,"usage: urdf srdf");
  auto urdf=urdf::parseURDF(read(argv[1]));auto srdf=std::make_shared<srdf::Model>();
  require(urdf&&srdf->initString(*urdf,read(argv[2])),"invalid model");
  auto model=std::make_shared<moveit::core::RobotModel>(urdf,srdf);auto group=model->getJointModelGroup("arm");
  Joints lower,upper,mid,zero{},vm,am,jm;
  const double margin=.034906585;
  for(size_t i=0;i<6;++i){const auto& b=model->getVariableBounds(group->getVariableNames()[i]);
    lower[i]=b.min_position_;upper[i]=b.max_position_;mid[i]=(lower[i]+upper[i])/2.;}
  JointLimitGovernor governor;governor.configure(lower,upper,{margin});
  int scenarios=0;
  for(int speed:{100,1500,3000})for(size_t axis=0;axis<6;++axis)for(int sign:{-1,1}){
    Guard guard;guard.set_follow_speed(speed);guard.lower=lower;guard.upper=upper;
    vm.fill(guard.max_velocity);am.fill(guard.max_acceleration);jm.fill(guard.max_jerk);
    auto brake=[&](const P& p){JointStopProfile s;require(s.start(vec(p.position),vec(p.velocity),vec(p.acceleration),vm,am,jm,1.5),"stop failed");return s;};
    P tail{};tail.position=mid;
    const double edge=sign>0?upper[axis]-margin:lower[axis]+margin;
    tail.position[axis]=edge-sign*.15;
    const double start=tail.position[axis];guard.reset(tail.position);
    ruckig::Ruckig<6> solver(.008);ruckig::InputParameter<6> input;ruckig::OutputParameter<6> output;
    input.control_interface=ruckig::ControlInterface::Velocity;input.synchronization=ruckig::Synchronization::Time;
    input.max_velocity=vm;input.max_acceleration=am;input.max_jerk=jm;input.target_acceleration=zero;
    JointStopProfile stop;bool stopping=false;int limited=0;double turned=0.;
    for(int tick=0;tick<900;++tick){
      P candidate{};
      if(!stopping){
        const auto initial_stop=brake(tail);Joints request{};
        request[axis]=(tick<450?sign:tick<650?-sign:0)*vm[axis];
        const double scale=governor.scale(tail.position,request,initial_stop);
        if(scale<1.)++limited;
        input.current_position=tail.position;input.current_velocity=tail.velocity;input.current_acceleration=tail.acceleration;
        for(size_t i=0;i<6;++i)input.target_velocity[i]=request[i]*scale;
        require(solver.update(input,output)>=0,"ramp failed");
        const auto interval=sample_servo_interval(output.trajectory,output.time-.008,output.time);
        candidate=interval.back();const auto next_stop=brake(candidate);
        if(!governor.allows(interval,tail.position)||!governor.allows(next_stop,tail.position)){
          require(stop.start(vec(tail.position),vec(tail.velocity),vec(tail.acceleration),vm,am,jm,1.5),"fallback stop failed");stopping=true;++limited;
        }
      }
      if(stopping){
        require(stop.step(.008),"brake failed");candidate.position=stop.position();candidate.velocity=stop.velocity();candidate.acceleration=stop.acceleration();
        if(stop.finished()){stopping=false;solver.reset();output=ruckig::OutputParameter<6>();}
      }
      require(sign*(candidate.position[axis]-edge)<=1e-9,"crossed Servo reserved boundary");
      guard.check(candidate.position,candidate.position,.008);
      require(moveit_servo::jointVariablesToHalt(Eigen::Map<const Eigen::Vector<double,6>>(candidate.position.data()),
        Eigen::Map<const Eigen::Vector<double,6>>(candidate.velocity.data()),group->getActiveJointModelsBounds(),std::vector<double>(6,margin)).empty(),"native Servo joint halt still triggered");
      tail=candidate;if(tick==449)turned=tail.position[axis];
    }
    require(limited>0&&sign*(turned-start)>.01,"did not approach the bound");
    require(sign*(tail.position[axis]-turned)<-.02,"reverse direction remained stuck");
    require(std::abs(tail.velocity[axis])<1e-8&&std::abs(tail.acceleration[axis])<1e-8,"release not stationary");
    ++scenarios;
    // From rest already INSIDE the soft margin, native Servo and our governor
    // must allow inward motion, while outward motion remains blocked.
    P near{};near.position=mid;near.position[axis]=edge+sign*margin*.5;
    P inward=near;inward.position[axis]-=sign*.001;inward.velocity[axis]=-sign*.02;
    P outward=near;outward.position[axis]+=sign*.001;outward.velocity[axis]=sign*.02;
    require(governor.allows(brake(inward),near.position),"inward recovery blocked");
    require(!governor.allows(brake(outward),near.position),"outward recovery admitted");
    for(const auto* p:{&inward,&outward}){
      const auto halted=moveit_servo::jointVariablesToHalt(Eigen::Map<const Eigen::Vector<double,6>>(p->position.data()),
        Eigen::Map<const Eigen::Vector<double,6>>(p->velocity.data()),group->getActiveJointModelsBounds(),std::vector<double>(6,margin));
      require(halted.empty()==(p==&inward),"native margin direction disagrees");
    }
    // Stop prediction must catch a breach before current q reaches the margin.
    P fast{};fast.position=mid;fast.position[axis]=edge-sign*.001;fast.velocity[axis]=sign*.1;
    require(!governor.allows(brake(fast),fast.position),"unsafe future stop admitted");
  }
  // A reversal can have safe endpoints and an unsafe interior position maximum.
  P a{},b{};a.position=b.position=mid;a.time_ns=0;b.time_ns=8000000;
  a.position[0]=b.position[0]=upper[0]-margin-.00001;a.velocity[0]=.01;b.velocity[0]=-.01;
  a.acceleration[0]=b.acceleration[0]=-2.5;
  require(!governor.allows(std::vector<P>{a,b},a.position),"interior position extremum missed");
  std::cout<<"PASS: "<<scenarios<<" native Ruckig approaches/reversals, all six joint bounds, native MoveIt margin predicates, near-bound escape and interior extrema; no robot\n";
}catch(const std::exception& e){std::cerr<<"FAIL: "<<e.what()<<'\n';return 1;}}
