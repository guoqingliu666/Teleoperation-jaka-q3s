#include "v3_moveit/following_governor.hpp"
#include "v3_moveit/servo_interval.hpp"
#include <deque>
#include <iostream>
using namespace v3_moveit;
using P=ServoIntervalPoint;
std::vector<double> vec(const Joints& x){return {x.begin(),x.end()};}
void require(bool ok,const char* what){if(!ok)throw std::runtime_error(what);}

// Deterministic 8 ms producer, 32 ms queue, downstream Guard and lagged plant.
// Exercise the production governor and native stop primitive at all speed tiers.
double trial(int speed,double lag,bool freeze,bool enabled,bool pure_delay=false,bool oscillating=false){
  Guard guard;guard.set_follow_speed(speed);Joints zero{},vmax,amax,jmax;
  guard.lower.fill(-20.);guard.upper.fill(20.);
  guard.reset(zero);vmax.fill(guard.max_velocity);amax.fill(guard.max_acceleration);jmax.fill(guard.max_jerk);
  P tail{};std::deque<P> queue(4,tail);Joints measured{},measured_v{};
  std::deque<Joints> delayed(static_cast<size_t>(std::ceil(lag/.008)),zero);
  ruckig::Ruckig<6> solver(.008);ruckig::InputParameter<6> in;ruckig::OutputParameter<6> out;
  in.control_interface=ruckig::ControlInterface::Velocity;in.synchronization=ruckig::Synchronization::Time;
  in.max_velocity=vmax;in.max_acceleration=amax;in.max_jerk=jmax;
  JointStopProfile stop;bool stopping=false;double peak=0.;
  FollowingGovernor governor;
  auto brake=[&](const P& p){JointStopProfile s;require(s.start(vec(p.position),vec(p.velocity),vec(p.acceleration),vmax,amax,jmax,1.5),"cannot stop test state");return s;};
  for(int k=0;k<1500;++k){
    const P command=queue.front();queue.pop_front();
    if(!freeze){
      auto requested=command.position;
      if(pure_delay){delayed.push_back(requested);requested=delayed.front();delayed.pop_front();}
      const double alpha=pure_delay||lag==0.?1.:-std::expm1(-.008/lag);
      for(size_t i=0;i<6;++i){measured_v[i]=alpha*(requested[i]-measured[i])/.008;measured[i]+=measured_v[i]*.008;}
    }
    const double error=std::abs(command.position[0]-measured[0]);peak=std::max(peak,error);
    if(!enabled&&error>guard.tracking_error)return peak;
    guard.check(command.position,measured,.008);
    governor.observe(tail.position,tail.velocity);
    P next;
    if(!stopping){
      const auto held_stop=brake(tail);
      const double risk=std::max(governor.risk(held_stop,measured),
        FollowingGovernor::growing_error(command.position,command.velocity,measured,measured_v));
      const double scale=enabled?FollowingGovernor::scale(risk):1.;
      in.current_position=tail.position;in.current_velocity=tail.velocity;in.current_acceleration=tail.acceleration;
      in.target_velocity.fill(0.);in.target_acceleration.fill(0.);
      // Reverse while moving, then release. No measurement-based command reset.
      const double request=oscillating?(k>=1000?0.:((k/60)%2?-.8:.8)):(k<500?.8:k<1000?-.8:0.);
      in.target_velocity[0]=request*guard.max_velocity*scale;
      const auto result=solver.update(in,out);
      require(result==ruckig::Result::Working||result==ruckig::Result::Finished,"Ruckig test target failed");
      next.position=out.new_position;next.velocity=out.new_velocity;next.acceleration=out.new_acceleration;
      const auto next_stop=brake(next);
      if(enabled&&governor.risk(next_stop,measured)>FollowingGovernor::budget){
        require(stop.start(vec(tail.position),vec(tail.velocity),vec(tail.acceleration),vmax,amax,jmax,1.5),"fallback stop failed");stopping=true;
      }
    }
    if(stopping){
      require(stop.step(.008),"stop step failed");next.position=stop.position();next.velocity=stop.velocity();next.acceleration=stop.acceleration();
      if(stop.finished()){stopping=false;solver.reset();out=ruckig::OutputParameter<6>();}
    }
    tail=next;queue.push_back(next);
  }
  require(std::abs(tail.velocity[0])<1e-8&&std::abs(tail.acceleration[0])<1e-8,"release did not reach rest");
  return peak;
}
int main(){try{
  for(int speed:{100,1500,3000})for(double lag:{0.,.04,.12,.25,.5}){
    const double peak=trial(speed,lag,false,true);
    require(peak<5.*Guard::radians_per_degree,"feedback governor exceeded hard tracking limit");
    std::cout<<"speed="<<speed<<" lag="<<lag<<" peak_error_deg="<<peak/Guard::radians_per_degree<<'\n';
  }
  for(int speed:{100,1500,3000}){
    const double peak=trial(speed,0.,true,true);
    require(peak<=FollowingGovernor::budget+1e-9,"frozen plant consumed reserved 1 degree margin");
    std::cout<<"frozen speed="<<speed<<" peak_error_deg="<<peak/Guard::radians_per_degree<<'\n';
  }
  for(int speed:{100,1500,3000})for(double lag:{.04,.12,.25,.5}){
    const double peak=trial(speed,lag,false,true,true);
    require(peak<5.*Guard::radians_per_degree,"pure-delay plant exceeded tracking limit");
    std::cout<<"pure_delay speed="<<speed<<" lag="<<lag<<" peak_error_deg="<<peak/Guard::radians_per_degree<<'\n';
  }
  const double baseline=trial(1500,.25,false,false);
  require(baseline>5.*Guard::radians_per_degree,"baseline did not reproduce following fault");
  std::cout<<"baseline speed=1500 lag=0.25 first_error_over_limit_deg="<<baseline/Guard::radians_per_degree<<'\n';
  for(int speed:{100,1500,3000})for(double lag:{.25,.5}){
    const double peak=trial(speed,lag,false,true,true,true);
    require(peak<5.*Guard::radians_per_degree,"rapid reversal exceeded tracking limit");
    std::cout<<"rapid_reversal speed="<<speed<<" lag="<<lag<<" peak_error_deg="<<peak/Guard::radians_per_degree<<'\n';
  }
  Guard g;Joints command{},actual{};g.reset(command);actual[3]=6.*Guard::radians_per_degree;
  bool rejected=false;try{g.check(command,actual,.008);}catch(const std::exception&){rejected=true;}
  require(rejected,"idle external displacement was absorbed");
  std::cout<<"PASS: 36 feedback/stop scenarios, baseline fault and idle-displacement rejection; no robot connection\n";
}catch(const std::exception& e){std::cerr<<"FAIL: "<<e.what()<<'\n';return 1;}}
