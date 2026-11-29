#pragma once
#include "v3_moveit/joint_stop_profile.hpp"
#include "v3_moveit/servo_interval.hpp"

namespace v3_moveit {
// 关节行程调节器：提前留出原 Servo 的软余量，避免等到硬边界才停车。
// 机械臂已经在软余量内时，允许向行程中间退出，禁止继续向外靠近硬限位。
// 仿真与实机使用同一规则；本类不会放宽 URDF 的真实关节范围。
class JointLimitGovernor {
 public:
  void configure(const Joints& lower,const Joints& upper,const std::vector<double>& margins){
    if(margins.size()!=1&&margins.size()!=6)throw std::runtime_error("invalid Servo joint margin count");
    lower_=lower;upper_=upper;
    for(size_t i=0;i<6;++i){
      const double m=margins[margins.size()==1?0:i];
      if(!std::isfinite(lower[i])||!std::isfinite(upper[i])||!std::isfinite(m)||m<0.||lower[i]+2*m>=upper[i])
        throw std::runtime_error("invalid Servo joint position margin");
      soft_lower_[i]=lower[i]+m;soft_upper_[i]=upper[i]-m;
    }
  }
  double scale(const Joints& q,const Joints& requested_velocity,const JointStopProfile& stop)const{
    double result=1.;
    for(size_t i=0;i<6;++i){
      const double v=requested_velocity[i];
      if(std::abs(v)<1e-12)continue;
      const double room=v>0.?soft_upper_[i]-q[i]:q[i]-soft_lower_[i];
      const double travel=v>0.?stop.upper_position()[i]-q[i]:q[i]-stop.lower_position()[i];
      // 剩余行程不足两倍停车距离时逐渐减速；也计入下一次 8 ms 请求。
      result=std::min(result,std::clamp(room/(2.*std::max(travel,0.)+2.*std::abs(v)*.008+1e-12),0.,1.));
    }
    return result;
  }
  bool allows(const JointStopProfile& stop,const Joints& from)const{
    for(size_t i=0;i<6;++i)
      if(!inside(i,stop.lower_position()[i],from)||!inside(i,stop.upper_position()[i],from))return false;
    return true;
  }
  bool allows(const std::vector<ServoIntervalPoint>& interval,const Joints& from)const{
    if(interval.size()<2)return false;
    for(size_t k=0;k<interval.size();++k)for(size_t i=0;i<6;++i){
      const auto& p=interval[k];
      if(!inside(i,p.position[i],from))return false;
      if(k+1==interval.size())continue;
      const auto& end=interval[k+1];const double dt=(end.time_ns-p.time_ns)*1e-9;
      if(dt<=0.)return false;
      const double jerk=(end.acceleration[i]-p.acceleration[i])/dt;
      // 每小段内加加速度恒定。关节可能在两端点之间先冲出去再回来，
      // 所以还要解速度为零的时刻，检查这些内部位置极值。
      auto extremum=[&](double t){return !(t>0.&&t<dt)||inside(i,
        p.position[i]+p.velocity[i]*t+.5*p.acceleration[i]*t*t+jerk*t*t*t/6.,from);};
      if(std::abs(jerk)<1e-12){
        if(std::abs(p.acceleration[i])>1e-12&&!extremum(-p.velocity[i]/p.acceleration[i]))return false;
      }else{
        const double d=p.acceleration[i]*p.acceleration[i]-2.*jerk*p.velocity[i];
        if(d>=0.&&(!extremum((-p.acceleration[i]+std::sqrt(d))/jerk)||
                   !extremum((-p.acceleration[i]-std::sqrt(d))/jerk)))return false;
      }
    }
    return true;
  }
 private:
  bool inside(size_t i,double q,const Joints& from)const{
    // 浮点容差只用于软余量。URDF 硬边界仍逐值严格检查。
    return std::isfinite(q)&&q>=lower_[i]&&q<=upper_[i]&&
      q>=std::min(from[i],soft_lower_[i])-1e-10&&q<=std::max(from[i],soft_upper_[i])+1e-10;
  }
  Joints lower_{},upper_{},soft_lower_{},soft_upper_{};
};
}
