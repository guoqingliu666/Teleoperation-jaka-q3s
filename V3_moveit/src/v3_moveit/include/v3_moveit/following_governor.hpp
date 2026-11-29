#pragma once
#include "v3_moveit/joint_stop_profile.hpp"

namespace v3_moveit {
// 跟随误差调节器：在最终 5° 写入保护之前，提前给排队动作和停车留余量。
// soft/budget 是预测停车范围的阈值，并非“当前实测误差已达到这个值”。
// 预测时假设机械臂来不及追上指令，所以仿真几乎零延迟也可能减速。
// q/v/a 分别是关节角、角速度、角加速度；禁止用实测 q 覆盖已排队指令。
class FollowingGovernor {
 public:
  static constexpr double soft = 1.5 * Guard::radians_per_degree;
  static constexpr double budget = 4.0 * Guard::radians_per_degree;
  // 从现在到完全停止，找出每个关节离实测角度最远的位置。
  static double envelope(const JointStopProfile& stop, const Joints& measured) {
    double result=0.;
    for(size_t i=0;i<6;++i)
      result=std::max({result,std::abs(stop.lower_position()[i]-measured[i]),
                              std::abs(stop.upper_position()[i]-measured[i])});
    return result;
  }
  // 1.5°以下不减速；接近 4°时平滑降到零。最终的 5°硬保护仍独立保留。
  static double scale(double risk) {
    if(!std::isfinite(risk))return 0.;
    const double x=std::clamp((budget-risk)/(budget-soft),0.,1.);
    return x*x*(3.-2.*x);
  }
  static double growing_error(const Joints& command,const Joints& velocity,
                              const Joints& measured,const Joints& measured_velocity) {
    double risk=0.;
    for(size_t i=0;i<6;++i){
      const double e=command[i]-measured[i];
      const double growth=(e>=0.?1.:-1.)*(velocity[i]-measured_velocity[i]);
      // 额外考虑误差正在变大的趋势：32 ms 已排队指令，加下一个 8 ms 周期。
      risk=std::max(risk,std::abs(e)+.040*std::max(0.,growth));
    }
    return risk;
  }
  void observe(const Joints& q,const Joints& v){
    auto& turn=turns_[cursor_];turn.active.fill(false);
    for(size_t i=0;i<6;++i){
      const int direction=v[i]>1e-6?1:v[i]<-1e-6?-1:0;
      // 指令已经反向时，真实机械臂可能仍在走上一段。保留旧转向点，
      // 避免误认为“指令回来了，所以真实跟随误差也已经消失”。
      if(direction&&direction_[i]&&direction!=direction_[i]){
        turn.q[i]=previous_[i];turn.active[i]=true;
      }
      if(direction)direction_[i]=direction;
      previous_[i]=q[i];
    }
    cursor_=(cursor_+1)%turns_.size();
  }
  double risk(const JointStopProfile& stop,const Joints& measured)const{
    double result=envelope(stop,measured);
    for(const auto& turn:turns_)for(size_t i=0;i<6;++i)if(turn.active[i])
      result=std::max({result,std::abs(stop.lower_position()[i]-turn.q[i]),std::abs(stop.upper_position()[i]-turn.q[i])});
    return result;
  }
 private:
  // 75 × 8 ms = 600 ms 的固定历史，覆盖已测试的 500 ms 模拟滞后和 32 ms 队列。
  // 它不是柜端延迟的实测值。多个来回动作的转向点都保留到各自过期，
  // 不能因看到一次实测速度反向就清除后面仍可能发生的转向。
  struct Turn {Joints q{};std::array<bool,6> active{};};
  std::array<Turn,75> turns_{};size_t cursor_{};
  Joints previous_{};std::array<int,6> direction_{};
};
}
