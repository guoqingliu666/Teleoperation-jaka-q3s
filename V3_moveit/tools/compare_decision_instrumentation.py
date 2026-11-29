#!/usr/bin/env python3
"""Compile actual before/after governor + Ruckig methods against identical data.

This is a deterministic partial-control replay, not a DDS/IK/scene replay or a
real-time latency guarantee. The method bodies are extracted, never reimplemented.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shlex
import subprocess

ROOT=Path(__file__).resolve().parents[1]


def method(source,signature):
    start=source.index(signature);opening=source.index('{',start);depth=1;end=opening+1
    while depth:
        if source[end]=='{':depth+=1
        if source[end]=='}':depth-=1
        end+=1
    return source[start:end]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--before',required=True);parser.add_argument('--output',required=True)
    args=parser.parse_args();before=Path(args.before);after=ROOT/'src/v3_moveit/cpp/fixed_servo_node.cpp'
    output=Path(args.output);output.mkdir(parents=True,exist_ok=True)
    signatures=['void update_following_risk(', 'std::vector<Point> smooth_candidate(']
    classes=[]
    for name,path in [('Before',before),('After',after)]:
        text=path.read_text();body='\n'.join(method(text,sig) for sig in signatures).replace('v3_servo::KinematicState','moveit_servo::KinematicState')
        classes.append('struct '+name+':Base {\n'+body+'\n};')
    code=r'''
#include "v3_moveit/decision_diagnostics.hpp"
#include "v3_moveit/joint_limit_governor.hpp"
#include "v3_moveit/following_governor.hpp"
#include <moveit_servo/utils/datatypes.hpp>
#include <chrono>
#include <iostream>
#include <deque>
using namespace v3_moveit;
struct Base {
  using Point=ServoIntervalPoint;
  Point tail_{};std::deque<Point> window_;
  Joints measured_q_{},command_q_{},measured_v_{},command_v_{};
  FollowingGovernor following_governor_;JointLimitGovernor joint_governor_;
  bool governor_enabled_=true,velocity_tracking_=true,joint_limited_=false;
  int64_t state_stamp_=0;static constexpr int64_t tick_ns=8000000;
  double feedback_scale_=1.,tracking_error_=0.,stop_error_=0.;
  DecisionFrame decision_;
  ruckig::Ruckig<6> ruckig_{.008};ruckig::InputParameter<6> input_;ruckig::OutputParameter<6> output_;
  static double max_difference(const Joints& a,const Joints& b){double v=0.;for(int i=0;i<6;++i)v=std::max(v,std::abs(a[i]-b[i]));return v;}
  void init(int speed,bool edge){
    Guard guard;guard.set_follow_speed(speed);
    Joints lower,upper;lower.fill(-6.);upper.fill(6.);joint_governor_.configure(lower,upper,{.034906585});
    input_.control_interface=ruckig::ControlInterface::Velocity;input_.synchronization=ruckig::Synchronization::Time;
    input_.max_velocity.fill(guard.max_velocity);input_.max_acceleration.fill(guard.max_acceleration);input_.max_jerk.fill(guard.max_jerk);
    if(edge)tail_.position[0]=5.96;
  }
  JointStopProfile stop(){JointStopProfile s;
    if(!s.start({tail_.position.begin(),tail_.position.end()},{tail_.velocity.begin(),tail_.velocity.end()},
       {tail_.acceleration.begin(),tail_.acceleration.end()},input_.max_velocity,input_.max_acceleration,input_.max_jerk,1.5))
       throw std::runtime_error(s.error());return s;}
};
'''+ '\n'.join(classes)+r'''
int main(){try{
  using Clock=std::chrono::steady_clock;double before_us=0.,after_us=0.;size_t count=0;
  for(int speed:{100,1500,3000})for(bool edge:{false,true}){
    Before before;After after;before.init(speed,edge);after.init(speed,edge);
    for(int tick=0;tick<1000;++tick){
      for(int i=0;i<6;++i){
        before.command_q_[i]=after.command_q_[i]=before.tail_.position[i];
        before.measured_q_[i]=after.measured_q_[i]=before.tail_.position[i]-(tick%5)*.001;
        before.command_v_[i]=after.command_v_[i]=before.tail_.velocity[i];
      }
      moveit_servo::KinematicState raw;raw.positions.resize(6);raw.velocities.resize(6);
      for(int i=0;i<6;++i){raw.velocities[i]=.08*std::sin(tick*.017+i);raw.positions[i]=before.tail_.position[i]+.008*raw.velocities[i];}
      auto stop=before.stop();auto t=Clock::now();before.update_following_risk(stop);auto a=before.smooth_candidate(raw,stop);
      before_us+=std::chrono::duration<double,std::micro>(Clock::now()-t).count();
      t=Clock::now();after.update_following_risk(stop);auto b=after.smooth_candidate(raw,stop);
      after_us+=std::chrono::duration<double,std::micro>(Clock::now()-t).count();
      if(a.size()!=b.size()||before.feedback_scale_!=after.feedback_scale_)throw std::runtime_error("governor/sample mismatch");
      for(size_t k=0;k<a.size();++k)if(a[k].position!=b[k].position||a[k].velocity!=b[k].velocity||
         a[k].acceleration!=b[k].acceleration||a[k].time_ns!=b[k].time_ns)throw std::runtime_error("q/v/a/time mismatch");
      before.tail_=a.back();after.tail_=b.back();++count;
    }
  }
  std::cout<<"{\"passed\":true,\"identical_cycles\":"<<count<<",\"before_mean_us\":"<<before_us/count
    <<",\"after_mean_us\":"<<after_us/count<<"}\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
'''
    source=output/'methods.cpp';source.write_text(code);binary=output/'methods'
    directory=ROOT/'build/v3_moveit/CMakeFiles/v3_joint_limit_governor_tests.dir'
    variables={line.split(' = ')[0]:line.split(' = ')[1] for line in (directory/'flags.make').read_text().splitlines() if ' = ' in line}
    flags=sum((shlex.split(variables[key]) for key in ('CXX_DEFINES','CXX_INCLUDES','CXX_FLAGS')),[])
    link=shlex.split((directory/'link.txt').read_text());libs=link[link.index('-o')+2:]
    command=['/usr/bin/c++',*flags,str(source),'-o',str(binary),*libs]
    subprocess.run(command,cwd=ROOT,check=True)
    result=subprocess.run([str(binary.resolve())],capture_output=True,text=True,check=True)
    report=json.loads(result.stdout);report.update(scope='actual extracted governor/smoother methods under the SAME current curve sampler; excludes the interval rewrite, IK, scene, DDS and full callback',
        before_sha256=hashlib.sha256(before.read_bytes()).hexdigest(),after_sha256=hashlib.sha256(after.read_bytes()).hexdigest(),
        hard_realtime_validation=False)
    (output/'result.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))


if __name__=='__main__':main()
