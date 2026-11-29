#include "v3_moveit/decision_diagnostics.hpp"
#include <cassert>
#include <chrono>
#include <iostream>
int main(){
  v3_moveit::DiagnosticRing<v3_moveit::DecisionFrame,4> ring;
  v3_moveit::DecisionFrame f,out;f.before_q[0]=.42;
  for(int i=0;i<4;++i){f.cycle=i;assert(ring.push(f));}
  assert(!ring.push(f));assert(ring.dropped()==1);
  for(int i=0;i<4;++i){assert(ring.pop(out));assert(out.cycle==static_cast<unsigned>(i));assert(out.before_q[0]==.42);}
  assert(!ring.pop(out));
  const auto start=std::chrono::steady_clock::now();
  for(int i=0;i<100000;++i){f.cycle=i;assert(ring.push(f));assert(ring.pop(out));assert(out.cycle==f.cycle);}
  const auto ns=std::chrono::duration<double,std::nano>(std::chrono::steady_clock::now()-start).count()/100000.;
  std::cout<<"PASS bounded queue/drop/wrap; push+pop mean ns="<<ns<<" (microbenchmark, not control-cycle latency)\n";
  std::cout<<v3_moveit::decision_json(f,ring.dropped())<<'\n';
}
