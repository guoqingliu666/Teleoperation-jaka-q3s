#pragma once
#include <algorithm>
#include <cstdint>
#include <stdexcept>
#include <vector>

namespace v3_moveit {
// Preserve every actual 8 ms command sample, resolving near-coincident jerk
// boundaries onto intervals long enough for double-precision JTC quintics.
// Evaluate p/v/a at the returned times; never relabel a state at a new time.
inline std::vector<std::int64_t> resolve_jtc_knots(std::vector<std::int64_t> times,
                                                 std::int64_t end) {
  constexpr std::int64_t tick=8000000,minimum=20000;
  if(end<=0 || end%tick)throw std::runtime_error("curve endpoint outside 8 ms grid");
  std::sort(times.begin(),times.end());
  std::vector<std::int64_t> resolved{0};
  std::size_t index=0;
  for(std::int64_t begin=0;begin<end;begin+=tick) {
    while(index<times.size() && times[index]<begin+tick) {
      const auto time=times[index++];if(time<=begin)continue;
      const auto represented=std::min(begin+tick-minimum,std::max(time,resolved.back()+minimum));
      if(represented-resolved.back()>=minimum)resolved.push_back(represented);
    }
    resolved.push_back(begin+tick);
  }
  return resolved;
}
}
