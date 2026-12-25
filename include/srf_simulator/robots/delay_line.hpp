#pragma once
// 잰 값이 늦게 닿는 길: 걸음마다 넣고, delay 만큼 앞의 값을 두 표본 사이를 곧게 이어 읽는다. 잠금은 쓰는 쪽이 한다
#include <algorithm>
#include <deque>
#include <utility>

namespace srf_simulator::robots {

template <class T>
class DelayLine {
 public:
  void push(double time, T value, double delay) {
    samples_.emplace_back(time, std::move(value));
    while (samples_.size() > 2 && samples_[1].first <= time - delay) samples_.pop_front();
  }
  void clear() { samples_.clear(); }
  [[nodiscard]] bool empty() const { return samples_.empty(); }
  // mix(앞, 뒤, 뒤의 몫)
  template <class Mix>
  [[nodiscard]] T read(double time, const Mix& mix) const {
    const auto& a = samples_.front();
    const auto& b = samples_.size() > 1 ? samples_[1] : a;
    return mix(a.second, b.second, b.first > a.first ? std::clamp((time - a.first) / (b.first - a.first), 0.0, 1.0) : 0.0);
  }

 private:
  std::deque<std::pair<double, T>> samples_;
};

}  // namespace srf_simulator::robots
