// 애니메이션의 값 (CSS animation 과 같은 셈)
#include <algorithm>
#include <cmath>
#include <cstdio>

#include "srf_simulator/config/object_config.hpp"

namespace srf_simulator {

std::optional<std::array<double, 4>> AnimationConfig::curve(const std::string& name) {
  if (name == "linear") return std::array{0.0, 0.0, 1.0, 1.0};
  if (name == "ease") return std::array{0.25, 0.1, 0.25, 1.0};
  if (name == "ease-in") return std::array{0.42, 0.0, 1.0, 1.0};
  if (name == "ease-out") return std::array{0.0, 0.0, 0.58, 1.0};
  if (name == "ease-in-out") return std::array{0.42, 0.0, 0.58, 1.0};
  std::array<double, 4> p{};
  char end = 0;
  if (std::sscanf(name.c_str(), "cubic-bezier( %lf , %lf , %lf , %lf %c", &p[0], &p[1], &p[2], &p[3], &end) == 5 && end == ')' && p[0] >= 0.0 && p[0] <= 1.0 && p[2] >= 0.0 && p[2] <= 1.0) return p;
  return std::nullopt;
}

std::optional<double> AnimationConfig::eased(const std::string& name, double x) {
  if (name == "step-end") return x < 1.0 ? 0.0 : 1.0;  // 그대로 있다가 한 번에
  const auto p = curve(name);
  if (!p) return std::nullopt;
  const auto bezier = [](double a, double b, double t) { return 3.0 * a * t * (1.0 - t) * (1.0 - t) + 3.0 * b * t * t * (1.0 - t) + t * t * t; };
  double low = 0.0, high = 1.0;
  for (int i = 0; i < 40; ++i) (bezier((*p)[0], (*p)[2], (low + high) / 2.0) < x ? low : high) = (low + high) / 2.0;
  return bezier((*p)[1], (*p)[3], (low + high) / 2.0);
}

double AnimationConfig::value(const std::string& track, double base, double progress) const {
  const Keyframe start{0.0, {{track, base}}, {}}, finish{1.0, {{track, base}}, {}};  // 안 적은 from · to 는 원래 자리
  const Keyframe *before = &start, *after = &finish;
  for (const auto& key : keyframes) {
    if (key.values.count(track) == 0) continue;
    if (key.at <= progress && key.at >= before->at) before = &key;
    if (key.at > progress && key.at <= after->at && after == &finish) after = &key;  // 차례대로 있다
  }
  const double from = before->values.at(track), to = after->values.at(track);
  if (after->at <= before->at) return from;
  const double x = std::clamp((progress - before->at) / (after->at - before->at), 0.0, 1.0);
  return from + (to - from) * *eased(before->timing_function.empty() ? timing_function : before->timing_function, x);
}

std::optional<AnimationConfig::Moment> AnimationConfig::moment(double time) const {
  double turns = ((running ? time : 0.0) - delay) / duration;
  const bool early = turns < 0.0, over = turns >= iteration_count;
  if (early && fill_mode != FillMode::Backwards && fill_mode != FillMode::Both) return std::nullopt;
  if (over && fill_mode != FillMode::Forwards && fill_mode != FillMode::Both) return std::nullopt;
  turns = std::clamp(turns, 0.0, iteration_count);
  double round = std::floor(turns);
  if (over && round == turns && round > 0.0) round -= 1.0;  // 다 돌았으면 마지막 바퀴의 끝
  const bool odd = std::fmod(round, 2.0) != 0.0;
  const bool back = direction == Direction::Reverse || (direction == Direction::Alternate && odd) || (direction == Direction::AlternateReverse && !odd);
  return Moment{back ? 1.0 - (turns - round) : turns - round, round};
}

srf_engine::msgs::Transform offset_of(const AnimationConfig& animation, double progress) {
  const auto at = [&](const char* track) { return animation.value(track, 0.0, progress); };
  return transform_of({at("x"), at("y"), at("z"), at("roll"), at("pitch"), at("yaw")});
}

}  // namespace srf_simulator
