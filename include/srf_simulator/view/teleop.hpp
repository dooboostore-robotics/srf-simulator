#pragma once

#include <QSet>

#include <string>

#include "srf_engine/node.hpp"

namespace srf_simulator {

// 키보드 (W/A/S/D · 방향키) 텔레옵: 로봇을 직접 만지지 않고 ROS 2 표준 cmd_vel 토픽으로 낸다.
class KeyboardTeleop {
 public:
  KeyboardTeleop(srf_engine::Node& node, std::string topic) : node_(node), topic_(std::move(topic)) {}

  bool press(int key);  // 이동 키면 잡고 true (뷰가 다른 키로 넘기지 않게)
  void release(int key) { keys_.remove(key); }
  void clear() { keys_.clear(); }
  void faster();
  void slower();
  [[nodiscard]] double scale() const { return scale_; }
  void publish();  // 주기적으로 (50 ms) 부른다: 누른 키가 있거나 방금 놓았으면 낸다

 private:
  [[nodiscard]] bool held(std::initializer_list<int> keys) const;

  srf_engine::Node& node_;
  std::string topic_;
  QSet<int> keys_;
  double scale_ = 1.0;
  double last_linear_ = 0.0;
  double last_angular_ = 0.0;
};

}  // namespace srf_simulator
