#include "srf_simulator/view/teleop.hpp"

#include <Qt>

#include <algorithm>

#include "srf_engine/qos.hpp"

namespace srf_simulator {

bool KeyboardTeleop::press(int key) {
  switch (key) {
    case Qt::Key_W:
    case Qt::Key_A:
    case Qt::Key_S:
    case Qt::Key_D:
    case Qt::Key_Up:
    case Qt::Key_Down:
    case Qt::Key_Left:
    case Qt::Key_Right:
      keys_.insert(key);
      return true;
    default:
      return false;
  }
}

void KeyboardTeleop::faster() { scale_ = std::min(4.0, scale_ * 1.25); }
void KeyboardTeleop::slower() { scale_ = std::max(0.25, scale_ / 1.25); }

bool KeyboardTeleop::held(std::initializer_list<int> keys) const {
  return std::any_of(keys.begin(), keys.end(), [this](int key) { return keys_.contains(key); });
}

void KeyboardTeleop::publish() {
  const double forward = (held({Qt::Key_W, Qt::Key_Up}) ? 1.0 : 0.0) - (held({Qt::Key_S, Qt::Key_Down}) ? 1.0 : 0.0);
  const double left = (held({Qt::Key_A, Qt::Key_Left}) ? 1.0 : 0.0) - (held({Qt::Key_D, Qt::Key_Right}) ? 1.0 : 0.0);
  const double linear = 0.26 * scale_ * forward;
  const double angular = 1.5 * scale_ * left;
  const bool active = linear != 0.0 || angular != 0.0;
  if (active || last_linear_ != 0.0 || last_angular_ != 0.0) {
    node_.publish(topic_, srf_engine::msgs::Twist{{linear, 0.0, 0.0}, {0.0, 0.0, angular}}, srf_engine::QOS_COMMAND);
  }
  last_linear_ = linear;
  last_angular_ = angular;
}

}  // namespace srf_simulator
