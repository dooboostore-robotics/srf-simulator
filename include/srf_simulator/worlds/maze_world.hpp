#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_simulator/objects/puck/puck.hpp"
#include "srf_simulator/world.hpp"

namespace srf_simulator::worlds {

// isaac rl_maze 트랙: 바깥 4.48 x 6.37 m 방 + 안쪽 벽. 시작할 때 퍽을 흩뿌린다.
//   wall_waviness (m): 벽 면의 굴곡 크기 (objects/wall_segment/wall_waviness.hpp, seed 로 벽마다 다르다). 0 = 평면. 벽 자리는 늘 같다
class MazeWorld final : public World {
 public:
  explicit MazeWorld(int puck_count = 10, std::optional<std::uint32_t> seed = std::nullopt, double wall_waviness = 0.0);

  [[nodiscard]] const srf_engine::msgs::Pose2D& start_pose() const { return start_pose_; }
  [[nodiscard]] const std::vector<Puck*>& pucks() const { return pucks_; }
  [[nodiscard]] Puck* graspable() const { return graspable_; }

  static constexpr std::array<double, 2> kCenter{0.0, 0.0};
  static constexpr std::array<double, 2> kSize{4.48, 6.37};

 private:
  [[nodiscard]] srf_engine::msgs::Pose2D free_spot(std::mt19937& rng, double radius) const;

  srf_engine::msgs::Pose2D start_pose_{0.0, 0.0, 0.0};
  std::vector<Puck*> pucks_;
  Puck* graspable_ = nullptr;
};

}  // namespace srf_simulator::worlds
