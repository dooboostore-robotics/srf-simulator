#pragma once
#include <array>

#include "srf_simulator/config/physics_config.hpp"
#include "srf_simulator/config/robot_config.hpp"

namespace srf_simulator {

// 화면의 빛. 비운 칸은 render::Lighting 의 값
struct LightingConfig {
  std::optional<double> key, fill;  // 천장 빛 · 채우는 빛의 세기
  std::optional<std::array<double, 3>> key_direction, fill_direction, sky, ground, background;
};

// 세상 하나: 빈 바닥 + objects (로봇의 몸도 그 하나) + robots (그 가운데 앱이 움직이는 것). 이 파일만으로 되살아난다
struct WorldConfig {
  std::string path;  // 읽은 파일 ("" = 코드로 만든 것)
  double gravity = 9.81;
  std::optional<Seed> seed;  // seed 를 안 적은 물건들이 여기와 제 이름에서 고른다. 배치 (one_of) 도 여기서 고른다. 없음 = 모두 seed 0 (one_of 로 안 바꾼 것)
  SurfacePhysics ground;
  LightingConfig lighting;
  std::vector<ObjectConfig> objects;
  std::vector<RobotConfig> robots;  // objects 가운데 앱이 움직이는 것
  std::string name;                 // one_of 의 하나일 때 그 이름
  std::vector<WorldConfig> one_of;  // 다른 배치들. 파일에는 위의 배치에서 다른 칸 (objects · ground · lighting) 만 적고, 여기에는 합친 것이 있다

  // 이 seed 의 배치: 0 = 나, 1 부터 one_of 의 차례대로. 개수를 넘으면 처음부터 다시 센다 (물건의 one_of 와 같다)
  [[nodiscard]] const WorldConfig& layout(std::uint32_t number) const {
    const std::size_t at = number % (1 + one_of.size());
    return at == 0 ? *this : one_of[at - 1];
  }

  static const std::vector<std::string>& fields();  // 월드 파일의 맨 위에 적을 수 있는 칸
  static WorldConfig load(const std::string& path, const Packages& packages, const Texts& texts = {});

  // 물성 파일의 값을 덮는다. 돌려주는 것: 덮인 칸마다 한 줄 ("can_1.friction 0.35 → 0.41"), 켤 때 로그에
  std::vector<std::string> apply(const PhysicsConfig& physics);

  [[nodiscard]] srf_engine::Json to_json(const std::string& file, const Packages& packages) const;
  void save(const std::string& path, const Packages& packages) const;
  void save_changes(const std::string& path, const Packages& packages) const;  // extends: 읽은 파일 + 고친 것만. 읽은 파일 위에는 못 쓴다
};

}  // namespace srf_simulator
