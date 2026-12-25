#pragma once
#include <array>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>

#include "srf_simulator/config/soft_config.hpp"
#include "srf_simulator/objects/solid/solid_part.hpp"

namespace srf_simulator {

class Physics;

// 눌리는 껍질 (MuJoCo flex). 여러 물건이 같이 쓴다: 바깥 속심 (원래 모양) 은 바닥 · 물건과, 껍질은 로봇과 닿는다.
//   안 속심 (끝까지 눌린 굵기) 은 껍질이 다 눌린 뒤 로봇이 뚫고 들어가지 않게 막는다.
//   모서리 여덟이 x · y 로만 움직인다: 물건 하나에 움직이는 축 16 개
class SoftShell {
 public:
  static constexpr int kCorners = 8;
  static constexpr int kCoreContype = 8, kCoreConaffinity = 1 | 8;  // 바깥 속심: 환경 · 다른 속심

  SoftShell(const SoftConfig& soft, const std::vector<SolidPart>& parts);
  // 몸에 껍질과 안 속심을 붙인다. 돌려주는 것: 껍질 모서리 몫의 무게 (kg)
  double attach(Physics& physics, mjsBody* body, const std::string& name, double mass);
  void detach();  // 껍질을 뗀다 (몸을 떼기 전에). 남은 자국은 그대로 들고 있다
  void set_grip(Physics& physics, const std::optional<double>& grip_friction);  // 없음 = 코드의 값
  void scale_mass(Physics& physics, double ratio);
  // 변위를 읽고, 남는 변위 (kept 가 돌려준다) 를 용수철의 기준으로 삼는다
  void sync(const Physics& physics, const std::function<double(const Press&)>& kept);
  [[nodiscard]] bool bent() const;                  // 그릴 것이 달라질 만큼 눌렸나 (0.3 mm)
  [[nodiscard]] std::array<double, 2> offset(const std::array<double, 3>& at) const;  // 물건 기준 점이 밀린 만큼 (x, y)
  [[nodiscard]] std::shared_ptr<const Mesh> bend(const SolidPart& part) const;        // 눌린 부품의 메시 (part 의 자리 · 방향 기준)
  [[nodiscard]] const std::array<double, 16>& moved() const { return moved_; }
  [[nodiscard]] const SoftConfig& config() const { return soft_; }

 private:
  [[nodiscard]] std::string corner(int n) const { return name_ + "_corner_" + std::to_string(n); }

  SoftConfig soft_;
  std::string name_;
  std::array<double, 3> lo_{}, hi_{};
  std::vector<std::array<double, 3>> surface_;  // 겉모양의 점
  std::vector<double> points_;  // 껍질의 점
  std::vector<int> cells_;      // 사면체
  mjsFlex* flex_ = nullptr;
  mjsMesh* mesh_ = nullptr;   // 안 속심
  mjsGeom* inner_ = nullptr;
  std::vector<mjsBody*> corners_;
  std::vector<mjsJoint*> joints_;
  std::array<double, 16> moved_{}, kept_{}, deepest_{};  // 모서리 × (x, y)
  std::array<int, 16> address_{};
  const void* model_ = nullptr;  // address_ 를 찾은 모델 (다시 만들면 바뀐다)
};

}  // namespace srf_simulator
