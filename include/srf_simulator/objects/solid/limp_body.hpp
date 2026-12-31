#pragma once
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <mujoco/mujoco.h>

#include "srf_engine/msgs.hpp"
#include "srf_simulator/config/limp_config.hpp"
#include "srf_simulator/objects/solid/solid_part.hpp"

namespace srf_simulator {

class Physics;

// 접히고 구겨지는 몸: 보이는 메시를 납작한 조각 (타원체) 으로 덮고, 이웃한 조각을 약한 볼 관절로 잇는다. 화면의 메시는 조각을 따라 휜다.
//   손이 가까울 때만 관절이 있다 (loose). 멀면 지금 구겨진 모양 그대로 한 몸이다: 싸고, 구김이 남는다
//   손은 가운데를 쥔다: 한 겹은 거기만 잘게 나누고 이웃을 모두 잇는다 (비닐에는 구멍이 없다). 나머지와 뭉친 것은 나무로만 이어 접힌 금이 벌어진다: 이은 것은 걸음 시간이 많이 든다
//   shortcut: 무른 것끼리는 안 부딪힌다. 비닐이 겹쳐 쌓이는 것을 볼 때는 제 조각끼리만 빼는 짝이 있어야 한다
class LimpBody {
 public:
  LimpBody(const LimpConfig& limp, const std::vector<SolidPart>& parts);  // 보이는 메시가 없으면 std::invalid_argument
  // 몸에 조각을 붙인다. 돌려주는 것: 부딪히는 형상
  std::vector<mjsGeom*> attach(Physics& physics, mjsBody* holder, const std::string& body, double mass);
  void detach();  // 몸을 떼기 전에
  void scale_mass(Physics& physics, double ratio) const;  // 뿌리 말고 나머지
  void sync(const Physics& physics);
  void set_loose(bool loose) { loose_ = loose; }  // 떼어 놓은 동안
  [[nodiscard]] bool loose() const { return loose_; }
  [[nodiscard]] std::vector<double> crush() const;  // m, 조각마다 손이 힘껏 쥐면 한쪽에서 눌리는 깊이: 뭉치는 납작해진다 (attach 뒤에)
  [[nodiscard]] std::pair<std::array<double, 3>, std::array<double, 3>> box() const;       // 지금 모양을 감싼 상자 (물건 기준): 작은 끝 · 큰 끝
  [[nodiscard]] std::size_t cells() const { return cells_.size(); }
  [[nodiscard]] bool crosses(const std::vector<SolidPart>& parts, const std::array<double, 3>& from, const std::array<double, 3>& to) const;  // 이 선 (물건 기준) 이 보이는 겉을 지나나: 비닐을 뚫은 손끝을 가려낸다
  [[nodiscard]] std::shared_ptr<const Mesh> bend(const std::vector<SolidPart>& parts, std::size_t part, bool now = false) const;  // 휜 부품. 메시가 아니거나 처음 그대로면 nullptr

 private:
  using Transform = srf_engine::msgs::Transform;
  struct Dent {  // 손가락 하나에 눌린 자리, 조각의 몸 기준. 그림의 겉은 손가락의 면 앞까지 밀린다
    srf_engine::msgs::Vector3 at, way;  // 손가락의 겉에서 가장 깊은 점 · 밀린 쪽 (길이 1)
    double deep;                        // m
  };
  struct Cell {
    srf_engine::msgs::Vector3 at, half, joint;  // 처음 자리 (물건 기준) · 반지름 셋 · 부모와 이어진 점
    std::array<int, 3> index{};  // 몇째 칸
    int parent = -1;
    Transform now;  // 조각의 몸 (원점 = joint) 의 지금 자리, 물건 기준
    std::vector<Dent> dents;
  };
  struct Skin {
    std::array<int, 4> cell{};
    std::array<float, 4> share{};
  };
  void cover(const std::vector<srf_engine::msgs::Vector3>& points, const std::vector<std::uint32_t>& triangles, double cell);
  void link();
  [[nodiscard]] double dented() const;  // m, 눌린 깊이의 합
  [[nodiscard]] std::string name(std::size_t cell) const { return cell == 0 ? body_ : body_ + "_cell_" + std::to_string(cell); }

  LimpConfig limp_;
  bool sheet_ = false;                    // 한 겹
  std::vector<Cell> cells_;               // 부모가 늘 앞에 있다. 0 = 뿌리
  std::vector<std::array<int, 2>> loops_;  // 나무에 없는 이웃
  std::vector<std::vector<Skin>> skins_;  // 부품마다, 점마다
  std::vector<mjsEquality*> ties_;
  std::string body_;
  double cell_mass_ = 0.0;
  double flat_ = 0.0;                     // m, 손이 다 쥐었을 때 남는 두께
  bool loose_ = false;
  std::vector<Transform> drawn_;  // 지난번 휜 메시를 만든 자리 (비면 처음 그대로)
  std::size_t version_ = 0;
  bool moving_ = false;
  mutable std::vector<std::pair<std::size_t, std::shared_ptr<const Mesh>>> bent_;  // 부품마다: version_ 과 메시
};

}  // namespace srf_simulator
