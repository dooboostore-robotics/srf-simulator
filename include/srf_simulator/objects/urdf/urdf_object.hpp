#pragma once
// URDF 로 된 물건 (서랍장, 앱이 안 움직이는 로봇): link = 몸, joint = 관계. 무게 · 관성 · 부딪힘 · 관절은 MuJoCo 가 URDF 에서 읽고, 설정의 links 가 그 위를 덮는다.
//   물리의 몸 이름 = "<물건 이름>/<link 이름>"
#include <array>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "srf_engine/urdf.hpp"
#include "srf_simulator/world.hpp"

namespace srf_simulator {

// URDF 파일 → MuJoCo 명세 (link 마다 몸 하나가 남는다). 못 읽으면 nullptr 이고 error 에 까닭
[[nodiscard]] mjSpec* read_urdf(const std::string& path, std::string& error, const std::map<std::string, std::string>& packages = {});
// 관절로 움직이는 link → 그 관절의 이름 (URDF 의)
[[nodiscard]] std::map<std::string, std::string> joints_of_links(const std::string& urdf);

// 월드에 붙은 URDF 의 link 들. 붙은 때의 값 (URDF + 로봇 클래스) 을 기억하고, 설정의 links 를 늘 그 위에 쓴다: 칸을 지우면 그 값으로 돌아온다
class UrdfLinks {
 public:
  // 붙이고 모터를 단 뒤 한 번. root = 붙은 뿌리 몸, prefix = 이름의 앞머리, degree = 그 URDF 명세의 각이 도 단위인가
  void attach(mjSpec* world, mjsBody* root, const std::string& prefix, bool degree);
  // 덮을 수 없는 값이면 std::runtime_error (아무것도 바꾸지 않는다)
  void check(const LinkConfigs& links) const;
  // 명세에 쓰고 도는 모델에도 쓴다. true = 모델을 다시 만들어야 한다 (radius · shape · pose)
  bool apply(Physics& physics, const LinkConfigs& links);

 private:
  struct Link {  // 값은 붙은 때의 것
    mjsBody* body;
    double mass;
    std::array<double, 3> pos, inertia;
    std::array<double, 4> quat;
    std::array<double, 6> fullinertia;
    std::vector<std::pair<mjsGeom*, mjsGeom>> geoms;
    mjsJoint* joint = nullptr;
    mjsJoint joint_values{};
    mjsActuator* motor = nullptr;
    mjsActuator motor_values{};
    double position = 0.0;  // 명세가 이미 품은 처음 관절 값
  };
  std::map<std::string, Link> links_;
  LinkConfigs applied_;
  bool degree_ = false, fresh_ = true;  // fresh_ = 붙인 뒤 아직 한 번도 안 썼다
};

class UrdfObject final : public WorldObject {
 public:
  explicit UrdfObject(const ObjectConfig& config);
  // 도는 중에 (시뮬레이션 스레드). true = 다음 걸음에 물리 모델을 다시 만든다
  bool apply(const ObjectConfig& config);
  [[nodiscard]] ObjectConfig config() const;  // 지금 값: 옮긴 자리 · 열린 만큼까지
  [[nodiscard]] std::string kind() const override;

  void tick(double time, double dt) override;
  void sync(const Physics& physics) override;
  void detach(Physics& physics) override;
  void visuals(std::vector<RobotVisual>& out) const override;

 private:
  void place(const ObjectPose& at);

  ObjectConfig config_;
  srf_engine::UrdfRobot urdf_;
  struct Part {
    std::string link;
    RobotVisual visual;  // transform = link 기준
  };
  std::vector<Part> parts_;
  std::map<std::string, srf_engine::msgs::Transform> poses_;  // link 의 월드 자리
  UrdfLinks links_;
  mjsBody* root_ = nullptr;
};

}  // namespace srf_simulator
