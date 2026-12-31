#pragma once

#include <array>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>

#include "srf_simulator/object_physics.hpp"

namespace srf_simulator {

struct Mesh;

// 3D 자세 (월드): 위치 + 쿼터니언 (w, x, y, z)
struct Pose3D {
  double x = 0.0, y = 0.0, z = 0.0;
  std::array<double, 4> q{1.0, 0.0, 0.0, 0.0};
  [[nodiscard]] double yaw() const;
};

// 충돌 형상 묶음 (geom group). 라이다·카메라가 고를 때 쓴다.
enum PhysicsGroup : int {
  kEnvironmentGroup = 0,  // 바닥·벽·물체
  kRobotGroup = 1,        // 로봇 몸 (라이다가 자기 몸을 보지 않게)
  kLowGroup = 2,          // 라이다보다 낮아 라이다가 지나치는 것 (회수통 입구 턱 등 lidar_visible=false 벽)
  kCollisionGroup = 3,    // 부딪히기만 하는 단순한 모양 (굴곡진 벽 속의 곧은 상자): 광선은 대신 메시 형상 (add_mesh_geom) 에 맞는다
};
// 충돌 짝: 로봇끼리는 부딪히지 않는다 (자기 충돌은 팔 계획이 피한다). 로봇 ↔ 환경, 환경 ↔ 환경은 부딪힌다.
constexpr int kRobotContype = 2, kRobotConaffinity = 1;
constexpr int kEnvironmentContype = 1, kEnvironmentConaffinity = 3;

// MuJoCo 강체 물리 (접촉·마찰·관절·모터). 모델은 MuJoCo 의 mjSpec 으로 짓는다:
//   로봇·물체·벽이 각자 spec() 에 자기 몸을 붙이고 (mjs_* API), 다음 step 전에 컴파일된다.
//   몸을 더하거나 빼면 다시 컴파일하고, 이미 있던 관절(이름이 같은)의 자세·속도·모터 명령을 옮긴다.
class Physics {
 public:
  explicit Physics(double timestep = 0.002);
  ~Physics();
  Physics(const Physics&) = delete;
  Physics& operator=(const Physics&) = delete;

  [[nodiscard]] mjSpec* spec() { return spec_; }
  [[nodiscard]] mjsBody* world_body();
  // 광선만 맞는 메시 형상을 몸에 붙인다 (부딪히지 않는다, kEnvironmentGroup). 자리 · 이름은 부른 쪽이 정한다
  mjsGeom* add_mesh_geom(mjsBody* body, const Mesh& mesh);
  // 이 물리 월드에 붙이는 로봇의 MuJoCo 이름 앞머리: 첫 로봇은 "" (이름 그대로), 둘째부터 "r2_" · "r3_" … — 한 월드에 로봇이 여럿이어도 몸 · 관절 · 모터 이름이 겹치지 않는다
  [[nodiscard]] std::string claim_robot_prefix() { return ++robots_attached_ == 1 ? std::string() : "r" + std::to_string(robots_attached_) + "_"; }
  void changed() { dirty_ = true; }  // spec 을 고쳤다 → 다음 step 전에 다시 컴파일
  bool compile(std::string& error);  // 바뀐 것이 있으면 지금 컴파일 (실패하면 error, 모델은 그대로)

  // 물건의 부딪히는 형상 하나의 물성 (무게 빼고). 바닥 · 패드와의 접촉은 따로 정하고 (MuJoCo 의 geom pair), 물건이 적은 friction (own_friction) 은 나머지 모든 것에도 듣는다
  //   값만 바뀌면 도는 모델에 바로 쓴다. 처음 정할 때는 짝을 만들어야 해서 모델을 다시 만든다: ready 면 아직 정한 값이 없어도 짝을 미리 만들어 둔다 (손 다이얼)
  //   crush: 형상마다 손이 힘껏 쥐면 눌리는 깊이 (m). 처음에는 거의 안 버티고 그 깊이에 다가가면 단단해진다. 0 = 안 눌린다
  void set_object_physics(const std::vector<mjsGeom*>& geoms, const ObjectPhysics& object, bool ready = false, bool own_friction = false, bool pads = true, const std::vector<double>& crush = {});
  // 움직이지 않는 것 (벽 · 고정 물건) 의 형상: 닿는 모든 것과의 접촉이 이 값을 쓴다. 비우면 MuJoCo 의 기본값
  void set_surface_physics(mjsGeom* geom, const SurfacePhysics& surface);
  void set_gravity(double down);  // m/s², 아래로 당기는 크기
  // 도는 모델에서 몸의 무게와 관성을 ratio 배로 (spec 의 형상 무게는 부르는 쪽이 같이 고친다)
  void scale_body_mass(const std::string& body, double ratio);
  // spec 에서 고친 값을 도는 모델에도 쓴다 (형상: 마찰 · 우선, 관절: 감쇠 · 마찰, 모터: 게인 · 힘 한계). 모델을 다시 만들 차례면 아무 일도 없다
  void push(mjsGeom* geom);
  void push(mjsJoint* joint);
  void push(mjsActuator* motor);
  // 이 몸의 부딪히는 형상은 그리퍼 패드다 (grip_friction · grip_stiffness 가 듣는 곳). 로봇이 알린다
  void add_grip_body(const std::string& body);
  [[nodiscard]] std::vector<int> grips() const;  // 그 몸들의 번호

  void step(double dt);  // timestep 단위로 나눠 dt 만큼 진행

  [[nodiscard]] const mjModel* model() const { return model_.get(); }
  [[nodiscard]] mjModel* model() { return model_.get(); }  // 도는 모델의 값만 바꾼다 (다시 컴파일하면 spec 의 값으로 돌아간다)
  [[nodiscard]] mjData* data() { return data_; }
  [[nodiscard]] const mjData* data() const { return data_; }

  [[nodiscard]] int body(const std::string& name) const;  // 이름 → id (없으면 -1)
  [[nodiscard]] int joint(const std::string& name) const;
  [[nodiscard]] int actuator(const std::string& name) const;
  [[nodiscard]] Pose3D body_pose(int id) const;
  // freejoint 로 떠 있는 몸을 그 자세에 놓는다 (속도 0) — 장면 편집
  void place(const std::string& body, const Pose3D& pose);
  // 고정 형상 (월드 몸에 붙은 것) 을 옮긴다 — 장면 편집. 지금 모델과 명세를 함께 고쳐 다시 컴파일해도 그 자리에 남는다
  void set_geom_pose(const std::string& geom, const std::array<double, 3>& pos, const std::array<double, 4>& quat_wxyz);
  // 도는 모델의 용수철 관절 (걸음마다 부른다): 지금 자리 (없으면 nullopt) · 값 바꾸기
  [[nodiscard]] std::optional<double> spring(const std::string& joint) const;
  void set_spring(const std::string& joint, double stiffness, double rest, double damping, double armature);
  // 도는 모델에서 둥근 형상 (원통 · 타원체) 의 반지름을 처음보다 by 만큼 작게 한다
  void shrink_geom(const std::string& geom, double by);
  // 모터를 끄고 켠다 (끄면 이득 0 = 힘 0, 켜면 명세의 이득). 다시 컴파일하면 켜진 채가 되니, 끄는 쪽이 매 tick 부른다
  void enable_actuator(const std::string& name, bool enabled);
  // 광선: from 에서 dir 쪽 첫 형상까지 거리 (없으면 +inf). groups[i] = 1 이면 그 group 을 본다
  [[nodiscard]] double ray(const std::array<double, 3>& from, const std::array<double, 3>& dir,
                           const std::array<unsigned char, 6>& groups) const;

 private:
  friend class RaySnapshot;
  void stiffen(mjModel& model) const;
  void sync_pairs();  // 물성 → geom pair

  struct ObjectValues {
    ObjectPhysics values;
    bool ready = false;
    double friction = 0.0;  // friction 을 적기 전의 형상 값
    int priority = 0;
    double crush = 0.0;  // m, 손에 눌리는 깊이
    bool own_friction = false;
    bool pads = true;  // 그리퍼 패드와 닿는 형상인가 (눌리는 물건은 껍질이 닿는다)
  };
  std::map<mjsGeom*, ObjectValues> object_physics_;
  mjsGeom* floor_ = nullptr;           // 바닥 평면 · 패드 형상 (sync_pairs 가 찾아 둔 것)
  std::vector<mjsGeom*> grip_pads_;
  std::vector<std::pair<std::string, std::string>> pairs_;  // 지금 있는 짝 (형상 이름 둘)
  struct Stiff {
    std::string pair;
    double stiffness, crush;  // N/m · m: 0 이면 깊이와 상관없이 stiffness
  };
  std::vector<Stiff> stiff_;
  std::set<std::string> grip_bodies_;
  int geoms_named_ = 0;
  int robots_attached_ = 0;
  int meshes_added_ = 0;
  mjSpec* spec_ = nullptr;
  std::shared_ptr<mjModel> model_;  // 다시 컴파일해도 광선 사본이 보던 모델은 남는다
  mjData* data_ = nullptr;
  double timestep_;
  double carry_ = 0.0;  // dt 가 timestep 으로 나눠떨어지지 않은 나머지
  bool dirty_ = true;
};

// 광선 사본: 지금 자세 (mjData) 를 따로 복사해 들고 있다. 라이다처럼 시뮬레이션 스레드 밖에서 광선을 쏠 때 쓴다 (걸음과 겹치지 않는다).
//   모델 (형상 · 몸) 은 Physics 와 나눠 갖는다 — 물체를 더하면 모델이 다시 컴파일되니 그 뒤의 것을 보려면 새로 만든다. 광선 규칙은 Physics::ray 와 같다.
class RaySnapshot {
 public:
  explicit RaySnapshot(const Physics& physics);
  ~RaySnapshot();
  RaySnapshot(const RaySnapshot&) = delete;
  RaySnapshot& operator=(const RaySnapshot&) = delete;

  [[nodiscard]] double ray(const std::array<double, 3>& from, const std::array<double, 3>& dir, const std::array<unsigned char, 6>& groups) const;
  // 한 점에서 여러 광선 (mj_multiRay — 형상마다 한 번 거르니 ray 를 되풀이하는 것보다 빠르다): dirs = 광선마다 x · y · z (단위 벡터), out = 거리 (cutoff 너머 · 없음은 +inf).
  //   사본의 작업 메모리를 쓴다 — 한 사본을 여러 스레드가 동시에 부르면 안 된다 (ray 는 된다)
  void rays(const std::array<double, 3>& from, const std::vector<double>& dirs, const std::array<unsigned char, 6>& groups, double cutoff, std::vector<double>& out);

 private:
  std::shared_ptr<const mjModel> model_;
  mjData* data_ = nullptr;
};

}  // namespace srf_simulator
