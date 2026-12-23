#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/physics.hpp"

namespace srf_simulator {

// 벽 상자 (반폭/반높이). yaw 로 돌릴 수 있다 (0 = 월드 축에 평행, half_x 가 yaw 방향).
struct Wall {
  double center_x = 0.0;
  double center_y = 0.0;
  double half_x = 0.0;
  double half_y = 0.0;
  double height = 0.25;  // 바닥에서 벽 윗면까지 (시각/충돌 높이)
  bool lidar_visible = true;  // false 면 라이다 레이캐스트가 지나친다 (라이다보다 낮은 턱 등: 충돌·그림에는 쓴다)
  double yaw = 0.0;           // 상자 회전 (rad, z 축)
  // 있으면 카메라 (scene_source) 와 3D 물리의 광선은 상자 대신 이 모양을 본다 (상자 가운데 기준 x · y, 바닥 z = 0) — 굴곡진 벽. 충돌과 물리 없는 2D 광선은 상자 그대로
  std::shared_ptr<const Mesh> mesh = nullptr;
};

// 모양을 가진 물체를 화면에 그리는 3D 조각
// Box: size = 전체 x/y/z · Cylinder: radius, length (축 z) · Sphere: radius · Capsule: radius, length = 끝에서 끝까지 (반구 포함, 축 z)
enum class RobotVisualType { Box, Cylinder, Sphere, Capsule, Mesh };  // Mesh: mesh 를 transform 자리에 그린다

// 화면에 그리기 위한 3D 조각 (상자 · 원기둥). 로봇은 state() 에서, 그 밖의 물체는 WorldObject::visuals() 에서 채운다.
struct RobotVisual {
  RobotVisualType type = RobotVisualType::Box;
  srf_engine::msgs::Transform transform;
  std::array<double, 3> size{};   // Box: full x/y/z
  double radius = 0.0;            // Cylinder · Sphere · Capsule
  double length = 0.0;            // Cylinder · Capsule
  int sides = 24;
  std::array<double, 3> color{0.55, 0.58, 0.65};  // 텍스처가 있으면 텍스처에 곱한다
  std::string texture;            // 표면 그림 파일 경로 (비면 단색). 코어는 문자열만 나르고, 그리는 쪽 (GPU) 이 읽는다
  double texture_size = 1.0;      // 그림 한 장이 덮는 크기 (m): 넓은 바닥에 한 장이 늘어나지 않고 되풀이된다
  double gloss = 0.0;             // 반사광 0 (무광) ~ 1 (광택: 금속 · 칠한 면). 1 보다 크면 더 좁고 밝은 반사 (아크릴 판 · 칠한 캔 ≈ 1.3 ~ 1.6)
  double opacity = 1.0;           // 1 미만이거나 그림에 투명 (알파) 이 있으면 뒤가 비친다 (투명 PET · 유리)
  double emission = 0.0;          // 스스로 빛나는 정도 (조명판 · 화면): 0 = 아님, 1 = 색 그대로 밝게
  bool decal = false;             // 밑면에 곱해 그리는 얇은 판 (접촉 그림자 · 얼룩): 그림 밝기만큼 아래를 어둡게 한다 (흰색 = 그대로)
  std::shared_ptr<const Mesh> mesh;  // type == Mesh 일 때 (지역 좌표)
  bool overhead = false;          // 천장처럼 머리 위에 있는 것: 카메라가 그보다 높이 올라가 내려다보면 숨긴다
  double contrast = 1.0;          // 그림 대비 (1 = 원본): 그림의 평균 둘레로 이 배율 (textures::contrast)
  std::optional<double> roughness;  // 표면 전체의 거칠기 0 (매끈) ~ 1 (거칠다): 주면 그림 옆의 _rough 맵 대신 이 값. gloss = 반사의 세기, 이것 = 그 반사가 퍼지는 정도
  double metallic = 0.0;          // 금속성 0 (비금속: 칠한 쇠도) ~ 1 (맨 금속): 금속은 제 색을 띠고 둘레 (하늘 · 바닥 빛) 와 등을 비춘다
};

// 점광원 (천장 조명 · 스탠드 …): 그리는 쪽 (GPU) 이 이 빛으로 면을 비춘다. 물리 · 센서와는 상관없다
struct Light {
  srf_engine::msgs::Vector3 position;
  std::array<double, 3> color{1.0, 0.95, 0.88};
  double intensity = 1.0;  // 1 m 거리에서의 밝기 (상대 값)
  double range = 6.0;      // 이 거리 밖은 빛이 닿지 않는다 (m)
};

class World;

class WorldObject {
 public:
  virtual ~WorldObject() = default;

  srf_engine::msgs::Pose2D pose;
  double radius = 0.0;    // 충돌 판정용 원 반지름 (0이면 충돌하지 않는다)
  double height = 0.0;    // 바닥에서 윗면까지 (센서 높이보다 낮으면 센서가 못 본다)
  double z = 0.0;         // 바닥 기준 아래면 높이 (들었을 때만 변한다)
  double mass = 1.0;
  double friction = 0.3;
  bool is_static = false;  // 월드 지형: 움직이지 않는다
  bool movable = false;    // 월드 물리가 움직인다 (로봇은 false: 스스로 움직인다)
  bool graspable = false;  // 매니퓰레이터가 집을 수 있는 물체
  bool held = false;       // 로봇 그리퍼가 들고 있다 (충돌/벽 밀림 제외)
  bool on_robot = false;   // 로봇 상판에 실려 로봇과 함께 움직인다
  std::pair<double, double> velocity{0.0, 0.0};
  // 화면 표시 힌트. sides가 0이면 스냅샷에 넣지 않는다.
  int sides = 32;
  std::array<double, 3> color{0.75, 0.78, 0.84};
  World* world = nullptr;
  // 3D 물리 (World::enable_physics) 의 몸 이름. 비어 있으면 물리가 없는 물체다.
  //   물리가 있으면 step 마다 sync() 가 몸 자세를 pose·z·orientation 으로 옮긴다
  std::string body;
  std::array<double, 4> orientation{1.0, 0.0, 0.0, 0.0};  // 3D 자세 쿼터니언 (w, x, y, z)

  // 물리 몸 자세 → pose (x, y, yaw) · z (몸 원점 높이) · orientation. 물체마다 원점 뜻이 다르면 덮어쓴다
  virtual void sync(const Physics& physics);

  virtual void tick(double time, double dt) {
    (void)time;
    (void)dt;
  }

  // 화면용 3D 조각을 out 에 덧붙인다 (원기둥 · 다각기둥으로 충분하면 sides/radius 로 그려지니 안 덮어도 된다).
  //   상자 · 관절 달린 모양처럼 그것으로 안 되는 물체가 덮어쓴다 — 쓰면 sides 를 0 으로 해서 이중으로 그리지 않게 한다
  virtual void visuals(std::vector<RobotVisual>& out) const { (void)out; }
  // 이 물체가 내는 빛 (조명). 화면만 쓴다
  virtual void lights(std::vector<Light>& out) const { (void)out; }
  // 장면 편집 (화면에서 집어 옮기기 · 돌리기): 시뮬레이션 스레드에서 부른다. 물리 몸이 있는 물체는 물리 쪽 자리도 옮겨야 한다 (Solid 등이 바꾼다)
  virtual void move_to(const srf_engine::msgs::Pose2D& new_pose, double new_z) {
    pose = new_pose;
    z = new_z;
    velocity = {0.0, 0.0};
  }

  [[nodiscard]] virtual std::string kind() const { return "object"; }
};

// 월드: 벽과 객체를 들고, 레이/원 충돌을 푼다. srf 토픽과 무관하다.
class World {
 public:
  explicit World(double gravity = 9.81, double ground_friction = 0.3);
  virtual ~World() = default;

  World(const World&) = delete;
  World& operator=(const World&) = delete;

  // 3D 물리를 켠다 (바닥 평면을 넣는다). 켠 뒤 add_wall 은 물리에도 고정 상자를 넣는다.
  //   켠 월드의 step: 물체 tick (모터 명령) → 물리 진행 → 물체 sync. 2D 원 충돌(resolve_*)은 쓰지 않는다
  Physics& enable_physics(double timestep = 0.002);
  [[nodiscard]] Physics* physics() { return physics_.get(); }
  [[nodiscard]] const Physics* physics() const { return physics_.get(); }

  void add_wall(const Wall& wall);
  void truncate_walls(std::size_t count) { if (walls_.size() > count) walls_.resize(count); }  // 앞에서 count 개만 남긴다 (움직이는 장애물을 다시 놓을 때)
  WorldObject* add(std::unique_ptr<WorldObject> object, std::optional<srf_engine::msgs::Pose2D> pose = std::nullopt);

  void step(double dt);
  // step 끝 (물체 sync 뒤) 에 부른다 — 월드가 물리 결과로 자기 상태를 고칠 때 (접촉 집계 등)
  virtual void after_step() {}

  [[nodiscard]] double time() const { return time_; }
  [[nodiscard]] double gravity() const { return gravity_; }
  [[nodiscard]] double ground_friction() const { return ground_friction_; }
  [[nodiscard]] const std::vector<Wall>& walls() const { return walls_; }
  [[nodiscard]] const std::vector<std::unique_ptr<WorldObject>>& objects() const { return objects_; }
  [[nodiscard]] std::vector<std::unique_ptr<WorldObject>>& objects() { return objects_; }

  [[nodiscard]] double ray_distance(double x, double y, double angle, double height = 0.0) const;
  void ray_distances(double x, double y, const std::vector<double>& angles, double height,
                     std::vector<float>& out) const;
  // 원 (x, y, radius) 을 벽 밖으로 민다. bottom = 원의 아랫면 높이: 그보다 낮은 벽은 건너뛴다
  [[nodiscard]] std::pair<double, double> push_out(double x, double y, double radius, double bottom = 0.0) const;

 private:
  void add_wall_body(const Wall& wall);
  void resolve_objects(double dt);
  void resolve_walls();
  double friction_with_ground(const WorldObject& object) const;

  double gravity_;
  double ground_friction_;
  double time_ = 0.0;
  std::vector<Wall> walls_;
  std::vector<std::unique_ptr<WorldObject>> objects_;
  std::unique_ptr<Physics> physics_;
};

// 원과 상자/원의 충돌. (도형에서 원 쪽 단위 법선 nx, ny, 깊이)
struct Push {
  double nx = 0.0;
  double ny = 0.0;
  double depth = 0.0;
};

[[nodiscard]] std::optional<Push> circle_vs_box(const Wall& box, double x, double y, double radius);
[[nodiscard]] std::optional<Push> circle_vs_circle(double cx, double cy, double cr, double x, double y, double radius);
[[nodiscard]] double ray_hit_box(const Wall& box, double x, double y, double dx, double dy);
[[nodiscard]] double ray_hit_circle(double cx, double cy, double radius, double x, double y, double dx, double dy);

}  // namespace srf_simulator
