#include "srf_simulator/worlds/recycling_facility_world.hpp"

#include "srf_simulator/robot.hpp"

#include <cmath>
#include <cstdio>
#include <memory>

#include "srf_simulator/objects/acrylic_wall/acrylic_maze.hpp"
#include "srf_simulator/objects/carpet_floor/carpet_floor.hpp"
#include "srf_simulator/objects/floor_tape/floor_tape.hpp"
#include "srf_simulator/objects/recycling_bin/recycling_bin.hpp"
#include "srf_simulator/render/scene_renderer.hpp"

namespace srf_simulator::worlds {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr unsigned kCarpetSeed = 20261214;  // 카펫 굴곡 (실기 깊이로 잰 바닥 거칠기에 맞춘 값)
}  // namespace

RecyclingFacilityWorld::RecyclingFacilityWorld(RecyclingFacilityLayout layout) : layout_(std::move(layout)) {
  enable_physics();  // 3D 물리 (MuJoCo): 벽·수거함은 고정 상자, 박스는 자유 몸, 로봇은 URDF
  const auto& L = layout_;
  const double hx = L.hall_x, hy = L.hall_y;

  // ---- 바닥: 미로 둘레 1 m 까지 카펫 (물리 바닥은 평평하다). 출발 구역은 따로 칠하지 않는다 (도면의 연두색은 구역 표시용) ----
  const double margin = 1.0;
  CarpetFloor floor(hx + 2 * margin, hy + 2 * margin, kCarpetSeed, 0);  // 무늬 없는 카펫 (실기 녹화와 맞춘 월드)
  floor.pose = {hx / 2, hy / 2, 0.0};
  add_static(floor);
  // ---- 외곽 테이프 ----
  const FloorTape tape(hx, hy, 0, 0.012, 0, 1);  // 끊이지 않는 한 줄 띠 (실기 녹화와 맞춘 월드)
  add_static(tape);

  // ---- 벽판 · 기둥 (충돌·라이다): srf-simulator 아크릴 미로 (판 + 기둥, 판 둘 이상이 만나면 파란 연결 기둥) ----
  std::vector<MazeSegment> segments;
  for (const auto& w : L.walls) segments.push_back({w.x0, w.y0, w.x1, w.y1});
  AcrylicMazeOptions maze_options;
  maze_options.wall_height = L.wall_height;
  maze_options.thickness = L.wall_thickness;
  maze_options.pillar_size = L.pillar_size;
  maze_options.max_panel = 10.0;  // 판은 레이아웃에 적힌 그대로
  const auto maze = build_acrylic_maze(segments, maze_options);
  for (const auto& object : maze.objects) add_static(*object);
  for (const auto& wall : maze.walls) add_wall(wall);

  // ---- 수거함: srf-simulator RecyclingBin (옆·뒤 벽 3개 + 입구 낮은 턱 + 바닥 + 안쪽 뒷벽 AprilTag). 앞 (서쪽, 로봇이 보는 쪽) 이 열려 있다 ----
  for (std::size_t i = 0; i < L.bins.size(); ++i) {
    const auto& bin = L.bins[i];
    int tag = 0;  // 이 수거함 안쪽 뒷벽의 태그 (레이아웃의 태그 중 이 수거함 자리에 있는 것)
    for (const auto& t : L.tags)
      if (std::abs(t.y - bin.y) < 0.05 && std::abs(t.x - bin.x) < bin.inner_x) tag = t.id;
    RecyclingBin object(tag, static_cast<unsigned>(i) + 1U, bin.inner_x, bin.inner_y, bin.height);
    object.pose = {bin.x, bin.y, 0.0};
    add_static(object);
    for (const auto& wall : object.walls()) add_wall(wall);
  }
  fixed_wall_count_ = walls().size();
  std::string error;
  if (!physics()->compile(error)) std::fprintf(stderr, "[recycling_world] MuJoCo 컴파일 실패: %s\n", error.c_str());
}

void RecyclingFacilityWorld::add_static(const WorldObject& object) {
  std::vector<RobotVisual> visuals;
  object.visuals(visuals);
  render::add_visual_instances(visuals, -1, static_instances_);
}

void RecyclingFacilityWorld::place_obstacles(int count, std::mt19937& rng) {
  while (!obstacles_.empty()) remove_box(obstacles_.size() - 1);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  const auto& area = layout_.work_area;
  for (int i = 0; i < count; ++i) {
    for (int attempt = 0; attempt < 300; ++attempt) {
      const unsigned seed = static_cast<unsigned>(rng());
      const double yaw = (unit(rng) * 2 - 1) * kPi;  // 다른 물품처럼 아무 방향
      const double x = area.min_x + unit(rng) * (area.max_x - area.min_x);
      const double y = area.min_y + unit(rng) * (area.max_y - area.min_y);
      bool ok = layout_.wall_clearance(x, y) > 0.30 && !layout_.robot_cell.contains(x, y, -0.25) && clear_of_robot(x, y, 0.45);
      for (const auto& bin : layout_.bins) ok = ok && std::hypot(x - bin.x, y - bin.y) > 0.55;
      for (const auto* other : obstacles_) ok = ok && std::hypot(x - other->pose.x, y - other->pose.y) > 0.45;
      if (!ok) continue;
      add_box(seed, x, y, yaw);
      break;
    }
  }
  refresh_obstacle_view();
}

void RecyclingFacilityWorld::reset_collision_counts() {
  obstacle_collisions_ = 0;
  wall_collisions_ = 0;
  last_touch_.clear();
}

// 지금 로봇 자리에서 r 밖인가 — 재배치는 로봇을 출발 칸으로 옮기지 않는다 (지난 미션이 끝난 자리에 있다).
bool RecyclingFacilityWorld::clear_of_robot(double x, double y, double r) const {
  for (const auto& object : objects()) {
    if (dynamic_cast<const SimulatorRobot*>(object.get()) != nullptr && std::hypot(object->pose.x - x, object->pose.y - y) < r) return false;
  }
  return true;
}

CardboardBox* RecyclingFacilityWorld::add_box(unsigned seed, double x, double y, double yaw) {
  auto box = std::make_unique<CardboardBox>(seed, seed % 4U == 0U, kObstacleWidth, kObstacleThickness, kObstacleHeight);  // 넷 중 하나는 찌그러진 상자
  auto* raw = static_cast<CardboardBox*>(add(std::move(box), srf_engine::msgs::Pose2D{x, y, yaw}));
  obstacles_.push_back(raw);
  return raw;
}

void RecyclingFacilityWorld::remove_box(std::size_t index) {
  auto* box = obstacles_[index];
  auto& physics = *this->physics();
  if (!box->body.empty()) {
    if (mjsBody* b = mjs_findBody(physics.spec(), box->body.c_str())) mjs_detachBody(physics.spec(), b);
    physics.changed();
  }
  auto& all = objects();
  all.erase(std::remove_if(all.begin(), all.end(), [box](const auto& object) { return object.get() == box; }), all.end());
  obstacles_.erase(obstacles_.begin() + static_cast<std::ptrdiff_t>(index));
}

void RecyclingFacilityWorld::refresh_obstacle_view() {
  obstacle_view_.clear();
  for (const auto* box : obstacles_) obstacle_view_.push_back({box->pose.x, box->pose.y, box->pose.theta});
}

bool RecyclingFacilityWorld::rotate_obstacle(int index, double yaw) {  // 다른 물건과 같다: Solid::move_to (몸을 그 자리 · 방향으로)
  if (index < 0 || index >= static_cast<int>(obstacles_.size())) return false;
  auto* box = obstacles_[static_cast<std::size_t>(index)];
  box->move_to({box->pose.x, box->pose.y, yaw}, 0.0);
  refresh_obstacle_view();
  return true;
}

bool RecyclingFacilityWorld::move_obstacle(int index, double x, double y) {
  if (index < 0 || index >= static_cast<int>(obstacles_.size())) return false;
  auto* box = obstacles_[static_cast<std::size_t>(index)];
  box->move_to({x, y, box->pose.theta}, 0.0);
  refresh_obstacle_view();
  return true;
}

bool RecyclingFacilityWorld::lift_obstacle(int index, double z) {
  if (index < 0 || index >= static_cast<int>(obstacles_.size())) return false;
  auto* box = obstacles_[static_cast<std::size_t>(index)];
  box->move_to(box->pose, std::max(0.0, z));
  return true;
}

bool RecyclingFacilityWorld::tip_obstacle(int index, bool lying) {
  if (index < 0 || index >= static_cast<int>(obstacles_.size())) return false;
  auto* box = obstacles_[static_cast<std::size_t>(index)];
  if (!lying) {  // 세우기: 지금 방향 그대로 바로 선다
    box->move_to(box->pose, 0.0);
    return true;
  }
  auto& physics = *this->physics();
  if (box->body.empty() || physics.body(box->body) < 0) return false;
  // 눕히기: 넓은 면이 바닥에 닿게 — 몸 원점 (바닥 가운데) 둘레로 x 축을 90° 돌리고, 두께 반만큼 띄운다
  const double cy = std::cos(box->pose.theta / 2), sy = std::sin(box->pose.theta / 2), c = std::cos(kPi / 4), s = std::sin(kPi / 4);
  srf_simulator::Pose3D placed;
  placed.x = box->pose.x, placed.y = box->pose.y, placed.z = kObstacleThickness / 2 + 0.002;
  placed.q = {cy * c, cy * s, sy * s, sy * c};
  physics.place(box->body, placed);
  return true;
}

bool RecyclingFacilityWorld::remove_obstacle(int index) {
  if (index < 0 || index >= static_cast<int>(obstacles_.size())) return false;
  remove_box(static_cast<std::size_t>(index));
  refresh_obstacle_view();
  return true;
}

bool RecyclingFacilityWorld::add_obstacle(double x, double y, double yaw) {
  add_box(static_cast<unsigned>(next_box_serial_++) * 7919U, x, y, yaw);
  refresh_obstacle_view();
  return true;
}

void RecyclingFacilityWorld::add_obstacle_instances(std::vector<render::Instance>& out) const {
  std::vector<RobotVisual> visuals;
  for (std::size_t i = 0; i < obstacles_.size(); ++i) {
    visuals.clear();
    obstacles_[i]->visuals(visuals);
    render::add_visual_instances(visuals, kObstacleIdBase + static_cast<int>(i), out);
  }
}

void RecyclingFacilityWorld::after_step() {
  const auto* physics = this->physics();
  if (physics == nullptr || physics->model() == nullptr) return;
  refresh_obstacle_view();  // 박스가 밀린 자리 (몸 자세는 Solid 가 받아 온다)
  // 감점: 로봇 몸 (팔 끝·그리퍼·손목 카메라 빼고) 이 박스·벽·기둥·회수통에 새로 닿을 때마다 1회.
  //   그리퍼로 일부러 미는 것은 감점이 아니다 (규칙)
  const mjModel* m = physics->model();
  const mjData* d = physics->data();
  static const std::set<std::string> kArmTip{"link5", "gripper_left_link", "gripper_right_link", "wrist_bracket",
                                             "camera_link", "end_effector_link"};
  std::set<std::string> now;
  const int floor = mj_name2id(m, mjOBJ_GEOM, "floor");
  for (int c = 0; c < d->ncon; ++c) {
    const int g1 = d->contact[c].geom[0], g2 = d->contact[c].geom[1];
    if (g1 < 0 || g2 < 0) continue;  // 물품 껍질 (flex) 접촉: 박스 · 벽 감점과 상관없다
    for (const auto& [robot_geom, other_geom] : {std::pair{g1, g2}, std::pair{g2, g1}}) {
      if (m->geom_group[robot_geom] != srf_simulator::kRobotGroup || other_geom == floor) continue;
      if (m->geom_group[other_geom] == srf_simulator::kRobotGroup) continue;
      const char* link = mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[robot_geom]);
      if (link != nullptr && kArmTip.count(link)) continue;
      const int other_body = m->geom_bodyid[other_geom];
      const char* name = mj_id2name(m, mjOBJ_BODY, other_body);
      const std::string what = other_body == 0 ? "wall" + std::to_string(other_geom) : (name ? name : "");
      const bool is_box = std::any_of(obstacles_.begin(), obstacles_.end(), [&what](const auto* box) { return box->body == what; });
      if (is_box || other_body == 0) {
        if (is_box) box_touch_.insert(what);
        now.insert(what);
        touch_link_[what] = link ? link : "?";  // 진단: 어느 로봇 링크가 닿았나
      }
    }
  }
  // 접촉은 스텝마다 붙었다 떨어졌다 한다 → 0.5 s 넘게 떨어졌다가 다시 닿을 때만 새로 센다
  for (const auto& what : now) {
    const auto last = last_touch_.find(what);
    const bool fresh = last == last_touch_.end() || time() - last->second > 0.5;
    last_touch_[what] = time();
    if (!fresh) continue;
    if (box_touch_.count(what)) {
      ++obstacle_collisions_;
      std::fprintf(stderr, "[recycling_world] 로봇 몸(%s)이 박스(%s)에 부딪힘 (박스 %d회 · 벽 %d회 — 감점)\n", touch_link_[what].c_str(), what.c_str(),
                   obstacle_collisions_, wall_collisions_);
    } else {
      ++wall_collisions_;
      std::fprintf(stderr, "[recycling_world] 로봇 몸(%s)이 벽·회수통(%s)에 부딪힘 (박스 %d회 · 벽 %d회 — 감점)\n", touch_link_[what].c_str(), what.c_str(),
                   obstacle_collisions_, wall_collisions_);
    }
  }
}

srf_engine::msgs::OccupancyGrid RecyclingFacilityWorld::truth_map(double resolution) const {
  srf_engine::msgs::OccupancyGrid grid;
  grid.header = srf_engine::msgs::Header{0.0, "map"};
  const double margin = 0.5;
  grid.info.resolution = resolution;
  grid.info.width = static_cast<std::uint32_t>(std::ceil((layout_.hall_x + 2 * margin) / resolution));
  grid.info.height = static_cast<std::uint32_t>(std::ceil((layout_.hall_y + 2 * margin) / resolution));
  grid.info.origin.position = {-margin, -margin, 0.0};
  grid.info.origin.orientation.w = 1.0;
  grid.data.assign(static_cast<std::size_t>(grid.info.width) * grid.info.height, -1);
  for (std::uint32_t j = 0; j < grid.info.height; ++j) {
    for (std::uint32_t i = 0; i < grid.info.width; ++i) {
      const double x = -margin + (i + 0.5) * resolution, y = -margin + (j + 0.5) * resolution;
      // 지도는 물체 없이 고정 구조물(미로 벽·기둥·수거함)만 담는다: 앞쪽 fixed_wall_count_ 개. 그 뒤는 장면마다 바뀌는 박스다.
      // 벽(두께 1~2 cm)이 셀(5 cm)보다 얇아서 셀 중심 한 점만 보면 가로 벽이 통째로 빠진다 → 셀과 겹치면 점유로 칠한다.
      bool occupied = false;
      const double reach = resolution / 2 - 1e-6;
      for (std::size_t k = 0; k < fixed_wall_count_ && k < walls().size(); ++k) {
        const auto& w = walls()[k];
        if (std::abs(x - w.center_x) <= w.half_x + reach && std::abs(y - w.center_y) <= w.half_y + reach && w.height > 0.05) {
          occupied = true;
          break;
        }
      }
      const bool inside = x > 0 && y > 0 && x < layout_.hall_x && y < layout_.hall_y;
      grid.data[static_cast<std::size_t>(j) * grid.info.width + i] = occupied ? 100 : inside ? 0 : -1;
    }
  }
  return grid;
}

void RecyclingFacilityWorld::make_opaque(std::vector<render::Instance>& out, std::size_t from) {
  // 3D truth 뷰: 유리·비닐 같은 투명 재질도 불투명하게 그려 뒤가 비쳐 보이지 않게 한다.
  for (std::size_t i = from; i < out.size(); ++i) {
    auto& instance = out[i];
    if (instance.material.see_through) continue;  // 투명 PET 병은 비친다
    if (instance.material.blend == render::Blend::Multiply) continue;  // 접촉 그림자 판은 그림자로 (불투명으로 바꾸면 흰 판이 된다)
    instance.material.blend = render::Blend::Opaque;
    instance.material.opacity = 1.0F;
  }
}

void RecyclingFacilityWorld::add_render_instances(std::vector<render::Instance>& out, bool opaque) const {
  const std::size_t from = out.size();
  out.insert(out.end(), static_instances_.begin(), static_instances_.end());
  add_obstacle_instances(out);
  if (opaque) make_opaque(out, from);
}

}  // namespace srf_simulator::worlds
