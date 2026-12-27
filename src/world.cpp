#include "srf_engine/util/i18n.hpp"
#include "srf_simulator/world.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <iterator>
#include <limits>
#include <random>
#include <set>
#include <stdexcept>

#include "srf_simulator/god.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/objects/urdf/urdf_object.hpp"
#include "srf_simulator/robot.hpp"

namespace srf_simulator {

namespace i18n = srf_engine::i18n;

namespace {
constexpr double kEpsilon = 1e-12;

double clamp(double value, double lo, double hi) { return std::min(hi, std::max(lo, value)); }

// random 은 한 번만 뽑는다: 지금 도는 것도 random 이면 그 숫자 그대로
std::optional<Seed> settled(std::optional<Seed> next, const std::optional<Seed>& now, const std::string& what) {
  if (!next || !next->random || next->number) return next;
  if (now && now->random && now->number) return now;
  next->number = std::random_device{}();
  std::fprintf(stderr, "[srf_simulator] %s: seed random → %u\n", what.c_str(), *next->number);
  return next;
}
std::string full_name(const ObjectConfig& config, const Solid* parent) { return parent != nullptr ? parent->name + "/" + config.name : config.name; }
}  // namespace

std::optional<Push> circle_vs_box(const Wall& box, double x, double y, double radius) {
  if (box.yaw != 0.0) {  // 상자 좌표로 돌려 축 평행으로 풀고, 밀어내는 방향만 다시 돌린다
    const double c = std::cos(box.yaw), s = std::sin(box.yaw);
    const double lx = c * (x - box.center_x) + s * (y - box.center_y), ly = -s * (x - box.center_x) + c * (y - box.center_y);
    Wall local = box;
    local.center_x = local.center_y = local.yaw = 0.0;
    auto push = circle_vs_box(local, lx, ly, radius);
    if (push) push = Push{c * push->nx - s * push->ny, s * push->nx + c * push->ny, push->depth};
    return push;
  }
  const double min_x = box.center_x - box.half_x;
  const double max_x = box.center_x + box.half_x;
  const double min_y = box.center_y - box.half_y;
  const double max_y = box.center_y + box.half_y;
  const double px = clamp(x, min_x, max_x);
  const double py = clamp(y, min_y, max_y);
  const double dx = x - px;
  const double dy = y - py;
  const double distance = std::hypot(dx, dy);
  if (distance > 1e-9) {
    if (distance >= radius) {
      return std::nullopt;
    }
    return Push{dx / distance, dy / distance, radius - distance};
  }
  const std::pair<double, Push> sides[] = {
      {x - min_x, {-1.0, 0.0, 0.0}},
      {max_x - x, {1.0, 0.0, 0.0}},
      {y - min_y, {0.0, -1.0, 0.0}},
      {max_y - y, {0.0, 1.0, 0.0}},
  };
  const auto best = std::min_element(std::begin(sides), std::end(sides),
                                     [](const auto& a, const auto& b) { return a.first < b.first; });
  return Push{best->second.nx, best->second.ny, best->first + radius};
}

std::optional<Push> circle_vs_circle(double cx, double cy, double cr, double x, double y, double radius) {
  const double dx = x - cx;
  const double dy = y - cy;
  const double distance = std::hypot(dx, dy);
  const double depth = radius + cr - distance;
  if (depth <= 0.0) {
    return std::nullopt;
  }
  if (distance > 1e-9) {
    return Push{dx / distance, dy / distance, depth};
  }
  return Push{1.0, 0.0, depth};
}

double ray_hit_box(const Wall& box, double x, double y, double dx, double dy) {
  if (box.yaw != 0.0) {  // 광선을 상자 좌표로 (거리는 회전에 변하지 않는다)
    const double c = std::cos(box.yaw), s = std::sin(box.yaw);
    Wall local = box;
    local.center_x = local.center_y = local.yaw = 0.0;
    return ray_hit_box(local, c * (x - box.center_x) + s * (y - box.center_y), -s * (x - box.center_x) + c * (y - box.center_y),
                       c * dx + s * dy, -s * dx + c * dy);
  }
  const double min_x = box.center_x - box.half_x;
  const double max_x = box.center_x + box.half_x;
  const double min_y = box.center_y - box.half_y;
  const double max_y = box.center_y + box.half_y;
  if (x > min_x && x < max_x && y > min_y && y < max_y) {
    return std::numeric_limits<double>::infinity();
  }
  double t0 = 0.0;
  double t1 = std::numeric_limits<double>::infinity();
  const double origins[2] = {x, y};
  const double directions[2] = {dx, dy};
  const double lows[2] = {min_x, min_y};
  const double highs[2] = {max_x, max_y};
  for (int axis = 0; axis < 2; ++axis) {
    if (std::abs(directions[axis]) < kEpsilon) {
      if (origins[axis] < lows[axis] || origins[axis] > highs[axis]) {
        return std::numeric_limits<double>::infinity();
      }
      continue;
    }
    double ta = (lows[axis] - origins[axis]) / directions[axis];
    double tb = (highs[axis] - origins[axis]) / directions[axis];
    if (ta > tb) {
      std::swap(ta, tb);
    }
    t0 = std::max(t0, ta);
    t1 = std::min(t1, tb);
    if (t0 > t1) {
      return std::numeric_limits<double>::infinity();
    }
  }
  return t0 > 0.0 ? t0 : std::numeric_limits<double>::infinity();
}

double ray_hit_circle(double cx, double cy, double radius, double x, double y, double dx, double dy) {
  const double fx = cx - x;
  const double fy = cy - y;
  const double along = fx * dx + fy * dy;
  const double off2 = fx * fx + fy * fy - along * along;
  if (fx * fx + fy * fy <= radius * radius || off2 > radius * radius || along < 0.0) {
    return std::numeric_limits<double>::infinity();
  }
  return along - std::sqrt(std::max(0.0, radius * radius - off2));
}

World::World(double gravity, double ground_friction) : gravity_(gravity), ground_friction_(ground_friction) {}

void WorldObject::sync(const Physics& physics) {
  if (body.empty()) return;
  const Pose3D p = physics.body_pose(physics.body(body));
  pose.x = p.x;
  pose.y = p.y;
  pose.theta = p.yaw();
  z = p.z;
  orientation = p.q;
}

World::World(const WorldConfig& whole, const MakeRobot& make_robot) : World(whole.gravity) {
  enable_physics();
  seed_ = settled(whole.seed, {}, "world");
  const WorldConfig& config = whole.layout(seed_ ? *seed_->number : 0U);
  path_ = config.path, lighting_ = config.lighting, robots_ = config.robots;
  set_ground_physics(config.ground);
  for (const auto& object : config.objects) {
    if (object.urdf.empty()) {
      add_tree(object, nullptr);
      continue;
    }
    const auto robot = std::find_if(config.robots.begin(), config.robots.end(), [&](const auto& entry) { return entry.object == object.name; });
    if (robot == config.robots.end()) {
      add(std::make_unique<UrdfObject>(object));
      continue;
    }
    if (!make_robot) throw i18n::Error("srf-simulator.world.no_function_to_make_the", robot->name.c_str());
    auto body = make_robot(object, *robot);
    body->apply(*robot);
    add(std::move(body));
  }
}

WorldObject* World::add(const ObjectConfig& config) {
  return config.urdf.empty() ? static_cast<WorldObject*>(add_tree(config, nullptr)) : add(std::make_unique<UrdfObject>(config));
}

std::uint32_t World::number(const ObjectConfig& config, const std::string& full, const Solid* parent) const {
  // 한 물건의 조각들 (의자의 받침과 앉는 판: 부모의 파일에 바로 적은 것) 은 같은 번호로 크기 · 색을 맞춘다. 제 파일이 있는 것 (팔레트 위의 상자) 은 저마다 다르다
  if (!config.seed && config.source.empty() && parent != nullptr && !parent->config().one_of.empty()) return parent->seed;
  if (config.seed) return *config.seed->number;
  return seed_ ? seed_for(*seed_->number, full) : 0U;  // 아무 데도 안 적었으면 one_of 밖의 모양
}

Solid* World::add_tree(const ObjectConfig& config, Solid* parent) {
  const std::string full = full_name(config, parent);
  ObjectConfig own = config;
  own.seed = settled(config.seed, {}, full);
  auto made = std::make_unique<Solid>(std::vector<SolidPart>{}, 0.0);
  made->seed = number(own, full, parent);
  made->adopt(own, parent);
  auto* solid = static_cast<Solid*>(add(std::move(made)));
  for (const auto& child : config.inside(solid->seed)) add_tree(child, solid);
  return solid;
}

WorldObject* World::find(const std::string& name) const {
  for (const auto& object : objects_) if (!name.empty() && object->name == name) return object.get();
  return nullptr;
}

void World::remove(WorldObject* object) {
  if (auto* solid = dynamic_cast<Solid*>(object)) {
    while (!solid->children().empty()) remove(solid->children().back());
    if (physics_) solid->detach(*physics_);
    solid->leave_parent();
  }
  const auto found = std::find_if(objects_.begin(), objects_.end(), [&](const auto& entry) { return entry.get() == object; });
  if (found == objects_.end()) return;
  if (physics_) object->detach(*physics_);
  objects_.erase(found);
}

bool World::apply(const WorldConfig& whole) {
  const auto next_seed = settled(whole.seed, seed_, "world");
  const WorldConfig& config = whole.layout(next_seed ? *next_seed->number : 0U);
  bool rebuild = false;
  const auto is_robot = [](const WorldObject* object) { return dynamic_cast<const SimulatorRobot*>(object) != nullptr; };
  std::set<std::string> listed;
  for (const auto& object : config.objects) listed.insert(object.name);
  std::vector<std::string> gone;
  for (const auto& object : objects_) {
    if (object->name.empty() || listed.count(object->name) > 0) continue;
    if (const auto* solid = dynamic_cast<const Solid*>(object.get()); solid != nullptr && solid->parent() != nullptr) continue;  // 안의 것은 apply_tree 가
    if (is_robot(object.get())) throw i18n::Error("srf-simulator.world.a_robot_cannot_be_removed", object->name.c_str());
    gone.push_back(object->name);
  }
  const bool same_robots = config.robots.size() == robots_.size() && std::all_of(config.robots.begin(), config.robots.end(), [&](const RobotConfig& next) {
    return std::any_of(robots_.begin(), robots_.end(), [&](const RobotConfig& now) { return now.name == next.name && now.object == next.object && now.same_build(next); });
  });
  if (!same_robots) throw i18n::Error("srf-simulator.world.while_running_robots_cannot_be");
  seed_ = next_seed;
  for (const auto& name : gone) remove(find(name)), rebuild = true;  // 부모와 함께 이미 치워졌으면 아무 일도 없다
  path_ = config.path, lighting_ = config.lighting;
  if (gravity_ != config.gravity) {
    gravity_ = config.gravity;
    if (physics_) physics_->set_gravity(gravity_);
  }
  if (!(ground_physics_ == config.ground)) set_ground_physics(config.ground);
  for (const auto& robot : config.robots) dynamic_cast<SimulatorRobot&>(*find(robot.object)).apply(robot);
  robots_ = config.robots;
  for (const auto& object : config.objects) {
    if (auto* robot = dynamic_cast<SimulatorRobot*>(find(object.name))) rebuild = robot->apply(object) || rebuild;
    else if (auto* urdf = dynamic_cast<UrdfObject*>(find(object.name)); urdf != nullptr && !object.urdf.empty()) rebuild = urdf->apply(object) || rebuild;
    else if (!object.urdf.empty()) add(std::make_unique<UrdfObject>(object)), rebuild = true;
    else rebuild = apply_tree(object, nullptr) || rebuild;
  }
  return rebuild;
}

bool World::apply_tree(const ObjectConfig& config, Solid* parent) {
  auto* solid = dynamic_cast<Solid*>(find(parent != nullptr ? parent->name + "/" + config.name : config.name));
  if (solid == nullptr) return add_tree(config, parent), true;
  ObjectConfig own = config;
  const ObjectConfig now = solid->config();
  own.seed = settled(config.seed, now.seed, solid->name);
  if (!own.one_of.empty() && number(own, solid->name, parent) != solid->seed) {  // 다른 모양: 새로 만들고, 밀려난 자리는 이어 준다
    const bool stay = own.pose == solid->placed() && !(now.pose == own.pose);
    remove(solid);
    Solid* fresh = add_tree(own, parent);
    if (stay) fresh->put(now.pose);
    return true;
  }
  bool rebuild = solid->apply(own);
  const auto& inside = config.inside(solid->seed);
  const auto children = solid->children();
  for (auto* child : children) {  // 이 모양에 없는 것
    const std::string last = child->name.substr(child->name.rfind('/') + 1);
    if (std::none_of(inside.begin(), inside.end(), [&](const auto& one) { return one.name == last; })) remove(child), rebuild = true;
  }
  for (const auto& child : inside) rebuild = apply_tree(child, solid) || rebuild;
  return rebuild;
}

WorldConfig World::config() const {
  WorldConfig out;
  out.robots = robots_, out.seed = seed_;
  out.path = path_, out.gravity = gravity_, out.lighting = lighting_, out.ground = ground_physics_;
  // 안 적은 바닥 값의 실제: 물건 (0.6) 과 바닥 (ground_friction_) 가운데 큰 쪽이 걸린다
  if (path_.empty() && !out.ground.friction) out.ground.friction = std::max(0.6, ground_friction_);
  std::string refused;
  const auto refuse = [&](const std::string& what) { refused += (refused.empty() ? "" : ", ") + what; };
  std::map<std::string, int> used;
  const auto unique = [&](const std::string& name) {
    const int count = ++used[name];
    return count == 1 ? name : name + "_" + std::to_string(count);
  };
  for (const auto& wall : walls_) {
    if (!wall.lidar_visible) {
      refuse(i18n::text("srf-simulator.world.a_wall_the_lidar_passes", wall.center_x, wall.center_y));
      continue;
    }
    ObjectConfig object;
    object.name = unique("wall");
    object.physics = {};
    static_cast<SurfacePhysics&>(object.physics) = wall_physics_;
    object.pose = {wall.center_x, wall.center_y, 0.0, 0.0, 0.0, wall.yaw};
    object.contact_shadow = ContactShadow::None;
    SolidPart body{SolidShape::Box, 0.0, 0.0, wall.half_x, wall.half_y, 0.0, wall.height, 0.0, {0.85, 0.84, 0.80}};
    if (wall.mesh) {
      SolidPart face;
      face.shape = SolidShape::Mesh, face.mesh = wall.mesh, face.a = face.b = face.height = 0.0, face.color = body.color, face.collides = false, face.scan_mesh = true;
      body.visible = false;
      object.parts = {{"body", body}, {"face", face}};
    } else {
      object.parts = {{"", body}};
    }
    out.objects.push_back(std::move(object));
  }
  const std::function<ObjectConfig(const Solid&)> tree = [&](const Solid& solid) {
    ObjectConfig object = solid.config();
    const std::size_t shape = solid.seed % (1 + object.one_of.size());
    auto& inside = shape > 0 && object.one_of[shape - 1].own_objects ? object.one_of[shape - 1].objects : object.objects;
    inside.clear();
    for (const auto* child : solid.children()) inside.push_back(tree(*child));
    return object;
  };
  for (const auto& object : objects_) {
    if (dynamic_cast<const God*>(object.get()) != nullptr) continue;  // 끼어든 손은 세상의 것이 아니다
    if (const auto* robot = dynamic_cast<const SimulatorRobot*>(object.get())) {
      out.objects.push_back(robot->config());
      out.objects.back().name = unique(robot->name.empty() ? robot->kind() : robot->name);
    } else if (const auto* urdf = dynamic_cast<const UrdfObject*>(object.get())) {
      out.objects.push_back(urdf->config());
    } else if (const auto* solid = dynamic_cast<const Solid*>(object.get())) {
      if (solid->parent() != nullptr) continue;  // 부모 안에 적는다
      try {
        out.objects.push_back(tree(*solid));
        out.objects.back().name = unique(out.objects.back().name);
      } catch (const std::runtime_error& error) {
        refuse(error.what());
      }
    } else {
      refuse(object->kind());
    }
  }
  if (!refused.empty()) throw i18n::Error("srf-simulator.world.some_things_cannot_be_written", refused.c_str());
  return out;
}

void SimulatorRobot::apply(const RobotConfig& next) {
  if (next.physics != RobotPhysics{}) throw i18n::Error("srf-simulator.world.robots_knows_no_delays_or", next.name.c_str(), kind().c_str());
}

bool SimulatorRobot::apply(const ObjectConfig& next) {
  if (!(next.links == config_.links)) throw i18n::Error("srf-simulator.world.cannot_change_link_values_while", next.name.c_str(), kind().c_str());
  if (next.urdf != config_.urdf) throw i18n::Error("srf-simulator.world.the_urdf_of_a_robot", next.name.c_str());
  if (!(next.pose == config_.pose)) move_to({next.pose.x, next.pose.y, next.pose.yaw}, 0.0);
  config_ = next;
  return false;
}

ObjectConfig SimulatorRobot::config() const {
  if (config_.urdf.empty()) throw i18n::Error("srf-simulator.world.not_a_robot_made_from", kind().c_str());
  ObjectConfig out = config_;
  if (std::hypot(pose.x - out.pose.x, pose.y - out.pose.y) > 1e-3 || std::abs(std::remainder(pose.theta - out.pose.yaw, 6.283185307179586)) > 1e-3) {
    const auto round = [](double value) { return std::round(value * 1e6) / 1e6 + 0.0; };
    out.pose = {round(pose.x), round(pose.y), 0.0, 0.0, 0.0, round(pose.theta)};
  }
  return out;
}

void SimulatorRobot::configure(const ObjectConfig& config) {
  config_ = config;
  name = config.name;
  pose = {config.pose.x, config.pose.y, config.pose.yaw};
}

Physics& World::enable_physics(double timestep) {
  if (!physics_) {
    physics_ = std::make_unique<Physics>(timestep);
    physics_->spec()->option.gravity[2] = -gravity_;
    mjsGeom* floor = mjs_addGeom(physics_->world_body(), nullptr);
    mjs_setString(floor->name, "floor");
    floor->type = mjGEOM_PLANE;
    floor->size[0] = floor->size[1] = 50.0;
    floor->size[2] = 0.1;
    floor->friction[0] = ground_friction_;
    floor->contype = kEnvironmentContype;
    floor->conaffinity = kEnvironmentConaffinity;
    floor->group = kEnvironmentGroup;
    for (const auto& wall : walls_) add_wall_body(wall);
  }
  return *physics_;
}

void World::add_wall_body(const Wall& wall) {
  // 고정 상자 (바닥 0 ~ height). 라이다가 지나치는 턱(lidar_visible=false)은 다른 group 에 둔다
  mjsGeom* g = mjs_addGeom(physics_->world_body(), nullptr);
  g->type = mjGEOM_BOX;
  g->size[0] = wall.half_x;
  g->size[1] = wall.half_y;
  g->size[2] = wall.height / 2.0;
  g->pos[0] = wall.center_x;
  g->pos[1] = wall.center_y;
  g->pos[2] = wall.height / 2.0;
  g->quat[0] = std::cos(wall.yaw / 2.0);
  g->quat[3] = std::sin(wall.yaw / 2.0);
  g->contype = kEnvironmentContype;
  g->conaffinity = kEnvironmentConaffinity;
  g->group = wall.lidar_visible ? kEnvironmentGroup : kLowGroup;
  wall_geoms_.push_back(g);
  if (wall_physics_ != SurfacePhysics{}) physics_->set_surface_physics(g, wall_physics_);
  if (wall.mesh) {
    mjsGeom* surface = physics_->add_mesh_geom(physics_->world_body(), *wall.mesh);
    surface->pos[0] = wall.center_x, surface->pos[1] = wall.center_y;
    surface->quat[0] = g->quat[0], surface->quat[3] = g->quat[3];
    surface->group = g->group;
    g->group = kCollisionGroup;
  }
  physics_->changed();
}

void World::set_ground_physics(const SurfacePhysics& ground) {
  check(ground, "ground");
  ground_physics_ = ground;
  for (auto& object : objects_) object->apply_physics();
}

void World::set_wall_physics(const SurfacePhysics& walls) {
  check(walls, "walls");
  wall_physics_ = walls;
  for (auto* geom : wall_geoms_) physics_->set_surface_physics(geom, wall_physics_);
}

void World::add_wall(const Wall& wall) {
  walls_.push_back(wall);
  if (physics_) add_wall_body(wall);
}

WorldObject* World::add(std::unique_ptr<WorldObject> object, std::optional<srf_engine::msgs::Pose2D> pose) {
  if (pose) {
    object->pose = *pose;
  }
  object->world = this;
  WorldObject* raw = object.get();
  objects_.push_back(std::move(object));
  return raw;
}

void World::step(double dt) {
  if (dt <= 0.0) {
    return;
  }
  time_ += dt;
  for (std::size_t i = 0; i < objects_.size(); ++i) objects_[i]->tick(time_, dt);  // tick 이 물건을 더할 수 있다 (GOD 모드의 떨어뜨리기)
  if (physics_) {
    physics_->step(dt);
    for (auto& object : objects_) object->sync(*physics_);
    after_step();
    return;
  }
  resolve_objects(dt);
  resolve_walls();
  after_step();
}

double World::ray_distance(double x, double y, double angle, double height) const {
  const double dx = std::cos(angle);
  const double dy = std::sin(angle);
  if (physics_) {  // 실제 3D 형상: 그 높이의 수평 광선이 처음 닿는 것 (로봇 자기 몸·라이다 아래 턱은 뺀다)
    return physics_->ray({x, y, height}, {dx, dy, 0.0}, {1, 0, 0, 0, 0, 0});
  }
  double best = std::numeric_limits<double>::infinity();
  for (const auto& wall : walls_) {
    if (!wall.lidar_visible) continue;
    best = std::min(best, ray_hit_box(wall, x, y, dx, dy));
  }
  for (const auto& object : objects_) {
    if (!object->held && !object->on_robot && object->radius > 0.0 &&
        object->z <= height && object->z + object->height > height) {
      best = std::min(best, ray_hit_circle(object->pose.x, object->pose.y, object->radius, x, y, dx, dy));
    }
  }
  return best;
}

void World::ray_distances(double x, double y, const std::vector<double>& angles, double height,
                          std::vector<float>& out) const {
  out.resize(angles.size());
  for (std::size_t i = 0; i < angles.size(); ++i) {
    out[i] = static_cast<float>(ray_distance(x, y, angles[i], height));
  }
}

std::pair<double, double> World::push_out(double x, double y, double radius, double bottom) const {
  for (int iteration = 0; iteration < 4; ++iteration) {
    for (const auto& wall : walls_) {
      if (wall.height <= bottom) continue;  // 떠 있는 것 (드론) 은 자기 아랫면보다 낮은 벽을 넘어간다
      if (const auto hit = circle_vs_box(wall, x, y, radius); hit) {
        x += hit->nx * hit->depth;
        y += hit->ny * hit->depth;
      }
    }
  }
  return {x, y};
}

double World::friction_with_ground(const WorldObject& object) const {
  return std::sqrt(object.friction * ground_friction_);
}

void World::resolve_objects(double dt) {
  // movable 객체(퍽)가 미끄러진다: 벽/서로/로봇에 막힌 만큼만 실제 속도가 된다.
  for (auto& object : objects_) {
    if (!object->movable || object->is_static || object->held || object->on_robot) {
      continue;
    }
    const double vx = object->velocity.first;
    const double vy = object->velocity.second;
    if (vx == 0.0 && vy == 0.0) {
      continue;
    }
    const double nx = object->pose.x + vx * dt;
    const double ny = object->pose.y + vy * dt;
    const auto [px, py] = push_out(nx, ny, object->radius);
    const double moved_x = px - object->pose.x;
    const double moved_y = py - object->pose.y;
    object->pose.x = px;
    object->pose.y = py;
    const double speed = std::hypot(moved_x, moved_y) / dt;
    if (speed <= 1e-9) {
      object->velocity = {0.0, 0.0};
      continue;
    }
    const double slowed = std::max(0.0, speed - friction_with_ground(*object) * gravity_ * dt) / speed;
    object->velocity = {moved_x / dt * slowed, moved_y / dt * slowed};
  }

  // 원 충돌: 로봇(비 movable)은 밀리지 않고, movable 쪽이 밀린다.
  for (std::size_t i = 0; i < objects_.size(); ++i) {
    for (std::size_t j = i + 1; j < objects_.size(); ++j) {
      WorldObject& a = *objects_[i];
      WorldObject& b = *objects_[j];
      if (a.radius <= 0.0 || b.radius <= 0.0 || a.is_static || b.is_static ||
          a.held || b.held || a.on_robot || b.on_robot ||
          (!a.movable && !b.movable)) {
        continue;
      }
      const double dx = b.pose.x - a.pose.x;
      const double dy = b.pose.y - a.pose.y;
      const double distance = std::hypot(dx, dy);
      const double gap = a.radius + b.radius;
      if (distance >= gap) {
        continue;
      }
      const double nx = distance > 1e-9 ? dx / distance : 1.0;
      const double ny = distance > 1e-9 ? dy / distance : 0.0;
      const double overlap = gap - distance;
      const double share_a = !a.movable ? 0.0 : (b.movable ? b.mass / (a.mass + b.mass) : 1.0);
      const double share_b = 1.0 - share_a;
      const auto [ax, ay] = a.movable ? push_out(a.pose.x - nx * overlap * share_a, a.pose.y - ny * overlap * share_a, a.radius)
                                      : std::pair<double, double>{a.pose.x, a.pose.y};
      const auto [bx, by] = b.movable ? push_out(b.pose.x + nx * overlap * share_b, b.pose.y + ny * overlap * share_b, b.radius)
                                      : std::pair<double, double>{b.pose.x, b.pose.y};
      if (a.movable) {
        a.pose.x = ax;
        a.pose.y = ay;
      }
      if (b.movable) {
        b.pose.x = bx;
        b.pose.y = by;
      }
    }
  }
}

void World::resolve_walls() {
  for (auto& object : objects_) {
    if (!object->is_static && !object->held && !object->on_robot &&
        object->radius > 0.0) {
      const auto [x, y] = push_out(object->pose.x, object->pose.y, object->radius, object->z);
      object->pose.x = x;
      object->pose.y = y;
    }
  }
}

}  // namespace srf_simulator
