#include "stage.hpp"

#include <QEvent>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "srf_engine/math.hpp"
#include "srf_engine/util/i18n.hpp"
#include "srf_engine/util/yaml.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/robots/arm_robot.hpp"
#include "srf_simulator/scene/gpu_scene_view.hpp"

namespace srf_simulator::editor {

using srf_engine::Json;
using srf_engine::math::compose;
using srf_engine::math::inverse;

namespace {
render::Lighting lighting(const LightingConfig& light) {
  render::Lighting out;
  // 보통 빛은 어두운 제품 사진에 맞춘 것이라 칠한 면이 하얗게 난다 (data/worlds/room.yaml)
  out.key *= 0.6F, out.fill *= 0.6F;
  for (auto* color : {&out.sky, &out.ground}) for (auto& value : *color) value *= 0.6F;
  if (light.key) out.key = static_cast<float>(*light.key);
  if (light.fill) out.fill = static_cast<float>(*light.fill);
  const auto direction = [](const auto& from, render::Vec3& to) { if (from) to = {(*from)[0], (*from)[1], (*from)[2]}; };
  const auto color = [](const auto& from, render::Color& to) { if (from) to = {static_cast<float>((*from)[0]), static_cast<float>((*from)[1]), static_cast<float>((*from)[2])}; };
  direction(light.key_direction, out.key_direction), direction(light.fill_direction, out.fill_direction);
  color(light.sky, out.sky), color(light.ground, out.ground), color(light.background, out.background);
  return out;
}

double rounded(double value) { return std::round(value * 1e4) / 1e4; }  // 0.1 mm

const ObjectConfig* child_of(const std::vector<ObjectConfig>& objects, const std::string& name) {
  const auto found = std::find_if(objects.begin(), objects.end(), [&](const auto& object) { return object.name == name; });
  return found == objects.end() ? nullptr : &*found;
}

// 좌표계: 빨강 x · 초록 y · 파랑 z
void add_axes(double length, std::vector<render::Instance>& out, std::vector<SharedScene::Label>& labels) {
  const double radius = length * 0.006, head = length * 0.08;
  const render::Pose along[3] = {render::Pose::axis_angle({0, 1, 0}, M_PI / 2), render::Pose::axis_angle({1, 0, 0}, -M_PI / 2), {}};
  const render::Color colors[3] = {{0.86F, 0.16F, 0.16F}, {0.13F, 0.62F, 0.2F}, {0.16F, 0.36F, 0.9F}};
  const char* names[3] = {"x", "y", "z"};
  for (int i = 0; i < 3; ++i) {
    render::Material material;
    material.color = colors[i], material.emissive = 1.0F;
    out.push_back({render::make_cylinder(radius, length, 12), along[i] * render::Pose::translation(0, 0, length / 2), material});
    out.push_back({render::make_frustum(radius * 3.2, 0.0, head, 16), along[i] * render::Pose::translation(0, 0, length + head / 2), material});
    labels.push_back({(along[i] * render::Pose::translation(0, 0, length + head * 2.0)).t, names[i]});
  }
}
}  // namespace

Stage::Stage(Documents& documents, srf_engine::Node& node, Kind kind, QWidget* parent) : QWidget(parent), documents_(documents), kind_(kind) {
  scene_.view_distance = 3.5;
  auto* column = new QVBoxLayout(this);
  column->setContentsMargins(0, 0, 0, 0);
  auto* view = make_scene_view(scene_, snapshots_, node, "cmd_vel", this);
  view->installEventFilter(this);
  column->addWidget(view);

  reload_.setSingleShot(true);
  reload_.setInterval(15);
  connect(&reload_, &QTimer::timeout, this, &Stage::reload);
  connect(&documents_, &Documents::changed, this, [this] { if (!path_.empty() && !reload_.isActive()) reload_.start(); });
  connect(&documents_, &Documents::moved, this, [this](const QString& from, const QString& to) { if (from.toStdString() == path_) path_ = to.toStdString(); });

  scene_.edits.select = [this](int id, const render::Vec3& at) {
    if (place_) {
      const auto done = std::exchange(place_, nullptr);
      unsetCursor();
      return done({rounded(at.x), rounded(at.y), std::max(0.0, rounded(at.z))});
    }
    selected_ = id > 0 ? targets_[static_cast<std::size_t>(id - 1)].at : Keys{};
    show_scene();
    emit selected(selected_);
  };
  scene_.edits.selected = [this](int id) { return !place_ && id > 0 && !selected_.empty() && targets_[static_cast<std::size_t>(id - 1)].at == selected_; };
  scene_.edits.place = [this](int id) { return place_of(id); };
  scene_.edits.move = [this](int id, double x, double y) { drag(id, x, y, {}, {}); };
  scene_.edits.lift = [this](int id, double z, bool hold) { if (hold) drag(id, {}, {}, z, {}); };
  scene_.edits.rotate = [this](int id, double yaw) { drag(id, {}, {}, {}, yaw); };
}

void Stage::show_document(const std::string& path) {
  path_ = path;
  selected_.clear();
  world_.reset();
  look_ = true;
  reload();
}

void Stage::select(const Keys& at) {
  if (at == selected_) return;
  selected_ = at;
  show_scene();
}

void Stage::set_shape(std::uint32_t seed) {
  shape_ = seed;
  reload();
}

void Stage::ask_place(std::function<void(const render::Vec3&)> done) {
  place_ = std::move(done);
  if (place_) setCursor(Qt::CrossCursor);
  else unsetCursor();
}

int Stage::target(const Keys& at, const ObjectPose& pose, const srf_engine::msgs::Transform& parent) {
  targets_.push_back({at, pose, parent});
  return static_cast<int>(targets_.size());
}

render::Vec3 Stage::place_of(int id) const {
  const Target& target = targets_[static_cast<std::size_t>(id - 1)];
  const auto at = compose(target.parent, transform_of(target.pose)).translation;
  return {at.x, at.y, at.z};
}

void Stage::drag(int id, std::optional<double> x, std::optional<double> y, std::optional<double> z, std::optional<double> yaw) {
  const Target& target = targets_[static_cast<std::size_t>(id - 1)];
  if (!dragged_ || dragged_->id != id) {
    Json pose = Documents::at(documents_.written(path_), target.at)["pose"];
    dragged_ = Dragged{id, target.pose, pose.is_object() ? pose : Json::object()};
  }
  const auto now = compose(target.parent, transform_of(dragged_->pose)).translation;
  srf_engine::msgs::Transform goal;
  goal.translation = {x.value_or(now.x), y.value_or(now.y), z.value_or(now.z)};
  goal.rotation = {0, 0, 0, 1};
  const auto local = compose(inverse(target.parent), goal).translation;
  auto& [_, pose, written] = *dragged_;
  if (x || y) written["x"] = pose.x = rounded(local.x), written["y"] = pose.y = rounded(local.y);
  if (z) written["z"] = pose.z = rounded(local.z);
  if (yaw) {
    const auto up = target.parent.rotation;
    written["yaw"] = pose.yaw = rounded(*yaw - std::atan2(2.0 * (up.w * up.z + up.x * up.y), 1.0 - 2.0 * (up.y * up.y + up.z * up.z)));
  }
  show_scene();
}

bool Stage::eventFilter(QObject*, QEvent* event) {
  if (event->type() != QEvent::MouseButtonRelease || !dragged_) return false;
  const Dragged done = *dragged_;
  Keys at = targets_[static_cast<std::size_t>(done.id - 1)].at;
  at.push_back("pose");
  try {
    documents_.set(path_, at, done.written);
  } catch (const std::exception& error) {
    dragged_.reset();
    show_scene();
    emit failed(QString::fromStdString(srf_engine::i18n::local_message(error)));
  }
  return false;  // 화면도 놓은 것을 안다
}

void Stage::reload() {
  try {
    WorldConfig next;
    if (kind_ == Kind::World) {
      next = WorldConfig::load(path_, documents_.packages(), documents_.texts());
    } else {
      Texts texts = documents_.texts();
      if (documents_.effective(path_).contains("joint")) {  // 다른 물건 안에 들어가는 것 (서랍): 여기서는 관절 없이 혼자 보인다
        const Json written = documents_.written(path_);
        Json alone = Json::object();
        for (const auto& [key, value] : written.as_object()) if (key != "joint") alone[key] = value;
        if (written.contains("extends")) alone["joint"] = Json();
        texts[path_] = srf_engine::yaml::update(documents_.text(path_), alone);
      }
      ObjectConfig object = ObjectConfig::load(path_, documents_.packages(), texts);
      shapes_ = 1 + static_cast<int>(object.one_of.size());
      shape_ = shapes_ > 1 ? shape_ % static_cast<std::uint32_t>(shapes_) : 0;
      object.name = "object";
      object.pose = {};
      if (shapes_ > 1) object.seed = Seed{shape_, false};
      next.objects.push_back(std::move(object));
    }
    auto world = std::make_unique<World>(next, robots::make_robot);
    config_ = std::move(next);
    world_ = std::move(world);
  } catch (const std::exception& error) {
    emit failed(QString::fromStdString(srf_engine::i18n::local_message(error)));
    return;
  }
  draw();
  emit failed({});
  emit loaded();
}

void Stage::draw() {
  if (!world_) return;
  dragged_.reset();
  targets_.clear();
  instances_.clear();
  overhead_.clear();
  std::vector<RobotVisual> visuals;
  const std::size_t inner = kind_ == Kind::Object ? 1 : 0;  // 물건 문서: 이름의 첫 조각 "object" 는 문서 자신이다
  for (const auto& object : world_->objects()) {
    Keys names;
    for (std::size_t from = 0; from <= object->name.size();) {
      const auto slash = std::min(object->name.find('/', from), object->name.size());
      names.push_back(object->name.substr(from, slash - from));
      from = slash + 1;
    }
    if (names.empty()) continue;
    const ObjectConfig* config = child_of(config_.objects, names[0]);
    if (config == nullptr) continue;
    Keys at;
    if (inner == 0) at = {"objects", names[0]};
    ObjectPose placed = config->pose;
    if (!config->urdf.empty()) {
      auto& mesh = robots_[config->urdf];
      if (!mesh) mesh = std::make_shared<render::RobotMesh>(config->urdf, config->packages), mesh->hide_link("end_effector_link");
      const std::size_t first = instances_.size();
      const auto* robot = dynamic_cast<const SimulatorRobot*>(object.get());
      mesh->add_instances(object->pose, robot != nullptr ? robot->state().joints : std::map<std::string, double>{}, instances_);
      const int id = kind_ == Kind::World ? target(at, placed, transform_of({})) : -1;
      for (std::size_t i = first; i < instances_.size(); ++i) instances_[i].id = id, instances_[i].pose.t.z += placed.z;
      continue;
    }
    visuals.clear();
    object->visuals(visuals);
    if (kind_ == Kind::World) {  // 월드에서는 놓은 물건 통째로
      render::add_visual_instances(visuals, target(at, placed, transform_of({})), instances_, &overhead_);
      continue;
    }
    const ObjectConfig* chosen = config;
    for (std::size_t i = inner; i < names.size() && chosen != nullptr; ++i) {
      at.insert(at.end(), {"objects", names[i]});
      chosen = child_of(chosen->objects, names[i]);
    }
    const auto* solid = dynamic_cast<const Solid*>(object.get());
    if (chosen == nullptr || solid == nullptr) continue;
    srf_engine::msgs::Transform own;
    own.translation = {object->pose.x, object->pose.y, object->z};
    own.rotation = object->is_static ? srf_engine::math::from_yaw(object->pose.theta)
                                     : srf_engine::msgs::Quaternion{object->orientation[1], object->orientation[2], object->orientation[3], object->orientation[0]};
    const ObjectConfig& shape = chosen->shape(solid->seed);
    if (&shape != chosen) at.insert(at.end(), {"one_of", shape.name});
    // 조각 = (접촉 그림자) + 보이는 부품들 차례로 + (벨트 이음매)
    std::size_t next = 0;
    while (next < visuals.size() && visuals[next].decal) ++next;
    render::add_visual_instances({visuals.begin(), visuals.begin() + static_cast<std::ptrdiff_t>(next)}, -1, instances_, &overhead_);
    for (const auto& [name, part] : shape.parts) {
      if (!part.visible || next >= visuals.size()) continue;
      Keys part_at = at;
      if (!name.empty()) part_at.insert(part_at.end(), {"parts", name});
      int id = -1;
      if (!name.empty()) id = target(part_at, {part.x, part.y, part.z0, 0.0, part.pitch, part.yaw}, own);
      else if (chosen != config)  // 모양을 바로 적은 안의 물건: 그 물건이 움직인다
        id = target(at, chosen->pose, compose(own, inverse(compose(transform_of(chosen->pose), chosen->joint ? motion(*chosen->joint) : transform_of({})))));
      render::add_visual_instances({visuals[next]}, id, instances_, nullptr);
      ++next;
    }
    render::add_visual_instances({visuals.begin() + static_cast<std::ptrdiff_t>(next), visuals.end()}, -1, instances_, &overhead_);
  }

  if (look_) {  // 다 보이게: 꼭짓점의 상자
    render::Vec3 low{1e9, 1e9, 1e9}, high{-1e9, -1e9, -1e9};
    for (const auto& instance : instances_) {
      if (!instance.mesh) continue;
      for (const auto& triangle : instance.mesh->positions) {
        for (const auto& corner : triangle) {
          const render::Vec3 p = instance.pose.apply({corner.x, corner.y, corner.z});
          low = {std::min(low.x, p.x), std::min(low.y, p.y), std::min(low.z, p.z)};
          high = {std::max(high.x, p.x), std::max(high.y, p.y), std::max(high.z, p.z)};
        }
      }
    }
    const bool empty = high.x < low.x;
    if (!empty) span_ = std::max(0.03, std::hypot(high.x - low.x, high.y - low.y, high.z - low.z));
    std::lock_guard<std::mutex> lock(scene_.mutex);
    scene_.look = empty ? SharedScene::Look{{0.0, 0.0, 0.3}, 3.0} : SharedScene::Look{{(low.x + high.x) / 2, (low.y + high.y) / 2, (low.z + high.z) / 2}, std::min(40.0, span_ * (kind_ == Kind::World ? 1.15 : 1.5))};
    look_ = false;
  }
  show_scene();
}

void Stage::show_scene() {
  std::vector<render::Instance> shown = instances_, overhead = overhead_;
  const auto inside = [this](int id, const Keys& at) {  // 그것이거나 그 안의 것
    if (id < 1 || at.empty()) return false;
    const Keys& own = targets_[static_cast<std::size_t>(id - 1)].at;
    return own.size() >= at.size() && std::equal(at.begin(), at.end(), own.begin());
  };
  render::Pose moved;
  Keys moving;
  if (dragged_) {
    const Target& target = targets_[static_cast<std::size_t>(dragged_->id - 1)];
    moving = target.at;
    const auto change = compose(compose(target.parent, transform_of(dragged_->pose)), inverse(compose(target.parent, transform_of(target.pose))));
    const auto& q = change.rotation;
    const double sine = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
    moved = render::Pose::translation(change.translation.x, change.translation.y, change.translation.z);
    if (sine > 1e-9) moved = moved * render::Pose::axis_angle({q.x / sine, q.y / sine, q.z / sine}, 2.0 * std::atan2(sine, q.w));
  }
  for (auto* list : {&shown, &overhead}) {
    for (auto& instance : *list) {
      if (inside(instance.id, moving)) instance.pose = moved * instance.pose;
      if (!inside(instance.id, selected_)) continue;
      auto& color = instance.material.color;
      color = {color[0] * 0.5F + 0.05F, color[1] * 0.5F + 0.25F, color[2] * 0.5F + 0.6F};
      instance.material.emissive = std::max(instance.material.emissive, 0.35F);
    }
  }
  std::vector<SharedScene::Label> labels;
  add_axes(kind_ == Kind::World ? 1.0 : span_ * 0.45, shown, labels);

  std::lock_guard<std::mutex> lock(scene_.mutex);
  scene_.instances = std::move(shown);
  scene_.overhead = std::move(overhead);
  scene_.labels = std::move(labels);
  scene_.lighting = lighting(config_.lighting);
}

void Stage::look_at_all() {
  look_ = true;
  draw();
}

}  // namespace srf_simulator::editor
