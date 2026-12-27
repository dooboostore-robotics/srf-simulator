#include "stage.hpp"

#include <QDragEnterEvent>
#include <QMimeData>
#include <QMouseEvent>
#include <QUrl>
#include <QVBoxLayout>

#include <algorithm>
#include <chrono>
#include <cmath>

#include "fields.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/util/i18n.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/mounts/drive_mount.hpp"
#include "srf_simulator/robots/arm_robot.hpp"
#include "srf_simulator/robots/flying_robot.hpp"
#include "srf_simulator/scene/gpu_scene_view.hpp"
#include "srf_simulator/scene/scene_pick.hpp"
#ifdef SRF_SIMULATOR_USD
#include "srf_simulator/usd/usd_import.hpp"
#endif

namespace srf_simulator::editor {

using srf_engine::Json;
using srf_engine::math::compose;
using srf_engine::math::inverse;

namespace {
render::Instance piece(std::shared_ptr<const render::Mesh> mesh, const render::Pose& pose, const render::Material& material) {
  render::Instance out;
  out.mesh = std::move(mesh), out.pose = pose, out.material = material;
  return out;
}

double rounded(double value) { return std::round(value * 1e4) / 1e4 + 0.0; }  // + 0.0: -0 을 0 으로  // 0.1 mm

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
    out.push_back(piece(render::make_cylinder(radius, length, 12), along[i] * render::Pose::translation(0, 0, length / 2), material));
    out.push_back(piece(render::make_frustum(radius * 3.2, 0.0, head, 16), along[i] * render::Pose::translation(0, 0, length + head / 2), material));
    labels.push_back({(along[i] * render::Pose::translation(0, 0, length + head * 2.0)).t, names[i]});
  }
}

Keys names_of(const std::string& path) {  // desk/drawer → {desk, drawer}
  Keys out;
  for (std::size_t from = 0; from <= path.size();) {
    const auto slash = std::min(path.find('/', from), path.size());
    out.push_back(path.substr(from, slash - from));
    from = slash + 1;
  }
  return out;
}
}  // namespace

Stage::Stage(Documents& documents, srf_engine::Node& node, Kind kind, QWidget* parent) : QWidget(parent), documents_(documents), kind_(kind) {
  scene_.view_distance = 3.5;
  auto* column = new QVBoxLayout(this);
  column->setContentsMargins(0, 0, 0, 0);
  auto* view = make_scene_view(scene_, snapshots_, node, "cmd_vel", this);
  view->setMouseTracking(true);  // 가리킨 손잡이를 밝힌다
  view->setAcceptDrops(true);
  view->installEventFilter(this);
  column->addWidget(view);

  reload_.setSingleShot(true);
  reload_.setInterval(15);
  connect(&reload_, &QTimer::timeout, this, [this] { if (!play_) (void)reload(); });  // 도는 동안 바뀐 것은 멈출 때 읽는다
  playing_.setInterval(16);
  connect(&playing_, &QTimer::timeout, this, &Stage::show_play);
  connect(&documents_, &Documents::changed, this, [this] { if (!path_.empty() && !reload_.isActive()) reload_.start(); });
  connect(&documents_, &Documents::moved, this, [this](const QString& from, const QString& to) { if (from.toStdString() == path_) path_ = to.toStdString(); });

  scene_.edits.select = [this](int id, const render::Vec3&) {
    select(id > 0 ? targets_[static_cast<std::size_t>(id - 1)].at : Keys{});
    emit selected(selected_);
  };
  scene_.edits.grabs = [this](int id) {  // 고른 것과, 월드의 움직이는 물건 · 로봇. 벽 · 바닥은 먼저 골라야 끌린다 (둘러보다가 옮기지 않게)
    if (id < 1) return false;
    if (play_) return !played_object(id)->is_static;
    const Keys& at = targets_[static_cast<std::size_t>(id - 1)].at;
    if (at == selected_) return true;
    const Json object = kind_ == Kind::World ? Documents::at(documents_.effective(path_), at) : Json();
    return object["body_type"].as_string() == "dynamic" || stands_on_floor(object);
  };
  scene_.edits.liftable = [this](int id) { return !play_ && id > 0 && !stands_on_floor(Documents::at(documents_.effective(path_), targets_[static_cast<std::size_t>(id - 1)].at)); };
  scene_.edits.place = [this](int id) {
    if (play_) {
      std::size_t index = 0;
      (void)played_object(id, &index);
      return index < play_->places.size() ? play_->places[index] : render::Vec3{};
    }
    const auto at = place_of(id).translation;
    return render::Vec3{at.x, at.y, at.z};
  };
  scene_.edits.handles = [this]() -> std::optional<SceneEdits::Handles> {
    if (selected_.empty() || coming_at_ || play_) return std::nullopt;
    for (std::size_t i = 0; i < targets_.size(); ++i) {
      if (targets_[i].at != selected_) continue;
      const auto at = place_of(static_cast<int>(i) + 1);
      SceneEdits::Handles out{static_cast<int>(i) + 1, {at.translation.x, at.translation.y, at.translation.z}, {}, {}};
      const Json written = Documents::at(documents_.effective(path_), selected_);
      const Target& target = targets_[i];
      const ObjectPose now = dragged_ && dragged_->id == out.id ? dragged_->pose : target.pose;
      const auto axis = [&](double pitch, double yaw, const srf_engine::msgs::Vector3& own) {  // 고리 하나 = 파일의 숫자 하나 (yaw, 그다음 pitch, 그다음 roll 로 돈다)
        const auto turned = srf_engine::math::rotate(target.parent.rotation, srf_engine::math::rotate(srf_engine::math::from_rpy(0.0, pitch, yaw), own));
        return render::Vec3{turned.x, turned.y, turned.z};
      };
      out.axes[2] = axis(0.0, 0.0, {0, 0, 1});
      const bool part = selected_.size() > 1 && selected_[selected_.size() - 2] == "parts";  // 부품에는 roll 이 없다
      const bool tilts = part || (written["body_type"].as_string() == "dynamic" && !stands_on_floor(written));  // 고정 물건은 yaw 로만 돈다 (ObjectConfig)
      if (tilts) out.axes[1] = axis(0.0, now.yaw, {0, 1, 0});
      if (tilts && !part) out.axes[0] = axis(now.pitch, now.yaw, {1, 0, 0});
      if (!stands_on_floor(written)) out.scale = dragged_ && dragged_->scale ? *dragged_->scale : written["scale"].is_number() ? written["scale"].as_double() : 1.0;  // 로봇은 제 크기 그대로
      return out;
    }
    return std::nullopt;
  };
  scene_.edits.move = [this](int id, double x, double y) {
    if (!play_) return drag(id, x, y, {}, {});
    play_->runner->post([object = played_object(id), x, y](World&) { object->move_to({x, y, object->pose.theta}, object->z); });
  };
  scene_.teleop = [this](const srf_engine::msgs::Twist& twist) { drive(twist); };
  scene_.edits.lift = [this](int id, double z, bool hold) { if (hold) drag(id, {}, {}, z, {}); };
  scene_.edits.rotate = [this](int id, double yaw) { if (!play_) drag(id, {}, {}, {}, yaw); };
  scene_.edits.turn = [this](int id, int axis, double by) { turn(id, axis, by); };
  scene_.edits.resize = [this](int id, double by) { resize(id, by); };
}

void Stage::show_document(const std::string& path) {
  stop();
  path_ = path;
  selected_.clear();
  world_.reset();
  look_ = true;
  (void)reload();
}

void Stage::select(const Keys& at) {
  if (at == selected_) return;
  selected_ = at;
  show_scene();
}

void Stage::set_shape(std::uint32_t seed) {
  shape_ = seed;
  (void)reload();
}

void Stage::set_grid(bool on) {
  grid_.clear();
  render::Material line;
  line.color = {0.42F, 0.44F, 0.47F}, line.emissive = 1.0F;
  if (on) {
    const auto along = render::make_box(40.0, 0.018, 0.001), across = render::make_box(0.018, 40.0, 0.001);
    for (int i = -20; i <= 20; ++i) {
      grid_.push_back(piece(along, render::Pose::translation(0, i, 0), line));
      grid_.push_back(piece(across, render::Pose::translation(i, 0, 0), line));
    }
  }
  show_scene();
}

int Stage::target(const Keys& at, const ObjectPose& pose, const srf_engine::msgs::Transform& parent, double scale) {
  targets_.push_back({at, pose, parent, scale});
  return static_cast<int>(targets_.size());
}

srf_engine::msgs::Transform Stage::place_of(int id) const {
  const Target& target = targets_[static_cast<std::size_t>(id - 1)];
  return compose(target.parent, transform_of(dragged_ && dragged_->id == id ? dragged_->pose : target.pose));
}

bool Stage::inside(int id, const Keys& at) const {
  if (id < 1 || at.empty()) return false;
  const Keys& own = targets_[static_cast<std::size_t>(id - 1)].at;
  return own.size() >= at.size() && std::equal(at.begin(), at.end(), own.begin());
}

std::pair<Keys, render::Vec3> Stage::under(const QPointF& at) const {
  const auto camera = scene_.camera();
  if (const auto surface = pick_surface(instances_, camera, at.x(), at.y())) return {targets_[static_cast<std::size_t>(surface->first - 1)].at, surface->second};
  const auto ground = ground_point(camera, at.x(), at.y());
  return {{}, ground ? render::Vec3{ground->first, ground->second, 0.0} : render::Vec3{}};
}

render::Vec3 Stage::landing(const QPointF& at) const {
  render::Vec3 here = under(at).second;
  const render::Vec3 near = under(at + QPointF(0, 4)).second;  // 조금 아래 화소와 높이가 다르면 눕지 않은 면 (벽 옆면): 그 밑 바닥에
  if (std::fabs(here.z - near.z) > 0.3 * std::hypot(here.x - near.x, here.y - near.y)) here.z = 0.0;
  return here;
}

render::Vec3 Stage::middle() const { return landing({width() / 2.0, height() / 2.0}); }

void Stage::drag(int id, std::optional<double> x, std::optional<double> y, std::optional<double> z, std::optional<double> yaw) {
  const Target& target = targets_[static_cast<std::size_t>(id - 1)];
  if (!dragged_ || dragged_->id != id) {
    const Json pose = Documents::at(documents_.written(path_), target.at)["pose"];
    dragged_ = Dragged{id, target.pose, pose.is_object() ? pose : Json::object()};
  }
  const auto now = place_of(id).translation;
  if (snap_) {  // 움직인 축만 맞춘다
    const auto fit = [](std::optional<double>& value, double old, double step) { if (value && std::fabs(*value - old) > 1e-9) value = std::round(*value / step) * step; };
    fit(x, now.x, 0.05), fit(y, now.y, 0.05), fit(z, now.z, 0.05), fit(yaw, 1e9, M_PI / 12.0);
  }
  srf_engine::msgs::Transform goal;
  goal.translation = {x.value_or(now.x), y.value_or(now.y), z.value_or(now.z)};
  goal.rotation = {0, 0, 0, 1};
  const auto local = compose(inverse(target.parent), goal).translation;
  auto& pose = dragged_->pose;
  auto& written = dragged_->written;
  const auto put = [&](const char* key, double& place, double value) { written[key] = rounded(value / target.scale), place = value; };
  if (x || y) put("x", pose.x, local.x), put("y", pose.y, local.y);
  if (z) put("z", pose.z, local.z);
  if (yaw) written["yaw"] = pose.yaw = rounded(std::remainder(*yaw - srf_engine::math::yaw_of(target.parent.rotation), 2.0 * M_PI));
  show_scene();
}

void Stage::turn(int id, int axis, double by) {
  const Target& target = targets_[static_cast<std::size_t>(id - 1)];
  const Json pose = Documents::at(documents_.written(path_), target.at)["pose"];
  dragged_ = Dragged{id, target.pose, pose.is_object() ? pose : Json::object()};
  double& angle = axis == 0 ? dragged_->pose.roll : axis == 1 ? dragged_->pose.pitch : dragged_->pose.yaw;
  angle = std::remainder(angle + by, 2.0 * M_PI);
  const double step = (snap_ ? 15.0 : 0.1) * M_PI / 180.0;
  angle = std::round(std::round(angle / step) * step * 1e6) / 1e6 + 0.0;
  dragged_->written[axis == 0 ? "roll" : axis == 1 ? "pitch" : "yaw"] = angle;
  show_scene();
}

void Stage::resize(int id, double by) {
  const Target& target = targets_[static_cast<std::size_t>(id - 1)];
  const Json now = Documents::at(documents_.effective(path_), target.at)["scale"];
  const double old = now.is_number() ? now.as_double() : 1.0;
  double scale = old * std::max(0.05, by);  // 가운데까지 끌어도 안 보이게 작아지지는 않는다
  scale = std::max(0.001, snap_ ? std::max(0.1, std::round(scale * 10.0) / 10.0) : std::round(scale * 1e3) / 1e3);
  dragged_ = Dragged{id, target.pose, {}, scale / old, scale};
  show_scene();
}

void Stage::finish_drag() {
  if (!dragged_) return;
  const Dragged done = *dragged_;
  Keys at = targets_[static_cast<std::size_t>(done.id - 1)].at;
  at.push_back(done.scale ? "scale" : "pose");
  try {
    documents_.set(path_, at, done.scale ? Json(*done.scale) : done.written);  // 다시 읽을 때 (draw) 끈 것이 풀린다
  } catch (const std::exception& error) {
    dragged_.reset();
    show_scene();
    emit failed(QString::fromStdString(srf_engine::i18n::local_message(error)));
  }
}

namespace {
QString file_of(const QMimeData* mime) {
  if (mime->hasFormat(kFileMime)) return QString::fromUtf8(mime->data(kFileMime));
  const auto urls = mime->urls();  // Finder · 탐색기에서
  const QString file = urls.isEmpty() ? QString() : urls.front().toLocalFile();
#ifdef SRF_SIMULATOR_USD
  if (is_usd(file.toStdString())) return file;  // 놓을 때 가져온다
#endif
  return file.endsWith(".yaml") || is_picture(file.toStdString()) ? file : QString();
}
}  // namespace

bool Stage::preview(const QString& path) {
  coming_.clear();
  try {
    const WorldConfig config = alone(documents_.open(path.toStdString()), documents_.packages(), documents_.texts());
    const World world(config);
    std::vector<render::Instance> overhead;
    for (const auto& object : world.objects()) draw_object(*object, config.objects[0], -1, robots_, coming_, overhead);
    coming_.insert(coming_.end(), overhead.begin(), overhead.end());
    return true;
  } catch (const std::exception&) {  // 월드이거나 틀린 파일: 받은 쪽이 놓을 때 말한다
    return false;
  }
}

bool Stage::eventFilter(QObject*, QEvent* event) {
  if (play_ && (event->type() == QEvent::DragEnter || event->type() == QEvent::DragMove || event->type() == QEvent::Drop)) {
    event->ignore();  // 도는 동안에는 놓지 않는다
    return true;
  }
  switch (event->type()) {
    case QEvent::MouseButtonPress:
      pressed_ = static_cast<QMouseEvent*>(event)->position();
      return false;
    case QEvent::MouseButtonRelease: {
      finish_drag();
      const auto* mouse = static_cast<QMouseEvent*>(event);
      if (!play_ && mouse->button() == Qt::RightButton && (mouse->position() - pressed_).manhattanLength() < 5.0) {
        select(under(mouse->position()).first);
        emit selected(selected_);
        QMetaObject::invokeMethod(this, [this, at = mouse->globalPosition().toPoint()] { emit menu_wanted(selected_, at); }, Qt::QueuedConnection);
      }
      return false;  // 화면도 놓은 것을 안다
    }
    case QEvent::MouseButtonDblClick: {
      const Keys at = under(static_cast<QMouseEvent*>(event)->position()).first;
      if (!at.empty()) QMetaObject::invokeMethod(this, [this, at] { emit activated(at); }, Qt::QueuedConnection);
      return true;
    }
    case QEvent::DragEnter: {
      auto* drag = static_cast<QDragEnterEvent*>(event);
      const QString path = file_of(drag->mimeData());
      if (path.isEmpty()) return true;
      coming_.clear();
      if (path.endsWith(".yaml")) (void)preview(path);
      drag->setDropAction(Qt::CopyAction);
      drag->accept();
      return true;
    }
    case QEvent::DragMove: {
      auto* drag = static_cast<QDragMoveEvent*>(event);
      coming_at_ = landing(drag->position());
      show_scene();
      drag->setDropAction(Qt::CopyAction);
      drag->accept();
      return true;
    }
    case QEvent::DragLeave:
      coming_at_.reset();
      show_scene();
      return true;
    case QEvent::Drop: {
      auto* drop = static_cast<QDropEvent*>(event);
      const render::Vec3 at = landing(drop->position());
      coming_at_.reset();
      show_scene();
      drop->setDropAction(Qt::CopyAction);
      drop->accept();
      const QString path = file_of(drop->mimeData());
      if (is_picture(path.toStdString())) {
        QMetaObject::invokeMethod(this, [this, path, on = shape_under(drop->position())] { emit painted(path, on); }, Qt::QueuedConnection);
        return true;
      }
      QMetaObject::invokeMethod(this, [this, path, at] { emit dropped(path, rounded(at.x), rounded(at.y), std::max(0.0, rounded(at.z))); }, Qt::QueuedConnection);
      return true;
    }
    default: return false;
  }
}

bool Stage::reload() {
  try {
    WorldConfig next;
    if (kind_ == Kind::World) {
      next = WorldConfig::load(path_, documents_.packages(), documents_.texts());
    } else {
      next = alone(path_, documents_.packages(), documents_.texts());
      shapes_ = 1 + static_cast<int>(next.objects[0].one_of.size());
      shape_ = shapes_ > 1 ? shape_ % static_cast<std::uint32_t>(shapes_) : 0;
      if (shapes_ > 1) next.objects[0].seed = Seed{shape_, false};
    }
    auto world = std::make_unique<World>(next, robots::make_robot);
    config_ = std::move(next);
    world_ = std::move(world);
  } catch (const std::exception& error) {
    dragged_.reset();
    show_scene();
    emit failed(QString::fromStdString(srf_engine::i18n::local_message(error)));
    return false;
  }
  draw();
  emit failed({});
  emit loaded();
  return true;
}

void Stage::draw() {
  if (!world_) return;
  dragged_.reset();
  targets_.clear();
  ids_.clear();
  instances_.clear();
  overhead_.clear();
  for (const auto& object : world_->objects()) {
    ids_.push_back(0);
    const Keys names = names_of(object->name);
    if (names.empty()) continue;
    const ObjectConfig* config = child_of(config_.objects, names[0]);
    if (config == nullptr) continue;
    Keys at;
    if (kind_ == Kind::World) at = {"objects", names[0]};
    ObjectPose placed = config->pose;
    if (kind_ == Kind::World || !config->urdf.empty()) {  // 월드에서는 놓은 물건 통째로
      ids_.back() = kind_ == Kind::World ? target(at, placed, transform_of({})) : -1;
      draw_object(*object, *config, ids_.back(), robots_, instances_, overhead_);
      continue;
    }
    draw_parts(*object, *config, names, at, instances_, false);
  }

  if (std::exchange(look_, false)) {
    Box box;
    for (const auto& instance : instances_) box.add(instance);
    if (!box.empty()) span_ = std::max(0.03, box.span());
    look(box);
  }
  show_scene();
}

void Stage::draw_parts(const WorldObject& object, const ObjectConfig& config, const Keys& names, Keys at, std::vector<render::Instance>& out, bool painting) {
  std::vector<RobotVisual> visuals;
  object.visuals(visuals);
  const ObjectConfig* chosen = &config;
  double scale = 1.0;
  for (std::size_t i = 1; i < names.size() && chosen != nullptr; ++i) {
    scale *= chosen->scale;
    at.insert(at.end(), {"objects", names[i]});
    chosen = child_of(chosen->objects, names[i]);
  }
  const auto* solid = dynamic_cast<const Solid*>(&object);
  if (chosen == nullptr || solid == nullptr) return;
  srf_engine::msgs::Transform own;
  own.translation = {object.pose.x, object.pose.y, object.z};
  own.rotation = object.is_static ? srf_engine::math::from_yaw(object.pose.theta)
                                   : srf_engine::msgs::Quaternion{object.orientation[1], object.orientation[2], object.orientation[3], object.orientation[0]};
  // 안의 물건이 놓이는 기준 (부모): 거꾸로 셈한다
  const auto parent = compose(own, inverse(compose(transform_of(chosen->pose), chosen->joint ? motion(*chosen->joint) : transform_of({}))));
  const int whole = chosen != &config ? target(at, chosen->pose, parent, scale) : -1;
  const ObjectConfig& shape = chosen->shape(solid->seed);
  if (&shape != chosen) at.insert(at.end(), {"one_of", shape.name});
  // 조각 = (접촉 그림자) + 보이는 부품들 차례로 + (벨트 이음매)
  std::size_t next = 0;
  while (next < visuals.size() && visuals[next].decal) ++next;
  if (!painting) render::add_visual_instances({visuals.begin(), visuals.begin() + static_cast<std::ptrdiff_t>(next)}, -1, out, &overhead_);
  for (const auto& [name, part] : shape.parts) {
    if (!part.visible || next >= visuals.size()) continue;
    Keys part_at = at;
    if (!name.empty()) part_at.insert(part_at.end(), {"parts", name});
    const int id = name.empty() && !painting ? whole : target(part_at, {part.x, part.y, part.z0, 0.0, part.pitch, part.yaw}, own, scale * chosen->scale);  // 모양을 바로 적은 안의 물건은 통째로
    if (!painting || kind_ == Kind::Object || !visuals[next].overhead) render::add_visual_instances({visuals[next]}, id, out, nullptr);
    ++next;
  }
  if (!painting) render::add_visual_instances({visuals.begin() + static_cast<std::ptrdiff_t>(next), visuals.end()}, -1, out, &overhead_);
}

Keys Stage::shape_under(const QPointF& at) {
  if (!world_) return {};
  const Keys whole = kind_ == Kind::World ? under(at).first : Keys{};
  if (kind_ == Kind::World && whole.empty()) return {};
  const std::size_t before = targets_.size();
  std::vector<render::Instance> shapes;
  for (const auto& object : world_->objects()) {
    const Keys names = names_of(object->name);
    const ObjectConfig* config = child_of(config_.objects, names[0]);
    if (config == nullptr || !config->urdf.empty() || (!whole.empty() && names[0] != whole.back())) continue;
    draw_parts(*object, *config, names, whole, shapes, true);
  }
  const auto hit = pick_surface(shapes, scene_.camera(), at.x(), at.y());
  const Keys out = hit ? targets_[static_cast<std::size_t>(hit->first - 1)].at : Keys{};
  targets_.resize(before, {});  // 여기서만 쓴 번호
  return out;
}

bool Stage::play(double speed) {
  stop();
  if (kind_ != Kind::World || !reload()) return false;
  auto next = std::make_unique<Play>();
  try {
    next->world = std::make_unique<World>(config_, robots::make_robot);
    next->runner = std::make_unique<SimulationRunner>(*next->world, 100.0);
    next->runner->add_listener([this, play = next.get()](World& world) {
      const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
      if (now < play->next) return;
      play->next = now + 1.0 / 60.0;
      Play::Frame frame;
      frame.time = world.time();
      const auto& objects = world.objects();
      for (std::size_t i = 0; i < objects.size(); ++i) {
        frame.places.push_back({objects[i]->pose.x, objects[i]->pose.y, objects[i]->z});
        if (i < ids_.size() && ids_[i] != 0) draw_object(*objects[i], *config_of(config_, *objects[i]), ids_[i], robots_, frame.instances, frame.overhead);
      }
      std::lock_guard<std::mutex> lock(play->mutex);
      play->frame = std::move(frame);
    });
    next->runner->step_once();  // 물리 모델은 첫 걸음에 만들어진다: 못 만들면 여기서 안다
  } catch (const std::exception& error) {
    emit failed(QString::fromStdString(srf_engine::i18n::local_message(error)));
    return false;
  }
  play_ = std::move(next);
  play_->runner->set_speed(speed);
  play_->runner->start();
  playing_.start();
  show_play();
  return true;
}

void Stage::stop() {
  if (!play_) return;
  playing_.stop();
  play_.reset();
  (void)reload();
  emit stopped();
}

void Stage::show_play() {
  std::optional<Play::Frame> frame;
  {
    std::lock_guard<std::mutex> lock(play_->mutex);
    frame.swap(play_->frame);
  }
  if (!frame) return;
  instances_ = std::move(frame->instances), overhead_ = std::move(frame->overhead), play_->places = std::move(frame->places);
  show_scene();
  emit played(frame->time);
}

WorldObject* Stage::played_object(int id, std::size_t* index) const {
  const Keys& at = targets_[static_cast<std::size_t>(id - 1)].at;
  for (std::size_t i = 0; i < ids_.size(); ++i) {  // 안의 것 (서랍) 을 잡아도 통째로: 맨 위 물건이 먼저 온다
    if (ids_[i] < 1 || targets_[static_cast<std::size_t>(ids_[i] - 1)].at != at) continue;
    if (index != nullptr) *index = i;
    return play_->world->objects()[i].get();
  }
  return nullptr;
}

void Stage::drive(const srf_engine::msgs::Twist& twist) {
  if (!play_) return;
  WorldObject* robot = nullptr;
  for (std::size_t i = 0; i < ids_.size(); ++i) {
    auto* object = play_->world->objects()[i].get();
    if (dynamic_cast<mounts::DriveMount*>(object) == nullptr && dynamic_cast<robots::FlyingRobot*>(object) == nullptr) continue;
    if (robot == nullptr || (ids_[i] > 0 && targets_[static_cast<std::size_t>(ids_[i] - 1)].at == selected_)) robot = object;
  }
  scene_.holonomic = dynamic_cast<robots::FlyingRobot*>(robot) != nullptr;  // U/O · I/K 키도 듣는다
  play_->runner->post([robot, twist](World&) {
    if (auto* wheels = dynamic_cast<mounts::DriveMount*>(robot)) wheels->set_command(twist);
    else if (auto* wings = dynamic_cast<robots::FlyingRobot*>(robot)) wings->set_command(twist);
  });
}

void Stage::look(const Box& box) {
  std::lock_guard<std::mutex> lock(scene_.mutex);
  scene_.look = box.empty() ? SharedScene::Look{{0.0, 0.0, 0.3}, 3.0} : SharedScene::Look{box.middle(), std::clamp(box.span() * (box.span() > 8.0 ? 1.1 : 1.5), 0.06, 40.0)};
}

void Stage::look_at(const Keys& at) {
  Box box;
  for (const auto* list : {&instances_, &overhead_}) for (const auto& instance : *list) if (at.empty() ? list == &instances_ : inside(instance.id, at)) box.add(instance);
  look(box);
}

void Stage::show_scene() {
  std::vector<render::Instance> shown = instances_, overhead = overhead_;
  render::Pose moved;
  Keys moving;
  if (dragged_) {
    const Target& target = targets_[static_cast<std::size_t>(dragged_->id - 1)];
    moving = target.at;
    const auto change = compose(place_of(dragged_->id), inverse(compose(target.parent, transform_of(target.pose))));
    const auto& q = change.rotation;
    const double sine = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
    moved = render::Pose::translation(change.translation.x, change.translation.y, change.translation.z);
    if (sine > 1e-9) moved = moved * render::Pose::axis_angle({q.x / sine, q.y / sine, q.z / sine}, 2.0 * std::atan2(sine, q.w));
    if (dragged_->scale) {  // 제 자리를 가운데로 키운다
      const auto at = place_of(dragged_->id).translation;
      moved = {};
      for (int i = 0; i < 3; ++i) moved.r[i][i] = dragged_->by;
      moved.t = {at.x * (1.0 - dragged_->by), at.y * (1.0 - dragged_->by), at.z * (1.0 - dragged_->by)};
    }
  }
  for (auto* list : {&shown, &overhead}) {
    for (auto& instance : *list) {
      if (inside(instance.id, moving)) instance.pose = moved * instance.pose;
      if (!inside(instance.id, selected_)) continue;
      auto& color = instance.material.color;  // 고른 것은 푸르게 물들인다
      color = {color[0] * 0.65F + 0.03F, color[1] * 0.65F + 0.16F, color[2] * 0.65F + 0.4F};
      instance.material.emissive = std::max(instance.material.emissive, 0.25F);
    }
  }
  if (coming_at_) {
    for (auto instance : coming_) {
      instance.pose = render::Pose::translation(coming_at_->x, coming_at_->y, std::max(0.0, coming_at_->z)) * instance.pose;
      shown.push_back(std::move(instance));
    }
  }
  shown.insert(shown.end(), grid_.begin(), grid_.end());
  std::vector<SharedScene::Label> labels;
  add_axes(kind_ == Kind::World ? 1.0 : span_ * 0.45, shown, labels);

  std::lock_guard<std::mutex> lock(scene_.mutex);
  scene_.instances = std::move(shown);
  scene_.overhead = std::move(overhead);
  scene_.labels = std::move(labels);
  scene_.lighting = lighting_of(config_.lighting);
}

}  // namespace srf_simulator::editor
