#include "stage.hpp"

#include <QDragEnterEvent>
#include <QMimeData>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QUrl>
#include <QVBoxLayout>

#include <algorithm>
#include <chrono>
#include <random>
#include <tuple>
#include <cmath>

#include "fields.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/util/i18n/error.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/mounts/drive_mount.hpp"
#include "srf_simulator/robots/arm_robot.hpp"
#include "srf_simulator/robots/flying_robot.hpp"
#include "srf_simulator/robots/urdf_convert.hpp"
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

render::Pose pose_from(const srf_engine::msgs::Transform& t) {
  const auto& q = t.rotation;
  const double sine = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
  const auto at = render::Pose::translation(t.translation.x, t.translation.y, t.translation.z);
  return sine > 1e-9 ? at * render::Pose::axis_angle({q.x / sine, q.y / sine, q.z / sine}, 2.0 * std::atan2(sine, q.w)) : at;
}
render::Vec3 vec(const srf_engine::msgs::Vector3& v) { return {v.x, v.y, v.z}; }

double rounded(double value) { return std::round(value * 1e4) / 1e4 + 0.0; }  // + 0.0: -0 을 0 으로  // 0.1 mm

const ObjectConfig* child_of(const std::vector<ObjectConfig>& objects, const std::string& name) {
  const auto found = std::find_if(objects.begin(), objects.end(), [&](const auto& object) { return object.name == name; });
  return found == objects.end() ? nullptr : &*found;
}

// 이 몸의 설정과 문서에서의 자리: 부모들의 모양 (one_of) 을 거친다. scale = 바깥의 배율
const ObjectConfig* config_of(const ObjectConfig& top, const Solid* solid, Keys& at, double& scale) {
  if (solid == nullptr || solid->parent() == nullptr) return &top;
  const ObjectConfig* above = config_of(top, solid->parent(), at, scale);
  if (above == nullptr) return nullptr;
  const std::uint32_t seed = solid->parent()->seed;
  const std::string last = solid->name.substr(solid->name.rfind('/') + 1);
  if (const ObjectConfig& shape = above->shape(seed); &shape != above) at.insert(at.end(), {"one_of", shape.name});
  at.insert(at.end(), {"objects", last}), scale *= above->scale;
  return child_of(above->inside(seed), last);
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

constexpr int kGhost = 1 << 24;  // 흐리게 그리는 겉모습의 번호에 더한다 (show_scene 안에서만)

srf_engine::msgs::Transform place_of(const WorldObject& object) {
  srf_engine::msgs::Transform out;
  out.translation = {object.pose.x, object.pose.y, object.z};
  out.rotation = object.is_static ? srf_engine::math::from_yaw(object.pose.theta)
                                  : srf_engine::msgs::Quaternion{object.orientation[1], object.orientation[2], object.orientation[3], object.orientation[0]};
  return out;
}

bool timeline_key(const QKeyEvent& key) {
  const bool command = key.modifiers() & Qt::ControlModifier;
  return key.key() == Qt::Key_Escape || key.key() == Qt::Key_Space || key.key() == Qt::Key_Delete || key.key() == Qt::Key_Backspace || key.key() == Qt::Key_Left || key.key() == Qt::Key_Right || key.key() == Qt::Key_K ||
         (command && (key.key() == Qt::Key_C || key.key() == Qt::Key_V));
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
  god_ = new GodControl(*view, scene_);  // 뒤에 달아 먼저 받는다
  column->addWidget(view);

  reload_.setSingleShot(true);
  reload_.setInterval(15);
  connect(&reload_, &QTimer::timeout, this, [this] { if (!play_) (void)reload(); });  // 도는 동안 바뀐 것은 멈출 때 읽는다
  playing_.setInterval(16);
  connect(&playing_, &QTimer::timeout, this, &Stage::show_play);
  connect(&documents_, &Documents::changed, this, [this] { if (!path_.empty() && !reload_.isActive()) reload_.start(); });
  connect(&documents_, &Documents::moved, this, [this](const QString& from, const QString& to) { if (from.toStdString() == path_) path_ = to.toStdString(); });

  swinging_.setInterval(16);
  connect(&swinging_, &QTimer::timeout, this, [this] {
    show_scene();
    if (!only_chosen_) return;
    for (const auto& target : targets_) if (target.at == selected_ && target.object) if (const auto now = progress_of(target)) emit progressed(*now);
  });
  scene_.edits.overlay = [this](QPainter& painter, const render::Camera& camera) { overlay(painter, camera); };
  scene_.edits.select = [this](int id, const render::Vec3&) {
    if (god()->isChecked()) return;  // 끼어드는 클릭은 고르기가 아니다
    if (const int mine = lead(); mine > 0 && (id < 1 || targets_[static_cast<std::size_t>(mine - 1)].at.empty() || inside(id, selected_))) return;  // 움직임을 적는 동안에는 놓치지 않게
    select(id > 0 ? targets_[static_cast<std::size_t>(id - 1)].at : Keys{});
    emit selected(selected_);
  };
  scene_.edits.grabs = [this](int id) {  // 고른 것과, 월드의 움직이는 물건 · 로봇. 벽 · 바닥은 먼저 골라야 끌린다 (둘러보다가 옮기지 않게)
    if (god()->isChecked()) return false;  // 끼어드는 것은 손이 한다
    if (const int mine = lead(); id > 0 && mine > 0) return !targets_[static_cast<std::size_t>(mine - 1)].joint && (targets_[static_cast<std::size_t>(mine - 1)].at.empty() || inside(id, selected_));
    if (id < 1 || moving()) return false;
    if (play_) return !played_object(id)->is_static;
    const Keys& at = targets_[static_cast<std::size_t>(id - 1)].at;
    if (at == selected_) return true;
    const Json object = kind_ == Kind::World ? documents_.shown(path_, at) : Json();
    return object["body_type"].as_string() == "dynamic" || stands_on_floor(object);
  };
  scene_.edits.liftable = [this](int id) { return lead() > 0 || (!play_ && id > 0 && !stands_on_floor(documents_.shown(path_, targets_[static_cast<std::size_t>(id - 1)].at))); };
  scene_.edits.place = [this](int id) {
    if (play_) {
      std::size_t index = 0;
      (void)played_object(id, &index);
      return index < play_->places.size() ? play_->places[index] : render::Vec3{};
    }
    const auto at = place_of(lead() > 0 ? lead() : id).translation;
    return render::Vec3{at.x, at.y, at.z};
  };
  scene_.edits.handles = [this]() -> std::optional<SceneEdits::Handles> {
    const int mine = lead();
    if (coming_at_ || play_ || (mine == 0 && (selected_.empty() || moving())) || (mine > 0 && targets_[static_cast<std::size_t>(mine - 1)].joint)) return std::nullopt;
    for (std::size_t i = 0; i < targets_.size(); ++i) {
      if (targets_[i].at != selected_ || (mine > 0 && static_cast<int>(i) + 1 != mine)) continue;
      const auto at = place_of(static_cast<int>(i) + 1);
      SceneEdits::Handles out{static_cast<int>(i) + 1, {at.translation.x, at.translation.y, at.translation.z}, {}, {}};
      const Json written = documents_.shown(path_, selected_);
      const Target target = aimed(static_cast<int>(i) + 1);
      const ObjectPose now = dragged_ && dragged_->id == out.id ? dragged_->pose : target.pose;
      const auto axis = [&](double pitch, double yaw, const srf_engine::msgs::Vector3& own) {  // 고리 하나 = 파일의 숫자 하나 (yaw, 그다음 pitch, 그다음 roll 로 돈다)
        const auto turned = srf_engine::math::rotate(target.parent.rotation, srf_engine::math::rotate(srf_engine::math::from_rpy(0.0, pitch, yaw), own));
        return render::Vec3{turned.x, turned.y, turned.z};
      };
      out.axes[2] = axis(0.0, 0.0, {0, 0, 1});
      const bool part = selected_.size() > 1 && selected_[selected_.size() - 2] == "parts";  // 부품에는 roll 이 없다
      const bool tilts = part || mine > 0 || (written["body_type"].as_string() == "dynamic" && !stands_on_floor(written));  // 고정 물건은 yaw 로만 돈다 (ObjectConfig)
      if (tilts) out.axes[1] = axis(0.0, now.yaw, {0, 1, 0});
      if (tilts && !part) out.axes[0] = axis(now.pitch, now.yaw, {1, 0, 0});
      if (mine == 0 && !stands_on_floor(written)) out.scale = dragged_ && dragged_->scale ? *dragged_->scale : written["scale"].is_number() ? written["scale"].as_double() : 1.0;  // 로봇은 제 크기 그대로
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
  swing(false), pull_.reset(), follow_.reset();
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

void Stage::set_collision(bool on) {
  collision_ = on;
  show_scene();
}

void Stage::swing(bool on) {
  held_.reset(), only_chosen_ = false;
  if (on) swung_for_.start(), swinging_.start();
  else swinging_.stop();
  show_scene();
}

void Stage::animate(bool on) {
  swing(on);
  only_chosen_ = on;
}

void Stage::hold(std::optional<double> progress) {
  if (progress) swinging_.stop();
  held_ = progress, only_chosen_ = progress.has_value();
  show_scene();
}

int Stage::lead() const {
  if (!held_ || play_) return 0;
  for (std::size_t i = 0; i < targets_.size(); ++i) if (targets_[i].object && targets_[i].animation && targets_[i].at == selected_) return static_cast<int>(i) + 1;
  return 0;
}

Stage::Target Stage::aimed(int id) const {
  Target out = targets_[static_cast<std::size_t>(id - 1)];
  if (id != lead() || out.joint) return out;
  const auto at = [&](const char* track) { return out.animation->value(track, 0.0, *held_); };
  out.parent = compose(out.parent, transform_of(out.pose));
  out.pose = {at("x"), at("y"), at("z"), at("roll"), at("pitch"), at("yaw")};
  return out;
}

bool Stage::jointed() const {
  return (kind_ == Kind::Object && !config_.objects.empty() && config_.objects[0].shape(shape_).animation) || std::any_of(bones_.begin(), bones_.end(), [](const Bone& bone) { return bone.joint && bone.joint->type != JointType::Fixed; });
}

int Stage::target(const Keys& at, const ObjectPose& pose, const srf_engine::msgs::Transform& parent, double scale) {
  targets_.push_back({at, pose, parent, scale, false, std::nullopt});
  return static_cast<int>(targets_.size());
}

srf_engine::msgs::Transform Stage::place_of(int id) const {
  const Target target = aimed(id);
  return compose(target.parent, transform_of(dragged_ && dragged_->id == id ? dragged_->pose : target.pose));
}

bool Stage::inside(int id, const Keys& at) const {
  if (id < 1 || at.empty()) return false;
  const Keys& own = targets_[static_cast<std::size_t>(id - 1)].at;
  return own.size() >= at.size() && std::equal(at.begin(), at.end(), own.begin());
}

std::pair<Keys, render::Vec3> Stage::under(const QPointF& at) const {
  const auto camera = scene_.camera();
  if (const auto surface = pick_surface(scene_.instances, camera, at.x(), at.y())) return {targets_[static_cast<std::size_t>(surface->first - 1)].at, surface->second};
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
  if (lead() > 0) id = lead();
  const Target target = aimed(id);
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
  const Target target = aimed(id);
  const auto angle_of = [&](ObjectPose& pose) -> double& { return axis == 0 ? pose.roll : axis == 1 ? pose.pitch : pose.yaw; };
  const auto before = dragged_ && dragged_->id == id ? std::optional(angle_of(dragged_->pose)) : std::nullopt;
  const Json pose = Documents::at(documents_.written(path_), target.at)["pose"];
  dragged_ = Dragged{id, target.pose, pose.is_object() ? pose : Json::object()};
  double& angle = angle_of(dragged_->pose);
  angle += by;
  if (id != lead()) angle = std::remainder(angle, 2.0 * M_PI);
  else if (before) angle = *before + std::remainder(angle - *before, 2.0 * M_PI);  // 움직임은 몇 바퀴든 이어서 돈다
  const double step = (snap_ ? 15.0 : 0.1) * M_PI / 180.0;
  angle = std::round(std::round(angle / step) * step * 1e6) / 1e6 + 0.0;
  dragged_->written[axis == 0 ? "roll" : axis == 1 ? "pitch" : "yaw"] = angle;
  show_scene();
}

void Stage::resize(int id, double by) {
  const Target& target = targets_[static_cast<std::size_t>(id - 1)];
  const Json now = documents_.shown(path_, target.at)["scale"];
  const double old = now.is_number() ? now.as_double() : 1.0;
  double scale = old * std::max(0.05, by);  // 가운데까지 끌어도 안 보이게 작아지지는 않는다
  scale = std::max(0.001, snap_ ? std::max(0.1, std::round(scale * 10.0) / 10.0) : std::round(scale * 1e3) / 1e3);
  dragged_ = Dragged{id, target.pose, {}, scale / old, scale};
  show_scene();
}

void Stage::finish_drag() {
  if (!dragged_) return;
  const Dragged done = *dragged_;
  if (done.id == lead()) {
    const ObjectPose was = aimed(done.id).pose, &now = done.pose;
    std::map<std::string, double> values;
    for (const auto& [track, from, to] : {std::tuple{"x", was.x, now.x}, {"y", was.y, now.y}, {"z", was.z, now.z}, {"roll", was.roll, now.roll}, {"pitch", was.pitch, now.pitch}, {"yaw", was.yaw, now.yaw}}) if (std::fabs(to - from) > 1e-6) values[track] = to;
    dragged_.reset();
    if (values.empty()) show_scene();
    else emit keyed(values);
    return;
  }
  Keys at = targets_[static_cast<std::size_t>(done.id - 1)].at;
  if (origins_ && targets_[static_cast<std::size_t>(done.id - 1)].object && !done.scale) {
    const auto value = [&](const char* key) { return done.written[key].as_double(); };
    dragged_.reset();
    emit origin_moved(at, value("x"), value("y"), value("z"));
    return;
  }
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
  if (robots::is_urdf(file.toStdString())) return file;
  return file.endsWith(".yaml") || is_picture(file.toStdString()) ? file : QString();
}
}  // namespace

bool Stage::preview(const QString& path) {
  coming_.clear();
  try {
    const WorldConfig config = alone(documents_.open(path.toStdString()), documents_.paths(), documents_.texts());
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
    case QEvent::MouseButtonPress: {
      const auto* mouse = static_cast<QMouseEvent*>(event);
      pressed_ = mouse->position();
      if (follow_) {  // 왼쪽 = 이대로, 오른쪽 = 그만
        if (mouse->button() == Qt::LeftButton) follow_.reset(), finish_drag();
        else (void)type(Qt::Key_Escape, {});
        return true;
      }
      if (mouse->button() != Qt::LeftButton || play_ || (moving() && lead() == 0) || (mouse->modifiers() & Qt::ControlModifier)) return false;
      const auto camera = scene_.camera();
      const auto all = knobs(camera);
      auto hit = knob_at(camera, all, pressed_);
      if (const int mine = lead(); !hit && mine > 0 && !all.empty()) {  // 관절: 몸을 잡아끌어도 돈다
        const Keys on = under(pressed_).first;
        if (on.size() >= selected_.size() && !on.empty() && std::equal(selected_.begin(), selected_.end(), on.begin())) hit = 0;
      }
      if (hit) {
        static int count = 0;
        const Target& on = targets_[static_cast<std::size_t>(all[*hit].id - 1)];
        pull_ = Pull{all[*hit], on.at, "pull " + std::to_string(count++), 0.0, std::nullopt, on.joint.value_or(JointConfig{}), on.pose, documents_.shown(path_, on.at), on.parent, on.scale};
        if (lead() > 0) pull_->joint.position = swing_at(on), pull_->key = pull_->joint.position;
        cursor_ = pressed_;
        if (pull_->knob.kind == Knob::Kind::Between) pull_->point = pull_->knob.at;  // 누르기만 해도 점이 생긴다
        return true;
      }
      if (const int id = bones_on_ && !moving() ? bone_at(camera, bones_shown_, pressed_) : 0; id > 0 && targets_[static_cast<std::size_t>(id - 1)].at != selected_) {
        select(targets_[static_cast<std::size_t>(id - 1)].at);
        emit selected(selected_);
        return true;
      }
      return false;
    }
    case QEvent::MouseMove: {
      const QPointF at = static_cast<QMouseEvent*>(event)->position();
      if (pull_) pull(at);
      cursor_ = at;
      if (follow_) follow(at);
      return pull_.has_value() || follow_.has_value();
    }
    case QEvent::ShortcutOverride:
      if (follow_ || ((lead() > 0 || (only_chosen_ && !play_)) && timeline_key(*static_cast<QKeyEvent*>(event)))) event->accept();  // 숫자 · X · Y · Z 가 메뉴로 가지 않게
      return event->isAccepted();
    case QEvent::KeyPress: {
      const auto* key = static_cast<QKeyEvent*>(event);
      if (!follow_ && (lead() > 0 || (only_chosen_ && !play_)) && timeline_key(*key)) {
        emit key_pressed(key->key(), key->modifiers());
        return true;
      }
      return follow_ && type(key->key(), key->text());
    }
    case QEvent::Leave:
      cursor_ = {-1e4, -1e4};
      return false;
    case QEvent::MouseButtonRelease: {
      if (pull_ && pull_->key) {
        const double value = *pull_->key;
        const bool same = std::fabs(value - pull_->joint.position) < 1e-9;
        pull_.reset();
        show_scene();
        if (!same) emit keyed({{"", value}});
        return true;
      }
      if (pull_) {
        Keys at = pull_->at;
        at.insert(at.end(), {"path", "points"});
        const std::optional<Json> points = pull_->point ? std::optional(path_points()) : std::nullopt;
        pull_.reset();
        try {
          if (points) documents_.set(path_, at, *points);
        } catch (const std::exception& error) {
          emit failed(QString::fromStdString(srf_engine::i18n::local_message(error)));
        }
        return true;
      }
      if (follow_) return true;
      finish_drag();
      const auto* mouse = static_cast<QMouseEvent*>(event);
      if (!play_ && mouse->button() == Qt::RightButton && (mouse->position() - pressed_).manhattanLength() < 5.0) {
        const auto all = knobs(scene_.camera());
        if (const auto hit = knob_at(scene_.camera(), all, mouse->position()); hit && all[*hit].kind == Knob::Kind::Point) {
          emit point_menu_wanted(selected_, all[*hit].face, mouse->globalPosition().toPoint());
          return false;
        }
        select(under(mouse->position()).first);
        emit selected(selected_);
        QMetaObject::invokeMethod(this, [this, at = mouse->globalPosition().toPoint()] { emit menu_wanted(selected_, at); }, Qt::QueuedConnection);
      }
      return false;  // 화면도 놓은 것을 안다
    }
    case QEvent::MouseButtonDblClick: {
      if (god()->isChecked()) return false;  // 빠르게 두 번 떨어뜨리기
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
      const WorldConfig whole = WorldConfig::load(path_, documents_.paths(), documents_.texts());
      auto seed = whole.seed;
      if (seed && !seed->number) seed->number = drawn_ ? *drawn_ : *(drawn_ = std::random_device{}());
      next = whole.layout(seed ? *seed->number : 0U);
      next.seed = seed, next.one_of.clear();
      layout_ = next.name.empty() ? Keys{} : Keys{"one_of", next.name};
    } else {
      next = alone(path_, documents_.paths(), documents_.texts());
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
  shells_.clear();
  for (const auto& object : world_->objects()) {
    ids_.push_back(0);
    const Keys names = names_of(object->name);
    if (names.empty()) continue;
    const ObjectConfig* config = config_of(config_, *object);
    if (config == nullptr) continue;
    Keys at;
    if (kind_ == Kind::World) at = layout_, at.insert(at.end(), {child_of(config_.objects, names[0]) != nullptr ? "objects" : "robots", names[0]});
    ObjectPose placed = config->pose;
    if (kind_ == Kind::World || !config->urdf.empty()) {  // 월드에서는 놓은 물건 통째로
      ids_.back() = kind_ == Kind::World ? target(at, placed, transform_of({})) : -1;
      if (names.size() == 1 && kind_ == Kind::World) targets_.back().object = true, targets_.back().animation = config->shape(dynamic_cast<const Solid*>(object.get()) != nullptr ? static_cast<const Solid&>(*object).seed : 0U).animation, targets_.back().joint = config->joint;
      draw_object(*object, *config, ids_.back(), robots_, instances_, overhead_);
      const auto* solid = dynamic_cast<const Solid*>(object.get());
      Keys inside_at;
      double inside_scale = 1.0;
      const ObjectConfig* own = config_of(*config, solid, inside_at, inside_scale);
      if (solid != nullptr && own != nullptr) add_shells(*solid, own->shape(solid->seed), [&](const std::string&) { return ids_.back(); });
      continue;
    }
    if (names.size() == 1) (void)target({}, placed, transform_of({})), targets_.back().object = true, targets_.back().animation = config->shape(shape_).animation;  // 물건 전체
    draw_parts(*object, *config, at, instances_, false);
  }

  add_bones();
  if (std::exchange(look_, false)) {
    Box box;
    for (const auto& instance : instances_) box.add(instance);
    if (!box.empty()) span_ = std::max(0.03, box.span());
    look(box);
  }
  show_scene();
}

void Stage::draw_parts(const WorldObject& object, const ObjectConfig& config, Keys at, std::vector<render::Instance>& out, bool painting) {
  std::vector<RobotVisual> visuals;
  object.visuals(visuals);
  double scale = 1.0;
  const auto* solid = dynamic_cast<const Solid*>(&object);
  const ObjectConfig* chosen = config_of(config, solid, at, scale);
  if (chosen == nullptr || solid == nullptr) return;
  const auto own = editor::place_of(object);
  // 안의 물건이 놓이는 기준 (부모): 거꾸로 셈한다
  const auto parent = compose(own, inverse(compose(transform_of(chosen->pose), chosen->joint ? motion(*chosen->joint) : transform_of({}))));
  const int whole = chosen != &config ? target(at, chosen->pose, parent, scale) : -1;
  if (whole > 0) targets_.back().object = true, targets_.back().joint = chosen->joint, targets_.back().animation = chosen->shape(solid->seed).animation;
  const ObjectConfig& shape = chosen->shape(solid->seed);
  if (&shape != chosen) at.insert(at.end(), {"one_of", shape.name});
  // 조각 = (접촉 그림자) + 보이는 부품들 차례로 + (벨트 이음매)
  std::size_t next = 0;
  while (next < visuals.size() && visuals[next].decal) ++next;
  if (!painting) render::add_visual_instances({visuals.begin(), visuals.begin() + static_cast<std::ptrdiff_t>(next)}, -1, out, &overhead_);
  std::map<std::string, int> ids;  // 보이는 부품의 번호: 그 충돌 모양도 같은 것이다
  for (const auto& [name, part] : shape.parts) {
    if (!part.visible || next >= visuals.size()) continue;
    Keys part_at = at;
    if (!name.empty()) part_at.insert(part_at.end(), {"parts", name});
    const int id = name.empty() && !painting ? whole : target(part_at, {part.x, part.y, part.z0, 0.0, part.pitch, part.yaw}, own, scale * chosen->scale);  // 모양을 바로 적은 안의 물건은 통째로
    ids[name] = id;
    if (!painting || kind_ == Kind::Object || !visuals[next].overhead) render::add_visual_instances({visuals[next]}, id, out, nullptr);
    ++next;
  }
  if (painting) return;
  render::add_visual_instances({visuals.begin() + static_cast<std::ptrdiff_t>(next), visuals.end()}, -1, out, &overhead_);
  add_shells(*solid, shape, [&](const std::string& name) {
    if (const auto found = ids.find(name); found != ids.end()) return found->second;
    const SolidPart& part = std::find_if(shape.parts.begin(), shape.parts.end(), [&](const auto& one) { return one.first == name; })->second;
    Keys part_at = at;
    if (!name.empty()) part_at.insert(part_at.end(), {"parts", name});
    return name.empty() ? whole : target(part_at, {part.x, part.y, part.z0, 0.0, part.pitch, part.yaw}, own, scale * chosen->scale);
  });
}

void Stage::add_shells(const Solid& solid, const ObjectConfig& shape, const std::function<int(const std::string& part)>& id_of) {
  const auto own = editor::place_of(solid);
  for (const auto& [name, part] : shape.parts) {
    if (!part.collides || !part.sensed || part.shape == SolidShape::Mesh) continue;
    RobotVisual v;
    v.type = part.shape == SolidShape::Box ? RobotVisualType::Box : part.shape == SolidShape::Sphere ? RobotVisualType::Sphere : part.shape == SolidShape::Capsule ? RobotVisualType::Capsule : RobotVisualType::Cylinder;
    v.size = {2 * part.a, 2 * part.b, part.height}, v.radius = part.a, v.length = part.height;
    v.color = {0.25, 0.95, 0.45}, v.opacity = 0.4, v.emission = 0.25;
    srf_engine::msgs::Transform local;
    local.translation = {part.x, part.y, part.z0 + part.height / 2.0};
    local.rotation = srf_engine::math::from_rpy(0.0, part.pitch, part.yaw);
    v.transform = compose(own, local);
    render::add_visual_instances({v}, id_of(name), shells_, nullptr);
  }
}

void Stage::add_bones() {
  bones_.clear();
  for (std::size_t i = 0; i < targets_.size(); ++i) {
    const Target& target = targets_[i];
    if (!target.object || target.at.empty() || (kind_ == Kind::World && !target.joint)) continue;
    const int id = static_cast<int>(i) + 1;
    Bone bone;
    bone.id = id, bone.joint = target.joint, bone.own = target.joint.value_or(JointConfig{}), bone.from = vec(target.parent.translation);
    const auto rest = compose(target.parent, transform_of(target.pose));
    bone.head = vec(compose(rest, target.joint ? motion(*target.joint) : transform_of({})).translation);
    Box box;
    for (const auto* list : {&instances_, &shells_}) for (const auto& one : *list) if (inside(one.id, target.at)) box.add(one);
    bone.tip = box.empty() ? bone.head : box.middle();
    if (bone.joint && bone.joint->type != JointType::Fixed) {
      auto& axis = bone.joint->axis;
      const auto turned = srf_engine::math::rotate(rest.rotation, srf_engine::msgs::Vector3{axis[0], axis[1], axis[2]});
      const double length = std::hypot(turned.x, turned.y, turned.z);
      axis = {turned.x / length, turned.y / length, turned.z / length};
      // 뼈가 뻗는 쪽을 축에 수직으로 눕히고, 지금 돈 만큼 되돌린다
      const render::Vec3 way{bone.tip.x - bone.head.x, bone.tip.y - bone.head.y, bone.tip.z - bone.head.z};
      const auto flat = [&](const render::Vec3& v) {
        const double k = v.x * axis[0] + v.y * axis[1] + v.z * axis[2];
        return srf_engine::msgs::Vector3{v.x - k * axis[0], v.y - k * axis[1], v.z - k * axis[2]};
      };
      auto zero = flat(way);
      if (std::hypot(zero.x, zero.y, zero.z) < 0.05 * std::hypot(way.x, way.y, way.z) + 1e-6) zero = flat(std::fabs(axis[0]) < 0.9 ? render::Vec3{1, 0, 0} : render::Vec3{0, 1, 0});
      else if (bone.joint->type != JointType::Prismatic) zero = srf_engine::math::rotate(srf_engine::math::from_axis_angle({axis[0], axis[1], axis[2]}, -bone.joint->position), zero);
      const double size = std::hypot(zero.x, zero.y, zero.z);
      bone.zero = {zero.x / size, zero.y / size, zero.z / size};
    }
    bones_.push_back(bone);
  }
}

std::optional<double> Stage::progress_of(const Target& target) const {
  if (!moving() || !target.animation || (only_chosen_ && target.at != selected_)) return std::nullopt;
  if (held_) return held_;
  AnimationConfig animation = *target.animation;
  double time = swung_for_.elapsed() / 1000.0;
  if (only_chosen_) {  // 미리보기는 기다리지 않고, 다 돌면 1 초 뒤에 다시
    animation.delay = 0.0, animation.running = true, animation.fill_mode = AnimationConfig::FillMode::Both;
    if (std::isfinite(animation.iteration_count)) time = std::fmod(time, animation.duration * animation.iteration_count + 1.0);
  }
  const auto now = animation.moment(time);
  return now ? std::optional(now->progress) : std::nullopt;
}

double Stage::swing_at(const Target& target) const {
  const JointConfig& joint = *target.joint;
  if (pull_ && pull_->key && target.at == pull_->at) return *pull_->key;
  if (const auto progress = progress_of(target)) return target.animation->value("", joint.position, *progress);
  if (!moving() || only_chosen_ || target.animation) return joint.position;
  const double time = swung_for_.elapsed() / 1000.0;
  if (joint.walk) return joint.walk->at(time / joint.walk->length);  // 1 m/s 로 걷는 모습
  return joint.lower ? *joint.lower + (*joint.upper - *joint.lower) * (0.5 - 0.5 * std::cos(time * 1.6)) : joint.position + time;
}

srf_engine::msgs::Transform Stage::swung(const Keys& at) const {
  auto out = transform_of({});
  if (!moving()) return out;
  if (kind_ == Kind::Object && !config_.objects.empty() && config_.objects[0].shape(shape_).animation) {  // 물건 전체의 움직임
    Target whole;
    whole.animation = config_.objects[0].shape(shape_).animation;
    const auto rest = transform_of(config_.objects[0].pose);
    if (const auto progress = progress_of(whole)) out = compose(compose(rest, offset_of(*whole.animation, *progress)), inverse(rest));
  }
  for (std::size_t depth = 2; depth <= at.size(); depth += 2) {  // 바깥 관절부터
    for (const auto& target : targets_) {
      if (!target.object || target.at.size() != depth || !std::equal(target.at.begin(), target.at.end(), at.begin())) continue;
      const auto rest = compose(target.parent, transform_of(target.pose));
      if (!target.joint) {
        if (const auto progress = progress_of(target)) out = compose(out, compose(compose(rest, offset_of(*target.animation, *progress)), inverse(rest)));
        continue;
      }
      JointConfig now = *target.joint;
      now.position = swing_at(target);
      out = compose(out, compose(compose(rest, compose(motion(now), inverse(motion(*target.joint)))), inverse(rest)));
    }
  }
  return out;
}

std::vector<Knob> Stage::knobs(const render::Camera& camera) const {
  if (const int mine = lead(); mine > 0) {
    for (const auto& bone : bones_shown_) {
      if (bone.id != mine) continue;
      auto out = knobs_of(camera, bone);
      std::erase_if(out, [](const Knob& knob) { return knob.kind != Knob::Kind::Position; });
      return out;
    }
    return {};
  }
  if (kind_ == Kind::World && selected_.size() == layout_.size() + 2 && !play_ && !dragged_ && !coming_at_ && !follow_ && !moving()) {  // 다니는 길의 점과 그 사이
    std::vector<Knob> out;
    const Json points = path_points();
    const std::size_t count = points.as_array().size();
    if (count == 0) return out;
    const auto on = std::find_if(targets_.begin(), targets_.end(), [&](const Target& one) { return one.at == selected_; });
    if (on == targets_.end()) return out;
    const int id = static_cast<int>(on - targets_.begin()) + 1;
    const auto spot = [&](std::size_t i) { return render::Vec3{points.as_array()[i]["x"].as_double(), points.as_array()[i]["y"].as_double(), on->pose.z}; };
    if (!pull_)
      for (std::size_t i = 0; i <= count; ++i) {
        if (i == count && !documents_.shown(path_, selected_)["path"]["loop"].is_null() && !documents_.shown(path_, selected_)["path"]["loop"].as_bool()) break;
        const render::Vec3 a = i == 0 ? render::Vec3{on->pose.x, on->pose.y, on->pose.z} : spot(i - 1), b = spot(i % count);
        if (std::hypot(a.x - b.x, a.y - b.y) < 0.2) continue;
        const render::Vec3 middle{(a.x + b.x) / 2.0, (a.y + b.y) / 2.0, a.z};
        if (std::any_of(out.begin(), out.end(), [&](const Knob& one) { return std::hypot(one.at.x - middle.x, one.at.y - middle.y) < 0.05; })) continue;  // 갔다가 되돌아오는 길: 하나면 된다
        out.push_back({Knob::Kind::Between, id, static_cast<int>(i), middle, {}, {}, false, QColor(200, 240, 255), "+"});
      }
    for (std::size_t i = 0; i < count; ++i) {
      const Json& point = points.as_array()[i];
      QString text = QString::number(i + 1);
      if (point["wait"].as_double() > 0.0) text += QString(" · %1 s").arg(point["wait"].as_double());
      if (point["reverse"].as_bool()) text += " · ↩";
      out.push_back({Knob::Kind::Point, id, static_cast<int>(i), spot(i), {}, {}, false, QColor(90, 210, 255), text});
    }
    return out;
  }
  if (selected_.empty() || kind_ != Kind::Object || play_ || dragged_ || coming_at_ || follow_ || moving()) return {};
  if (bones_on_) for (const auto& bone : bones_shown_) if (bone.chosen) return knobs_of(camera, bone);
  std::vector<Knob> out;
  for (std::size_t i = 0; i < targets_.size(); ++i) {  // 고른 도형의 면
    const Target& target = targets_[i];
    if (target.at != selected_ || target.object) continue;
    const Json part = documents_.shown(path_, target.at);
    const std::string shape = part["shape"].as_string();
    if (shape.empty() || shape == "mesh") break;
    const double k = target.scale * (part["scale"].is_number() ? part["scale"].as_double() : 1.0), r = part["radius"].as_double() * k;
    std::array<double, 3> half{r, r, shape == "sphere" ? r : part["height"].as_double() * k / 2.0};
    if (shape == "box") for (std::size_t a = 0; a < 3; ++a) half[a] = part["size"].as_array()[a].as_double() * k / 2.0;
    srf_engine::msgs::Transform own;
    own.translation = {target.pose.x, target.pose.y, target.pose.z + half[2]};
    own.rotation = srf_engine::math::from_rpy(0.0, target.pose.pitch, target.pose.yaw);
    own = compose(target.parent, own);
    static const QColor kColors[3] = {{236, 92, 92}, {92, 200, 110}, {104, 150, 255}};
    for (int axis = 0; axis < 3; ++axis) {
      for (const int sign : {1, -1}) {
        srf_engine::msgs::Vector3 way{};
        (axis == 0 ? way.x : axis == 1 ? way.y : way.z) = sign;
        way = srf_engine::math::rotate(own.rotation, way);
        const double h = half[static_cast<std::size_t>(axis)];
        const render::Vec3 middle = vec(own.translation);
        out.push_back({Knob::Kind::Face, static_cast<int>(i) + 1, sign * (axis + 1), {middle.x + way.x * h, middle.y + way.y * h, middle.z + way.z * h}, vec(way), middle, false, kColors[axis],
                       QString::number(2000.0 * h, 'f', 1) + " mm"});
      }
    }
    break;
  }
  return out;
}

Json Stage::path_points() const {
  const Json object = documents_.shown(path_, selected_);
  Json out = Json::array();
  if (!object["path"]["points"].is_array()) return out;
  const auto& points = object["path"]["points"].as_array();
  for (std::size_t i = 0; i <= points.size(); ++i) {
    const bool here = pull_ && pull_->point && pull_->knob.face == static_cast<int>(i);
    Json moved = here && pull_->knob.kind == Knob::Kind::Point ? points[i] : Json::object();
    if (here) moved["x"] = rounded(pull_->point->x), moved["y"] = rounded(pull_->point->y);
    if (here && pull_->knob.kind == Knob::Kind::Between) out.push(moved);
    if (i < points.size()) out.push(here && pull_->knob.kind == Knob::Kind::Point ? moved : points[i]);
  }
  return out;
}

void Stage::pull(const QPointF& to) {
  Pull& now = *pull_;
  if (now.knob.kind == Knob::Kind::Point || now.knob.kind == Knob::Kind::Between) {
    auto at = on_floor(scene_.camera(), to, now.knob.at.z);
    if (!at) return;
    if (snap_) at->x = std::round(at->x / 0.05) * 0.05, at->y = std::round(at->y / 0.05) * 0.05;
    now.point = at;
    return;
  }
  now.by += pulled(scene_.camera(), now.knob, cursor_, to);
  if (now.key) {
    const bool slides = now.joint.type == JointType::Prismatic;
    const double step = snap_ ? (slides ? 0.05 : M_PI / 12.0) : (slides ? 0.001 : M_PI / 1800.0);
    now.key = std::round((now.joint.position + now.by) / step) * step;
    if (now.joint.lower) now.key = std::clamp(*now.key, *now.joint.lower, *now.joint.upper);
    show_scene();
    return;
  }
  const auto put = [&](std::initializer_list<std::string> more, const Json& value) {
    Keys at = now.at;
    at.insert(at.end(), more);
    documents_.set(path_, at, value, now.tag);
  };
  try {
    if (now.knob.kind == Knob::Kind::Axis) {
      const auto way = pointed(scene_.camera(), now.knob, to);
      if (!way) return;
      const auto rest = compose(now.parent, transform_of(now.pose)).rotation;
      const auto own = srf_engine::math::rotate({-rest.x, -rest.y, -rest.z, rest.w}, srf_engine::msgs::Vector3{way->x, way->y, way->z});
      std::array<double, 3> axis{own.x, own.y, own.z};
      for (std::size_t i = 0; i < 3; ++i) {  // 곧은 축 가까이면 거기에 붙는다 (맞춰 옮기기면 45° 마다)
        const double other = std::hypot(axis[(i + 1) % 3], axis[(i + 2) % 3]);
        if (other >= 0.07) continue;
        const double sign = axis[i] > 0.0 ? 1.0 : -1.0;
        axis = {}, axis[i] = sign;
        break;
      }
      if (snap_) {
        const double most = std::max({std::fabs(axis[0]), std::fabs(axis[1]), std::fabs(axis[2])});
        for (auto& one : axis) one = std::round(one / most);
      }
      Json next = Json::array();
      for (const double one : axis) next.push(Json(std::round(one * 1e4) / 1e4 + 0.0));
      put({"joint", "axis"}, next);
      return;
    }
    if (now.knob.kind != Knob::Kind::Face) {
      const bool slides = now.joint.type == JointType::Prismatic;
      const double unit = slides ? now.scale : 1.0, step = snap_ ? (slides ? 0.05 : M_PI / 12.0) : (slides ? 0.001 : M_PI / 1800.0);
      const auto fit = [&](double value) { return std::round((value + now.by) / step) * step; };
      const auto& [lower, upper] = std::pair{now.joint.lower, now.joint.upper};
      if (now.knob.kind == Knob::Kind::Position) {
        double value = fit(now.joint.position);
        if (lower) value = std::clamp(value, *lower, *upper);
        put({"joint", "position"}, Json(rounded(value / unit)));
      } else if (now.knob.kind == Knob::Kind::Lower) {  // 지금 값이 늘 범위 안에 있게
        put({"joint", "limit", "lower"}, Json(rounded(std::min({fit(*lower), now.joint.position, *upper - step}) / unit)));
      } else {
        put({"joint", "limit", "upper"}, Json(rounded(std::max({fit(*upper), now.joint.position, *lower + step}) / unit)));
      }
      return;
    }
    // 면 하나만 민다: 맞은편은 제자리
    const auto axis = static_cast<std::size_t>(std::abs(now.knob.face) - 1);
    const std::string shape = now.part["shape"].as_string();
    const double k = now.scale * (now.part["scale"].is_number() ? now.part["scale"].as_double() : 1.0);
    const auto grown = [&](double old, double by) { return std::max(0.001, snap_ ? std::round((old * k + by) / 0.01) * 0.01 : old * k + by); };  // 화면의 m
    const double tall = shape == "box" ? now.part["size"].as_array()[2].as_double() * k : shape == "sphere" ? 2.0 * now.part["radius"].as_double() * k : now.part["height"].as_double() * k;
    double by = 0.0, taller = tall;  // 가운데가 간 만큼, 새 높이
    if (shape == "box") {
      const double old = now.part["size"].as_array()[axis].as_double(), size = grown(old, now.by);
      Json next = Json::array();
      for (std::size_t i = 0; i < 3; ++i) next.push(i == axis ? Json(rounded(size / k)) : now.part["size"].as_array()[i]);
      by = (size - old * k) / 2.0, taller = axis == 2 ? size : tall;
      put({"size"}, next);
    } else if (shape == "sphere" || axis < 2) {  // 둥근 것은 가운데가 그대로다
      const double radius = grown(now.part["radius"].as_double(), now.by);
      taller = shape == "sphere" ? 2.0 * radius : tall;
      put({"radius"}, Json(rounded(radius / k)));
    } else {
      taller = grown(now.part["height"].as_double(), now.by), by = (taller - tall) / 2.0;
      put({"height"}, Json(rounded(taller / k)));
    }
    srf_engine::msgs::Vector3 way{};
    (axis == 0 ? way.x : axis == 1 ? way.y : way.z) = now.knob.face > 0 ? by : -by;
    way = srf_engine::math::rotate(srf_engine::math::from_rpy(0.0, now.pose.pitch, now.pose.yaw), way);
    const std::pair<const char*, double> place[] = {{"x", now.pose.x + way.x}, {"y", now.pose.y + way.y}, {"z", now.pose.z + tall / 2.0 + way.z - taller / 2.0}};
    const std::array<double, 3> old{now.pose.x, now.pose.y, now.pose.z};
    for (std::size_t i = 0; i < 3; ++i) if (now.part["pose"].contains(place[i].first) || std::fabs(place[i].second - old[i]) > 1e-9) put({"pose", place[i].first}, Json(rounded(place[i].second / now.scale)));
  } catch (const std::exception& error) {
    emit failed(QString::fromStdString(srf_engine::i18n::local_message(error)));
  }
}

void Stage::begin(char what) {
  if (play_ || (moving() && lead() == 0) || pull_ || follow_) return;
  const auto handles = scene_.edits.handles();
  if (!handles || (what == 's' && !handles->scale)) return;
  QPointF from = cursor_;
  if (!rect().contains(from.toPoint())) from = {width() / 2.0, height() / 2.0};
  follow_ = Follow{what, handles->id, from, handles->at};
  findChild<QWidget*>()->setFocus();
}

void Stage::follow(const QPointF& at) {
  const Follow& now = *follow_;
  const auto camera = scene_.camera();
  bool number = false;
  const double typed = now.typed.toDouble(&number);
  const Knob way{Knob::Kind::Face, now.id, 0, now.place, {now.axis == 0 ? 1.0 : 0.0, now.axis == 1 ? 1.0 : 0.0, now.axis == 2 ? 1.0 : 0.0}, now.place, false, {}, {}};
  const auto middle = project_point(camera, now.place);
  if (!middle) return;
  const QPointF from = now.from - QPointF(middle->first, middle->second), to = at - QPointF(middle->first, middle->second);
  if (now.what == 'g') {
    render::Vec3 by;
    if (now.axis || number) {
      const double far = number ? typed : pulled(camera, way, now.from, at);
      (now.axis == 1 ? by.y : now.axis == 2 ? by.z : by.x) = far;
    } else {  // 화면과 나란하게
      const double depth = camera.world_from_optical.inverse().apply(now.place).z;
      by = camera.world_from_optical.rotate({(at.x() - now.from.x()) * depth / camera.fx, (at.y() - now.from.y()) * depth / camera.fy, 0.0});
    }
    const bool lifts = scene_.edits.liftable(now.id);
    const auto some = [&](int axis, double value) { return !now.axis || *now.axis == axis ? std::optional(value) : std::nullopt; };
    drag(now.id, some(0, now.place.x + by.x), some(1, now.place.y + by.y), lifts ? some(2, now.place.z + by.z) : std::nullopt, {});
  } else if (now.what == 'r') {
    dragged_.reset();
    const auto handles = scene_.edits.handles();
    const int axis = now.axis.value_or(2);
    if (!handles || !handles->axes[static_cast<std::size_t>(axis)]) return show_scene();  // 그 축으로는 못 돈다
    const render::Vec3 about = *handles->axes[static_cast<std::size_t>(axis)], eye = camera.world_from_optical.t;
    const double facing = about.x * (eye.x - now.place.x) + about.y * (eye.y - now.place.y) + about.z * (eye.z - now.place.z);
    const double angle = std::remainder(std::atan2(from.y(), from.x()) - std::atan2(to.y(), to.x()), 2.0 * M_PI);  // 화면의 y 는 아래로 간다
    turn(now.id, axis, number ? typed * M_PI / 180.0 : facing < 0.0 ? -angle : angle);
  } else {
    resize(now.id, number ? typed : std::hypot(to.x(), to.y()) / std::max(8.0, std::hypot(from.x(), from.y())));
  }
}

bool Stage::type(int key, const QString& text) {
  if (key == Qt::Key_Escape) {
    follow_.reset(), dragged_.reset();
    show_scene();
    return true;
  }
  if (key == Qt::Key_Return || key == Qt::Key_Enter || key == Qt::Key_Space) {
    follow_.reset(), finish_drag();
    return true;
  }
  if (key == Qt::Key_X || key == Qt::Key_Y || key == Qt::Key_Z) {
    const int axis = key == Qt::Key_X ? 0 : key == Qt::Key_Y ? 1 : 2;
    follow_->axis = follow_->axis == axis ? std::nullopt : std::optional(axis);
  } else if (key == Qt::Key_Backspace) {
    follow_->typed.chop(1);
  } else if (key == Qt::Key_Minus) {
    if (!follow_->typed.startsWith('-')) follow_->typed.prepend('-');
    else follow_->typed.remove(0, 1);
  } else if (text.size() == 1 && (text[0].isDigit() || text[0] == '.')) {
    follow_->typed += text;
  } else {
    return true;
  }
  dragged_.reset();
  follow(cursor_);
  return true;
}

void Stage::overlay(QPainter& painter, const render::Camera& camera) {
  if (play_ || !world_) return;
  const auto all = knobs(camera);
  std::optional<std::size_t> lit;
  if (pull_) {
    for (std::size_t i = 0; i < all.size(); ++i) if (all[i].kind == pull_->knob.kind && all[i].face == pull_->knob.face) lit = i;
  } else {
    lit = knob_at(camera, all, cursor_);
  }
  if (const int mine = lead(); mine > 0) {
    const Target& on = targets_[static_cast<std::size_t>(mine - 1)];
    if (!on.joint) {  // 지나는 길
      const auto rest = compose(on.parent, transform_of(on.pose));
      const auto at = [&](double progress) { return vec(compose(rest, offset_of(*on.animation, progress)).translation); };
      std::vector<render::Vec3> way;
      for (int i = 0; i <= 60; ++i) way.push_back(at(i / 60.0));
      std::vector<render::Vec3> stops;
      for (const auto& key : on.animation->keyframes) stops.push_back(at(key.at));
      paint_motion(painter, camera, way, stops);
    }
    painter.setPen(QPen(QColor(255, 92, 92), 4.0)), painter.setBrush(Qt::NoBrush);
    painter.drawRect(QRectF(0.0, 0.0, camera.width, camera.height).adjusted(2, 2, -2, -2));
    say(painter, {14.0, 22.0}, QString("●  %1 s    ").arg(*held_ * on.animation->duration, 0, 'f', 2) + srf_engine::i18n::tr("srf-simulator.editor.how_to_key"), QColor(255, 130, 130));
  } else if (kind_ == Kind::World && !all.empty()) {
    const Target& on = targets_[static_cast<std::size_t>(all.front().id - 1)];
    std::vector<render::Vec3> way{{on.pose.x, on.pose.y, on.pose.z}};
    for (const Json points = path_points(); const auto& one : points.as_array()) way.push_back({one["x"].as_double(), one["y"].as_double(), on.pose.z});
    const Json loop = documents_.shown(path_, on.at)["path"]["loop"];
    if (loop.is_null() || loop.as_bool()) way.push_back(way[1]);
    paint_path(painter, camera, way);
  }
  auto bones = bones_on_ && kind_ == Kind::Object ? bones_shown_ : std::vector<Bone>{};
  if (kind_ == Kind::World) for (const auto& bone : bones_shown_) if (bone.id == lead()) bones.push_back(bone);
  editor::paint(painter, camera, bones, all, lit);
  if (!follow_) return;
  QString text = srf_engine::i18n::tr(follow_->what == 'g' ? "srf-simulator.editor.move" : follow_->what == 'r' ? "srf-simulator.editor.turn" : "srf-simulator.editor.resize");
  if (follow_->what != 's' && (follow_->axis || follow_->what == 'r')) text += QString(" ") + "XYZ"[follow_->axis.value_or(2)];
  if (!follow_->typed.isEmpty()) {
    text += "  " + follow_->typed + (follow_->what == 'g' ? " m" : follow_->what == 'r' ? "°" : "×");
  } else if (dragged_) {
    const auto to = place_of(follow_->id).translation;
    const Target on = aimed(follow_->id);
    const auto& pose = dragged_->pose;
    const int axis = follow_->axis.value_or(2);
    if (follow_->what == 'g') text += QString("  %1  %2  %3 m").arg(to.x - follow_->place.x, 0, 'f', 3).arg(to.y - follow_->place.y, 0, 'f', 3).arg(to.z - follow_->place.z, 0, 'f', 3);
    else if (follow_->what == 'r') text += QString("  %1°").arg(std::remainder(axis == 0 ? pose.roll - on.pose.roll : axis == 1 ? pose.pitch - on.pose.pitch : pose.yaw - on.pose.yaw, 2.0 * M_PI) * 180.0 / M_PI, 0, 'f', 1);
    else text += QString("  %1×").arg(dragged_->by, 0, 'f', 3);
  }
  say(painter, {14.0, camera.height - 44.0}, text + "    " + srf_engine::i18n::tr("srf-simulator.editor.how_to_follow"), QColor(255, 214, 60));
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
    draw_parts(*object, *config, whole, shapes, true);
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
        if (i < ids_.size()) continue;
        std::vector<RobotVisual> looks;  // 도는 중에 생긴 것: GOD 모드의 손과 떨어뜨린 물건
        objects[i]->visuals(looks);
        render::add_visual_instances(looks, -1, frame.instances, &frame.overhead);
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
  god_->run(play_->runner.get());
  playing_.start();
  show_play();
  return true;
}

void Stage::stop() {
  if (!play_) return;
  playing_.stop();
  god_->run(nullptr);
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

void Stage::look_from(double yaw, double pitch) {
  Box box;
  for (const auto* list : {&instances_, &shells_}) for (const auto& instance : *list) if (selected_.empty() ? list == &instances_ : inside(instance.id, selected_)) box.add(instance);
  look(box);
  std::lock_guard<std::mutex> lock(scene_.mutex);
  scene_.look->yaw = yaw, scene_.look->pitch = pitch;
}

void Stage::look_at(const Keys& at) {
  Box box;
  for (const auto* list : {&instances_, &overhead_, &shells_}) for (const auto& instance : *list) if (at.empty() ? list == &instances_ : inside(instance.id, at)) box.add(instance);
  look(box);
}

void Stage::show_scene() {
  std::vector<render::Instance> shown = instances_, overhead = overhead_;
  render::Pose moved;
  std::optional<Keys> carried;  // 끄는 것
  if (dragged_) {
    const Target& target = targets_[static_cast<std::size_t>(dragged_->id - 1)];
    carried = target.at;
    const auto change = compose(place_of(dragged_->id), inverse(compose(target.parent, transform_of(target.pose))));
    moved = pose_from(change);
    if (dragged_->scale) {  // 제 자리를 가운데로 키운다
      const auto at = place_of(dragged_->id).translation;
      moved = {};
      for (int i = 0; i < 3; ++i) moved.r[i][i] = dragged_->by;
      moved.t = {at.x * (1.0 - dragged_->by), at.y * (1.0 - dragged_->by), at.z * (1.0 - dragged_->by)};
    }
  }
  const bool still = dragged_ && origins_ && targets_[static_cast<std::size_t>(dragged_->id - 1)].object && !dragged_->scale;  // 관절의 자리만 간다
  std::map<int, render::Pose> swings;  // 움직여 보는 것
  if (this->moving()) for (std::size_t i = 0; i < targets_.size(); ++i) swings[static_cast<int>(i) + 1] = pose_from(swung(targets_[i].at));
  const auto goes = [&](int id) { return carried && id > 0 && (carried->empty() || inside(id, *carried)); };
  const auto swing_of = [&](int id) { return goes(id) ? render::Pose{} : swings.count(id) > 0 ? swings.at(id) : render::Pose{}; };
  bones_shown_ = bones_;
  for (auto& bone : bones_shown_) {
    bone.chosen = targets_[static_cast<std::size_t>(bone.id - 1)].at == selected_;
    const auto swing = swing_of(bone.id);
    bone.head = swing.apply(bone.head), bone.tip = swing.apply(bone.tip);
    if (this->moving()) {  // 축과 범위는 바깥 관절을 따라간다
      const Keys& at = targets_[static_cast<std::size_t>(bone.id - 1)].at;
      const auto outer = pose_from(swung(Keys(at.begin(), at.end() - 2)));
      bone.from = outer.apply(bone.from), bone.zero = outer.rotate(bone.zero);
      if (bone.joint) {
        const auto axis = outer.rotate({bone.joint->axis[0], bone.joint->axis[1], bone.joint->axis[2]});
        bone.joint->axis = {axis.x, axis.y, axis.z}, bone.joint->position = swing_at(targets_[static_cast<std::size_t>(bone.id - 1)]);
      }
    }
    if (!goes(bone.id)) continue;
    bone.head = moved.apply(bone.head);
    if (!still) bone.tip = moved.apply(bone.tip);
    if (targets_[static_cast<std::size_t>(bone.id - 1)].at != *carried) bone.from = moved.apply(bone.from);
  }
  std::vector<render::Instance> shells;
  for (const auto& shell : shells_) if (!play_ && (collision_ || inside(shell.id, selected_))) shells.push_back(shell);
  if (collision_ && !play_) {
    for (auto* list : {&shown, &overhead}) for (auto& instance : *list) {  // 겉모습은 흐리게, 부딪히는 것만 집힌다
      instance.id = instance.id > 0 ? instance.id + kGhost : instance.id;
      if (instance.material.blend == render::Blend::Multiply) continue;
      instance.material.opacity *= 0.22F, instance.material.blend = render::Blend::Alpha, instance.material.see_through = true;
    }
  } else if (!shells.empty()) {  // 고른 것의 충돌 모양은 보이지 않는 부품일 때만
    std::erase_if(shells, [&](const auto& shell) { return std::any_of(instances_.begin(), instances_.end(), [&](const auto& one) { return one.id == shell.id; }) || targets_[static_cast<std::size_t>(shell.id - 1)].at != selected_; });
  }
  shown.insert(shown.end(), shells.begin(), shells.end());
  for (auto* list : {&shown, &overhead}) {
    for (auto& instance : *list) {
      const bool ghost = instance.id > kGhost;
      if (ghost) instance.id -= kGhost;
      if (goes(instance.id) && !still) instance.pose = moved * instance.pose;
      if (!swings.empty()) instance.pose = swing_of(instance.id) * instance.pose;
      if (ghost) {
        instance.id = -1;
        continue;
      }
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
