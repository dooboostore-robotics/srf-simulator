#pragma once
// Ctrl + 마우스로 장면을 고친다 (GPU · CPU 두 화면이 같은 상태를 쓰도록 여기에 둔다). 이벤트를 먹었으면 true (그러면 카메라는 안 돈다).
//   Ctrl+왼쪽 끌기          물체를 바닥 위에서 옮긴다 — 잡은 높이의 수평면에서 커서가 움직인 만큼만 (빈 바닥 클릭이면 SceneEdits::add)
//   Ctrl+Shift+왼쪽 끌기    물체를 위아래로 든다 (놓으면 떨어진다)
//   Ctrl+Alt+왼쪽 끌기      물체를 끈 방향으로 돌린다
//   Ctrl+Alt+Shift+끌기     물체를 눕히고 세운다 (위로 끌면 세우고 아래로 끌면 눕힌다)
//   Ctrl+오른쪽 클릭        물체를 치운다
// 무엇을 할지는 SharedScene::edits 의 콜백이 정한다 (비어 있는 편집은 하지 않는다).
// macOS: Qt 는 ⌘ 를 Ctrl, Control 키를 Meta 로 준다. 그리고 Control+클릭은 macOS 가 오른쪽 클릭으로 바꿔 보낸다.
//   그래서 Control · ⌘ 둘 다 Ctrl 로 받고, "Meta(=Control)+오른쪽" 은 Control+왼쪽 클릭으로 본다. 맥에서 치우기는 ⌘+오른쪽 클릭 (두 손가락 클릭) 이다.
#include <QMouseEvent>
#include <QPainter>
#include <QPolygonF>

#include <cmath>
#include <mutex>
#include <optional>
#include <utility>

#include "srf_simulator/scene/scene_pick.hpp"
#include "srf_simulator/scene/shared_scene.hpp"

namespace srf_simulator {

class SceneEditor {
 public:
  bool press(SharedScene& scene, const QMouseEvent* event, const render::Camera& camera) {
    const auto mods = event->modifiers();
#ifdef Q_OS_MACOS
    const bool control_click = event->button() == Qt::RightButton && (mods & Qt::MetaModifier);  // macOS 가 바꾼 Control+왼쪽
    const bool ctrl = (mods & Qt::ControlModifier) || (mods & Qt::MetaModifier);
#else
    const bool control_click = false;
    const bool ctrl = mods & Qt::ControlModifier;
#endif
    const bool left = event->button() == Qt::LeftButton || control_click;
    const bool right = event->button() == Qt::RightButton && !control_click;
    const SceneEdits& edits = scene.edits;
    if (!(left || right) || (!ctrl && !(left && edits.select))) return false;
    const QPointF at = event->position();
    if (left && !ctrl && edits.handles) {
      if (const auto handles = edits.handles(); handles && (handle_ = handle_at(camera, edits, *handles, at)) != Handle::None) {
        hit_ = {handles->id, handles->at.x, handles->at.y, handles->at.z};
        if (is_ring(handle_)) {
          axis_ = *handles->axes[ring_index(handle_)];
          const render::Vec3 out = minus(camera.world_from_optical.t, handles->at);
          edge_on_ = std::fabs(dot(axis_, out)) < 0.5 * std::sqrt(dot(out, out));  // 비스듬한 면에서는 조금만 벗어나도 각이 튄다
        }
        start_ = along_handle(camera, at).value_or(0.0);
        return true;
      }
    }
    std::vector<render::Instance> instances;
    {
      std::lock_guard<std::mutex> lock(scene.mutex);
      instances = scene.instances;
    }
    std::optional<SceneHit> hit;
    render::Vec3 touched;  // 잡은 점
    if (edits.select) {
      if (const auto surface = pick_surface(instances, camera, at.x(), at.y())) {
        touched = surface->second;
        const render::Vec3 place = edits.place ? edits.place(surface->first) : touched;
        hit = SceneHit{surface->first, place.x, place.y, place.z};
      } else if (const auto ground = ground_point(camera, at.x(), at.y())) {
        touched = {ground->first, ground->second, 0.0};
      }
    } else if ((hit = pick_object(instances, camera, at.x(), at.y()))) {
      touched = {hit->x, hit->y, hit->z};
    }
    if (!ctrl && !(hit && edits.grabs && edits.grabs(hit->id))) {  // 누르고 그대로 떼면 고른다. 끌면 카메라가 돈다
      clicked_ = std::pair{hit ? hit->id : 0, touched};
      clicked_at_ = at;
      return false;
    }
    if (!ctrl) edits.select(hit->id, touched);  // 누르는 때 고르고, 이어서 끌면 옮긴다
    if (right) {  // 치우기
      if (hit && edits.remove) edits.remove(hit->id);
      return true;
    }
    const bool shift = mods & Qt::ShiftModifier, alt = mods & Qt::AltModifier;
    if (hit) {
      mode_ = shift && alt ? Mode::Tip : shift ? Mode::Lift : alt ? Mode::Rotate : Mode::Move;
      if ((mode_ == Mode::Lift || mode_ == Mode::Tip) && edits.liftable && !edits.liftable(hit->id)) return true;  // 바닥에 서 있는 물체
      tipped_ = 0;
      dragging_ = true;
      hit_ = *hit;
      start_y_ = at.y();
      pixels_per_meter_ = pixels_per_meter_up(camera, touched.x, touched.y, touched.z);
      height_ = touched.z;
      grab_ = plane_point(camera, at.x(), at.y(), height_);  // 잡은 높이에서 커서가 가리킨 점 (끈 만큼 = 이 점에서 움직인 만큼)
      return true;
    }
    if (!shift && !alt && edits.add) {  // 빈 바닥: 새로 놓는다
      if (const auto g = ground_point(camera, at.x(), at.y())) edits.add(g->first, g->second);
    }
    return true;
  }

  bool move(SharedScene& scene, const QMouseEvent* event, const render::Camera& camera) {
    if (clicked_ && (event->position() - clicked_at_).manhattanLength() > 4.0) clicked_.reset();
    const SceneEdits& edits = scene.edits;
    const QPointF at = event->position();
    if (handle_ != Handle::None) {
      if (const auto now = along_handle(camera, at)) {
        const double by = *now - start_;
        if (handle_ == Handle::Size && edits.resize && start_ > 0.0) edits.resize(hit_.id, *now / start_);
        if (handle_ == Handle::X && edits.move) edits.move(hit_.id, hit_.x + by, hit_.y);
        if (handle_ == Handle::Y && edits.move) edits.move(hit_.id, hit_.x, hit_.y + by);
        if (handle_ == Handle::Z && edits.lift) edits.lift(hit_.id, hit_.z + by, true);
        if (is_ring(handle_) && edits.turn) edits.turn(hit_.id, static_cast<int>(ring_index(handle_)), std::remainder(by, 2.0 * M_PI));
      }
      return true;
    }
    if (edits.handles && event->buttons() == Qt::NoButton) {  // 가리킨 손잡이를 밝힌다
      const auto handles = edits.handles();
      hover_ = handles ? handle_at(camera, edits, *handles, at) : Handle::None;
    }
    if (!dragging_) return false;
    switch (mode_) {
      case Mode::Move:
        // 물체 가운데 (hit_) 를 커서가 잡은 점에서 움직인 만큼만 옮긴다 — 바닥 점으로 보내면 높은 물체 (책상 위) 가 비스듬한 시점에서 팍 튄다
        if (const auto g = plane_point(camera, at.x(), at.y(), height_); g && grab_ && edits.move)
          edits.move(hit_.id, hit_.x + g->first - grab_->first, hit_.y + g->second - grab_->second);
        break;
      case Mode::Lift: {  // 화면 위로 끈 만큼 올린다
        const double z = std::max(0.0, hit_.z + (start_y_ - at.y()) / pixels_per_meter_);
        if (edits.lift) edits.lift(hit_.id, z, true);
        lifted_ = true;
        break;
      }
      case Mode::Tip: {  // 화면 위로 25 화소 넘게 끌면 세우고, 아래로 넘게 끌면 눕힌다 (바뀔 때 한 번만 보낸다)
        const double dy = start_y_ - at.y();
        const int want = dy > 25.0 ? 1 : dy < -25.0 ? -1 : 0;
        if (want != 0 && want != tipped_) {
          if (edits.tip) edits.tip(hit_.id, want < 0);
          tipped_ = want;
        }
        break;
      }
      case Mode::Rotate:
        if (const auto g = plane_point(camera, at.x(), at.y(), hit_.z); g && edits.rotate) edits.rotate(hit_.id, std::atan2(g->second - hit_.y, g->first - hit_.x));
        break;
    }
    return true;
  }

  bool release(SharedScene& scene) {
    if (std::exchange(handle_, Handle::None) != Handle::None) return true;
    if (clicked_) {
      const auto [id, at] = *std::exchange(clicked_, std::nullopt);
      scene.edits.select(id, at);
      return false;
    }
    const bool was = dragging_;
    if (was && mode_ == Mode::Lift && lifted_ && scene.edits.lift) scene.edits.lift(hit_.id, hit_.z, false);  // 놓는다: 중력으로 떨어진다
    dragging_ = lifted_ = false;
    return was;
  }

  // 손잡이를 덧그린다: 물체에 가리지 않고, 멀어도 같은 크기
  void paint(QPainter& painter, const SharedScene& scene, const render::Camera& camera) const {
    if (scene.edits.overlay) scene.edits.overlay(painter, camera);
    if (!scene.edits.handles) return;
    const auto handles = scene.edits.handles();
    if (!handles) return;
    painter.setRenderHint(QPainter::Antialiasing);
    const auto lit = handle_ != Handle::None ? handle_ : hover_;
    const auto draw = [&](Handle which, const QColor& color, bool arrow) {
      QPolygonF line;
      for (const auto& p : handle_line(camera, *handles, which)) line << p;
      if (line.size() < 2) return;
      const QColor shown = which == lit ? QColor(255, 214, 60) : color;
      painter.setBrush(Qt::NoBrush);
      painter.setPen(QPen(QColor(0, 0, 0, 90), arrow ? 6.0 : 4.5, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
      painter.drawPolyline(line);
      painter.setPen(QPen(shown, arrow ? 3.5 : 2.2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
      painter.drawPolyline(line);
      if (!arrow) return;
      const QPointF tip = line.back(), along = tip - line.front();
      const double length = std::hypot(along.x(), along.y());
      if (length < 6.0) return;  // 눈 쪽을 본다
      const QPointF u = along / length, side(-u.y(), u.x());
      painter.setPen(Qt::NoPen);
      painter.setBrush(shown);
      painter.drawPolygon(QPolygonF{tip + u * 14.0, tip + side * 6.5, tip - side * 6.5});
    };
    draw(Handle::Roll, QColor(236, 72, 72), false);
    draw(Handle::Pitch, QColor(70, 190, 90), false);
    draw(Handle::Yaw, QColor(72, 130, 255), false);
    draw(Handle::X, QColor(236, 72, 72), true);
    draw(Handle::Y, QColor(70, 190, 90), true);
    if (lifts(scene.edits, *handles)) draw(Handle::Z, QColor(72, 130, 255), true);
    if (const auto line = handle_line(camera, *handles, Handle::Size); line.size() == 2) {
      painter.setPen(QPen(QColor(255, 255, 255, 110), 1.5, Qt::DashLine));
      painter.drawLine(line[0], line[1]);
      painter.setPen(QPen(QColor(0, 0, 0, 120), 1.5));
      painter.setBrush(lit == Handle::Size ? QColor(255, 214, 60) : QColor(250, 250, 250));
      painter.drawRect(QRectF(line[1].x() - 6.5, line[1].y() - 6.5, 13.0, 13.0));
      if (handle_ == Handle::Size) {
        const QString text = QString("× %1").arg(*handles->scale, 0, 'g', 4);
        const QRectF box(line[1].x() + 14.0, line[1].y() - 12.0, painter.fontMetrics().horizontalAdvance(text) + 14.0, 24.0);
        painter.fillRect(box, QColor(20, 22, 26, 220));
        painter.setPen(QColor(255, 214, 60));
        painter.drawText(box, Qt::AlignCenter, text);
      }
    }
  }

 private:
  enum class Handle { None, X, Y, Z, Roll, Pitch, Yaw, Size };
  static bool is_ring(Handle handle) { return handle == Handle::Roll || handle == Handle::Pitch || handle == Handle::Yaw; }
  static std::size_t ring_index(Handle handle) { return static_cast<std::size_t>(handle) - static_cast<std::size_t>(Handle::Roll); }
  static double dot(const render::Vec3& a, const render::Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
  static render::Vec3 cross(const render::Vec3& a, const render::Vec3& b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
  static render::Vec3 minus(const render::Vec3& a, const render::Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
  static render::Vec3 times(const render::Vec3& a, double k) { return {a.x * k, a.y * k, a.z * k}; }
  // 고리의 면 위에서 toward 에 가장 가까운 방향 (길이 1). 축과 나란하면 아무 쪽이나
  static render::Vec3 on_ring(const render::Vec3& axis, const render::Vec3& toward) {
    render::Vec3 out = minus(toward, times(axis, dot(toward, axis)));
    if (dot(out, out) < 1e-9 * dot(toward, toward)) out = cross(axis, std::fabs(axis.x) < 0.9 ? render::Vec3{1, 0, 0} : render::Vec3{0, 1, 0});
    return times(out, 1.0 / std::sqrt(dot(out, out)));
  }

  // 손잡이의 화면 선 (화소). 팔 길이는 늘 창 높이의 0.13 배
  static std::vector<QPointF> handle_line(const render::Camera& camera, const SceneEdits::Handles& handles, Handle which) {
    const render::Vec3 c = handles.at;
    const double depth = camera.world_from_optical.inverse().apply(c).z;
    if (depth <= camera.near) return {};
    if (which == Handle::Size) {  // 가운데에서 화면의 오른쪽 위로: 어느 쪽에서 봐도 같은 자리
      const auto middle = project_point(camera, c);
      if (!middle || !handles.scale) return {};
      const double out = 0.13 * camera.height;
      return {QPointF(middle->first, middle->second), QPointF(middle->first + out, middle->second - out)};
    }
    const double arm = 0.13 * camera.height * depth / camera.fx;
    std::vector<render::Vec3> points;
    if (is_ring(which)) {  // 눈 쪽의 반만: 셋이 겹쳐도 어느 것인지 보이게. 거의 마주 본 고리는 다
      const auto& axis = handles.axes[ring_index(which)];
      if (!axis) return {};
      const render::Vec3 eye = minus(camera.world_from_optical.t, c), u = on_ring(*axis, eye), v = cross(*axis, u);
      const double far = std::sqrt(dot(eye, eye));
      for (int i = -32; i <= 32; ++i) {
        const double a = i * M_PI / 32, r = 0.72 * arm;
        const render::Vec3 off{r * (u.x * std::cos(a) + v.x * std::sin(a)), r * (u.y * std::cos(a) + v.y * std::sin(a)), r * (u.z * std::cos(a) + v.z * std::sin(a))};
        if (dot(off, eye) >= -0.25 * r * far) points.push_back({c.x + off.x, c.y + off.y, c.z + off.z});
      }
    } else {
      for (const double s : {0.12 * arm, arm}) points.push_back({c.x + (which == Handle::X ? s : 0.0), c.y + (which == Handle::Y ? s : 0.0), c.z + (which == Handle::Z ? s : 0.0)});
    }
    std::vector<QPointF> out;
    for (const auto& p : points) if (const auto pixel = project_point(camera, p)) out.emplace_back(pixel->first, pixel->second);
    return out;
  }

  static bool lifts(const SceneEdits& edits, const SceneEdits::Handles& handles) { return !edits.liftable || edits.liftable(handles.id); }

  static Handle handle_at(const render::Camera& camera, const SceneEdits& edits, const SceneEdits::Handles& handles, const QPointF& at) {
    Handle best = Handle::None;
    if (const auto line = handle_line(camera, handles, Handle::Size); line.size() == 2 && std::hypot(at.x() - line[1].x(), at.y() - line[1].y()) < 11.0) return Handle::Size;
    double nearest = 9.0;  // 화소
    for (const Handle which : {Handle::Z, Handle::X, Handle::Y, Handle::Yaw, Handle::Pitch, Handle::Roll}) {
      if (which == Handle::Z && !lifts(edits, handles)) continue;
      const auto line = handle_line(camera, handles, which);
      for (std::size_t i = 1; i < line.size(); ++i) {
        const QPointF a = line[i - 1], ab = line[i] - a, ap = at - a;
        const double length = QPointF::dotProduct(ab, ab);
        const double longest = is_ring(which) ? 1.0 : 1.15;  // 화살촉까지
        const double t = length > 0.0 ? std::clamp(QPointF::dotProduct(ap, ab) / length, 0.0, longest) : 0.0;
        const QPointF off = ap - ab * t;
        const double distance = std::hypot(off.x(), off.y());
        if (distance < nearest) nearest = distance, best = which;
      }
    }
    return best;
  }

  // 커서가 손잡이를 따라 어디인가: 축이면 m, 고리면 rad, 크기면 가운데에서 떨어진 화소
  [[nodiscard]] std::optional<double> along_handle(const render::Camera& camera, const QPointF& at) const {
    if (handle_ == Handle::Size) {
      const auto middle = project_point(camera, {hit_.x, hit_.y, hit_.z});
      return middle ? std::optional(std::hypot(at.x() - middle->first, at.y() - middle->second)) : std::nullopt;
    }
    render::Vec3 d = camera.world_from_optical.rotate({(at.x() - camera.cx) / camera.fx, (at.y() - camera.cy) / camera.fy, 1.0});
    const double length = std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
    d = {d.x / length, d.y / length, d.z / length};
    const render::Vec3 o = camera.world_from_optical.t, w{hit_.x - o.x, hit_.y - o.y, hit_.z - o.z};
    if (is_ring(handle_) && edge_on_) {  // 비스듬히 본 고리는 선처럼: 선을 따라 끈 만큼 (앞쪽이 커서를 따라온다)
      const render::Vec3 c{hit_.x, hit_.y, hit_.z}, along = cross(axis_, on_ring(axis_, times(w, -1.0)));
      const double arm = 0.13 * camera.height * camera.world_from_optical.inverse().apply(c).z / camera.fx * 0.72;
      const auto from = project_point(camera, c), to = project_point(camera, {c.x + along.x * arm, c.y + along.y * arm, c.z + along.z * arm});
      if (!from || !to) return std::nullopt;
      const double ux = to->first - from->first, uy = to->second - from->second, size = ux * ux + uy * uy;
      if (size < 1.0) return std::nullopt;
      return ((at.x() - from->first) * ux + (at.y() - from->second) * uy) / size;
    }
    if (is_ring(handle_)) {  // 고리의 면에서 커서가 가리킨 각
      const double facing = dot(d, axis_), t = std::fabs(facing) > 1e-6 ? dot(w, axis_) / facing : -1.0;
      if (t <= 0.0) return std::nullopt;
      const render::Vec3 off = minus(times(d, t), w), u = on_ring(axis_, {1, 0, 0});
      return std::atan2(dot(off, cross(axis_, u)), dot(off, u));
    }
    const double b = handle_ == Handle::X ? d.x : handle_ == Handle::Y ? d.y : d.z, wa = handle_ == Handle::X ? w.x : handle_ == Handle::Y ? w.y : w.z;
    if (1.0 - b * b < 1e-4) return std::nullopt;  // 축을 따라 본다
    return (b * (w.x * d.x + w.y * d.y + w.z * d.z) - wa) / (1.0 - b * b);
  }

  Handle handle_ = Handle::None, hover_ = Handle::None;
  double start_ = 0.0;
  render::Vec3 axis_{0, 0, 1};  // 잡은 고리의 축
  bool edge_on_ = false;       // 잡은 때 고리를 비스듬히 보았다
  enum class Mode { Move, Lift, Rotate, Tip };
  int tipped_ = 0;  // 마지막으로 보낸 방향 (1 세움, -1 눕힘)
  bool dragging_ = false, lifted_ = false;
  Mode mode_ = Mode::Move;
  SceneHit hit_;
  std::optional<std::pair<double, double>> grab_;
  std::optional<std::pair<int, render::Vec3>> clicked_;  // 눌렀다 (아직 끌지 않았다): 물체와 자리
  QPointF clicked_at_;
  double height_ = 0.0;  // 잡은 높이
  double start_y_ = 0.0, pixels_per_meter_ = 300.0;
};

}  // namespace srf_simulator
