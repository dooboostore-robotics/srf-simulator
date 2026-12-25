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
    if (!ctrl && !(hit && edits.selected && edits.selected(hit->id))) {  // 누르고 그대로 떼면 고른다. 끌면 카메라가 돈다
      clicked_ = std::pair{hit ? hit->id : 0, touched};
      clicked_at_ = at;
      return false;
    }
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
    if (!dragging_) return false;
    const SceneEdits& edits = scene.edits;
    const QPointF at = event->position();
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

 private:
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
