#pragma once
// 물건 안의 물건들이 어떻게 이어졌는지를 3D 위에 덧그리고 잡는다 (물체에 가리지 않는다).
//   뼈 = 관절의 자리에서 그 관절이 움직이는 것의 가운데까지. 점선 = 부모까지. 고른 관절에는 축 · 범위 · 지금 값의 손잡이, 고른 도형에는 면마다 손잡이
#include <QColor>
#include <QPainter>
#include <QPointF>
#include <QString>

#include <optional>
#include <vector>

#include "srf_simulator/config/object_config.hpp"
#include "srf_simulator/render/scene_renderer.hpp"

namespace srf_simulator::editor {

struct Bone {
  int id = 0;                    // 물건의 번호
  render::Vec3 head, tip, from;  // 관절의 자리 · 뼈의 끝 · 부모의 자리
  bool chosen = false;
  std::optional<JointConfig> joint;  // 없음 = 안 붙었다. 길이는 화면의 m, axis 는 세상 방향 (길이 1)
  JointConfig own;                   // 파일에 적힌 그대로 (축은 물건 기준)
  render::Vec3 zero{1, 0, 0};        // 도는 관절: position 0 일 때 뼈가 뻗는 방향 (축에 수직, 길이 1)
};

struct Knob {
  enum class Kind { Position, Lower, Upper, Face, Axis, Point, Between } kind = Kind::Position;
  int id = 0;
  int face = 0;  // Face: ±x · ±y · ±z = 1 -1 2 -2 3 -3. Point: 길의 몇째 점. Between: 그 점 앞에 새로 넣는다
  render::Vec3 at, axis, center;
  bool turns = false;  // axis 둘레로 돈다. 아니면 axis 를 따라 민다
  QColor color;
  QString text;  // 가리키거나 잡았을 때 곁에 보인다
};

const QColor& color_of(std::optional<JointType> joint);  // 관절의 종류마다 색 하나: 뼈 · 목록이 같이 쓴다

// 고른 관절의 손잡이 (고정이거나 안 붙은 것은 없다)
std::vector<Knob> knobs_of(const render::Camera& camera, const Bone& bone);
void paint(QPainter& painter, const render::Camera& camera, const std::vector<Bone>& bones, const std::vector<Knob>& knobs, std::optional<std::size_t> lit);
void paint_path(QPainter& painter, const render::Camera& camera, const std::vector<render::Vec3>& points);  // 가는 쪽으로 화살표
void paint_motion(QPainter& painter, const render::Camera& camera, const std::vector<render::Vec3>& way, const std::vector<render::Vec3>& keys);  // 움직임이 지나는 길과 키의 자리
std::optional<render::Vec3> on_floor(const render::Camera& camera, const QPointF& at, double z);  // 커서가 가리키는 높이 z 의 자리
std::optional<std::size_t> knob_at(const render::Camera& camera, const std::vector<Knob>& knobs, const QPointF& at);
int bone_at(const render::Camera& camera, const std::vector<Bone>& bones, const QPointF& at);  // 관절의 동그라미. 0 = 없다
std::optional<render::Vec3> pointed(const render::Camera& camera, const Knob& knob, const QPointF& to);  // 축 손잡이: 커서가 가리키는 방향 (길이 1)
double pulled(const render::Camera& camera, const Knob& knob, const QPointF& from, const QPointF& to);  // 커서가 간 만큼: m · rad
void say(QPainter& painter, const QPointF& at, const QString& text, const QColor& color);  // 어두운 판 위의 글

}  // namespace srf_simulator::editor
