#include "bones.hpp"

#include <QFontMetricsF>
#include <QPainterPath>
#include <QPolygonF>

#include <algorithm>
#include <cmath>

#include "srf_simulator/scene/scene_pick.hpp"

namespace srf_simulator::editor {

using render::Vec3;

namespace {
double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 cross(const Vec3& a, const Vec3& b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
Vec3 along(const Vec3& a, const Vec3& way, double k) { return {a.x + way.x * k, a.y + way.y * k, a.z + way.z * k}; }

std::optional<QPointF> pixel(const render::Camera& camera, const Vec3& at) {
  const auto out = project_point(camera, at);
  return out ? std::optional(QPointF(out->first, out->second)) : std::nullopt;
}
// 화면에서 늘 같은 크기로 보이는 길이 (옮기는 화살표 = 1)
double arm(const render::Camera& camera, const Vec3& at) { return 0.13 * camera.height * std::max(camera.near, camera.world_from_optical.inverse().apply(at).z) / camera.fx; }

Vec3 around(const Bone& bone, double angle, double radius) {
  const Vec3 axis{bone.joint->axis[0], bone.joint->axis[1], bone.joint->axis[2]}, side = cross(axis, bone.zero);
  return along(along(bone.head, bone.zero, radius * std::cos(angle)), side, radius * std::sin(angle));
}
constexpr double kAxis = 1.75;  // 축의 끝
constexpr double kRing = 1.45;  // 돌리는 고리 (0.72) · 옮기는 화살표 (1.15) 의 바깥

QString value_of(JointType type, double value) { return type == JointType::Prismatic ? QString::number(value * 1000.0, 'f', 0) + " mm" : QString::number(value * 180.0 / M_PI, 'f', 1) + "°"; }

void line(QPainter& painter, const QPolygonF& points, const QColor& color, double width, Qt::PenStyle style = Qt::SolidLine) {
  painter.setBrush(Qt::NoBrush);
  if (style == Qt::SolidLine) {
    painter.setPen(QPen(QColor(0, 0, 0, 110), width + 2.0, style, Qt::RoundCap, Qt::RoundJoin));
    painter.drawPolyline(points);
  }
  painter.setPen(QPen(color, width, style, Qt::RoundCap, Qt::RoundJoin));
  painter.drawPolyline(points);
}
}  // namespace

const QColor& color_of(std::optional<JointType> joint) {
  static const QColor loose(150, 155, 165), fixed(196, 200, 210), turns(255, 160, 60), spins(255, 120, 170), slides(80, 200, 235);
  if (!joint) return loose;
  switch (*joint) {
    case JointType::Revolute: return turns;
    case JointType::Continuous: return spins;
    case JointType::Prismatic: return slides;
    case JointType::Fixed: break;
  }
  return fixed;
}

std::vector<Knob> knobs_of(const render::Camera& camera, const Bone& bone) {
  std::vector<Knob> out;
  if (!bone.joint || bone.joint->type == JointType::Fixed) return out;
  const JointConfig& joint = *bone.joint;
  const Vec3 axis{joint.axis[0], joint.axis[1], joint.axis[2]};
  const bool turns = joint.type != JointType::Prismatic;
  const double radius = kRing * arm(camera, bone.head);
  const auto put = [&](Knob::Kind kind, double value, const QColor& color) {
    const Vec3 rest = turns ? bone.head : along(bone.head, axis, -joint.position);  // head 는 이미 밀린 자리다
    out.push_back({kind, bone.id, 0, turns ? around(bone, value, kind == Knob::Kind::Position ? radius * 1.12 : radius) : along(rest, axis, value), axis, bone.head, turns, color, value_of(joint.type, value)});
  };
  if (joint.lower) put(Knob::Kind::Lower, *joint.lower, QColor(245, 245, 245));
  if (joint.upper) put(Knob::Kind::Upper, *joint.upper, QColor(245, 245, 245));
  const auto two = [](double value) { return QString::number(value + 0.0, 'g', 2); };
  const JointConfig& own = bone.own;
  out.push_back({Knob::Kind::Axis, bone.id, 0, along(bone.head, axis, kAxis * arm(camera, bone.head)), axis, bone.head, false, QColor(190, 130, 255), QString("(%1, %2, %3)").arg(two(own.axis[0]), two(own.axis[1]), two(own.axis[2]))});
  put(Knob::Kind::Position, joint.position, QColor(255, 214, 60));
  return out;
}

void say(QPainter& painter, const QPointF& at, const QString& text, const QColor& color) {
  const QFont font = painter.font();
  const QFontMetricsF metrics(font);
  const QRectF box(at.x(), at.y() - 11.0, metrics.horizontalAdvance(text) + 14.0, 22.0);
  painter.setPen(Qt::NoPen);
  painter.setBrush(QColor(20, 22, 26, 225));
  painter.drawRoundedRect(box, 4.0, 4.0);
  QPainterPath letters;  // drawText 의 글자 텍스처는 GL 화면과 섞여 깨질 때가 있다: 윤곽을 칠한다
  letters.addText(box.left() + 7.0, box.center().y() + (metrics.ascent() - metrics.descent()) / 2.0, font, text);
  painter.fillPath(letters, color);
}

void paint(QPainter& painter, const render::Camera& camera, const std::vector<Bone>& bones, const std::vector<Knob>& knobs, std::optional<std::size_t> lit) {
  painter.setRenderHint(QPainter::Antialiasing);
  for (const bool chosen : {false, true}) {  // 고른 것을 맨 위에
    for (const auto& bone : bones) {
      if (bone.chosen != chosen) continue;
      const auto head = pixel(camera, bone.head), tip = pixel(camera, bone.tip), from = pixel(camera, bone.from);
      if (!head) continue;
      const QColor color = color_of(bone.joint ? std::optional(bone.joint->type) : std::nullopt);
      if (from) line(painter, QPolygonF{*from, *head}, QColor(230, 232, 238, chosen ? 220 : 130), 1.3, Qt::DashLine);
      if (tip) {  // 블렌더의 뼈: 관절 쪽이 넓은 마름모
        const QPointF way = *tip - *head;
        const double length = std::hypot(way.x(), way.y());
        if (length > 6.0) {
          const QPointF u = way / length, side(-u.y(), u.x());
          const double wide = std::clamp(length * 0.1, 3.5, 11.0);
          const QPointF waist = *head + way * 0.16, left = waist + side * wide, right = waist - side * wide;
          const auto fill = [&](const QPolygonF& shape, int shade) {
            QColor tone = color.darker(shade);
            tone.setAlpha(chosen ? 210 : 120);
            painter.setPen(Qt::NoPen), painter.setBrush(tone);
            painter.drawPolygon(shape);
          };
          fill({*head, left, *tip, waist}, 100), fill({*head, waist, *tip, right}, 150);
          painter.setBrush(Qt::NoBrush);
          painter.setPen(QPen(chosen ? QColor(255, 255, 255, 230) : QColor(0, 0, 0, 130), chosen ? 1.6 : 1.0));
          painter.drawPolygon(QPolygonF{*head, left, *tip, right});
        }
      }
      if (chosen && bone.joint && bone.joint->type != JointType::Fixed) {
        const JointConfig& joint = *bone.joint;
        const Vec3 axis{joint.axis[0], joint.axis[1], joint.axis[2]};
        const double unit = arm(camera, bone.head), radius = kRing * unit;
        if (joint.type == JointType::Prismatic) {
          const Vec3 rest = along(bone.head, axis, -joint.position);
          const auto a = pixel(camera, along(rest, axis, *joint.lower)), b = pixel(camera, along(rest, axis, *joint.upper));
          if (const auto end = pixel(camera, along(bone.head, axis, kAxis * unit))) line(painter, {*head, *end}, color, 1.6, Qt::DashDotLine);
          if (a && b) line(painter, {*a, *b}, color, 3.0);
        } else {
          const auto a = pixel(camera, along(bone.head, axis, -radius)), b = pixel(camera, along(bone.head, axis, kAxis * unit));  // 축
          if (a && b) line(painter, {*a, *b}, color, 1.6, Qt::DashDotLine);
          const double lower = joint.lower.value_or(-M_PI), upper = joint.upper.value_or(M_PI);
          QPolygonF arc;
          const int steps = std::clamp(static_cast<int>((upper - lower) / 0.08), 8, 400);
          for (int i = 0; i <= steps; ++i) if (const auto p = pixel(camera, around(bone, lower + (upper - lower) * i / steps, radius))) arc << *p;
          if (joint.lower) {  // 움직이는 범위: 부채꼴
            QPolygonF fan = arc;
            fan << *head;
            QColor tone = color;
            tone.setAlpha(60);
            painter.setPen(Qt::NoPen), painter.setBrush(tone);
            painter.drawPolygon(fan, Qt::WindingFill);
          }
          line(painter, arc, color, 2.4);
          if (const auto now = pixel(camera, around(bone, joint.position, radius * 1.12))) line(painter, {*head, *now}, QColor(255, 214, 60), 2.0);
        }
      }
      painter.setPen(QPen(QColor(20, 22, 26), 1.6));
      painter.setBrush(chosen ? QColor(255, 255, 255) : color);
      if (bone.joint && bone.joint->type == JointType::Fixed) painter.drawRect(QRectF(head->x() - 5.0, head->y() - 5.0, 10.0, 10.0));
      else painter.drawEllipse(*head, 6.0, 6.0);
      if (!bone.joint) painter.setBrush(QColor(20, 22, 26)), painter.drawEllipse(*head, 2.5, 2.5);  // 속이 빈 동그라미 = 안 붙었다
    }
  }
  for (std::size_t i = 0; i < knobs.size(); ++i) {
    const auto at = pixel(camera, knobs[i].at);
    if (!at) continue;
    const bool on = lit == i;
    painter.setPen(QPen(QColor(20, 22, 26), 1.6));
    painter.setBrush(on ? QColor(255, 214, 60) : knobs[i].color);
    const double r = on ? 7.5 : knobs[i].kind == Knob::Kind::Between ? 3.0 : knobs[i].kind == Knob::Kind::Face ? 5.0 : 6.0;
    if (knobs[i].kind == Knob::Kind::Position || knobs[i].kind == Knob::Kind::Axis || knobs[i].kind == Knob::Kind::Between) painter.drawEllipse(*at, r + 1.0, r + 1.0);
    else painter.drawRect(QRectF(at->x() - r, at->y() - r, 2 * r, 2 * r));
    if (on || knobs[i].kind == Knob::Kind::Position || knobs[i].kind == Knob::Kind::Point) say(painter, *at + QPointF(13.0, 14.0), knobs[i].text, QColor(255, 214, 60));
  }
}

void paint_path(QPainter& painter, const render::Camera& camera, const std::vector<Vec3>& points) {
  painter.setRenderHint(QPainter::Antialiasing);
  const QColor color(90, 210, 255);
  for (std::size_t i = 0; i + 1 < points.size(); ++i) {
    const auto a = pixel(camera, points[i]), b = pixel(camera, points[i + 1]);
    if (!a || !b) continue;
    const QPointF way = *b - *a;
    const double length = std::hypot(way.x(), way.y());
    if (length < 2.0) continue;
    line(painter, {*a, *b}, color, 2.4);
    const QPointF u = way / length, side(-u.y(), u.x()), tip = *a + way * 0.72;
    painter.setPen(QPen(QColor(20, 22, 26), 1.0)), painter.setBrush(color);
    painter.drawPolygon(QPolygonF{tip + u * 8.0, tip - u * 5.0 + side * 6.0, tip - u * 5.0 - side * 6.0});
  }
}

void paint_motion(QPainter& painter, const render::Camera& camera, const std::vector<Vec3>& way, const std::vector<Vec3>& keys) {
  painter.setRenderHint(QPainter::Antialiasing);
  for (std::size_t i = 0; i + 1 < way.size(); ++i) if (const auto a = pixel(camera, way[i]), b = pixel(camera, way[i + 1]); a && b) line(painter, {*a, *b}, QColor(90, 210, 255), 2.4);
  painter.setPen(QPen(QColor(20, 22, 26), 1.4)), painter.setBrush(QColor(255, 214, 60));
  for (const auto& key : keys) if (const auto at = pixel(camera, key)) painter.drawPolygon(QPolygonF{*at + QPointF(0, -7), *at + QPointF(7, 0), *at + QPointF(0, 7), *at + QPointF(-7, 0)});
}

std::optional<Vec3> on_floor(const render::Camera& camera, const QPointF& at, double z) {
  const Vec3 eye = camera.world_from_optical.t, d = camera.world_from_optical.rotate({(at.x() - camera.cx) / camera.fx, (at.y() - camera.cy) / camera.fy, 1.0});
  const double t = std::fabs(d.z) > 1e-6 ? (z - eye.z) / d.z : -1.0;
  if (t <= 0.0 || t > 500.0) return std::nullopt;
  return along(eye, d, t);
}

std::optional<std::size_t> knob_at(const render::Camera& camera, const std::vector<Knob>& knobs, const QPointF& at) {
  std::optional<std::size_t> best;
  double nearest = 11.0;
  for (std::size_t i = 0; i < knobs.size(); ++i) {
    const auto p = pixel(camera, knobs[i].at);
    if (!p) continue;
    const double far = std::hypot(p->x() - at.x(), p->y() - at.y());
    if (far <= nearest) nearest = far, best = i;  // 같은 자리면 뒤의 것 (지금 값)
  }
  return best;
}

int bone_at(const render::Camera& camera, const std::vector<Bone>& bones, const QPointF& at) {
  int best = 0;
  double nearest = 9.0;
  for (const auto& bone : bones) {
    const auto p = pixel(camera, bone.head);
    if (!p) continue;
    const double far = std::hypot(p->x() - at.x(), p->y() - at.y());
    if (far < nearest) nearest = far, best = bone.id;
  }
  return best;
}

std::optional<Vec3> pointed(const render::Camera& camera, const Knob& knob, const QPointF& to) {
  // 관절을 가운데 둔 공 위의 점. 공 밖을 가리키면 그쪽 가장자리. 뒤를 보던 축은 뒤에서 움직인다
  const Vec3 eye = camera.world_from_optical.t, d = camera.world_from_optical.rotate({(to.x() - camera.cx) / camera.fx, (to.y() - camera.cy) / camera.fy, 1.0});
  const Vec3 out{knob.at.x - knob.center.x, knob.at.y - knob.center.y, knob.at.z - knob.center.z}, view{eye.x - knob.center.x, eye.y - knob.center.y, eye.z - knob.center.z};
  const double a = dot(d, d), b = dot(view, d), c = dot(view, view) - dot(out, out), root = b * b - a * c;
  const double side = dot(out, d) > 0.0 ? 1.0 : -1.0;
  Vec3 at = along(view, d, (-b + side * std::sqrt(std::max(0.0, root))) / a);
  const double length = std::sqrt(dot(at, at));
  if (length < 1e-9) return std::nullopt;
  return Vec3{at.x / length, at.y / length, at.z / length};
}

double pulled(const render::Camera& camera, const Knob& knob, const QPointF& from, const QPointF& to) {
  const Vec3 eye = camera.world_from_optical.t;
  const auto ray = [&](const QPointF& at) { return camera.world_from_optical.rotate({(at.x() - camera.cx) / camera.fx, (at.y() - camera.cy) / camera.fy, 1.0}); };
  const Vec3 out{knob.at.x - knob.center.x, knob.at.y - knob.center.y, knob.at.z - knob.center.z};
  const Vec3 view{eye.x - knob.center.x, eye.y - knob.center.y, eye.z - knob.center.z};
  if (knob.turns && std::fabs(dot(knob.axis, view)) > 0.35 * std::sqrt(dot(view, view))) {  // 고리의 면에서 가리킨 각
    const auto angle = [&](const QPointF& at) -> std::optional<double> {
      const Vec3 d = ray(at);
      const double facing = dot(d, knob.axis), t = std::fabs(facing) > 1e-9 ? -dot(view, knob.axis) / facing : -1.0;
      if (t <= 0.0) return std::nullopt;
      const Vec3 off = along(view, d, t);
      return std::atan2(dot(off, cross(knob.axis, out)), dot(off, out));
    };
    const auto a = angle(from), b = angle(to);
    return a && b ? std::remainder(*b - *a, 2.0 * M_PI) : 0.0;
  }
  // 화면에 비친 방향을 따라 간 만큼
  const Vec3 way = knob.turns ? cross(knob.axis, out) : knob.axis;
  const double step = 0.01 * arm(camera, knob.at) / std::max(1e-9, std::sqrt(dot(way, way)));
  const auto a = pixel(camera, knob.at), b = pixel(camera, along(knob.at, way, step));
  if (!a || !b) return 0.0;
  const QPointF u = *b - *a;
  const double size = QPointF::dotProduct(u, u);
  return size > 1e-4 ? QPointF::dotProduct(to - from, u) / size * step : 0.0;
}

}  // namespace srf_simulator::editor
