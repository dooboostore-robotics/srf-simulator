#include "srf_simulator/objects/solid/limp_body.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>

#include "srf_engine/math.hpp"
#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/physics.hpp"

namespace srf_simulator {

namespace math = srf_engine::math;
using srf_engine::msgs::Transform;
using srf_engine::msgs::Vector3;

namespace {
constexpr std::size_t kMost = 48;                     // 조각의 수: 이보다 많으면 조각을 키운다 (걸음 시간)
constexpr double kOutside = 2.6, kLump = 2;         // 조각의 배율: 한 겹의 바깥 · 뭉친 것
constexpr double kTied = 0.05;                        // m: 한 겹의 가운데에서 이 안의 이웃은 모두 잇는다
constexpr double kThin = 0.003;                       // m, 조각의 가장 얇은 반 두께
constexpr double kFilled = 0.25;                      // 속의 두께 / 그려진 높이: 이보다 차 있으면 뭉치, 아니면 주름진 한 장
constexpr double kLap = 1.45, kTouch = 1.3;          // 조각이 제 칸보다 큰 배율: 한 겹은 모서리의 틈까지 덮는다
constexpr int kLimpContype = 32, kLimpConaffinity = kEnvironmentContype | kRobotContype | 8;  // 8 = 눌리는 물건의 속심
constexpr double kFriction = 0.6;
// 구긴 비닐과 종이는 거의 빈 곳이다. 손이 힘껏 쥐면 (35 kPa 쯤) 찬 몫이 kPacked 까지 눌린다: docs/config.md 의 limp
constexpr double kPacked = 0.1, kDensity = 900.0;  // 부피의 몫 · kg/m³ (비닐 920, 종이 800)
constexpr double kDeepest = 0.35;                     // 조각의 가장 얇은 쪽의 몫: 한쪽에서 이보다 깊이 눌리면 손가락이 조각의 가운데를 지나 뚫는다
constexpr std::size_t kStale = 4;                     // 걸음: 움직이는 동안 그림은 이만큼에 한 번만 다시 휜다 (메시 하나에 몇 ms)

double apart(const Vector3& a, const Vector3& b) { return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z); }
Vector3 minus(const Vector3& a, const Vector3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vector3 middle(const Vector3& a, const Vector3& b) { return {(a.x + b.x) / 2, (a.y + b.y) / 2, (a.z + b.z) / 2}; }

Transform frame(const SolidPart& part) {
  return {{part.x, part.y, part.z0}, math::multiply(math::from_yaw(part.yaw), math::from_rpy(0.0, part.pitch, 0.0))};
}

// 축 하나를 나눈 자리들. graded: 손가락이 닫히는 가운데는 cell 넷으로 잘게, 바깥은 성기게
std::vector<double> cuts(double low, double high, double cell, bool graded) {
  std::vector<double> out{low};
  const auto fill = [&](double to, int count) {
    const double from = out.back();
    for (int i = 1; i <= count; ++i) out.push_back(from + (to - from) * i / count);
  };
  if (!graded || high - low < 5.2 * cell) return fill(high, std::max(1, static_cast<int>(std::lround((high - low) / cell)))), out;
  const double side = (high - low) / 2 - 2 * cell;
  const int outside = std::max(1, static_cast<int>(std::lround(side / (kOutside * cell))));
  return fill(low + side, outside), fill(high - side, 4), fill(high, outside), out;
}

bool bends(const SolidPart& part) { return part.visible && part.shape == SolidShape::Mesh && part.mesh; }

Vector3 at(const SolidPart& part, const std::array<float, 3>& p) { return math::apply(frame(part), Vector3{p[0], p[1], p[2]}); }
}  // namespace

LimpBody::LimpBody(const LimpConfig& limp, const std::vector<SolidPart>& parts) : limp_(limp) {
  std::vector<Vector3> points;
  std::vector<std::uint32_t> triangles;  // points 의 번호 셋씩
  for (const auto& part : parts) {
    if (!bends(part)) continue;
    for (const auto i : part.mesh->indices) triangles.push_back(static_cast<std::uint32_t>(points.size() + i));
    for (const auto& p : part.mesh->positions) points.push_back(at(part, p));
  }
  if (points.empty()) throw std::invalid_argument("limp: a visible mesh is needed");
  double cell = limp_.cell;
  for (cover(points, triangles, cell); cells_.size() > kMost; cover(points, triangles, cell)) cell *= 1.1;
  link();
  for (const auto& part : parts) {
    auto& skin = skins_.emplace_back();
    if (!bends(part)) continue;
    for (const auto& p : part.mesh->positions) {
      const auto here = at(part, p);
      std::vector<std::pair<double, int>> near;
      for (std::size_t c = 0; c < cells_.size(); ++c) near.emplace_back(apart(here, cells_[c].at), static_cast<int>(c));
      const auto last = near.begin() + static_cast<std::ptrdiff_t>(std::min<std::size_t>(4, near.size()));
      std::partial_sort(near.begin(), last, near.end());
      Skin one;
      double total = 0.0;
      for (auto n = near.begin(); n != last; ++n) total += std::exp(-2.0 * (n->first - near[0].first) / cell);
      for (auto n = near.begin(); n != last; ++n) {
        const auto k = static_cast<std::size_t>(n - near.begin());
        one.cell[k] = n->second, one.share[k] = static_cast<float>(std::exp(-2.0 * (n->first - near[0].first) / cell) / total);
      }
      skin.push_back(one);
    }
  }
  bent_.resize(parts.size());
}

// 메시의 점이 있는 칸마다 조각 하나
void LimpBody::cover(const std::vector<Vector3>& points, const std::vector<std::uint32_t>& triangles, double cell) {
  constexpr double kFar = std::numeric_limits<double>::max();
  struct Box {
    double volume = 0.0, area = 0.0;  // 그 칸의 겉이 감싼 부피 · 위와 아래에서 본 넓이의 합
    std::array<double, 3> low{kFar, kFar, kFar}, high{-kFar, -kFar, -kFar};
    void add(const std::array<double, 3>& p) {
      for (std::size_t k = 0; k < 3; ++k) low[k] = std::min(low[k], p[k]), high[k] = std::max(high[k], p[k]);
    }
  };
  Box all;
  for (const auto& p : points) all.add({p.x, p.y, p.z});
  sheet_ = cuts(all.low[2], all.high[2], cell, false).size() == 2;
  std::array<std::vector<double>, 3> at;
  for (std::size_t k = 0; k < 3; ++k) at[k] = cuts(all.low[k], all.high[k], sheet_ ? cell : kLump * cell, sheet_);
  std::map<std::array<int, 3>, Box> boxes;
  const auto index_of = [&](const std::array<double, 3>& one) {
    std::array<int, 3> index{};
    for (std::size_t k = 0; k < 3; ++k) index[k] = static_cast<int>(std::upper_bound(at[k].begin() + 1, at[k].end() - 1, one[k]) - at[k].begin()) - 1;
    return index;
  };
  for (const auto& p : points) boxes[index_of({p.x, p.y, p.z})].add({p.x, p.y, p.z});
  if (sheet_) for (std::size_t t = 0; t + 2 < triangles.size(); t += 3) {
    const auto &a = points[triangles[t]], &b = points[triangles[t + 1]], &c = points[triangles[t + 2]];
    const std::array<double, 3> middle{(a.x + b.x + c.x) / 3, (a.y + b.y + c.y) / 3, (a.z + b.z + c.z) / 3};
    const auto box = boxes.find(index_of(middle));
    if (box == boxes.end()) continue;
    const double area = ((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)) / 2;
    box->second.volume += area * (middle[2] - (box->second.low[2] + box->second.high[2]) / 2), box->second.area += std::abs(area);
  }
  cells_.clear();
  for (const auto& [index, box] : boxes) {
    std::array<double, 3> center{}, half{};
    for (std::size_t k = 0; k < 3; ++k) center[k] = (box.low[k] + box.high[k]) / 2, half[k] = (box.high[k] - box.low[k]) / 2;
    if (std::max({half[0], half[1], half[2]}) < 0.18 * cell && boxes.size() > 1) continue;  // 귀퉁이의 부스러기: 이웃 조각이 덮는다
    const double thick = box.area > 0.0 ? std::abs(box.volume) / (box.area / 2) : 0.0;  // 속의 두께: 한 장은 주름져도 얇다. 한 장의 조각을 주름의 높이만큼 두껍게 하면 미끄러운 비닐도 걸려 들린다
    if (sheet_) half = {std::max(half[0] * kLap, kThin), std::max(half[1] * kLap, kThin), std::max(thick > kFilled * 2 * half[2] ? half[2] : 0.0, kThin)};
    else for (std::size_t k = 0; k < 3; ++k) half[k] = std::max(half[k] * kTouch, (at[k][1] - at[k][0]) / 4);
    for (std::size_t k = 0; k < 3; ++k) {  // 키운 조각도 그려진 물건 밖으로는 안 나간다: 보이는 만큼 닿는다
      const double low = std::max(center[k] - half[k], all.low[k]), high = std::min(center[k] + half[k], all.high[k]);
      if (high - low >= 2 * kThin) center[k] = (low + high) / 2, half[k] = (high - low) / 2;
    }
    cells_.push_back({{center[0], center[1], center[2]}, {half[0], half[1], half[2]}, {}, index, -1, {}});
  }
}

// 바닥의 가운데에서 가까운 이웃으로 뻗는 나무 (부모가 앞에 오게 다시 놓는다), 한 겹이면 가운데의 남은 이웃까지
void LimpBody::link() {
  const Vector3 middle_of{0.0, 0.0, std::min_element(cells_.begin(), cells_.end(), [](const Cell& a, const Cell& b) { return a.at.z < b.at.z; })->at.z};
  std::vector<Cell> left = std::move(cells_);
  cells_.clear();
  const auto root = std::min_element(left.begin(), left.end(), [&](const Cell& a, const Cell& b) { return apart(a.at, middle_of) < apart(b.at, middle_of); });
  cells_.push_back(*root), left.erase(root);
  while (!left.empty()) {
    double best = std::numeric_limits<double>::max();
    std::size_t parent = 0, child = 0;
    for (std::size_t a = 0; a < cells_.size(); ++a) for (std::size_t b = 0; b < left.size(); ++b)
      if (const double far = apart(cells_[a].at, left[b].at) + 0.15 * apart(cells_[a].at, cells_[0].at); far < best) best = far, parent = a, child = b;
    auto next = left[child];
    next.parent = static_cast<int>(parent), next.joint = middle(cells_[parent].at, next.at);
    cells_.push_back(next), left.erase(left.begin() + static_cast<std::ptrdiff_t>(child));
  }
  for (auto& cell : cells_) cell.now = {cell.joint, {0, 0, 0, 1}};
  if (!sheet_) return;
  const auto inside = [](const Cell& cell) { return std::hypot(cell.at.x, cell.at.y) < kTied; };
  for (std::size_t i = 1; i < cells_.size(); ++i) for (std::size_t j = 0; j < i; ++j) {
    const auto &a = cells_[i], &b = cells_[j];
    if (a.parent != static_cast<int>(j) && inside(a) && inside(b) && std::abs(a.index[0] - b.index[0]) + std::abs(a.index[1] - b.index[1]) == 1) loops_.push_back({static_cast<int>(i), static_cast<int>(j)});
  }
}

std::vector<mjsGeom*> LimpBody::attach(Physics& physics, mjsBody* holder, const std::string& body, double mass) {
  body_ = body, cell_mass_ = mass / static_cast<double>(cells_.size());
  std::array<double, 3> low{1e9, 1e9, 1e9}, high{-1e9, -1e9, -1e9};
  for (const auto& cell : cells_) {
    const std::array<double, 3> center{cell.at.x, cell.at.y, cell.at.z}, half{cell.half.x, cell.half.y, cell.half.z};
    for (std::size_t k = 0; k < 3; ++k) low[k] = std::min(low[k], center[k] - half[k]), high[k] = std::max(high[k], center[k] + half[k]);
  }
  flat_ = mass / kDensity / kPacked / (math::kPi / 4 * std::max(high[0] - low[0], high[1] - low[1]) * (high[2] - low[2]));
  std::vector<mjsGeom*> out;
  std::vector<mjsBody*> bodies{holder};
  const auto place = [](const Transform& t, double* pos, double* quat) {
    pos[0] = t.translation.x, pos[1] = t.translation.y, pos[2] = t.translation.z;
    quat[0] = t.rotation.w, quat[1] = t.rotation.x, quat[2] = t.rotation.y, quat[3] = t.rotation.z;
  };
  for (std::size_t i = 0; i < cells_.size(); ++i) {
    const auto& cell = cells_[i];
    if (i > 0 && loose_) {
      const auto parent = static_cast<std::size_t>(cell.parent);
      mjsBody* one = mjs_addBody(bodies[parent], nullptr);
      mjs_setString(one->name, name(i).c_str());
      place(math::compose(math::inverse(cells_[parent].now), cell.now), one->pos, one->quat);
      const double r = apart(cell.at, cell.joint), armature = std::max(limp_.stiffness * 1e-4, 2.0 * cell_mass_ * r * r);  // 이보다 작으면 2 ms 걸음에서 튄다
      mjsJoint* joint = mjs_addJoint(one, nullptr);
      joint->type = mjJNT_BALL;
      mjs_setString(joint->name, (name(i) + "_fold").c_str());  // 이름이 있어야 모델을 다시 만들 때 접힌 각이 이어진다
      joint->stiffness = limp_.stiffness, joint->armature = armature, joint->damping = std::sqrt(limp_.stiffness * (armature + cell_mass_ * r * r));
      bodies.push_back(one);
    }
    mjsGeom* geom = mjs_addGeom(loose_ ? bodies[i] : holder, nullptr);
    geom->type = mjGEOM_ELLIPSOID;
    geom->size[0] = cell.half.x, geom->size[1] = cell.half.y, geom->size[2] = cell.half.z;
    const Transform inside{minus(cell.at, cell.joint), {0, 0, 0, 1}};
    place(loose_ ? inside : math::compose(cell.now, inside), geom->pos, geom->quat);
    geom->mass = cell_mass_, geom->friction[0] = kFriction;
    geom->contype = kLimpContype, geom->conaffinity = kLimpConaffinity, geom->group = kEnvironmentGroup;
    out.push_back(geom);
  }
  if (loose_) for (const auto& [a, b] : loops_) {
    const auto first = static_cast<std::size_t>(a), second = static_cast<std::size_t>(b);
    const auto point = minus(middle(cells_[first].at, cells_[second].at), cells_[first].joint);
    mjsEquality* tie = mjs_addEquality(physics.spec(), nullptr);
    tie->type = mjEQ_CONNECT, tie->objtype = mjOBJ_BODY;
    mjs_setString(tie->name1, name(first).c_str()), mjs_setString(tie->name2, name(second).c_str());
    tie->data[0] = point.x, tie->data[1] = point.y, tie->data[2] = point.z;
    tie->solref[0] = 0.004;  // s, 물리 걸음의 두 배: MuJoCo 가 받는 가장 단단한 값
    ties_.push_back(tie);
  }
  return out;
}

std::vector<double> LimpBody::crush() const {
  std::vector<double> out;
  for (const auto& cell : cells_) {
    std::array<double, 3> thick{2 * cell.half.x, 2 * cell.half.y, 2 * cell.half.z};
    std::sort(thick.begin(), thick.end());
    out.push_back(thick[0] > 2.1 * kThin && thick[1] > flat_ ? std::min((thick[1] - flat_) / 2, kDeepest * thick[0]) : 0.0);  // 양쪽에서 반씩. 한 장은 눌릴 것이 없다
  }
  return out;
}

void LimpBody::detach() {
  for (auto* tie : ties_) mjs_delete(tie->element);
  ties_.clear();
}

void LimpBody::scale_mass(Physics& physics, double ratio) const {
  if (loose_) for (std::size_t i = 1; i < cells_.size(); ++i) physics.scale_body_mass(name(i), ratio);
}

void LimpBody::sync(const Physics& physics) {
  if (!loose_ || physics.model() == nullptr) return;
  const auto pose = [&](std::size_t cell) -> std::optional<Transform> {
    const int id = physics.body(name(cell));
    if (id < 0) return std::nullopt;
    const auto p = physics.body_pose(id);
    return Transform{{p.x, p.y, p.z}, {p.q[1], p.q[2], p.q[3], p.q[0]}};
  };
  const auto root = pose(0);
  if (!root) return;
  const auto back = math::inverse(*root);
  moving_ = false;
  for (std::size_t i = 1; i < cells_.size(); ++i) if (const auto now = pose(i)) cells_[i].now = math::compose(back, *now);
  const auto before_dents = dented();
  std::map<int, std::size_t> cell_of;  // MuJoCo 의 몸 → 조각
  for (std::size_t i = 0; i < cells_.size(); ++i) cell_of[physics.body(name(i))] = i, cells_[i].dents.clear();
  const auto grips = physics.grips();
  for (int c = 0; c < physics.data()->ncon; ++c) {
    const auto& contact = physics.data()->contact[c];
    const int one = physics.model()->geom_bodyid[contact.geom[0]], two = physics.model()->geom_bodyid[contact.geom[1]];
    const bool first = cell_of.count(one) > 0;
    const auto cell = cell_of.find(first ? one : two);
    if (contact.dist >= 0.0 || cell == cell_of.end() || std::find(grips.begin(), grips.end(), first ? two : one) == grips.end()) continue;
    const double side = first ? -1.0 : 1.0, deep = -contact.dist;  // 법선은 첫째에서 둘째로: 조각은 그 반대로 밀린다
    double way[3], face[3], turned[3], point[3], turn[4];
    for (int k = 0; k < 3; ++k) way[k] = side * contact.frame[k], face[k] = contact.pos[k] + way[k] * deep / 2 - physics.data()->xpos[3 * cell->first + k];
    mju_negQuat(turn, physics.data()->xquat + 4 * cell->first), mju_rotVecQuat(turned, way, turn), mju_rotVecQuat(point, face, turn);
    cells_[cell->second].dents.push_back({{point[0], point[1], point[2]}, {turned[0], turned[1], turned[2]}, deep});
  }
  const auto moved = [&](std::size_t i) {
    const auto before = drawn_.empty() ? Transform{cells_[i].joint, {0, 0, 0, 1}} : drawn_[i];
    const auto &a = before.rotation, &b = cells_[i].now.rotation;
    return apart(before.translation, cells_[i].now.translation) > 0.0005 || std::abs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w) < 0.99998;
  };
  for (std::size_t i = 1; i < cells_.size() && !moving_; ++i) moving_ = moved(i);
  moving_ = moving_ || std::abs(dented() - before_dents) > 0.0005;
  if (!moving_) return;
  drawn_.clear();
  for (const auto& cell : cells_) drawn_.push_back(cell.now);
  ++version_;
}

double LimpBody::dented() const {
  double out = 0.0;
  for (const auto& cell : cells_) for (const auto& dent : cell.dents) out += dent.deep;
  return out;
}

std::pair<std::array<double, 3>, std::array<double, 3>> LimpBody::box() const {
  std::pair<std::array<double, 3>, std::array<double, 3>> out{{1e9, 1e9, 1e9}, {-1e9, -1e9, -1e9}};
  for (const auto& cell : cells_) {
    const auto center = math::apply(cell.now, minus(cell.at, cell.joint));
    const std::array<double, 3> p{center.x, center.y, center.z};
    const std::array<Vector3, 3> own{math::rotate(cell.now.rotation, {cell.half.x, 0, 0}), math::rotate(cell.now.rotation, {0, cell.half.y, 0}), math::rotate(cell.now.rotation, {0, 0, cell.half.z})};
    const std::array<double, 3> reach{std::hypot(own[0].x, own[1].x, own[2].x), std::hypot(own[0].y, own[1].y, own[2].y), std::hypot(own[0].z, own[1].z, own[2].z)};
    for (std::size_t k = 0; k < 3; ++k) out.first[k] = std::min(out.first[k], p[k] - reach[k]), out.second[k] = std::max(out.second[k], p[k] + reach[k]);
  }
  return out;
}

// 그려진 겉으로는 못 가른다: 깊이 눌린 뭉치에서 그림이 손끝을 덜 따라와 뚫린 것처럼 보인다
bool LimpBody::crosses(const std::array<double, 3>& from, const std::array<double, 3>& to) const {
  constexpr double kCore = 0.0045;  // m, 심의 반지름: 손가락의 두께 (7 mm) 반보다 조금 크고, 앞에서 눌린 한 장 (6 mm) 의 가운데에는 안 닿는다
  const auto near = [&](const Vector3& a, const Vector3& b) {
    const double one[3] = {to[0] - from[0], to[1] - from[1], to[2] - from[2]}, two[3] = {b.x - a.x, b.y - a.y, b.z - a.z};
    for (int i = 0; i <= 20; ++i) {  // 이은 선의 점마다 심까지
      const double s = i / 20.0, p[3] = {a.x + s * two[0] - from[0], a.y + s * two[1] - from[1], a.z + s * two[2] - from[2]};
      const double t = std::clamp(mju_dot3(p, one) / mju_dot3(one, one), 0.0, 1.0);
      if (std::hypot(p[0] - t * one[0], p[1] - t * one[1], p[2] - t * one[2]) < kCore) return true;
    }
    return false;
  };
  const auto center = [&](std::size_t i) { return math::apply(cells_[i].now, minus(cells_[i].at, cells_[i].joint)); };
  if (cells_.size() == 1) return near(center(0), center(0));
  for (std::size_t i = 1; i < cells_.size(); ++i)
    if (const auto& joint = cells_[i].now.translation; near(center(i), joint) || near(joint, center(static_cast<std::size_t>(cells_[i].parent)))) return true;
  return std::any_of(loops_.begin(), loops_.end(), [&](const auto& pair) { return near(center(static_cast<std::size_t>(pair[0])), center(static_cast<std::size_t>(pair[1]))); });
}

std::shared_ptr<const Mesh> LimpBody::bend(const std::vector<SolidPart>& parts, std::size_t index) const {
  if (version_ == 0 || skins_[index].empty()) return nullptr;
  auto& [made, mesh] = bent_[index];
  if (mesh && (made == version_ || (moving_ && version_ - made < kStale))) return mesh;
  const auto& part = parts[index];
  const auto out = frame(part), back = math::inverse(out);
  std::vector<std::array<Vector3, 4>> moves;  // 조각마다: 물건 기준 점을 옮기는 식 (열 셋과 자리)
  for (const auto& cell : cells_) {
    const auto shift = math::compose(cell.now, {{-cell.joint.x, -cell.joint.y, -cell.joint.z}, {0, 0, 0, 1}});
    moves.push_back({math::rotate(shift.rotation, {1, 0, 0}), math::rotate(shift.rotation, {0, 1, 0}), math::rotate(shift.rotation, {0, 0, 1}), shift.translation});
  }
  auto bent = std::make_shared<Mesh>(*part.mesh);
  for (std::size_t i = 0; i < bent->positions.size(); ++i) {
    const auto& skin = skins_[index][i];
    std::array<Vector3, 4> m{};
    for (std::size_t k = 0; k < 4; ++k) {
      const double w = skin.share[k];
      const auto& move = moves[static_cast<std::size_t>(skin.cell[k])];
      for (std::size_t c = 0; c < 4; ++c) m[c].x += w * move[c].x, m[c].y += w * move[c].y, m[c].z += w * move[c].z;
    }
    const auto turned = [&](const Vector3& v) { return Vector3{m[0].x * v.x + m[1].x * v.y + m[2].x * v.z, m[0].y * v.x + m[1].y * v.y + m[2].y * v.z, m[0].z * v.x + m[1].z * v.y + m[2].z * v.z}; };
    auto p = turned(at(part, bent->positions[i]));
    p = {p.x + m[3].x, p.y + m[3].y, p.z + m[3].z};
    for (std::size_t k = 0; k < 4; ++k) {
      const auto& cell = cells_[static_cast<std::size_t>(skin.cell[k])];
      if (skin.share[k] < 0.05F) continue;  // 먼 조각이 눌린 것은 이 점과 상관없다
      for (const auto& dent : cell.dents) {
        const auto face = math::apply(cell.now, dent.at), way = math::rotate(cell.now.rotation, dent.way);
        const double over = (face.x - p.x) * way.x + (face.y - p.y) * way.y + (face.z - p.z) * way.z;
        if (over > 0.0) p = {p.x + over * way.x, p.y + over * way.y, p.z + over * way.z};
      }
    }
    p = math::apply(back, p);
    bent->positions[i] = {static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z)};
    if (i >= bent->normals.size()) continue;
    auto& normal = bent->normals[i];
    const auto n = math::rotate(back.rotation, turned(math::rotate(out.rotation, {normal[0], normal[1], normal[2]})));
    const double length = std::max(1e-9, std::hypot(n.x, n.y, n.z));
    normal = {static_cast<float>(n.x / length), static_cast<float>(n.y / length), static_cast<float>(n.z / length)};
  }
  made = version_, mesh = std::move(bent);
  return mesh;
}

}  // namespace srf_simulator
