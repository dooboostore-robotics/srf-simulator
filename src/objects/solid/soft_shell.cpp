#include "srf_simulator/objects/solid/soft_shell.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "srf_engine/math.hpp"
#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/physics.hpp"

namespace srf_simulator {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr int kInnerContype = 16, kSkinContype = 4;
const char* const kAxis[] = {"_x", "_y"};

using Point = std::array<double, 3>;

srf_engine::msgs::Transform frame(const SolidPart& part) {
  const auto q = srf_engine::math::compose({{0, 0, 0}, srf_engine::math::from_yaw(part.yaw)}, {{0, 0, 0}, srf_engine::math::from_rpy(0.0, part.pitch, 0.0)}).rotation;
  return {{part.x, part.y, part.shape == SolidShape::Mesh ? part.z0 : part.z0 + part.height / 2.0}, q};
}

// 부품의 겉을 덮는 점들 (물건 기준)
std::vector<Point> outline(const SolidPart& part) {
  std::vector<Point> local;
  const double h = part.height / 2.0;
  if (part.shape == SolidShape::Mesh) {
    for (const auto& p : part.mesh->positions) local.push_back({p[0], p[1], p[2]});
  } else if (part.shape == SolidShape::Box) {
    for (const double x : {-part.a, part.a}) for (const double y : {-part.b, part.b}) for (const double z : {-h, h}) local.push_back({x, y, z});
  } else {
    const bool round = part.shape == SolidShape::Sphere || part.shape == SolidShape::Capsule;
    for (int i = 0; i < 16; ++i)
      for (const double z : round ? std::vector<double>{-h, -(h - part.a), h - part.a, h} : std::vector<double>{-h, h}) {
        const double r = round && std::abs(z) == h ? 0.0 : part.a;
        local.push_back({r * std::cos(kPi * i / 8.0), r * std::sin(kPi * i / 8.0), z});
      }
  }
  const auto at = frame(part);
  for (auto& p : local) {
    const auto w = srf_engine::math::apply(at, srf_engine::msgs::Vector3{p[0], p[1], p[2]});
    p = {w.x, w.y, w.z};
  }
  return local;
}
}  // namespace

// 껍질: 높이 4 고리 (가운데 점 + 둘레 8 점). 둥근 것은 방향마다 가장 먼 거리, 상자는 모서리와 변 가운데
SoftShell::SoftShell(const SoftConfig& soft, const std::vector<SolidPart>& parts) : soft_(soft) {
  std::vector<Point>& all = surface_;
  const bool any_visible = std::any_of(parts.begin(), parts.end(), [](const SolidPart& part) { return part.visible; });
  for (const auto& part : parts)
    if (part.visible || !any_visible) for (const auto& p : outline(part)) all.push_back(p);
  bool boxy = true;
  for (const auto& part : parts) if (part.collides) boxy = boxy && part.shape == SolidShape::Box;
  double low = 1e9, high = -1e9;
  for (const auto& p : all) low = std::min(low, p[2]), high = std::max(high, p[2]);
  constexpr int kRings = 4, kAround = 8;
  const double band = (high - low) / (kRings - 1);
  for (int r = 0; r < kRings; ++r) {
    const double z = low + band * r;
    double x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
    std::array<double, kAround> reach;
    reach.fill(0.002);
    // 이 높이의 띠에 드는 점. 세로로 긴 부품은 띠에 점이 없을 수 있다 (상자 · 원기둥): 그때는 모두에서
    for (const bool banded : {true, false}) {
      if (x0 <= x1) break;
      for (const auto& p : all) {
        if (banded && std::abs(p[2] - z) > band * 0.55) continue;
        x0 = std::min(x0, p[0]), x1 = std::max(x1, p[0]), y0 = std::min(y0, p[1]), y1 = std::max(y1, p[1]);
        for (int i = 0; i < kAround; ++i) reach[static_cast<std::size_t>(i)] = std::max(reach[static_cast<std::size_t>(i)], p[0] * std::cos(kPi * i / 4.0) + p[1] * std::sin(kPi * i / 4.0));
      }
    }
    points_.insert(points_.end(), {boxy ? (x0 + x1) / 2.0 : 0.0, boxy ? (y0 + y1) / 2.0 : 0.0, z});
    static constexpr int kX[kAround] = {1, 1, 0, -1, -1, -1, 0, 1}, kY[kAround] = {0, 1, 1, 1, 0, -1, -1, -1};
    for (int i = 0; i < kAround; ++i) {
      const auto side = [](int sign, double a, double b) { return sign > 0 ? b : sign < 0 ? a : (a + b) / 2.0; };
      if (boxy) points_.insert(points_.end(), {side(kX[i], x0, x1), side(kY[i], y0, y1), z});
      else points_.insert(points_.end(), {reach[static_cast<std::size_t>(i)] * std::cos(kPi * i / 4.0), reach[static_cast<std::size_t>(i)] * std::sin(kPi * i / 4.0), z});
    }
  }
  for (int r = 0; r + 1 < kRings; ++r)
    for (int i = 0; i < kAround; ++i) {
      const int c0 = r * (kAround + 1), a0 = c0 + 1 + i, b0 = c0 + 1 + (i + 1) % kAround;
      const int c1 = c0 + kAround + 1, a1 = a0 + kAround + 1, b1 = b0 + kAround + 1;
      cells_.insert(cells_.end(), {c0, a0, b0, c1, a0, b0, c1, a1, b0, c1, a1, b1});
    }
  lo_ = {1e9, 1e9, 1e9}, hi_ = {-1e9, -1e9, -1e9};
  for (std::size_t i = 0; i < points_.size(); ++i) lo_[i % 3] = std::min(lo_[i % 3], points_[i]), hi_[i % 3] = std::max(hi_[i % 3], points_[i]);
}

double SoftShell::attach(Physics& physics, mjsBody* body, const std::string& name, double mass) {
  name_ = name;
  // 안 속심: 겉모양의 볼록 껍질을 굵기만 줄인 것
  std::vector<float> shrunk;
  for (const auto& p : surface_) shrunk.insert(shrunk.end(), {static_cast<float>(p[0] * *soft_.core), static_cast<float>(p[1] * *soft_.core), static_cast<float>(p[2])});
  mesh_ = mjs_addMesh(physics.spec(), nullptr);
  mjs_setString(mesh_->name, (name + "_core").c_str());
  mjs_setFloat(mesh_->uservert, shrunk.data(), static_cast<int>(shrunk.size()));
  inner_ = mjs_addGeom(body, nullptr);
  inner_->type = mjGEOM_MESH;
  mjs_setString(inner_->meshname, (name + "_core").c_str());
  inner_->contype = kInnerContype, inner_->conaffinity = kRobotContype, inner_->group = kEnvironmentGroup;
  inner_->solref[0] = 0.005, inner_->mass = 0.0, inner_->density = 0.0;
  const double corner_mass = std::min(0.0005, mass * 0.02);
  const double range = (1.0 - *soft_.core) * std::max({-lo_[0], hi_[0], -lo_[1], hi_[1]}) + 0.002;  // 안 속심에 닿을 만큼 + 여유
  const double armature = *soft_.stiffness * 1e-5;                                                  // 이보다 작으면 2 ms 걸음에서 튄다 (recycling-ws 에서 잰 것)
  flex_ = mjs_addFlex(physics.spec());
  mjs_setString(flex_->name, (name + "_skin").c_str());
  for (int n = 0; n < kCorners; ++n) {
    mjsBody* at = mjs_addBody(body, nullptr);
    corners_.push_back(at);
    mjs_setString(at->name, corner(n).c_str());
    at->pos[0] = (n & 4) ? hi_[0] : lo_[0], at->pos[1] = (n & 2) ? hi_[1] : lo_[1], at->pos[2] = (n & 1) ? hi_[2] : lo_[2];
    at->mass = corner_mass, at->explicitinertial = true;
    at->inertia[0] = at->inertia[1] = at->inertia[2] = 1e-8;
    for (int a = 0; a < 2; ++a) {
      mjsJoint* j = mjs_addJoint(at, nullptr);
      mjs_setString(j->name, (corner(n) + kAxis[a]).c_str());  // 이름이 있어야 모델을 다시 만들 때 변위가 이어진다
      j->type = mjJNT_SLIDE;
      j->axis[0] = j->axis[1] = j->axis[2] = 0.0, j->axis[a] = 1.0;
      j->stiffness = *soft_.stiffness, j->damping = std::sqrt(*soft_.stiffness * armature), j->armature = armature;
      j->springref = kept_[static_cast<std::size_t>(2 * n + a)];
      joints_.push_back(j);
      j->limited = mjLIMITED_TRUE, j->range[0] = -range, j->range[1] = range;
    }
    mjs_appendString(flex_->nodebody, corner(n).c_str());
  }
  flex_->dim = 3, flex_->radius = 0.001;
  flex_->contype = kSkinContype, flex_->conaffinity = kRobotContype, flex_->selfcollide = mjFLEXSELF_NONE, flex_->internal = 0;
  flex_->solref[0] = 0.005, flex_->group = kEnvironmentGroup;
  mjs_setDouble(flex_->vert, points_.data(), static_cast<int>(points_.size()));
  mjs_setInt(flex_->elem, cells_.data(), static_cast<int>(cells_.size()));
  for (std::size_t i = 0; i < points_.size() / 3; ++i) mjs_appendString(flex_->vertbody, name.c_str());
  set_grip(physics, {});
  return kCorners * corner_mass;
}

// 껍질에는 형상 짝 (pair) 이 안 들어 마찰을 껍질에 적는다. 적은 값은 패드의 값을 이긴다 (priority). 나머지 값은 손가락 패드의 것
void SoftShell::set_grip(Physics& physics, const std::optional<double>& grip_friction) {
  if (flex_ == nullptr) return;
  const double friction[3] = {grip_friction.value_or(0.4), grip_friction ? 0.01 : 0.005, 0.0001};
  const int priority = grip_friction ? 1 : 0, condim = grip_friction ? 4 : 3;
  if (flex_->friction[0] == friction[0] && flex_->priority == priority) return;
  std::copy_n(friction, 3, flex_->friction), flex_->priority = priority, flex_->condim = condim;
  std::copy_n(friction, 3, inner_->friction), inner_->priority = priority, inner_->condim = condim;
  physics.changed();
}

void SoftShell::detach() {
  if (flex_ != nullptr) mjs_delete(flex_->element), mjs_delete(inner_->element), mjs_delete(mesh_->element);
  flex_ = nullptr, inner_ = nullptr, mesh_ = nullptr, corners_.clear(), joints_.clear(), model_ = nullptr;
}

void SoftShell::scale_mass(Physics& physics, double ratio) {
  for (int n = 0; n < static_cast<int>(corners_.size()); ++n) {
    corners_[static_cast<std::size_t>(n)]->mass *= ratio;
    for (double& inertia : corners_[static_cast<std::size_t>(n)]->inertia) inertia *= ratio;
    physics.scale_body_mass(corner(n), ratio);
  }
}

void SoftShell::sync(const Physics& physics, const std::function<double(const Press&)>& kept) {
  if (physics.model() == nullptr) return;
  // const_cast: 용수철의 기준은 모델 값이다 (MuJoCo 에는 소성이 없다). 다시 만드는 모델은 springref 에서 받는다
  auto* model = const_cast<mjModel*>(physics.model());
  if (model_ != model) {
    const bool fresh = model_ == nullptr;  // 갓 붙였다: 자국이 있는 자리에서 시작한다
    model_ = model;
    for (std::size_t i = 0; i < 16; ++i) {
      const int joint = physics.joint(corner(static_cast<int>(i / 2)) + kAxis[i % 2]);
      if (joint < 0) {
        model_ = nullptr;
        return;
      }
      address_[i] = model->jnt_qposadr[joint];
      if (fresh) const_cast<mjData*>(physics.data())->qpos[address_[i]] = kept_[i];
    }
  }
  for (std::size_t i = 0; i < 16; ++i) {
    const int n = static_cast<int>(i / 2);
    moved_[i] = physics.data()->qpos[address_[i]];
    const double next = kept({{(n & 4) ? hi_[0] : lo_[0], (n & 2) ? hi_[1] : lo_[1], (n & 1) ? hi_[2] : lo_[2]}, static_cast<int>(i % 2), *soft_.stiffness * (moved_[i] - kept_[i]), moved_[i], kept_[i], deepest_[i]});
    if (next == kept_[i]) continue;
    kept_[i] = next;
    if (std::abs(next) > std::abs(deepest_[i])) deepest_[i] = next;
    model->qpos_spring[address_[i]] = joints_[i]->springref = next;
  }
}

bool SoftShell::bent() const {
  return std::any_of(moved_.begin(), moved_.end(), [](double value) { return std::abs(value) >= 0.0003; });
}

// MuJoCo 가 껍질의 점을 움직이는 보간 (trilinear) 과 같다
std::array<double, 2> SoftShell::offset(const std::array<double, 3>& at) const {
  std::array<double, 3> t;
  for (std::size_t a = 0; a < 3; ++a) t[a] = hi_[a] - lo_[a] > 1e-9 ? std::clamp((at[a] - lo_[a]) / (hi_[a] - lo_[a]), 0.0, 1.0) : 0.5;
  std::array<double, 2> out{};
  for (int n = 0; n < kCorners; ++n) {
    const double w = ((n & 4) ? t[0] : 1.0 - t[0]) * ((n & 2) ? t[1] : 1.0 - t[1]) * ((n & 1) ? t[2] : 1.0 - t[2]);
    out[0] += w * moved_[static_cast<std::size_t>(2 * n)], out[1] += w * moved_[static_cast<std::size_t>(2 * n + 1)];
  }
  return out;
}

std::shared_ptr<const Mesh> SoftShell::bend(const SolidPart& part) const {
  std::shared_ptr<const Mesh> source = part.mesh;
  const double r = part.a, h = part.height / 2.0;
  if (part.shape == SolidShape::Box) source = rounded_box(part.a, part.b, part.height / 2.0, 0.0005, 1);
  if (part.shape == SolidShape::Cylinder) source = lathe({{0.0, -h}, {r, -h}, {r, h}, {0.0, h}});
  if (part.shape == SolidShape::Sphere || part.shape == SolidShape::Capsule) {
    std::vector<Vec2f> profile;
    for (int i = -8; i <= 8; ++i) {
      const double a = kPi / 16.0 * i, middle = i < 0 ? -(h - r) : h - r;
      if (i == 0) profile.push_back({r, -(h - r)});
      profile.push_back({i == -8 || i == 8 ? 0.0 : r * std::cos(a), middle + r * std::sin(a)});
    }
    source = lathe(profile);
  }
  auto mesh = std::make_shared<Mesh>(*source);
  const auto at = frame(part), back = srf_engine::math::inverse(at);
  for (auto& p : mesh->positions) {
    auto w = srf_engine::math::apply(at, srf_engine::msgs::Vector3{p[0], p[1], p[2]});
    const auto d = offset({w.x, w.y, w.z});
    w.x += d[0], w.y += d[1];
    const auto local = srf_engine::math::apply(back, w);
    p = {static_cast<float>(local.x), static_cast<float>(local.y), static_cast<float>(local.z)};
  }
  return mesh;
}

}  // namespace srf_simulator
