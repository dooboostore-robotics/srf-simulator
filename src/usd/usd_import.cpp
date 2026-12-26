#include "srf_simulator/usd/usd_import.hpp"

#include <QBuffer>
#include <QImage>
#include <QImageReader>

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <map>
#include <optional>
#include <set>

#include "collision_fit.hpp"
#include "next/eval/attribute-eval.hh"
#include "next/eval/xform-eval.hh"
#include "next/layer/asset-anchor.hh"
#include "next/layer/layer.hh"
#include "next/layer/prim-spec.hh"
#include "next/load-usd.hh"
#include "next/reader/usdz-reader.hh"
#include "next/resolver/asset-resolver.hh"
#include "next/schema/physics-api.hh"
#include "next/schema/usd-shade.hh"
#include "srf_engine/util/i18n.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_engine/util/yaml.hpp"
#include "srf_simulator/mesh/mesh.hpp"
#include "srf_simulator/mesh/mesh_io.hpp"

namespace srf_simulator {

namespace fs = std::filesystem;
namespace i18n = srf_engine::i18n;
namespace usd = lightusd::next;
using srf_engine::Json;

namespace {
constexpr int kLargestPicture = 2048;

using Point = std::array<double, 3>;
using Matrix = std::array<double, 16>;  // 가로줄 벡터 (p' = p · M): USD 의 약속

Matrix operator*(const Matrix& a, const Matrix& b) {
  Matrix out{};
  for (std::size_t i = 0; i < 4; ++i) for (std::size_t j = 0; j < 4; ++j) for (std::size_t k = 0; k < 4; ++k) out[i * 4 + j] += a[i * 4 + k] * b[k * 4 + j];
  return out;
}
Point carry(const Matrix& m, const Point& p) {
  Point out{};
  for (std::size_t j = 0; j < 3; ++j) out[j] = p[0] * m[j] + p[1] * m[4 + j] + p[2] * m[8 + j] + m[12 + j];
  return out;
}
Point cross(const Point& a, const Point& b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
double dot(const Point& a, const Point& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
double length(const Point& a) { return std::hypot(a[0], a[1], a[2]); }
Point row(const Matrix& m, std::size_t i) { return {m[i * 4], m[i * 4 + 1], m[i * 4 + 2]}; }
constexpr Matrix kStill{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
Matrix rigid(const Matrix& m, const Point& at) {  // 크기 · 뒤집힘을 뺀 방향, 원점은 at
  const Point x = row(m, 0), y = row(m, 1);
  Matrix out = kStill;
  Point z = cross(x, y);
  const Point side = cross(z, x);
  for (std::size_t k = 0; k < 3; ++k) out[k] = x[k] / std::max(1e-18, length(x)), out[4 + k] = side[k] / std::max(1e-18, length(side)), out[8 + k] = z[k] / std::max(1e-18, length(z)), out[12 + k] = at[k];
  return out;
}
Matrix undo(const Matrix& m) {  // rigid 한 것만
  Matrix out = kStill;
  for (std::size_t i = 0; i < 3; ++i) for (std::size_t j = 0; j < 3; ++j) out[i * 4 + j] = m[j * 4 + i];
  for (std::size_t j = 0; j < 3; ++j) out[12 + j] = -(m[12] * m[j * 4] + m[13] * m[j * 4 + 1] + m[14] * m[j * 4 + 2]);
  return out;
}
Matrix turned(const Point& axis, double angle) {
  const double c = std::cos(angle), s = std::sin(angle), k = 1 - c;
  const auto& [x, y, z] = axis;
  return {c + x * x * k, y * x * k + z * s, z * x * k - y * s, 0, x * y * k - z * s, c + y * y * k, z * y * k + x * s, 0, x * z * k + y * s, y * z * k - x * s, c + z * z * k, 0, 0, 0, 0, 1};
}
Point minus(const Point& a, const Point& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }

// 이름은 파일에서 온다: 폴더 · 파일 · YAML 의 이름으로 쓸 수 있는 글자만
std::string plain(const std::string& name, const char* otherwise) {
  std::string out;
  for (const char c : name.substr(0, 80)) out += std::isalnum(static_cast<unsigned char>(c)) != 0 || c == '_' || c == '-' ? c : '_';
  return out.find_first_not_of('_') == std::string::npos ? otherwise : out;
}
double srgb(double linear) {  // USD 의 색은 빛의 세기, 우리 색은 화면의 값
  linear = std::clamp(linear, 0.0, 1.0);
  return linear <= 0.0031308 ? 12.92 * linear : 1.055 * std::pow(linear, 1 / 2.4) - 0.055;
}
double rounded(double value) { return std::round(value * 1e6) / 1e6 + 0.0; }  // + 0 = "-0" 을 적지 않는다
Json numbers(const Point& values) {
  Json out = Json::array();
  for (const double one : values) out.push(rounded(one));
  return out;
}

struct Picture {
  QImage image;
  std::string path, channel;  // rgb · r · g · b · a
  std::array<float, 4> scale{1, 1, 1, 1}, bias{0, 0, 0, 0};
  [[nodiscard]] double at(int x, int y) const {  // 0 ~ 1, scale · bias 까지
    const QRgb pixel = image.pixel(x, y);
    const std::size_t i = channel == "g" ? 1 : channel == "b" ? 2 : channel == "a" ? 3 : 0;
    const int value = i == 0 ? qRed(pixel) : i == 1 ? qGreen(pixel) : i == 2 ? qBlue(pixel) : qAlpha(pixel);
    return std::clamp(value / 255.0 * scale[i] + bias[i], 0.0, 1.0);
  }
  [[nodiscard]] std::string name() const {
    std::string out = path + "|" + channel;
    for (const auto& four : {scale, bias}) for (const float one : four) out += "|" + std::to_string(one);
    return out;
  }
};

struct Look {  // 재질 하나
  Point color{0.6, 0.6, 0.6};
  double roughness = 0.5, metallic = 0.0, opacity = 1.0, emission = 0.0;
  std::string texture;                // 만든 그림 파일의 이름
  bool rough_map = false;
  std::optional<Picture> metal;  // 쓰는 자리만 평균한다 (한 그림을 여러 재질이 나눠 쓴다)
  std::string uv = "st";              // 그림 좌표의 이름
  std::array<double, 2> scale{1, 1}, move{0, 0};
  double turn = 0.0;                  // rad
};
struct Friction {
  double friction = 0.0, restitution = 0.0, density = 0.0;
};
// 파일에 적힌 단순한 충돌 모양. at = 크기까지 든 자리 (상자는 한 변 1)
struct Collider {
  std::string shape;
  Matrix at;
  double radius = 0.0, height = 0.0;
  std::size_t axis = 2;
};
struct Body {  // 움직이는 몸 하나 ("" = 안 움직이는 것 모두)
  Matrix at = kStill;
  std::map<std::string, Mesh> meshes;  // 재질마다 하나
  std::vector<Point> corners;          // 모든 삼각형 (m, z 위)
  std::vector<Collider> colliders;
  bool mesh_collider = false;
  double mass = 0.0, density = 0.0, friction = 0.0, restitution = 0.0, touching = 0.0;
};
struct Joint {
  std::string from, to;  // 몸
  bool slides = false;
  Matrix a = kStill, b = kStill;  // 두 몸에서 본 관절의 틀 (지금의 월드 자리, 축 = x 줄)
  double lower = 0.0, upper = 0.0, damping = 0.0, stiffness = 0.0;
};
struct Around {  // 위에서 물려받는 것
  Matrix at;
  std::string material, physics;  // 재질의 경로
  bool material_wins = false;     // strongerThanDescendants
  std::string body;               // 가장 가까운 움직이는 몸의 경로
  bool weighed = false, hidden = false;
};

class Reader {
 public:
  Reader(const std::string& file, fs::path folder) : folder_(std::move(folder)) {
    usd::LoadUSDOptions options;
    options.input_policy = usd::InputPolicy::Trusted;  // 규칙에 조금 어긋난 파일 · 옆 폴더의 조각도 읽는다. 크기의 한도 (limits) 는 그대로 건다
    usd::pcp::CompositionOptions compose;
    compose.detect_instances = false;  // 되풀이 쓴 것을 모두 펼친다
    compose.usdc_use_mmap = false;
    std::string warn, error;
    if (!usd::LoadUSDComposed(file, &stage_, options, &warn, &error, &compose)) throw i18n::Error("srf-simulator.usd.cannot_read", file.c_str(), error.c_str());
    resolver_.SetWorkingDirectory(fs::path(file).parent_path().string());
    base_ = stage_.GetRootLayer() == nullptr ? 0 : stage_.GetRootLayer()->source_asset_anchor_id();  // 묶음 (usdz) 이면 그 안이 기준이다
    if (base_ == 0) base_ = usd::InternAssetAnchor(fs::path(file).parent_path().string());
    if (!warn.empty()) note("srf-simulator.usd.some_parts_missing", warn.substr(0, 400).c_str());
  }

  void read() {
    const double unit = stage_.GetMeta().metersPerUnit;
    if (!std::isfinite(unit) || unit <= 0.0) throw i18n::Error("srf-simulator.usd.bad_unit");
    unit_ = unit;
    Around top;
    top.at = {unit, 0, 0, 0, 0, unit, 0, 0, 0, 0, unit, 0, 0, 0, 0, 1};
    if (stage_.GetUpAxis() == "Y") top.at = {unit, 0, 0, 0, 0, 0, unit, 0, 0, -unit, 0, 0, 0, 0, 0, 1};  // y 위 → z 위
    if (const auto main = stage_.GetDefaultPrim(); main.IsValid()) walk(main, top);
    else for (const auto& prim : stage_.GetRootPrims()) walk(prim, top);
    if (std::all_of(bodies_.begin(), bodies_.end(), [](const auto& one) { return one.second.corners.empty(); })) throw i18n::Error("srf-simulator.usd.nothing_to_draw");
    connect();
    if (frozen_ > 0) note("srf-simulator.usd.frozen_joints", frozen_);
    if (scattered_ > 0) note("srf-simulator.usd.scattered", scattered_);
    if (unknown_looks_ > 0) note("srf-simulator.usd.unknown_material", unknown_looks_);
  }

  // 뿌리는 밑면 가운데가 원점, 안의 물건은 관절이 원점이다
  Json write(const std::string& name) {
    Point low{1e18, 1e18, 1e18}, high{-1e18, -1e18, -1e18};
    for (const auto& [path, body] : bodies_) for (const auto& p : body.corners) for (std::size_t k = 0; k < 3; ++k) low[k] = std::min(low[k], p[k]), high[k] = std::max(high[k], p[k]);
    std::set<std::string> left;
    for (const auto& [path, body] : bodies_) if (!path.empty() || !body.corners.empty()) left.insert(path);
    const auto moved = [&](const std::string& path) { return std::any_of(joints_.begin(), joints_.end(), [&](const Joint& one) { return one.to == path; }); };
    const auto next = [&] {  // 고정된 것 먼저, 다음은 아무 관절도 움직이지 않는 몸
      const auto top = std::find_if(left.begin(), left.end(), [&](const std::string& path) { return path.empty() || !moved(path); });
      return top == left.end() ? *left.begin() : *top;
    };
    for (const auto& one : joints_) if (one.from.empty() || one.to.empty()) left.insert(std::string());
    const std::string root = next();
    Matrix frame = kStill;
    frame[12] = (low[0] + high[0]) / 2, frame[13] = (low[1] + high[1]) / 2, frame[14] = low[2];
    Json out = tree(root, frame, left);
    while (!left.empty()) {  // 이어지지 않은 몸들: 자리만 뿌리 기준
      const std::string path = next();
      const Body& body = bodies_.at(path);
      const Matrix own = rigid(body.at, {body.at[12], body.at[13], body.at[14]});
      const std::string child = free(plain(path.substr(path.find_last_of('/') + 1), "body"), names_of_bodies_);
      Json inside = tree(path, own, left);
      inside["pose"] = pose_of(own * undo(frame));
      out["objects"][child] = inside;
    }
    if (loops_ > 0) note("srf-simulator.usd.joint_loops", loops_);
    if (guessed_ > 0.0) note("srf-simulator.usd.guessed_mass", rounded(guessed_));
    if (bodies_.size() == 1 && bodies_.contains("")) note("srf-simulator.usd.no_body");
    Json about = Json::object();
    about["source"] = name;
    if (!stage_.GetMeta().copyright.empty()) about["license"] = stage_.GetMeta().copyright.substr(0, 400);
    out["about"] = about;
    return out;
  }

  std::vector<std::string> notes;

 private:
  static std::string free(const std::string& wanted, std::set<std::string>& used) {
    std::string one = wanted;
    for (int i = 2; !used.insert(one).second; ++i) one = wanted + "_" + std::to_string(i);
    return one;
  }
  static Json pose_of(const Matrix& m) {
    Json out = Json::object();
    for (const auto& [key, i] : {std::pair{"x", 12}, std::pair{"y", 13}, std::pair{"z", 14}}) if (const double value = rounded(m[static_cast<std::size_t>(i)]); value != 0.0) out[key] = value;
    const double pitch = std::asin(std::clamp(-m[2], -1.0, 1.0));
    const bool up = std::abs(m[2]) > 1.0 - 1e-12;
    for (const auto& [key, value] : {std::pair{"roll", up ? std::atan2(-m[9], m[5]) : std::atan2(m[6], m[10])}, std::pair{"pitch", pitch}, std::pair{"yaw", up ? 0.0 : std::atan2(m[1], m[0])}}) if (rounded(value) != 0.0) out[key] = rounded(value);
    return out;
  }

  // 몸 하나와, 관절로 이어진 몸들을 그 안의 물건으로
  Json tree(const std::string& path, const Matrix& frame, std::set<std::string>& left) {
    left.erase(path);
    Json out = shape_of(path, frame), objects = Json::object();
    std::vector<const Joint*> own_joints;  // 바로 이어진 것을 모두 먼저 갖는다 (고리에서 손자가 채 가지 않게)
    for (const auto& joint : joints_) {
      const bool back = joint.to == path;
      const std::string other = back ? joint.from : joint.to;
      if ((!back && joint.from != path) || used_.contains(&joint)) continue;
      used_.insert(&joint);
      if (left.erase(other) > 0) own_joints.push_back(&joint);
      else ++loops_;
    }
    for (const Joint* one_joint : own_joints) {
      const Joint& joint = *one_joint;
      const bool back = joint.to == path;
      const std::string& other = back ? joint.from : joint.to;
      const Matrix &here = back ? joint.b : joint.a, &there = back ? joint.a : joint.b;
      Point axis = row(joint.a, 0), at{here[12], here[13], here[14]}, end{there[12], there[13], there[14]};
      if (back) for (auto& one : axis) one = -one;
      // 지금 얼마나 움직여 있나
      const Point was = row(here, 1), now = row(there, 1);
      const double gone = joint.slides ? dot(minus(end, at), axis) : std::atan2(dot(cross(was, now), axis), dot(was, now));
      const double position = joint.lower < joint.upper ? std::clamp(gone, joint.lower, joint.upper) : gone;
      Matrix own = rigid(bodies_.at(other).at, end), rest = own;  // rest = 관절 0 일 때의 자리
      Json one = Json::object();
      if (joint.slides) {
        for (std::size_t k = 0; k < 3; ++k) rest[12 + k] -= gone * axis[k];
      } else {
        rest[12] = rest[13] = rest[14] = 0.0, rest = rest * turned(axis, -gone);
        for (std::size_t k = 0; k < 3; ++k) rest[12 + k] = at[k];
      }
      Json inside = tree(other, own, left);
      inside["pose"] = pose_of(rest * undo(frame));
      Point local{};
      for (std::size_t k = 0; k < 3; ++k) local[k] = dot(axis, row(own, k));
      one["type"] = joint.slides ? "prismatic" : joint.lower < joint.upper ? "revolute" : "continuous", one["axis"] = numbers(local);
      if (joint.lower < joint.upper) one["limit"]["lower"] = rounded(joint.lower), one["limit"]["upper"] = rounded(joint.upper);
      // ponytail: 로봇 팔의 모터처럼 아주 뻣뻣한 용수철은 걸음 (2 ms) 이 버티는 데까지만. 더 뻣뻣해야 하면 모터로 옮긴다
      const Body& body = bodies_.at(other);
      double reach = 0.05;
      for (const auto& p : body.corners) reach = std::max(reach, length(minus(p, end)));
      const double most = 3e4 * inside["mass"].as_double() * (joint.slides ? 1.0 : reach * reach);
      if (joint.damping > 0.0) one["damping"] = rounded(joint.damping);
      if (joint.stiffness > 0.0) one["stiffness"] = rounded(std::min(joint.stiffness, most));
      if (rounded(position) != 0.0) one["position"] = joint.lower < joint.upper ? std::clamp(rounded(position), rounded(joint.lower), rounded(joint.upper)) : rounded(position);
      inside["joint"] = one;
      objects[free(plain(other.empty() ? "base" : other.substr(other.find_last_of('/') + 1), "body"), names_of_bodies_)] = inside;
    }
    if (!objects.as_object().empty()) out["objects"] = objects;
    return out;
  }

  Json shape_of(const std::string& path, const Matrix& frame) {
    Body& body = bodies_[path];
    const Matrix back = undo(frame);
    Json out = Json::object(), parts = Json::object();
    std::set<std::string> used;
    for (auto& p : body.corners) p = carry(back, p);
    std::vector<Json> solids;
    for (const auto& one : body.colliders) if (Json made; !body.mesh_collider && simple(one, back, made)) solids.push_back(made);
    const bool moves = !path.empty(), weighed = body.mass > 0.0;
    const bool exact = !body.mesh_collider && solids.size() == body.colliders.size() && (!solids.empty() || (!moves && colliders_));  // 파일이 적은 그대로
    usd_import::Solid fit;
    if ((!exact || (moves && !weighed)) && !body.corners.empty()) fit = usd_import::fit_collision(body.corners);
    out["body_type"] = moves ? "dynamic" : "static";
    if (moves) {
      out["mass"] = rounded(std::max(1e-4, weighed ? body.mass : (body.density > 0.0 ? body.density : 1000.0) * fit.volume));  // USD 의 규칙: 안 적은 것은 물
      if (!weighed) guessed_ += out["mass"].as_double();
    }
    if (body.touching > 0.0) out["friction"] = rounded(body.friction / body.touching), out["restitution"] = rounded(std::clamp(body.restitution / body.touching, 0.0, 1.0));
    for (auto& [look_path, mesh] : body.meshes) {
      const Look& look = looks_.at(look_path);
      for (auto& p : mesh.positions) {
        const Point q = carry(back, {p[0], p[1], p[2]});
        p = {static_cast<float>(q[0]), static_cast<float>(q[1]), static_cast<float>(q[2])};
      }
      for (auto& n : mesh.normals) {
        const Point q = minus(carry(back, {n[0], n[1], n[2]}), {back[12], back[13], back[14]});
        n = {static_cast<float>(q[0]), static_cast<float>(q[1]), static_cast<float>(q[2])};
      }
      const std::string file = free(plain(look_path.substr(look_path.find_last_of('/') + 1), "body"), files_), part = free(file, used);
      save_obj(mesh, (folder_ / (file + ".obj")).string());
      Json one = Json::object();
      one["shape"] = "mesh", one["mesh"] = file + ".obj", one["color"] = numbers(look.color);
      if (!look.texture.empty()) one["texture"] = look.texture;
      if (!look.rough_map) one["roughness"] = rounded(look.roughness);
      if (const double metallic = look.metal ? metallic_of(mesh, *look.metal) : look.metallic; metallic > 0.01) one["metallic"] = std::round(metallic * 100) / 100;
      if (look.opacity < 1.0) one["opacity"] = rounded(look.opacity);
      if (look.emission > 0.0) one["emission"] = rounded(look.emission);
      parts[part] = one;
    }
    if (!exact) solids.clear();
    if (!exact) for (const auto& one : fit.shapes) {
      Matrix at = kStill;
      for (std::size_t k = 0; k < 3; ++k) at[12 + k] = one.center[k];
      const auto axis = static_cast<std::size_t>(one.axis);
      Collider as{"Sphere", at, one.size[2] / 2, 0.0, axis};
      if (one.kind == usd_import::Fit::Kind::Box) for (std::size_t k = 0; k < 3; ++k) as.shape = "Cube", as.at[k * 5] = one.size[k];
      if (one.kind == usd_import::Fit::Kind::Cylinder) as.shape = "Cylinder", as.radius = one.size[(axis + 1) % 3] / 2, as.height = one.size[axis];
      if (Json made; simple(as, kStill, made)) solids.push_back(made);
    }
    if (moves && solids.empty()) {  // 그릴 것도 부딪힐 것도 없는 몸: 무게만 있다
      Json dot = Json::object();
      dot["shape"] = "sphere", dot["radius"] = 0.001, dot["visible"] = false;
      solids.push_back(dot);
    }
    for (const auto& one : solids) parts[free("solid", used)] = one;
    if (!parts.as_object().empty()) out["parts"] = parts;
    return out;
  }

  // 상자 · 원기둥 · 캡슐 · 공 → 우리 부품 (yaw 다음 pitch 로만 돈다). 못 적는 자세면 false
  static bool simple(const Collider& one, const Matrix& back, Json& out) {
    const Matrix at = one.at * back;
    std::array<Point, 3> way{row(at, 0), row(at, 1), row(at, 2)};
    std::array<double, 3> size{length(way[0]), length(way[1]), length(way[2])};
    for (std::size_t k = 0; k < 3; ++k) {
      if (size[k] < 1e-9) return false;
      for (auto& value : way[k]) value /= size[k];
    }
    if (std::abs(dot(way[0], way[1])) + std::abs(dot(way[1], way[2])) + std::abs(dot(way[2], way[0])) > 1e-3) return false;
    double yaw = 0.0, pitch = 0.0, tall = 0.0;
    out = Json::object();
    if (one.shape == "Cube") {
      std::size_t y = 1;
      for (const std::size_t k : {std::size_t{1}, std::size_t{0}, std::size_t{2}, std::size_t{3}}) {
        if (k == 3) return false;
        if (y = k; std::abs(way[k][2]) < 1e-3) break;
      }
      std::size_t z = (y + 1) % 3, x = (y + 2) % 3;
      if (std::abs(way[x][2]) > std::abs(way[z][2])) std::swap(x, z);
      if (way[y][1] < 0.0 || (way[y][1] == 0.0 && way[y][0] > 0.0)) for (auto& value : way[y]) value = -value;
      if (way[z][2] < 0.0) for (auto& value : way[z]) value = -value;
      yaw = std::atan2(-way[y][0], way[y][1]), pitch = std::atan2(way[z][0] * std::cos(yaw) + way[z][1] * std::sin(yaw), way[z][2]), tall = size[z];
      out["shape"] = "box", out["size"] = numbers({size[x], size[y], size[z]});
    } else {
      const std::size_t a = one.axis, b = (a + 1) % 3, c = (a + 2) % 3;
      if (std::abs(size[b] - size[c]) > 0.02 * size[b]) return false;
      if (one.shape == "Sphere") {
        if (std::abs(size[a] - size[b]) > 0.02 * size[b]) return false;
        tall = 2 * one.radius * size[a];
        out["shape"] = "sphere", out["radius"] = rounded(tall / 2);
      } else {
        Point way_up = way[a];
        if (way_up[2] < 0.0) for (auto& value : way_up) value = -value;
        const double flat = std::hypot(way_up[0], way_up[1]), radius = one.radius * size[b];
        pitch = std::atan2(flat, way_up[2]), yaw = flat > 1e-6 ? std::atan2(way_up[1], way_up[0]) : 0.0;
        tall = one.height * size[a] + (one.shape == "Capsule" ? 2 * radius : 0.0);
        out["shape"] = one.shape == "Capsule" ? "capsule" : "cylinder", out["radius"] = rounded(radius), out["height"] = rounded(tall);
      }
    }
    Json pose = Json::object();
    for (const auto& [key, value] : {std::pair{"x", at[12]}, std::pair{"y", at[13]}, std::pair{"z", at[14] - tall / 2}, std::pair{"pitch", pitch}, std::pair{"yaw", yaw}}) if (rounded(value) != 0.0) pose[key] = rounded(value);
    out["visible"] = false;
    if (!pose.as_object().empty()) out["pose"] = pose;
    return true;
  }

  // 관절마다 두 몸과 틀을 찾고, 굳은 것 (고정 · 우리에게 없는 종류) 은 한 몸으로 합친다
  void connect() {
    std::map<std::string, std::string> same;
    const auto whole = [&](std::string path) {
      for (auto found = same.find(path); found != same.end(); found = same.find(path)) path = found->second;
      return path;
    };
    const usd::AttributeEval eval(&stage_);
    std::vector<std::pair<Joint, bool>> found;
    for (const auto& prim : joint_prims_) {
      if (!eval.EvalBool(prim, "physics:jointEnabled").value_or(true)) continue;
      const std::string& type = prim.GetTypeName();
      Joint one;
      const auto side = [&](const std::string& number, std::string& body, Matrix& frame) {
        const auto* to = prim.GetRelationship("physics:body" + number);
        const auto place = to == nullptr || to->empty() ? places_.end() : places_.find(to->front().str());
        const Matrix at = place == places_.end() ? up() : place->second.at;
        body = place == places_.end() ? std::string() : place->second.body;
        float t[3] = {0, 0, 0}, q[4] = {1, 0, 0, 0};
        (void)eval.EvalFloat3(prim, "physics:localPos" + number, t);
        if (const auto turn = eval.Eval(prim, "physics:localRot" + number); turn.success) (void)turn.value.to_float4(q);  // w x y z
        const double w = q[0], n = std::max(1e-9, length({q[1], q[2], q[3]}));
        const Matrix turn = turned({q[1] / n, q[2] / n, q[3] / n}, 2 * std::atan2(n, w));
        const Matrix local = turn * rigid(at, carry(at, {t[0], t[1], t[2]}));
        const std::string axis = word(prim, "physics:axis");
        const std::size_t k = axis == "Y" ? 1 : axis == "Z" ? 2 : 0;
        for (std::size_t i = 0; i < 4; ++i) for (std::size_t j = 0; j < 4; ++j) frame[i * 4 + j] = local[(i == 3 ? 3 : (i + k) % 3) * 4 + j];
      };
      side("0", one.from, one.a), side("1", one.to, one.b);
      one.slides = type == "PhysicsPrismaticJoint";
      const bool turns = type == "PhysicsRevoluteJoint";
      const double unit = one.slides ? unit_ : std::acos(0.0) / 90;
      one.lower = value(prim, "physics:lowerLimit", -INFINITY) * unit, one.upper = value(prim, "physics:upperLimit", INFINITY) * unit;
      if (one.slides && !(std::isfinite(one.lower) && std::isfinite(one.upper))) one.lower = std::max(one.lower, -100.0), one.upper = std::min(one.upper, 100.0);
      if (turns && !(std::isfinite(one.lower) && std::isfinite(one.upper))) one.lower = one.upper = 0.0;
      const bool stiff = !(turns || one.slides) || (std::isfinite(value(prim, "physics:lowerLimit", -INFINITY)) && one.lower >= one.upper);
      const std::string drive = std::string("drive:") + (one.slides ? "linear" : "angular") + ":physics:";
      const double force = stage_.GetMeta().kilogramsPerUnit * (one.slides ? 1.0 : unit_ * unit_ / unit);
      one.damping = std::max(0.0, value(prim, drive + "damping", 0.0) * force), one.stiffness = std::max(0.0, value(prim, drive + "stiffness", 0.0) * force);
      if (stiff && type != "PhysicsFixedJoint") ++frozen_;
      found.emplace_back(one, stiff);
    }
    for (const auto& [one, stiff] : found) {
      if (!stiff) continue;
      std::string a = whole(one.from), b = whole(one.to);
      if (a == b) continue;
      if (b.empty()) std::swap(a, b);
      Body &into = bodies_[a], &from = bodies_.at(b);
      for (auto& [path, mesh] : from.meshes) into.meshes[path].append(mesh);
      into.corners.insert(into.corners.end(), from.corners.begin(), from.corners.end());
      into.colliders.insert(into.colliders.end(), from.colliders.begin(), from.colliders.end());
      into.mesh_collider = into.mesh_collider || from.mesh_collider;
      into.mass += from.mass, into.density = std::max(into.density, from.density);
      into.friction += from.friction, into.restitution += from.restitution, into.touching += from.touching;
      bodies_.erase(b), same[b] = a;
    }
    for (auto& [one, stiff] : found) {
      one.from = whole(one.from), one.to = whole(one.to);
      if (!stiff && one.from != one.to) joints_.push_back(one);
    }
    if (std::any_of(joints_.begin(), joints_.end(), [](const Joint& one) { return one.from.empty() || one.to.empty(); })) (void)bodies_[""];
  }

  template <class... Values>
  void note(const char* key, const Values&... values) {
    if (std::string text = i18n::text(key, values...); std::find(notes.begin(), notes.end(), text) == notes.end()) notes.push_back(std::move(text));
  }

  // ponytail: 우리 재질의 금속은 한 값뿐이라 이 메시가 쓰는 자리의 평균이다. 한 재질 안에 금속과 아닌 것이 섞이면 렌더러에 금속 맵이 있어야 한다
  static double metallic_of(const Mesh& mesh, const Picture& metal) {
    double sum = 0.0, area = 0.0;
    for (std::size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
      std::array<Point, 3> p;
      double u = 0.0, v = 0.0;
      for (std::size_t k = 0; k < 3; ++k) {
        const std::size_t at = mesh.indices[i + k];
        p[k] = {mesh.positions[at][0], mesh.positions[at][1], mesh.positions[at][2]};
        u += mesh.uvs[at][0] / 3.0, v += mesh.uvs[at][1] / 3.0;
      }
      const Point n = cross(minus(p[1], p[0]), minus(p[2], p[0]));
      const double size = std::hypot(n[0], n[1], n[2]);
      const int w = metal.image.width(), h = metal.image.height();
      sum += size * metal.at(std::min(w - 1, static_cast<int>((u - std::floor(u)) * w)), std::min(h - 1, static_cast<int>((v - std::floor(v)) * h))), area += size;
    }
    return sum / std::max(area, 1e-18);
  }

  void walk(const usd::UsdPrim& prim, Around in) {
    if (!prim.IsActive() || prim.IsAbstract() || !prim.IsDefined()) return;
    if (const auto purpose = word(prim, "purpose"); purpose == "guide" || purpose == "proxy") in.hidden = true;  // 안 그린다: 부딪히는 모양만 본다
    if (word(prim, "visibility") == "invisible") in.hidden = true;
    Matrix local;
    if (usd::ComputeLocalTransform(prim, local.data())) in.at = usd::HasResetXformStack(prim) ? local * up() : local * in.at;
    if (const std::string bound = usd::GetBoundMaterialPath(prim); !bound.empty() && !in.material_wins) in.material = bound, in.material_wins = usd::BindingIsStrongerThanDescendants(prim);
    if (const auto* bound = prim.GetRelationship("material:binding:physics"); bound != nullptr && !bound->empty()) in.physics = bound->front().str();
    if (usd::PhysicsRigidBodyData body; usd::GetPhysicsRigidBodyData(stage_, prim, &body) && body.rigidBodyEnabled && !body.kinematicEnabled) in.body = prim.GetPath().str(), in.weighed = false, bodies_[in.body].at = in.at;
    places_[prim.GetPath().str()] = {in.at, in.body};
    if (usd::PhysicsMassData mass; !in.weighed && usd::GetPhysicsMassData(stage_, prim, &mass)) {
      if (mass.mass > 0.0F) bodies_[in.body].mass += mass.mass * stage_.GetMeta().kilogramsPerUnit, in.weighed = true;  // 아래에 적힌 무게는 여기 든 것이다
      else if (mass.density > 0.0F) bodies_[in.body].density = density_of(mass.density);
    }
    const std::string& type = prim.GetTypeName();
    if (type.starts_with("Physics") && type.ends_with("Joint")) joint_prims_.push_back(prim);
    if (type == "PointInstancer") return void(++scattered_);
    if (usd::PhysicsCollisionData touch; usd::HasPhysicsCollisionAPI(prim) && usd::GetPhysicsCollisionData(stage_, prim, &touch) && touch.collisionEnabled) collide(prim, type, in);
    if (type == "Mesh" && !in.hidden) read_mesh(prim, in);
    else if (in.hidden) {}
    else if (type == "Cube" || type == "Sphere" || type == "Cylinder" || type == "Capsule" || type == "Cone") read_simple(prim, type, in);
    for (const auto& child : prim.GetChildren()) walk(child, in);
  }
  double value(const usd::UsdPrim& prim, const std::string& name, double otherwise) {  // float 이든 double 이든
    const usd::AttributeEval eval(&stage_);
    if (const auto exact = eval.EvalDouble(prim, name)) return *exact;
    if (const auto brief = eval.EvalFloat(prim, name)) return static_cast<double>(*brief);
    return otherwise;
  }
  void collide(const usd::UsdPrim& prim, const std::string& type, const Around& in) {
    Body& body = bodies_[in.body];
    if (type == "Mesh" || type == "Cone") return void(body.mesh_collider = colliders_ = true);
    if (type != "Cube" && type != "Sphere" && type != "Cylinder" && type != "Capsule") return;
    colliders_ = true;
    const std::string axis = word(prim, "axis");
    Collider one{type, in.at, value(prim, "radius", type == "Capsule" ? 0.5 : 1.0), value(prim, "height", type == "Capsule" ? 1.0 : 2.0), axis == "X" ? 0U : axis == "Y" ? 1U : 2U};
    if (type == "Cube") for (std::size_t i = 0; i < 12; ++i) one.at[i] *= value(prim, "size", 2.0);
    body.colliders.push_back(one);
  }
  std::string word(const usd::UsdPrim& prim, const std::string& name) const {
    const auto found = usd::AttributeEval(&stage_).Eval(prim, name);
    const auto token = found.value.as_token();
    return found.success && token ? std::string(*token) : std::string();
  }
  Matrix up() const { return stage_.GetUpAxis() == "Y" ? Matrix{unit_, 0, 0, 0, 0, 0, unit_, 0, 0, -unit_, 0, 0, 0, 0, 0, 1} : Matrix{unit_, 0, 0, 0, 0, unit_, 0, 0, 0, 0, unit_, 0, 0, 0, 0, 1}; }
  double density_of(double value) const { return value * stage_.GetMeta().kilogramsPerUnit / (unit_ * unit_ * unit_); }

  // ---- 모양 ----

  struct Primvar {  // 면 · 모서리 · 꼭짓점마다의 값
    std::vector<double> values;
    std::vector<int> indices;
    std::string per;
    std::size_t lanes = 0;
    [[nodiscard]] const double* at(std::size_t face, std::size_t corner, std::size_t vertex) const {
      std::size_t i = per == "constant" ? 0 : per == "uniform" ? face : per == "faceVarying" ? corner : vertex;
      if (!indices.empty()) {
        if (i >= indices.size() || indices[i] < 0) return nullptr;
        i = static_cast<std::size_t>(indices[i]);
      }
      return (i + 1) * lanes <= values.size() ? &values[i * lanes] : nullptr;
    }
  };
  std::vector<double> array(const usd::UsdPrim& prim, const std::string& name) const {
    const auto found = usd::AttributeEval(&stage_).Eval(prim, name);
    std::vector<double> out;
    if (!found.success) return out;
    if (const auto floats = found.value.as_float_array(); floats) out.assign(floats->begin(), floats->end());
    else if (const auto doubles = found.value.as_double_array(); doubles) out.assign(doubles->begin(), doubles->end());
    return out;
  }
  std::vector<int> integers(const usd::UsdPrim& prim, const std::string& name) const {
    const auto found = usd::AttributeEval(&stage_).Eval(prim, name);
    std::vector<int> out;
    if (found.success) if (const auto ints = found.value.as_int_array(); ints) out.assign(ints->begin(), ints->end());
    return out;
  }
  std::optional<Primvar> primvar(const usd::UsdPrim& prim, const std::string& name, std::size_t lanes, const char* usual) const {
    Primvar out{array(prim, name), integers(prim, name + ":indices"), usual, lanes};
    if (out.values.empty()) return std::nullopt;
    if (const auto* meta = prim.GetPropertyMeta(name); meta != nullptr && !meta->interpolation.empty()) out.per = meta->interpolation;
    return out;
  }

  void read_mesh(const usd::UsdPrim& prim, const Around& in) {
    const auto points = array(prim, "points");
    const auto counts = integers(prim, "faceVertexCounts"), corners = integers(prim, "faceVertexIndices");
    if (points.empty() || counts.empty()) return;
    // 면마다의 재질: GeomSubset
    std::vector<std::string> material(counts.size(), in.material), physics(counts.size(), in.physics);
    for (const auto& child : prim.GetChildren()) {
      if (child.GetTypeName() != "GeomSubset") continue;
      const std::string bound = in.material_wins ? std::string() : usd::GetBoundMaterialPath(child);
      const auto* touch = child.GetRelationship("material:binding:physics");
      for (const int face : integers(child, "indices")) {
        if (face < 0 || static_cast<std::size_t>(face) >= counts.size()) continue;
        if (!bound.empty()) material[static_cast<std::size_t>(face)] = bound;
        if (touch != nullptr && !touch->empty()) physics[static_cast<std::size_t>(face)] = touch->front().str();
      }
    }
    auto normals = primvar(prim, "primvars:normals", 3, "vertex");
    if (!normals) normals = primvar(prim, "normals", 3, "vertex");
    std::map<std::string, std::optional<Primvar>> uvs;
    const auto holes = integers(prim, "holeIndices");
    const std::set<int> hidden(holes.begin(), holes.end());
    const bool left = word(prim, "orientation") == "leftHanded";
    std::map<std::string, Piece> pieces;
    std::size_t start = 0;
    for (std::size_t face = 0; face < counts.size(); ++face) {
      if (counts[face] < 0 || start + static_cast<std::size_t>(counts[face]) > corners.size()) throw i18n::Error("srf-simulator.usd.broken_mesh", prim.GetPath().c_str());
      const auto n = static_cast<std::size_t>(counts[face]);
      const Look& look = look_of(material[face], prim);
      auto uv = uvs.find(look.uv);
      if (uv == uvs.end()) uv = uvs.emplace(look.uv, primvar(prim, "primvars:" + look.uv, 2, "vertex")).first;
      for (std::size_t i = 2; i < n && !hidden.contains(static_cast<int>(face)); ++i) {  // 부채꼴로 나눈다
        std::array<Corner, 3> triangle;
        for (std::size_t k = 0; k < 3; ++k) {
          const std::size_t corner = start + (k == 0 ? 0 : i - 2 + k);
          const int vertex = corners[corner];
          if (vertex < 0 || (static_cast<std::size_t>(vertex) + 1) * 3 > points.size()) throw i18n::Error("srf-simulator.usd.broken_mesh", prim.GetPath().c_str());
          const auto v = static_cast<std::size_t>(vertex);
          triangle[k].at = {points[v * 3], points[v * 3 + 1], points[v * 3 + 2]};
          if (const double* one = normals ? normals->at(face, corner, v) : nullptr) triangle[k].normal = Point{one[0], one[1], one[2]};
          if (const double* one = uv->second ? uv->second->at(face, corner, v) : nullptr) triangle[k].uv = {one[0], one[1]};
        }
        add(pieces[key_of(material[face], prim)], triangle, look, in.at, left, physics[face], bodies_[in.body]);
      }
      start += n;
    }
    keep(pieces, !normals, bodies_[in.body]);
  }

  void read_simple(const usd::UsdPrim& prim, const std::string& type, const Around& in) {
    usd::AttributeEval eval(&stage_);
    const double radius = value(prim, "radius", type == "Capsule" ? 0.5 : 1.0), height = value(prim, "height", type == "Capsule" ? 1.0 : 2.0), size = value(prim, "size", 2.0);
    std::shared_ptr<const Mesh> shape;
    if (type == "Cube") {
      shape = grid_box(size / 2, size / 2, size / 2, size);
    } else {
      std::vector<Vec2f> profile;
      const double body = type == "Sphere" ? 0.0 : height / 2;
      if (type == "Cylinder") profile = {{0, -body}, {radius, -body}, {radius, body}, {0, body}};
      else if (type == "Cone") profile = {{0, -body}, {radius, -body}, {0, body}};
      else for (int i = -8; i <= 8; ++i) {
        const double a = i * std::acos(0.0) / 8;
        if (i == 0) profile.push_back({radius, -body});
        profile.push_back({radius * std::cos(a), radius * std::sin(a) + (i < 0 ? -body : body)});
      }
      shape = lathe(profile, 40);
    }
    Matrix turn{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    const std::string axis = word(prim, "axis");
    if (type != "Cube" && type != "Sphere" && axis == "X") turn = {0, 1, 0, 0, 0, 0, 1, 0, 1, 0, 0, 0, 0, 0, 0, 1};
    if (type != "Cube" && type != "Sphere" && axis == "Y") turn = {0, 0, 1, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1};
    std::map<std::string, Piece> pieces;
    const Look& look = look_of(in.material, prim);
    for (std::size_t i = 0; i + 2 < shape->indices.size(); i += 3) {
      std::array<Corner, 3> triangle;
      for (std::size_t k = 0; k < 3; ++k) for (std::size_t j = 0; j < 3; ++j) triangle[k].at[j] = shape->positions[shape->indices[i + k]][j];
      add(pieces[key_of(in.material, prim)], triangle, look, turn * in.at, false, in.physics, bodies_[in.body]);
    }
    keep(pieces, true, bodies_[in.body]);
  }

  struct Corner {
    Point at{};
    std::optional<Point> normal;
    std::array<double, 2> uv{};
  };
  struct Piece {
    Mesh mesh;
    std::map<std::array<float, 8>, std::uint32_t> known;  // 같은 꼭짓점은 한 번만
  };
  void add(Piece& piece, std::array<Corner, 3> triangle, const Look& look, const Matrix& at, bool left, const std::string& physics, Body& body) {
    Mesh& mesh = piece.mesh;
    const Point x{at[0], at[1], at[2]}, y{at[4], at[5], at[6]}, z{at[8], at[9], at[10]};
    const std::array<Point, 3> turn{cross(y, z), cross(z, x), cross(x, y)};  // 법선은 여인수로 옮긴다: 축마다 다른 크기에도 곧다
    const bool mirrored = x[0] * turn[0][0] + x[1] * turn[0][1] + x[2] * turn[0][2] < 0.0;
    for (auto& corner : triangle) corner.at = carry(at, corner.at);
    if (left != mirrored) std::swap(triangle[1], triangle[2]);
    Point flat = cross(minus(triangle[1].at, triangle[0].at), minus(triangle[2].at, triangle[0].at));
    const double twice = std::hypot(flat[0], flat[1], flat[2]);
    if (!std::isfinite(twice)) throw i18n::Error("srf-simulator.usd.broken_mesh", "nan");
    if (twice < 1e-18) return;
    for (auto& one : flat) one /= twice;
    if (const double heavy = friction_of(physics).density; heavy > 0.0 && body.density <= 0.0) body.density = density_of(heavy);
    if (const Friction touch = friction_of(physics); touch.friction > 0.0) body.friction += touch.friction * twice, body.restitution += touch.restitution * twice, body.touching += twice;
    const double c = std::cos(look.turn), s = std::sin(look.turn);
    for (const auto& corner : triangle) {
      Point normal = flat;
      if (corner.normal) {
        Point moved{};
        for (std::size_t j = 0; j < 3; ++j) for (std::size_t k = 0; k < 3; ++k) moved[j] += (*corner.normal)[k] * turn[k][j] * (mirrored ? -1 : 1);
        if (const double length = std::hypot(moved[0], moved[1], moved[2]); length > 1e-18) for (std::size_t j = 0; j < 3; ++j) normal[j] = moved[j] / length;
      }
      const double u = corner.uv[0] * look.scale[0], v = corner.uv[1] * look.scale[1];
      std::array<float, 8> one{float(corner.at[0]), float(corner.at[1]), float(corner.at[2]), float(normal[0]), float(normal[1]), float(normal[2]), float(u * c - v * s + look.move[0]), float(1.0 - (u * s + v * c + look.move[1]))};  // 우리 그림 좌표는 위가 0
      for (auto& value : one) if (!std::isfinite(value)) value = 0.0F;
      const auto [found, fresh] = piece.known.try_emplace(one, static_cast<std::uint32_t>(mesh.positions.size()));
      if (fresh) mesh.positions.push_back({one[0], one[1], one[2]}), mesh.normals.push_back({one[3], one[4], one[5]}), mesh.uvs.push_back({one[6], one[7]});
      mesh.indices.push_back(found->second);
      body.corners.push_back(corner.at);
    }
  }
  void keep(std::map<std::string, Piece>& pieces, bool flat, Body& body) {
    for (auto& [path, piece] : pieces) {
      if (piece.mesh.indices.empty()) continue;
      if (flat) smooth_normals(piece.mesh);
      body.meshes[path].append(piece.mesh);
    }
  }

  // ---- 재질 ----

  static std::string key_of(const std::string& material, const usd::UsdPrim& prim) { return material.empty() ? prim.GetPath().str() : material; }

  const Look& look_of(const std::string& material, const usd::UsdPrim& prim) {
    const std::string key = key_of(material, prim);
    if (const auto found = looks_.find(key); found != looks_.end()) return found->second;
    Look& look = looks_[key];
    const auto surface = material.empty() ? usd::UsdPrim() : stage_.GetPrimAtPath(usd::GetSurfaceShader(stage_, stage_.GetPrimAtPath(material)));
    if (usd::PreviewSurfaceData data; surface.IsValid() && usd::GetPreviewSurfaceData(stage_, surface, &data)) {
      read_look(surface, data, plain(key.substr(key.find_last_of('/') + 1), "material"), look);
    } else {
      if (!material.empty()) ++unknown_looks_;
      if (const auto color = array(prim, "primvars:displayColor"); color.size() >= 3) look.color = {srgb(color[0]), srgb(color[1]), srgb(color[2])};
    }
    return look;
  }

  // 이어진 곳을 따라간다: 값을 적은 셰이더까지
  std::pair<usd::UsdPrim, std::string> follow(usd::UsdPrim prim, std::string port) const {
    for (int i = 0; i < 16 && prim.IsValid(); ++i) {
      const auto* spec = prim.GetPrimSpec();
      const auto* to = spec == nullptr ? nullptr : spec->connection(port);
      if (to == nullptr || to->empty()) break;
      port = to->front().property_name();
      prim = stage_.GetPrimAtPath(to->front().prim_path());
    }
    return {prim, port};
  }
  std::optional<Picture> picture(const usd::UsdPrim& surface, const char* input, Look& look) {
    const auto [shader, port] = follow(surface, std::string("inputs:") + input);
    usd::UVTextureData data;
    if (!shader.IsValid() || !usd::GetUVTextureData(stage_, shader, &data) || data.file.empty()) return std::nullopt;
    Picture out;
    out.channel = port.substr(port.find(':') + 1);
    std::copy_n(data.scale, 4, out.scale.begin()), std::copy_n(data.bias, 4, out.bias.begin());
    const auto [author, name] = follow(shader, "inputs:file");  // 상대 경로는 그것을 적은 조각 파일이 기준이다
    const std::uint32_t anchor = author.IsValid() && author.GetPrimSpec() != nullptr ? author.GetPrimSpec()->asset_anchor_id() : 0;
    const std::string path = usd::ResolveAssetAnchorPath(data.file, anchor != 0 ? anchor : base_);
    out.path = path;
    out.image = load(path);
    if (out.image.isNull()) return note("srf-simulator.usd.no_picture", data.file.c_str()), std::nullopt;
    // 그림 좌표
    auto [st, from] = follow(shader, "inputs:st");
    usd::AttributeEval eval(&stage_);
    if (st.IsValid() && usd::GetShaderId(st) == "UsdTransform2d") {
      float two[2];
      if (eval.EvalFloat2(st, "inputs:scale", two)) look.scale = {two[0], two[1]};
      if (eval.EvalFloat2(st, "inputs:translation", two)) look.move = {two[0], two[1]};
      look.turn = eval.EvalFloat(st, "inputs:rotation").value_or(0.0F) * std::acos(0.0) / 90;
      st = follow(st, "inputs:in").first;
    }
    if (st.IsValid() && usd::IsPrimvarReader(st)) if (const std::string uv = usd::GetPrimvarReaderVarname(stage_, st); !uv.empty()) look.uv = uv;
    return out;
  }
  QImage load(const std::string& path) {
    std::vector<std::uint8_t> bytes;
    if (path.empty() || !resolver_.ReadAsset(path, &bytes) || bytes.empty()) return {};
    QByteArray data;
    if (std::string package, inside; usd::AssetResolver::ParsePackagePath(path, &package, &inside)) {  // usdz: 받은 것은 묶음 전체다
      usd::USDZReader zip;
      if (!zip.Open(bytes.data(), bytes.size())) return {};
      for (std::size_t i = 0; i < zip.NumEntries(); ++i) if (zip.EntryName(i) == inside) data = QByteArray(reinterpret_cast<const char*>(zip.EntryData(i)), static_cast<qsizetype>(zip.EntrySize(i)));
    } else {
      data = QByteArray(reinterpret_cast<const char*>(bytes.data()), static_cast<qsizetype>(bytes.size()));
    }
    QBuffer buffer(&data);
    QImageReader reader(&buffer);
    if (const QSize size = reader.size(); size.width() > kLargestPicture || size.height() > kLargestPicture) reader.setScaledSize(size.scaled(kLargestPicture, kLargestPicture, Qt::KeepAspectRatio));
    return reader.read();
  }
  void read_look(const usd::UsdPrim& surface, const usd::PreviewSurfaceData& data, const std::string& name, Look& look) {
    const auto base = picture(surface, "diffuseColor", look), rough = picture(surface, "roughness", look), metal = picture(surface, "metallic", look), normal = picture(surface, "normal", look), clear = picture(surface, "opacity", look);
    for (std::size_t k = 0; k < 3; ++k) look.color[k] = base ? 1.0 : srgb(data.diffuse_color[k]);
    look.roughness = std::clamp(static_cast<double>(data.roughness), 0.0, 1.0), look.metallic = std::clamp(static_cast<double>(data.metallic), 0.0, 1.0);
    look.opacity = clear ? 1.0 : std::clamp(static_cast<double>(data.opacity), 0.0, 1.0);
    look.emission = std::clamp(static_cast<double>(std::max({data.emissive_color[0], data.emissive_color[1], data.emissive_color[2]})), 0.0, 1.0);
    if (const auto glow = picture(surface, "emissiveColor", look)) look.emission = std::clamp(static_cast<double>(std::max({glow->scale[0], glow->scale[1], glow->scale[2]})), 0.0, 1.0);
    look.metal = metal;
    if (!base && !rough && !normal && !clear) return;
    if (base) for (std::size_t k = 0; k < 3; ++k) look.color[k] = srgb(base->scale[k]);
    look.rough_map = rough.has_value();
    // 같은 그림을 쓰는 재질은 파일을 나눠 쓴다
    std::string sources = std::to_string(data.opacity_threshold);
    for (const auto* one : {&base, &rough, &normal, &clear}) sources += "\n" + (*one ? (*one)->name() : std::string());
    std::string& known = pictures_[sources];
    if (!known.empty()) return void(look.texture = known);
    std::string file = name;
    for (int i = 2; !names_.insert(file).second; ++i) file = name + "_" + std::to_string(i);
    known = look.texture = file + ".png";
    QImage color = base ? base->image.convertToFormat(QImage::Format_RGB888) : QImage(clear ? clear->image.size() : QSize(4, 4), QImage::Format_RGB888);
    if (!base) color.fill(Qt::white);
    if (clear) {
      Picture alpha = *clear;
      alpha.image = alpha.image.scaled(color.size(), Qt::IgnoreAspectRatio, Qt::SmoothTransformation);
      color = color.convertToFormat(QImage::Format_ARGB32);
      for (int y = 0; y < color.height(); ++y) for (int x = 0; x < color.width(); ++x) {
        const double a = alpha.at(x, y);
        const QRgb was = color.pixel(x, y);
        color.setPixel(x, y, qRgba(qRed(was), qGreen(was), qBlue(was), static_cast<int>(255 * (data.opacity_threshold > 0.0F ? (a >= data.opacity_threshold ? 1.0 : 0.0) : a))));
      }
    }
    save(color, look.texture);
    if (normal) save(normal->image.convertToFormat(QImage::Format_RGB888), file + "_normal.png");
    if (rough) {
      QImage gray(rough->image.size(), QImage::Format_Grayscale8);
      for (int y = 0; y < gray.height(); ++y) for (int x = 0; x < gray.width(); ++x) gray.scanLine(y)[x] = static_cast<uchar>(std::lround(255 * rough->at(x, y)));
      save(gray, file + "_rough.png");
    }
  }
  void save(const QImage& image, const std::string& name) const {
    const std::string path = (folder_ / name).string();
    if (!image.save(QString::fromStdString(path))) throw i18n::Error("srf-simulator.world.cannot_write_the_image", path.c_str());
  }

  const Friction& friction_of(const std::string& path) {
    if (const auto found = frictions_.find(path); found != frictions_.end()) return found->second;
    Friction& out = frictions_[path];
    if (usd::PhysicsMaterialData data; !path.empty() && usd::GetPhysicsMaterialData(stage_, stage_.GetPrimAtPath(path), &data)) {
      out = {data.dynamicFriction > 0.0F ? data.dynamicFriction : data.staticFriction, data.restitution, data.density};
    }
    return out;
  }

  fs::path folder_;
  usd::Stage stage_;
  usd::AssetResolver resolver_;
  std::uint32_t base_ = 0;
  double unit_ = 1.0;
  struct Place {
    Matrix at;
    std::string body;
  };
  std::map<std::string, Body> bodies_;
  std::map<std::string, Place> places_;
  std::vector<usd::UsdPrim> joint_prims_;
  std::vector<Joint> joints_;
  std::set<const Joint*> used_;
  std::map<std::string, Look> looks_;
  std::map<std::string, Friction> frictions_;
  std::map<std::string, std::string> pictures_;  // 어디서 온 그림인가 → 만든 파일
  std::set<std::string> names_;
  std::set<std::string> files_, names_of_bodies_;
  bool colliders_ = false;  // 파일이 부딪히는 모양을 적었다
  double guessed_ = 0.0;
  int frozen_ = 0, loops_ = 0, scattered_ = 0, unknown_looks_ = 0;
};
}  // namespace

bool is_usd(const std::string& path) {
  std::string kind = fs::path(path).extension().string();
  std::transform(kind.begin(), kind.end(), kind.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return kind == ".usd" || kind == ".usda" || kind == ".usdc" || kind == ".usdz";
}

UsdImport import_usd(const std::string& file, const std::string& folder) {
  if (!fs::is_regular_file(file)) throw i18n::Error("srf-simulator.usd.cannot_read", file.c_str(), "no such file");
  const std::string wanted = plain(fs::path(file).stem().string(), "object");
  std::string name = wanted;
  for (int i = 2; fs::exists(fs::path(folder) / name); ++i) name = wanted + "_" + std::to_string(i);
  const fs::path to = fs::path(folder) / name;
  fs::create_directories(to);
  try {
    Reader reader(fs::absolute(file).string(), to);
    reader.read();
    const Json object = reader.write(fs::path(file).filename().string());
    // 라이선스 글이 옆에 있으면 같이 옮긴다 (SimReady 는 한 폴더 위의 .metadata)
    std::error_code none;
    for (const auto& near : {fs::path("."), fs::path(".."), fs::path("../.metadata")})
      if (const auto license = fs::absolute(file).parent_path() / near / "LICENSE.txt"; !fs::exists(to / "LICENSE.txt") && fs::is_regular_file(license, none) && fs::file_size(license, none) < 1'000'000) fs::copy_file(license, to / "LICENSE.txt", none);
    UsdImport out{(to / (name + ".yaml")).string(), std::move(reader.notes)};
    srf_engine::yaml::save(object, out.file, i18n::text("srf-simulator.usd.header"));
    return out;
  } catch (...) {
    std::error_code none;
    fs::remove_all(to, none);  // 방금 만든 폴더다
    throw;
  }
}

}  // namespace srf_simulator
