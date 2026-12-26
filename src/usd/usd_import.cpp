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
double rounded(double value) { return std::round(value * 1e6) / 1e6; }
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
struct Around {  // 위에서 물려받는 것
  Matrix at;
  std::string material, physics;  // 재질의 경로
  bool material_wins = false;     // strongerThanDescendants
  bool weighed = false, body = false;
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
    if (corners_.empty()) throw i18n::Error("srf-simulator.usd.nothing_to_draw");
    if (bodies_ > 1 || joints_ > 0) note("srf-simulator.usd.one_body", bodies_, joints_);
    if (scattered_ > 0) note("srf-simulator.usd.scattered", scattered_);
    if (unknown_looks_ > 0) note("srf-simulator.usd.unknown_material", unknown_looks_);
  }

  // 밑면 가운데를 원점으로 옮겨 적는다
  Json write(const std::string& name) {
    Point low = corners_.front(), high = low;
    for (const auto& p : corners_) for (std::size_t k = 0; k < 3; ++k) low[k] = std::min(low[k], p[k]), high[k] = std::max(high[k], p[k]);
    const Point origin{(low[0] + high[0]) / 2, (low[1] + high[1]) / 2, low[2]};
    for (auto& p : corners_) p = minus(p, origin);
    const usd_import::Solid solid = usd_import::fit_collision(corners_);

    Json out = Json::object(), parts = Json::object();
    const bool moves = bodies_ > 0;
    out["body_type"] = moves ? "dynamic" : "static";
    if (moves) {
      const double density = density_ > 0.0 ? density_ : 1000.0;  // USD 의 규칙: 안 적은 것은 물
      out["mass"] = rounded(std::max(1e-6, mass_ > 0.0 ? mass_ : density * solid.volume));
      if (mass_ <= 0.0) note("srf-simulator.usd.guessed_mass", out["mass"].as_double());
    } else {
      note("srf-simulator.usd.no_body");
    }
    if (touching_ > 0.0) out["friction"] = rounded(friction_ / touching_), out["restitution"] = rounded(std::clamp(restitution_ / touching_, 0.0, 1.0));
    std::set<std::string> used;
    const auto free = [&used](const std::string& wanted) {
      std::string one = wanted;
      for (int i = 2; !used.insert(one).second; ++i) one = wanted + "_" + std::to_string(i);
      return one;
    };
    for (auto& [path, mesh] : meshes_) {
      const Look& look = looks_.at(path);
      for (auto& p : mesh.positions) for (std::size_t k = 0; k < 3; ++k) p[k] = static_cast<float>(p[k] - origin[k]);
      const std::string part = free(plain(path.substr(path.find_last_of('/') + 1), "body"));
      save_obj(mesh, (folder_ / (part + ".obj")).string());
      Json one = Json::object();
      one["shape"] = "mesh", one["mesh"] = part + ".obj", one["color"] = numbers(look.color);
      if (!look.texture.empty()) one["texture"] = look.texture;
      if (!look.rough_map) one["roughness"] = rounded(look.roughness);
      if (const double metallic = look.metal ? metallic_of(mesh, *look.metal) : look.metallic; metallic > 0.01) one["metallic"] = std::round(metallic * 100) / 100;
      if (look.opacity < 1.0) one["opacity"] = rounded(look.opacity);
      if (look.emission > 0.0) one["emission"] = rounded(look.emission);
      parts[part] = one;
    }
    for (const auto& fit : solid.shapes) {
      Json one = Json::object(), pose = Json::object();
      const auto axis = static_cast<std::size_t>(fit.axis);
      double tall = fit.size[2];
      if (fit.kind == usd_import::Fit::Kind::Box) {
        one["shape"] = "box", one["size"] = numbers(fit.size);
      } else if (fit.kind == usd_import::Fit::Kind::Sphere) {
        one["shape"] = "sphere", one["radius"] = rounded(tall / 2);
      } else {
        tall = fit.size[axis];
        one["shape"] = "cylinder", one["radius"] = rounded(fit.size[(axis + 1) % 3] / 2), one["height"] = rounded(tall);
        if (axis != 2) pose["pitch"] = rounded(std::acos(0.0));
        if (axis == 1) pose["yaw"] = rounded(std::acos(0.0));
      }
      pose["x"] = rounded(fit.center[0]), pose["y"] = rounded(fit.center[1]), pose["z"] = rounded(fit.center[2] - tall / 2);
      one["visible"] = false, one["pose"] = pose;
      parts[free("solid")] = one;
    }
    out["parts"] = parts;
    Json about = Json::object();
    about["source"] = name;
    if (!stage_.GetMeta().copyright.empty()) about["license"] = stage_.GetMeta().copyright.substr(0, 400);
    out["about"] = about;
    return out;
  }

  std::vector<std::string> notes;

 private:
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
    if (const auto purpose = word(prim, "purpose"); purpose == "guide" || purpose == "proxy") return;  // 그리는 이를 위한 표시 · 대역
    if (word(prim, "visibility") == "invisible") return;
    Matrix local;
    if (usd::ComputeLocalTransform(prim, local.data())) in.at = usd::HasResetXformStack(prim) ? local * up() : local * in.at;
    if (const std::string bound = usd::GetBoundMaterialPath(prim); !bound.empty() && !in.material_wins) in.material = bound, in.material_wins = usd::BindingIsStrongerThanDescendants(prim);
    if (const auto* bound = prim.GetRelationship("material:binding:physics"); bound != nullptr && !bound->empty()) in.physics = bound->front().str();
    if (usd::PhysicsRigidBodyData body; usd::GetPhysicsRigidBodyData(stage_, prim, &body) && body.rigidBodyEnabled && !body.kinematicEnabled) ++bodies_;
    if (usd::PhysicsMassData mass; !in.weighed && usd::GetPhysicsMassData(stage_, prim, &mass)) {
      if (mass.mass > 0.0F) mass_ += mass.mass * stage_.GetMeta().kilogramsPerUnit, in.weighed = true;  // 아래에 적힌 무게는 여기 든 것이다
      else if (mass.density > 0.0F) density_ = density_of(mass.density);
    }
    const std::string& type = prim.GetTypeName();
    if (type.starts_with("Physics") && type.ends_with("Joint")) ++joints_;
    if (type == "PointInstancer") return void(++scattered_);
    if (type == "Mesh") read_mesh(prim, in);
    else if (type == "Cube" || type == "Sphere" || type == "Cylinder" || type == "Capsule" || type == "Cone") read_simple(prim, type, in);
    for (const auto& child : prim.GetChildren()) walk(child, in);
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
        add(pieces[key_of(material[face], prim)], triangle, look, in.at, left, physics[face]);
      }
      start += n;
    }
    keep(pieces, !normals);
  }

  void read_simple(const usd::UsdPrim& prim, const std::string& type, const Around& in) {
    usd::AttributeEval eval(&stage_);
    const double radius = eval.EvalDouble(prim, "radius").value_or(type == "Capsule" ? 0.5 : 1.0), height = eval.EvalDouble(prim, "height").value_or(type == "Capsule" ? 1.0 : 2.0), size = eval.EvalDouble(prim, "size").value_or(2.0);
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
      add(pieces[key_of(in.material, prim)], triangle, look, turn * in.at, false, in.physics);
    }
    keep(pieces, true);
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
  void add(Piece& piece, std::array<Corner, 3> triangle, const Look& look, const Matrix& at, bool left, const std::string& physics) {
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
    if (const Friction touch = friction_of(physics); touch.friction > 0.0) friction_ += touch.friction * twice, restitution_ += touch.restitution * twice, touching_ += twice;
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
      corners_.push_back(corner.at);
    }
  }
  void keep(std::map<std::string, Piece>& pieces, bool flat) {
    for (auto& [path, piece] : pieces) {
      if (piece.mesh.indices.empty()) continue;
      if (flat) smooth_normals(piece.mesh);
      meshes_[path].append(piece.mesh);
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
      if (data.density > 0.0F && density_ <= 0.0) density_ = density_of(data.density);
    }
    return out;
  }

  fs::path folder_;
  usd::Stage stage_;
  usd::AssetResolver resolver_;
  std::uint32_t base_ = 0;
  double unit_ = 1.0;
  std::map<std::string, Mesh> meshes_;  // 재질마다 하나
  std::map<std::string, Look> looks_;
  std::map<std::string, Friction> frictions_;
  std::map<std::string, std::string> pictures_;  // 어디서 온 그림인가 → 만든 파일
  std::set<std::string> names_;
  std::vector<Point> corners_;  // 모든 삼각형 (m, z 위)
  double mass_ = 0.0, density_ = 0.0, friction_ = 0.0, restitution_ = 0.0, touching_ = 0.0;
  int bodies_ = 0, joints_ = 0, scattered_ = 0, unknown_looks_ = 0;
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
