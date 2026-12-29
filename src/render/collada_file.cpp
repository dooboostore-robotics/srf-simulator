#include "srf_simulator/render/collada_file.hpp"

#include <QFile>
#include <QXmlStreamReader>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <map>
#include <stdexcept>
#include <utility>

namespace srf_simulator::render {
namespace {

using Matrix = std::array<double, 16>;  // 줄마다
constexpr Matrix kSame{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};

Matrix operator*(const Matrix& a, const Matrix& b) {
  Matrix out{};
  for (std::size_t r = 0; r < 4; ++r)
    for (std::size_t c = 0; c < 4; ++c)
      for (std::size_t k = 0; k < 4; ++k) out[r * 4 + c] += a[r * 4 + k] * b[k * 4 + c];
  return out;
}

struct Source {
  std::vector<double> values;
  std::size_t stride = 3;
};

// 재질 하나를 쓰는 다각형들
struct Faces {
  std::string material;  // 도형 안에서 부르는 이름. 장면이 진짜 재질과 잇는다
  std::string positions, normals;  // source 의 id
  std::size_t position_at = 0, normal_at = 0, inputs = 1;  // <p> 의 꼭짓점 하나에 번호가 몇 개이고 몇 째인가
  std::vector<std::size_t> corners;  // 다각형마다 꼭짓점 수. 비면 모두 삼각형
  std::vector<std::size_t> indices;
};

struct Placed {
  std::string geometry;
  Matrix at;
  std::map<std::string, std::string> materials;  // 도형 안의 이름 → 재질의 id
};

class Reader {
 public:
  explicit Reader(const std::string& path) : file_(QString::fromStdString(path)) {
    if (!file_.open(QIODevice::ReadOnly)) throw std::runtime_error("cannot open it");
    xml_.setDevice(&file_);
    while (!xml_.atEnd()) {
      if (xml_.readNext() != QXmlStreamReader::StartElement) continue;
      const auto name = xml_.name();
      if (name == u"unit") metres_ = value("meter").isEmpty() ? 1.0 : value("meter").toDouble();
      else if (name == u"effect") effect();
      else if (name == u"material") material();
      else if (name == u"geometry") geometry();
      else if (name == u"visual_scene") while (xml_.readNextStartElement()) inside(kSame);
    }
    if (xml_.hasError()) throw std::runtime_error(xml_.errorString().toStdString() + " (line " + std::to_string(xml_.lineNumber()) + ")");
    if (!(metres_ > 0.0)) throw std::runtime_error("unit is not a length");
  }

  [[nodiscard]] std::vector<ColladaFile::Part> parts(const std::array<double, 3>& scale) const {
    std::vector<ColladaFile::Part> out;
    const Matrix size{metres_ * scale[0], 0, 0, 0, 0, metres_ * scale[1], 0, 0, 0, 0, metres_ * scale[2], 0, 0, 0, 0, 1};
    for (const auto& placed : scene_) {
      const auto found = geometries_.find(placed.geometry);
      if (found == geometries_.end()) continue;  // 곡선 같은 것
      for (const auto& faces : found->second) {
        auto mesh = build(faces, size * placed.at);
        if (mesh->triangle_count() == 0) continue;
        const auto bound = placed.materials.find(faces.material);
        out.push_back({std::move(mesh), color(bound == placed.materials.end() ? faces.material : bound->second)});
      }
    }
    if (out.empty()) throw std::runtime_error("no triangles in its scene");
    return out;
  }

 private:
  [[nodiscard]] QString value(const char* name) const { return xml_.attributes().value(QLatin1String(name)).toString(); }
  [[nodiscard]] std::string attribute(const char* name) const { return value(name).toStdString(); }
  [[nodiscard]] std::string reference(const char* name) const {  // "#id" → id
    const auto value = attribute(name);
    return !value.empty() && value.front() == '#' ? value.substr(1) : value;
  }

  template <class T>
  std::vector<T> numbers() {
    const auto body = xml_.readElementText(QXmlStreamReader::SkipChildElements).toLatin1();
    std::vector<T> out;
    const char* at = body.constData();
    const char* const end = at + body.size();
    while (true) {
      while (at != end && (*at == ' ' || *at == '\n' || *at == '\t' || *at == '\r' || *at == '+')) ++at;
      if (at == end) return out;
      T value{};
      const auto [next, wrong] = std::from_chars(at, end, value);
      if (wrong != std::errc{}) throw std::runtime_error("not a number: " + std::string(at, std::min(end, at + 20)));
      out.push_back(value), at = next;
    }
  }

  void effect() {
    const auto name = attribute("id");
    bool diffuse = false;
    for (int depth = 1; depth > 0 && !xml_.atEnd();) {
      const auto token = xml_.readNext();
      if (token == QXmlStreamReader::EndElement) {
        if (xml_.name() == u"diffuse") diffuse = false;
        --depth;
      } else if (token == QXmlStreamReader::StartElement) {
        ++depth;
        if (xml_.name() == u"diffuse") diffuse = true;
        if (!diffuse || xml_.name() != u"color") continue;
        const auto rgba = numbers<double>();  // </color> 까지 읽는다
        --depth;
        if (rgba.size() >= 3) effects_[name] = {static_cast<float>(rgba[0]), static_cast<float>(rgba[1]), static_cast<float>(rgba[2])};
      }
    }
  }

  void material() {
    const auto name = attribute("id");
    while (xml_.readNextStartElement()) {
      if (xml_.name() == u"instance_effect") materials_[name] = reference("url");
      xml_.skipCurrentElement();
    }
  }

  void geometry() {
    const auto name = attribute("id");
    while (xml_.readNextStartElement()) {
      if (xml_.name() != u"mesh") {
        xml_.skipCurrentElement();
        continue;
      }
      std::map<std::string, std::string> vertices;  // <vertices> 의 id → 자리의 source
      std::vector<Faces> all;
      while (xml_.readNextStartElement()) {
        const auto kind = xml_.name();
        if (kind == u"source") source();
        else if (kind == u"vertices") {
          const auto own = attribute("id");
          while (xml_.readNextStartElement()) {
            if (value("semantic") == u"POSITION") vertices[own] = reference("source");
            xml_.skipCurrentElement();
          }
        } else if (kind == u"triangles" || kind == u"polylist" || kind == u"polygons") all.push_back(faces());
        else xml_.skipCurrentElement();
      }
      for (auto& one : all)
        if (const auto found = vertices.find(one.positions); found != vertices.end()) one.positions = found->second;
      geometries_[name] = std::move(all);
    }
  }

  void source() {
    Source source;
    const auto name = attribute("id");
    while (xml_.readNextStartElement()) {
      if (xml_.name() == u"float_array") {
        source.values = numbers<double>();
      } else if (xml_.name() == u"technique_common") {
        while (xml_.readNextStartElement()) {
          if (xml_.name() == u"accessor" && !value("stride").isEmpty()) source.stride = value("stride").toULongLong();
          xml_.skipCurrentElement();
        }
      } else {
        xml_.skipCurrentElement();
      }
    }
    sources_[name] = std::move(source);
  }

  Faces faces() {
    Faces out;
    const bool polygons = xml_.name() == u"polygons";  // 다각형마다 <p> 하나
    out.material = attribute("material");
    while (xml_.readNextStartElement()) {
      if (xml_.name() == u"input") {
        const auto at = static_cast<std::size_t>(value("offset").toULongLong());
        const auto kind = value("semantic");
        out.inputs = std::max(out.inputs, at + 1);
        if (kind == u"VERTEX") out.positions = reference("source"), out.position_at = at;
        if (kind == u"NORMAL") out.normals = reference("source"), out.normal_at = at;
        xml_.skipCurrentElement();
      } else if (xml_.name() == u"vcount") {
        out.corners = numbers<std::size_t>();
      } else if (xml_.name() == u"p") {
        const auto more = numbers<std::size_t>();
        if (polygons) out.corners.push_back(more.size() / out.inputs);
        out.indices.insert(out.indices.end(), more.begin(), more.end());
      } else {
        xml_.skipCurrentElement();
      }
    }
    return out;
  }

  // 장면의 요소 하나: 마디 (node) 면 그 안까지
  void inside(Matrix at) {
    if (xml_.name() != u"node") return xml_.skipCurrentElement();
    while (xml_.readNextStartElement()) {
      const auto kind = xml_.name();
      if (kind == u"node") {
        inside(at);
      } else if (kind == u"instance_geometry") {
        Placed placed{reference("url"), at, {}};
        for (int depth = 1; depth > 0 && !xml_.atEnd();) {
          const auto token = xml_.readNext();
          if (token == QXmlStreamReader::EndElement) --depth;
          if (token != QXmlStreamReader::StartElement) continue;
          ++depth;
          if (xml_.name() == u"instance_material") placed.materials[attribute("symbol")] = reference("target");
        }
        scene_.push_back(std::move(placed));
      } else if (kind == u"matrix" || kind == u"translate" || kind == u"scale" || kind == u"rotate") {
        const auto name = kind.toString();  // 아래에서 읽으면 kind 가 사라진다
        const auto v = numbers<double>();
        if (v.size() != (name == u"matrix" ? 16U : name == u"rotate" ? 4U : 3U)) throw std::runtime_error("a <" + name.toStdString() + "> of a wrong size");
        Matrix step = kSame;
        if (name == u"matrix") std::copy(v.begin(), v.end(), step.begin());
        if (name == u"translate") step[3] = v[0], step[7] = v[1], step[11] = v[2];
        if (name == u"scale") step[0] = v[0], step[5] = v[1], step[10] = v[2];
        if (name == u"rotate") {
          const double length = std::hypot(v[0], v[1], v[2]);
          if (length > 0.0) {
            const auto turned = Pose::axis_angle({v[0] / length, v[1] / length, v[2] / length}, v[3] * 3.14159265358979323846 / 180.0);
            for (std::size_t r = 0; r < 3; ++r) for (std::size_t c = 0; c < 3; ++c) step[r * 4 + c] = turned.r[r][c];
          }
        }
        at = at * step;
      } else {
        xml_.skipCurrentElement();
      }
    }
  }

  [[nodiscard]] std::optional<Color> color(const std::string& material) const {
    const auto effect = materials_.find(material);
    if (effect == materials_.end()) return std::nullopt;
    const auto found = effects_.find(effect->second);
    return found == effects_.end() ? std::nullopt : std::optional(found->second);
  }

  [[nodiscard]] std::shared_ptr<Mesh> build(const Faces& faces, const Matrix& m) const {
    auto mesh = std::make_shared<Mesh>();
    const auto positions = sources_.find(faces.positions), normals = sources_.find(faces.normals);
    if (positions == sources_.end()) throw std::runtime_error("a shape without positions");
    const auto point = [](const Source& source, std::size_t index) {
      if (source.stride < 3 || (index + 1) * source.stride > source.values.size()) throw std::runtime_error("no such vertex: " + std::to_string(index));
      const double* v = &source.values[index * source.stride];
      return Vec3{v[0], v[1], v[2]};
    };
    // 법선은 역행렬의 옮긴 꼴로 (여인수 행렬): 축마다 다른 배율에서도 면에 곧다
    const std::array<double, 9> n{m[5] * m[10] - m[6] * m[9], m[6] * m[8] - m[4] * m[10], m[4] * m[9] - m[5] * m[8], m[2] * m[9] - m[1] * m[10], m[0] * m[10] - m[2] * m[8],
                                  m[1] * m[8] - m[0] * m[9], m[1] * m[6] - m[2] * m[5], m[2] * m[4] - m[0] * m[6], m[0] * m[5] - m[1] * m[4]};
    const double turned = m[0] * n[0] + m[1] * n[1] + m[2] * n[2];  // 행렬식. 음수면 거울
    const auto position = [&](std::size_t corner) {
      const auto v = point(positions->second, faces.indices[corner * faces.inputs + faces.position_at]);
      return F3{static_cast<float>(m[0] * v.x + m[1] * v.y + m[2] * v.z + m[3]), static_cast<float>(m[4] * v.x + m[5] * v.y + m[6] * v.z + m[7]), static_cast<float>(m[8] * v.x + m[9] * v.y + m[10] * v.z + m[11])};
    };
    const auto unit = [](double x, double y, double z) {
      const double length = std::hypot(x, y, z);
      return length > 1e-20 ? F3{static_cast<float>(x / length), static_cast<float>(y / length), static_cast<float>(z / length)} : F3{0.0F, 0.0F, 1.0F};
    };
    const double sign = turned < 0.0 ? -1.0 : 1.0;
    const auto triangle = [&](std::size_t a, std::size_t b, std::size_t c) {
      if (turned < 0.0) std::swap(b, c);
      const std::array<F3, 3> p{position(a), position(b), position(c)};
      std::array<F3, 3> normal{};
      if (normals != sources_.end()) {
        const std::array<std::size_t, 3> corners{a, b, c};
        for (std::size_t k = 0; k < 3; ++k) {
          const auto v = point(normals->second, faces.indices[corners[k] * faces.inputs + faces.normal_at]);
          normal[k] = unit(sign * (n[0] * v.x + n[1] * v.y + n[2] * v.z), sign * (n[3] * v.x + n[4] * v.y + n[5] * v.z), sign * (n[6] * v.x + n[7] * v.y + n[8] * v.z));
        }
      } else {
        const double ux = p[1].x - p[0].x, uy = p[1].y - p[0].y, uz = p[1].z - p[0].z, vx = p[2].x - p[0].x, vy = p[2].y - p[0].y, vz = p[2].z - p[0].z;
        normal.fill(unit(uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx));
      }
      mesh->positions.push_back(p), mesh->normals.push_back(normal);
    };
    const std::size_t count = faces.indices.size() / faces.inputs;
    if (faces.corners.empty()) {
      for (std::size_t i = 0; i + 2 < count; i += 3) triangle(i, i + 1, i + 2);
    } else {
      std::size_t first = 0;
      for (const auto corners : faces.corners) {
        if (corners > count - first) throw std::runtime_error("a polygon without all of its vertices");
        for (std::size_t i = 2; i < corners; ++i) triangle(first, first + i - 1, first + i);
        first += corners;
      }
    }
    mesh->finish();
    return mesh;
  }

  QFile file_;
  QXmlStreamReader xml_;
  double metres_ = 1.0;
  std::map<std::string, Color> effects_;
  std::map<std::string, std::string> materials_;  // 재질 → effect
  std::map<std::string, Source> sources_;
  std::map<std::string, std::vector<Faces>> geometries_;
  std::vector<Placed> scene_;
};

}  // namespace

ColladaFile::ColladaFile(const std::string& path, const std::array<double, 3>& scale) {
  try {
    parts_ = Reader(path).parts(scale);
  } catch (const std::exception& error) {
    throw std::runtime_error(path + ": " + error.what());
  }
}

}  // namespace srf_simulator::render
