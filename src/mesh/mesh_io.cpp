#include "srf_engine/util/i18n/error.hpp"
#include "srf_simulator/mesh/mesh_io.hpp"

#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <tuple>

namespace srf_simulator {

namespace i18n = srf_engine::i18n;

namespace {
// 법선이 없는 삼각형 묶음 (꼭짓점 셋씩): 면 법선을 주고 매끄럽게 잇는다
void flat_normals(Mesh& mesh) {
  mesh.normals.assign(mesh.positions.size(), {0.0F, 0.0F, 1.0F});
  for (std::size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
    const auto &a = mesh.positions[mesh.indices[i]], &b = mesh.positions[mesh.indices[i + 1]], &c = mesh.positions[mesh.indices[i + 2]];
    const double u[3] = {double(b[0]) - a[0], double(b[1]) - a[1], double(b[2]) - a[2]}, v[3] = {double(c[0]) - a[0], double(c[1]) - a[1], double(c[2]) - a[2]};
    const double n[3] = {u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
    const double length = std::hypot(n[0], n[1], n[2]);
    if (length <= 1e-20) continue;
    for (int k = 0; k < 3; ++k) mesh.normals[mesh.indices[i + static_cast<std::size_t>(k)]] = {float(n[0] / length), float(n[1] / length), float(n[2] / length)};
  }
  smooth_normals(mesh);
}

void triangle(Mesh& mesh, const std::array<std::array<float, 3>, 3>& corners) {
  for (const auto& p : corners) mesh.indices.push_back(static_cast<std::uint32_t>(mesh.positions.size())), mesh.positions.push_back(p);
}

Mesh read_stl(const std::string& data) {
  Mesh mesh;
  std::uint32_t count = 0;
  if (data.size() >= 84) std::memcpy(&count, data.data() + 80, 4);
  if (data.size() >= 84 && data.size() == 84 + static_cast<std::size_t>(count) * 50) {
    for (std::uint32_t i = 0; i < count; ++i) {
      std::array<std::array<float, 3>, 3> corners;
      std::memcpy(corners.data(), data.data() + 84 + static_cast<std::size_t>(i) * 50 + 12, 36);
      triangle(mesh, corners);
    }
  } else {
    std::istringstream text(data);
    std::array<std::array<float, 3>, 3> corners{};
    int n = 0;
    for (std::string word; text >> word;) {
      if (word != "vertex") continue;
      auto& p = corners[static_cast<std::size_t>(n)];
      text >> p[0] >> p[1] >> p[2];
      if (++n == 3) triangle(mesh, corners), n = 0;
    }
  }
  if (!mesh.indices.empty()) flat_normals(mesh);
  return mesh;
}

Mesh read_obj(const std::string& data) {
  Mesh mesh;
  std::vector<std::array<float, 3>> positions, normals;
  std::vector<std::array<float, 2>> uvs;
  std::map<std::array<int, 3>, std::uint32_t> corners;
  bool all_normals = true;
  std::istringstream text(data);
  for (std::string line; std::getline(text, line);) {
    std::istringstream words(line);
    std::string kind;
    words >> kind;
    if (kind == "v") {
      std::array<float, 3> p{};
      words >> p[0] >> p[1] >> p[2], positions.push_back(p);
    } else if (kind == "vn") {
      std::array<float, 3> n{};
      words >> n[0] >> n[1] >> n[2], normals.push_back(n);
    } else if (kind == "vt") {
      std::array<float, 2> uv{};
      words >> uv[0] >> uv[1], uvs.push_back({uv[0], 1.0F - uv[1]});  // OBJ 는 그림 아래가 0, 우리 메시는 위가 0
    } else if (kind == "f") {
      std::vector<std::uint32_t> face;
      for (std::string word; words >> word;) {
        std::array<int, 3> key{0, 0, 0};  // 자리 / 그림 / 법선 번호
        std::istringstream parts(word);
        std::string part;
        for (int k = 0; k < 3 && std::getline(parts, part, '/'); ++k) key[static_cast<std::size_t>(k)] = part.empty() ? 0 : std::stoi(part);
        const int sizes[3] = {int(positions.size()), int(uvs.size()), int(normals.size())};
        for (int k = 0; k < 3; ++k) {
          auto& index = key[static_cast<std::size_t>(k)];
          if (index < 0) index += sizes[k] + 1;
          if (index < (k == 0 ? 1 : 0) || index > sizes[k]) throw i18n::Error("srf-simulator.mesh_io.no_such_vertex_number", line.c_str());
        }
        const auto [it, added] = corners.emplace(key, static_cast<std::uint32_t>(mesh.positions.size()));
        if (added) {
          mesh.positions.push_back(positions[static_cast<std::size_t>(key[0] - 1)]);
          mesh.uvs.push_back(key[1] > 0 ? uvs[static_cast<std::size_t>(key[1] - 1)] : std::array<float, 2>{0.0F, 0.0F});
          mesh.normals.push_back(key[2] > 0 ? normals[static_cast<std::size_t>(key[2] - 1)] : std::array<float, 3>{0.0F, 0.0F, 1.0F});
          all_normals = all_normals && key[2] > 0;
        }
        face.push_back(it->second);
      }
      for (std::size_t i = 2; i < face.size(); ++i) mesh.indices.insert(mesh.indices.end(), {face[0], face[i - 1], face[i]});
    }
  }
  if (uvs.empty()) mesh.uvs.clear();
  if (!all_normals) flat_normals(mesh);
  return mesh;
}
}  // namespace

std::shared_ptr<const Mesh> load_mesh(const std::string& path, double scale) {
  // 쓰는 데가 있는 동안은 한 벌만: 캔 열셋이 같은 파일을 열세 번 읽지 않는다. 고친 파일 (시각이 다르다) 은 새로 읽는다
  static std::mutex mutex;
  static std::map<std::tuple<std::string, double, std::filesystem::file_time_type>, std::weak_ptr<const Mesh>> loaded;
  std::error_code missing;
  const auto written = std::filesystem::last_write_time(path, missing);
  if (missing) throw i18n::Error("srf-simulator.mesh_io.no_such_mesh_file", path.c_str());
  const std::lock_guard<std::mutex> lock(mutex);
  auto& known = loaded[{path, scale, written}];
  if (auto mesh = known.lock()) return mesh;
  std::ifstream file(path, std::ios::binary);
  if (!file) throw i18n::Error("srf-simulator.mesh_io.no_such_mesh_file", path.c_str());
  const std::string data((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
  const std::string kind = std::filesystem::path(path).extension().string();
  if (kind != ".obj" && kind != ".stl" && kind != ".STL") throw i18n::Error("srf-simulator.mesh_io.meshes_are_read_from_obj", path.c_str());
  Mesh mesh;
  try {
    mesh = kind == ".obj" ? read_obj(data) : read_stl(data);
  } catch (const std::exception& error) {
    throw std::runtime_error(path + ": " + error.what());
  }
  if (mesh.indices.empty()) throw i18n::Error("srf-simulator.mesh_io.the_mesh_has_no_triangles", path.c_str());
  for (auto& p : mesh.positions) for (auto& value : p) value = static_cast<float>(value * scale);
  auto out = std::make_shared<const Mesh>(std::move(mesh));
  known = out;
  return out;
}

void save_obj(const Mesh& mesh, const std::string& path) {
  if (const auto folder = std::filesystem::path(path).parent_path(); !folder.empty()) std::filesystem::create_directories(folder);
  std::FILE* out = std::fopen(path.c_str(), "w");
  if (out == nullptr) throw i18n::Error("srf-simulator.mesh_io.cannot_write_the_mesh", path.c_str());
  for (const auto& p : mesh.positions) std::fprintf(out, "v %.9g %.9g %.9g\n", p[0], p[1], p[2]);
  for (const auto& uv : mesh.uvs) std::fprintf(out, "vt %.9g %.9g\n", uv[0], 1.0 - double(uv[1]));
  for (const auto& n : mesh.normals) std::fprintf(out, "vn %.9g %.9g %.9g\n", n[0], n[1], n[2]);
  const bool uv = mesh.uvs.size() == mesh.positions.size();
  for (std::size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
    std::fputs("f", out);
    for (std::size_t k = 0; k < 3; ++k) {
      const unsigned v = mesh.indices[i + k] + 1;
      if (uv) std::fprintf(out, " %u/%u/%u", v, v, v);
      else std::fprintf(out, " %u//%u", v, v);
    }
    std::fputs("\n", out);
  }
  const bool failed = std::ferror(out) != 0;
  if (std::fclose(out) != 0 || failed) throw i18n::Error("srf-simulator.mesh_io.cannot_write_the_mesh", path.c_str());
}

}  // namespace srf_simulator
