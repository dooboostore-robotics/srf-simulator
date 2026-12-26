#include "srf_simulator/usd/usd_export.hpp"

#include <QBuffer>
#include <QImage>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <memory>
#include <set>

#include "next/load-usd.hh"
#include "next/writer/usdc-writer.hh"
#include "next/writer/usdz-writer.hh"
#include "srf_engine/util/i18n.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/robots/arm_robot.hpp"
#include "srf_simulator/usd/usd_import.hpp"
#include "srf_simulator/world.hpp"

namespace srf_simulator {

namespace fs = std::filesystem;
namespace i18n = srf_engine::i18n;
namespace usd = lightusd::next;
using render::Pose;
using render::Vec3;

namespace {
constexpr double kDegrees = 57.29577951308232;

std::string number(double value) {
  if (!std::isfinite(value)) throw i18n::Error("srf-simulator.usd.broken_mesh", "nan");
  char text[32];
  std::snprintf(text, sizeof text, "%.7g", value == 0.0 ? 0.0 : value);
  return text;
}
template <class... Values>
std::string tuple(Values... values) {
  std::string out = "(";
  ((out += number(static_cast<double>(values)) + ", "), ...);
  return out.substr(0, out.size() - 2) + ")";
}
double linear(double shown) {  // 우리 색은 화면의 값, USD 의 색은 빛의 세기
  shown = std::clamp(shown, 0.0, 1.0);
  return shown <= 0.04045 ? shown / 12.92 : std::pow((shown + 0.055) / 1.055, 2.4);
}
std::string color(const render::Color& c, double by = 1.0) { return tuple(linear(c[0]) * by, linear(c[1]) * by, linear(c[2]) * by); }

Pose pose_of(const srf_engine::msgs::Transform& t) {
  const auto& q = t.rotation;
  const double n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
  Pose out = n < 1e-12 ? Pose{} : Pose::axis_angle({q.x / n, q.y / n, q.z / n}, 2.0 * std::atan2(n, q.w));
  out.t = {t.translation.x, t.translation.y, t.translation.z};
  return out;
}
std::array<double, 4> turn_of(const Pose& pose) {  // w x y z
  const auto& r = pose.r;
  std::array<double, 4> q{1 + r[0][0] + r[1][1] + r[2][2], 1 + r[0][0] - r[1][1] - r[2][2], 1 - r[0][0] + r[1][1] - r[2][2], 1 - r[0][0] - r[1][1] + r[2][2]};
  const auto most = static_cast<std::size_t>(std::max_element(q.begin(), q.end()) - q.begin());
  const double a = r[2][1] - r[1][2], b = r[0][2] - r[2][0], c = r[1][0] - r[0][1], d = r[1][0] + r[0][1], e = r[0][2] + r[2][0], f = r[2][1] + r[1][2];
  if (most == 0) q = {q[0], a, b, c};
  else if (most == 1) q = {a, q[1], d, e};
  else if (most == 2) q = {b, d, q[2], f};
  else q = {c, e, f, q[3]};
  const double length = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  for (auto& one : q) one /= length;
  return q;
}
std::string turn_text(const Pose& pose) {
  const auto q = turn_of(pose);
  return tuple(q[0], q[1], q[2], q[3]);
}
std::string placed(const Pose& pose) {
  return "double3 xformOp:translate = " + tuple(pose.t.x, pose.t.y, pose.t.z) + "\nquatf xformOp:orient = " + turn_text(pose) +
         "\nuniform token[] xformOpOrder = [\"xformOp:translate\", \"xformOp:orient\"]\n";
}

std::vector<std::uint8_t> bytes_of(const std::string& file) {
  std::ifstream in(file, std::ios::binary);
  if (!in) throw i18n::Error("srf-simulator.usd.no_picture", file.c_str());
  return {std::istreambuf_iterator<char>(in), {}};
}

class Writer {
 public:
  explicit Writer(const std::string& name) : root_(identifier(name)) {}

  void read(const WorldConfig& config) {
    const World world(config, robots::make_robot);
    const bool whole = !config.path.empty();
    for (const auto& object : world.objects()) add(*object, config);
    if (body_.empty()) throw i18n::Error("srf-simulator.usd.nothing_to_draw");
    if (whole) body_ += "def Plane \"ground\" (prepend apiSchemas = [\"PhysicsCollisionAPI\"]) {\nuniform token purpose = \"guide\"\nuniform token axis = \"Z\"\ndouble width = 200\ndouble length = 200\n}\n";
    if (whole) body_ += "def PhysicsScene \"physics\" {\nvector3f physics:gravityDirection = (0, 0, -1)\nfloat physics:gravityMagnitude = " + number(config.gravity) + "\n}\n";
    if (robots_ > 0) notes.push_back(i18n::text("srf-simulator.usd.robots_are_shapes", robots_));
    std::string left;
    for (const auto& one : left_out_) left += (left.empty() ? "" : " · ") + one;
    if (!left.empty()) notes.push_back(i18n::text("srf-simulator.usd.left_out", left));
  }
  [[nodiscard]] std::string text() const {
    return "#usda 1.0\n(\ndefaultPrim = \"" + root_ + "\"\nmetersPerUnit = 1\nkilogramsPerUnit = 1\nupAxis = \"Z\"\n)\ndef Xform \"" + root_ + "\"\n{\n" + body_ +
           "def Scope \"looks\"\n{\n" + materials_ + "}\nclass Scope \"shapes\"\n{\n" + shapes_ + "}\n}\n";
  }

  std::map<std::string, std::vector<std::uint8_t>> pictures;  // 묶음 안의 이름 → 내용
  std::vector<std::string> notes;

 private:
  std::string identifier(const std::string& name) {
    std::string out;
    for (const char c : name) out += std::isalnum(static_cast<unsigned char>(c)) != 0 ? c : '_';
    if (out.find_first_not_of('_') == std::string::npos) out = "object";
    if (std::isdigit(static_cast<unsigned char>(out[0])) != 0) out = "_" + out;
    std::string free = out;
    for (int i = 2; !names_.insert(free).second; ++i) free = out + "_" + std::to_string(i);
    return free;
  }
  [[nodiscard]] std::string at(const std::string& name) const { return "</" + root_ + "/" + name + ">"; }

  void add(const WorldObject& object, const WorldConfig& config) {
    std::vector<render::Instance> instances;
    std::vector<std::string> textures;
    const auto* solid = dynamic_cast<const Solid*>(&object);
    if (solid == nullptr) {  // URDF 의 몸: 지금 모습의 메시로
      const auto own = std::find_if(config.objects.begin(), config.objects.end(), [&](const ObjectConfig& one) { return one.name == object.name; });
      if (own == config.objects.end() || own->urdf.empty()) return;
      const auto* moving = dynamic_cast<const SimulatorRobot*>(&object);
      render::RobotMesh mesh(own->urdf, own->packages);
      mesh.hide_link("end_effector_link");
      mesh.add_instances(object.pose, moving != nullptr ? moving->state().joints : std::map<std::string, double>{}, instances);
      for (auto& one : instances) one.pose.t.z += own->pose.z;
      textures.resize(instances.size());
      ++robots_;
    } else {
      std::vector<RobotVisual> visuals;
      solid->visuals(visuals);
      for (const auto& visual : visuals) {
        if (visual.decal) continue;  // 그려 넣은 그림자
        render::add_visual_instances({visual}, -1, instances);
        textures.resize(instances.size(), visual.texture);
      }
    }
    Pose frame;
    std::string kinds, inside;
    ObjectConfig made;
    if (solid != nullptr) {
      frame = pose_of(solid->frame()), made = solid->config();
      const auto left = [&](bool any, const char* key) { if (any) left_out_.insert(i18n::text(key)); };
      left(made.path || made.belt || (made.joint && (made.joint->walk || made.joint->idle)), "srf-simulator.usd.left_motion");
      left(made.soft.has_value(), "srf-simulator.usd.left_soft"), left(!made.lights.empty(), "srf-simulator.usd.left_lamps"), left(!made.one_of.empty(), "srf-simulator.usd.left_shapes");
      if (!object.is_static) {
        kinds = "\"PhysicsRigidBodyAPI\", \"PhysicsMassAPI\", ";
        inside += "float physics:mass = " + number(object.mass) + "\n";
        if (made.path) inside += "bool physics:kinematicEnabled = 1\n";
      }
      if (made.physics.friction || made.physics.restitution) {
        kinds += "\"MaterialBindingAPI\", ";
        inside += "rel material:binding:physics = " + at("looks/" + touch(made.physics.friction, made.physics.restitution)) + "\n";
      }
    } else {
      frame.t = {object.pose.x, object.pose.y, object.z};
    }
    const std::string name = identifier(object.name.empty() ? object.kind() : object.name);
    if (solid != nullptr) prims_[solid] = name;
    body_ += "def Xform \"" + name + "\"" + (kinds.empty() ? "" : " (prepend apiSchemas = [" + kinds.substr(0, kinds.size() - 2) + "])") + "\n{\n" + placed(frame) + inside;
    const Pose back = frame.inverse();
    for (std::size_t i = 0; i < instances.size(); ++i) {
      if (!instances[i].mesh || instances[i].mesh->positions.empty()) continue;
      body_ += "def Mesh \"mesh_" + std::to_string(i + 1) + "\" (prepend apiSchemas = [\"MaterialBindingAPI\"]\nprepend references = " + at("shapes/" + shape(instances[i])) + ")\n{\n" +
               placed(back * instances[i].pose) + "rel material:binding = " + at("looks/" + look(instances[i].material, textures[i])) + "\n}\n";
    }
    int count = 0;
    for (const auto& [part_name, part] : made.parts) if (part.collides && part.shape != SolidShape::Mesh) body_ += collider(part, ++count);
    body_ += "}\n";
    if (solid != nullptr && made.joint && !object.is_static && solid->parent() != nullptr) body_ += joint(*solid, name, *made.joint, made.pose);
  }

  static std::string collider(const SolidPart& part, int count) {
    const Pose pose = Pose::translation(part.x, part.y, part.z0 + part.height / 2) * Pose::yaw(part.yaw) * Pose::axis_angle({0, 1, 0}, part.pitch);
    std::string kind = "Cube", inside = "double size = 1\n", order = placed(pose);
    if (part.shape == SolidShape::Box) {
      order = "double3 xformOp:translate = " + tuple(pose.t.x, pose.t.y, pose.t.z) + "\nquatf xformOp:orient = " + turn_text(pose) + "\nfloat3 xformOp:scale = " + tuple(2 * part.a, 2 * part.b, part.height) +
              "\nuniform token[] xformOpOrder = [\"xformOp:translate\", \"xformOp:orient\", \"xformOp:scale\"]\n";
    } else if (part.shape == SolidShape::Sphere) {
      kind = "Sphere", inside = "double radius = " + number(part.a) + "\n";
    } else {
      const bool round = part.shape == SolidShape::Capsule;  // USD 의 캡슐 길이는 양 끝의 반구를 빼고 잰다
      kind = round ? "Capsule" : "Cylinder", inside = "uniform token axis = \"Z\"\ndouble radius = " + number(part.a) + "\ndouble height = " + number(round ? std::max(0.0, part.height - 2 * part.a) : part.height) + "\n";
    }
    return "def " + kind + " \"solid_" + std::to_string(count) + "\" (prepend apiSchemas = [\"PhysicsCollisionAPI\"])\n{\nuniform token purpose = \"guide\"\n" + inside + order + "}\n";
  }

  std::string joint(const Solid& solid, const std::string& name, const JointConfig& joint, const ObjectPose& pose) {
    const bool turns = joint.type == JointType::Revolute || joint.type == JointType::Continuous, slides = joint.type == JointType::Prismatic;
    // USD 의 축은 x · y · z 뿐이다: x 가 우리 축이 되게 관절의 틀을 돌린다
    const double length = std::max(1e-9, std::hypot(joint.axis[0], joint.axis[1], joint.axis[2]));
    const Vec3 to{joint.axis[0] / length, joint.axis[1] / length, joint.axis[2] / length};
    const double side = std::hypot(to.y, to.z);
    const Pose axis = side > 1e-9 ? Pose::axis_angle({0.0, -to.z / side, to.y / side}, std::atan2(side, to.x)) : to.x > 0 ? Pose{} : Pose::yaw(std::acos(-1.0));
    const Pose from = Pose::translation(pose.x, pose.y, pose.z) * Pose::rpy({0, 0, 0}, {pose.roll, pose.pitch, pose.yaw}) * axis;
    const double unit = turns ? kDegrees : 1.0;
    const std::string drive = turns ? "angular" : "linear";
    const bool driven = (turns || slides) && (joint.damping > 0.0 || joint.stiffness > 0.0);
    std::string out = std::string("def ") + (turns ? "PhysicsRevoluteJoint" : slides ? "PhysicsPrismaticJoint" : "PhysicsFixedJoint") + " \"" + identifier(name + "_joint") + "\"" +
                      (driven ? " (prepend apiSchemas = [\"PhysicsDriveAPI:" + drive + "\"])" : "") + "\n{\nrel physics:body0 = " + at(prims_.at(solid.parent())) + "\nrel physics:body1 = " + at(name) +
                      "\npoint3f physics:localPos0 = " + tuple(from.t.x, from.t.y, from.t.z) + "\nquatf physics:localRot0 = " + turn_text(from) + "\npoint3f physics:localPos1 = (0, 0, 0)\nquatf physics:localRot1 = " + turn_text(axis) + "\n";
    if (turns || slides) out += "uniform token physics:axis = \"X\"\n";
    if (joint.type != JointType::Continuous && joint.lower && joint.upper) out += "float physics:lowerLimit = " + number(*joint.lower * unit) + "\nfloat physics:upperLimit = " + number(*joint.upper * unit) + "\n";
    if (driven) out += "float drive:" + drive + ":physics:damping = " + number(joint.damping / unit) + "\nfloat drive:" + drive + ":physics:stiffness = " + number(joint.stiffness / unit) +
                       "\nfloat drive:" + drive + ":physics:targetPosition = " + number(joint.position * unit) + "\n";
    return out + "}\n";
  }

  std::string touch(const std::optional<double>& friction, const std::optional<double>& restitution) {
    std::string inside = "(prepend apiSchemas = [\"PhysicsMaterialAPI\"])\n{\n";
    if (friction) inside += "float physics:staticFriction = " + number(*friction) + "\nfloat physics:dynamicFriction = " + number(*friction) + "\n";
    if (restitution) inside += "float physics:restitution = " + number(*restitution) + "\n";
    return material(inside + "}\n", "touch");
  }

  std::string material(const std::string& inside, const char* name) {  // %s = 재질의 경로
    auto& known = looks_[inside];
    if (!known.empty()) return known;
    known = std::string(name) + "_" + std::to_string(looks_.size());
    std::string text = inside;
    const std::string path = "/" + root_ + "/looks/" + known;
    for (std::size_t i = 0; (i = text.find("%s", i)) != std::string::npos; i += path.size()) text.replace(i, 2, path);
    materials_ += "def Material \"" + known + "\" " + text;
    return known;
  }

  std::string look(const render::Material& m, const std::string& texture) {
    std::string surface, shaders;
    const auto sampler = [&](const char* name, const std::string& file, const char* space, const std::string& extra, const char* outputs) {
      shaders += std::string("def Shader \"") + name + "\"\n{\nuniform token info:id = \"UsdUVTexture\"\nasset inputs:file = @" + file + "@\nfloat2 inputs:st.connect = <%s/st.outputs:result>\n" +
                 "token inputs:wrapS = \"repeat\"\ntoken inputs:wrapT = \"repeat\"\ntoken inputs:sourceColorSpace = \"" + space + "\"\n" + extra + outputs + "}\n";
    };
    const auto beside = [&](const char* suffix) {
      const fs::path path(texture);
      return (path.parent_path() / (path.stem().string() + suffix + path.extension().string())).string();
    };
    if (m.texture) {
      const bool clear = m.see_through;
      const std::string paint = picture(texture, m.color, m.opacity);
      sampler("color", paint, "sRGB", "", clear ? "float3 outputs:rgb\nfloat outputs:a\n" : "float3 outputs:rgb\n");
      surface += "color3f inputs:diffuseColor.connect = <%s/color.outputs:rgb>\n";
      if (clear) surface += "float inputs:opacity.connect = <%s/color.outputs:a>\n";
      if (m.emissive > 0.0F) {
        sampler("glow", paint, "sRGB", m.emissive < 1.0F ? "float4 inputs:scale = " + tuple(m.emissive, m.emissive, m.emissive, 1.0) + "\n" : "", "float3 outputs:rgb\n");
        surface += "color3f inputs:emissiveColor.connect = <%s/glow.outputs:rgb>\n";
      }
    } else {
      surface += "color3f inputs:diffuseColor = " + color(m.color) + "\n";
      if (m.opacity < 1.0F) surface += "float inputs:opacity = " + number(m.opacity) + "\n";
      if (m.emissive > 0.0F) surface += "color3f inputs:emissiveColor = " + color(m.color, m.emissive) + "\n";
    }
    if (m.normal_map) {
      sampler("bumps", picture(beside("_normal")), "raw", "float4 inputs:scale = (2, 2, 2, 1)\nfloat4 inputs:bias = (-1, -1, -1, 0)\n", "float3 outputs:rgb\n");
      surface += "normal3f inputs:normal.connect = <%s/bumps.outputs:rgb>\n";
    }
    if (m.rough_map) {
      sampler("rough", picture(beside("_rough")), "raw", "", "float outputs:r\n");
      surface += "float inputs:roughness.connect = <%s/rough.outputs:r>\n";
    } else {
      surface += "float inputs:roughness = " + number(m.roughness.value_or(0.5F)) + "\n";
    }
    surface += "float inputs:metallic = " + number(m.metallic) + "\n";
    if (!shaders.empty()) shaders += "def Shader \"st\"\n{\nuniform token info:id = \"UsdPrimvarReader_float2\"\nstring inputs:varname = \"st\"\nfloat2 outputs:result\n}\n";
    return material("{\ntoken outputs:surface.connect = <%s/surface.outputs:surface>\ndef Shader \"surface\"\n{\nuniform token info:id = \"UsdPreviewSurface\"\n" + surface + "token outputs:surface\n}\n" + shaders + "}\n", "look");
  }

  // 곱하는 색 · 투명도는 그림에 입혀 쓴다: UsdUVTexture 의 scale 을 안 읽는 프로그램이 있다 (macOS 의 SceneKit)
  std::string picture(const std::string& file, const render::Color& tint = {1, 1, 1}, float opacity = 1.0F) {
    std::string& known = painted_[{file, tint, opacity}];
    if (!known.empty()) return known;
    std::vector<std::uint8_t> bytes = bytes_of(file);
    const fs::path path(file);
    std::string stem, kind = path.extension().string();
    if (tint != render::Color{1, 1, 1} || opacity < 1.0F) {
      QImage image = QImage::fromData(bytes.data(), static_cast<int>(bytes.size())).convertToFormat(QImage::Format_RGBA8888);
      if (image.isNull()) throw i18n::Error("srf-simulator.usd.no_picture", file.c_str());
      const std::array<float, 4> by{tint[0], tint[1], tint[2], opacity};
      bool clear = false;
      for (int y = 0; y < image.height(); ++y) {
        uchar* line = image.scanLine(y);
        for (int x = 0; x < image.width() * 4; ++x) line[x] = static_cast<uchar>(std::clamp(static_cast<float>(line[x]) * by[static_cast<std::size_t>(x % 4)] + 0.5F, 0.0F, 255.0F)), clear = clear || (x % 4 == 3 && line[x] < 255);
      }
      QByteArray made;
      QBuffer buffer(&made);
      kind = clear ? ".png" : ".jpg";
      if (!clear) image = image.convertToFormat(QImage::Format_RGB888);
      if (!image.save(&buffer, clear ? "PNG" : "JPG", clear ? -1 : 92)) throw i18n::Error("srf-simulator.world.cannot_write_the_image", file.c_str());
      bytes.assign(made.begin(), made.end());
    }
    for (const char c : path.stem().string()) stem += std::isalnum(static_cast<unsigned char>(c)) != 0 || c == '_' || c == '-' ? c : '_';
    known = "textures/" + stem + kind;
    for (int i = 2; pictures.contains(known); ++i) known = "textures/" + stem + "_" + std::to_string(i) + kind;
    pictures[known] = std::move(bytes);
    return known;
  }

  std::string shape(const render::Instance& instance) {
    const auto& scale = instance.material.uv_scale;
    const auto& move = instance.material.uv_offset;
    auto& known = meshes_[{instance.mesh, scale, move}];
    if (!known.empty()) return known;
    known = "shape_" + std::to_string(meshes_.size());
    const render::Mesh& mesh = *instance.mesh;
    std::string points, indices, normals, uvs, counts;
    std::map<std::array<float, 3>, std::size_t> corners;
    for (std::size_t i = 0; i < mesh.positions.size(); ++i) {
      counts += "3, ";
      for (std::size_t k = 0; k < 3; ++k) {
        const auto& p = mesh.positions[i][k];
        const auto [found, fresh] = corners.try_emplace({p.x, p.y, p.z}, corners.size());
        if (fresh) points += tuple(p.x, p.y, p.z) + ", ";
        indices += std::to_string(found->second) + ", ";
        const auto& n = mesh.normals[i][k];
        normals += tuple(n.x, n.y, n.z) + ", ";
        const auto& uv = mesh.uvs[i][k];
        uvs += tuple(uv.u * scale[0] + move[0], 1.0F - (uv.v * scale[1] + move[1])) + ", ";  // USD 의 그림 좌표는 아래가 0
      }
    }
    const auto list = [](std::string& text) { return "[" + text.substr(0, text.size() - 2) + "]"; };
    shapes_ += "def Mesh \"" + known + "\"\n{\nuniform token subdivisionScheme = \"none\"\nuniform bool doubleSided = 1\nint[] faceVertexCounts = " + list(counts) + "\nint[] faceVertexIndices = " + list(indices) +
               "\npoint3f[] points = " + list(points) + "\nnormal3f[] normals = " + list(normals) + " (interpolation = \"faceVarying\")\ntexCoord2f[] primvars:st = " + list(uvs) + " (interpolation = \"faceVarying\")\n}\n";
    return known;
  }

  std::set<std::string> names_{"looks", "shapes", "ground", "physics"};
  std::string root_, body_, materials_, shapes_;
  std::map<const Solid*, std::string> prims_;
  std::map<std::string, std::string> looks_;  // 글 → 이름
  std::map<std::tuple<std::string, render::Color, float>, std::string> painted_;
  std::map<std::tuple<std::shared_ptr<const render::Mesh>, std::array<float, 2>, std::array<float, 2>>, std::string> meshes_;
  int robots_ = 0;
  std::set<std::string> left_out_;
};

}  // namespace

UsdExport export_usd(const WorldConfig& world, const std::string& file) {
  fs::path to = fs::absolute(file);
  if (!is_usd(file)) to += ".usdz";
  const std::string kind = to.extension().string();
  Writer writer(to.stem().string());
  writer.read(world);
  const std::string text = writer.text();
  if (kind != ".usdz" && !writer.pictures.empty() && to.parent_path().filename() != to.stem()) {
    const fs::path wanted = to.parent_path() / to.stem();
    fs::path folder = wanted;
    for (int i = 2; fs::exists(folder); ++i) folder = wanted.string() + "_" + std::to_string(i);
    to = folder / to.filename();
  }
  const auto failed = [&](const std::string& why) { return i18n::Error("srf-simulator.usd.cannot_write", to.c_str(), why.c_str()); };
  const auto save = [&](const fs::path& path, const std::vector<std::uint8_t>& bytes) {
    fs::create_directories(path.parent_path());
    const std::string part = path.string() + ".part";
    std::ofstream stream(part, std::ios::binary);
    stream.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    stream.close();
    if (!stream) throw failed(path.filename().string());
    fs::rename(part, path);
  };
  std::vector<std::uint8_t> out(text.begin(), text.end());
  if (kind != ".usda") {
    usd::Stage stage;
    std::string warn, error;
    if (!usd::LoadUSDFromMemory(out.data(), out.size(), &stage, &warn, &error)) throw failed(error);
    std::vector<std::uint8_t> crate;
    if (const auto done = usd::WriteUSDCToMemory(crate, stage); !done.success) throw failed(done.error);
    out = std::move(crate);
  }
  if (kind == ".usdz") {
    std::vector<std::uint8_t> zip;
    if (const auto done = usd::WriteUSDZFromUSDCAndAssetsToMemory(zip, out.data(), out.size(), writer.pictures); !done.success) throw failed(done.error);
    out = std::move(zip);
  } else {
    for (const auto& [name, bytes] : writer.pictures) save(to.parent_path() / name, bytes);
  }
  save(to, out);
  return {to.string(), std::move(writer.notes)};
}

}  // namespace srf_simulator
