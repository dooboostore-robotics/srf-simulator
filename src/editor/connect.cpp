#include "connect.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include "../mesh/collision_fit.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/util/i18n/error.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace srf_simulator::editor {

using srf_engine::Json;
using srf_engine::i18n::Error;
using srf_engine::msgs::Transform;
using srf_engine::math::compose;
using srf_engine::math::inverse;

namespace {
Keys plus(Keys at, std::initializer_list<std::string> more) {
  at.insert(at.end(), more);
  return at;
}
bool is_part(const Keys& at) { return at.size() > 1 && at[at.size() - 2] == "parts"; }
double tidy(double value) { return std::round(value * 1e5) / 1e5 + 0.0; }
bool dynamic(const Json& object) { return object["body_type"].as_string() == "dynamic"; }  // 안 적은 묶음은 고정이다

std::string free_name(const Json& in, const std::string& base) {
  if (!in.contains(base)) return base;
  int n = 2;
  while (in.contains(base + "_" + std::to_string(n))) ++n;
  return base + "_" + std::to_string(n);
}

// 이 자리에 적힌 것을 다른 데로 옮길 값: 파일이 적은 그대로, 물려받은 것이 섞였으면 합친 것
Json value_at(const Documents& documents, const std::string& path, const Keys& at) {
  const Json root = documents.written(path);  // 모양 (one_of) 안의 것은 원본과 합쳐서
  const Json* node = &root;
  bool inherits = (*node)["extends"].is_string();
  for (std::size_t i = 0; i + 1 < at.size(); ++i) inherits = inherits || (node = &(*node)[at[i]], (*node)["extends"].is_string());
  return inherits ? documents.shown(path, at) : Documents::seen(root, at);
}

ObjectPose pose_at(const Json& pose, double scale) {
  return {pose["x"].as_double() * scale, pose["y"].as_double() * scale, pose["z"].as_double() * scale, pose["roll"].as_double(), pose["pitch"].as_double(), pose["yaw"].as_double()};
}
Json write_pose(const Transform& at, double scale) {
  const ObjectPose pose = pose_of(at);
  Json out = Json::object();
  const std::pair<const char*, double> values[] = {{"x", pose.x / scale}, {"y", pose.y / scale}, {"z", pose.z / scale}, {"roll", pose.roll}, {"pitch", pose.pitch}, {"yaw", pose.yaw}};
  for (const auto& [key, value] : values) if (tidy(value) != 0.0) out[key] = tidy(value);
  return out;
}
JointConfig joint_of(const Json& joint, double scale) {
  JointConfig out;
  out.type = joint_type(joint["type"].as_string());
  if (joint["axis"].as_array().size() == 3) for (std::size_t i = 0; i < 3; ++i) out.axis[i] = joint["axis"].as_array()[i].as_double();
  out.position = joint["position"].as_double() * (out.type == JointType::Prismatic ? scale : 1.0);
  return out;
}

// 물건의 자리: 문서의 물건 기준 (m). scale = 안의 값이 몇 배로 보이는가, outer = 자기 pose 는 몇 배로 보이는가
struct Place {
  Transform rest, now;  // 관절을 뺀 자리, 관절이 간 자리
  double outer = 1.0, scale = 1.0;
};
Place place_of(const Json& root, const Keys& object) {
  const auto scale_of = [](const Json& node) { return node["scale"].is_number() ? node["scale"].as_double() : 1.0; };
  Place out{transform_of({}), transform_of({}), 1.0, scale_of(root)};
  Json node = root;
  for (std::size_t i = 0; i + 1 < object.size(); i += 2) {
    node = Documents::seen(node, {object[i], object[i + 1]});
    if (object[i] == "one_of") continue;  // 같은 물건의 다른 모양: 자리는 그대로다
    out.outer = out.scale;
    out.rest = compose(out.now, transform_of(pose_at(node["pose"], out.outer)));
    out.now = compose(out.rest, motion(joint_of(node["joint"], out.outer)));
    out.scale *= scale_of(node);
  }
  return out;
}

double height_of(const Json& part) {  // 부품의 z 는 아랫면, 도는 것은 가운데 둘레로다
  const std::string shape = part["shape"].as_string();
  const double scale = part["scale"].is_number() ? part["scale"].as_double() : 1.0;
  if (shape == "box") return part["size"].as_array().size() == 3 ? part["size"].as_array()[2].as_double() * scale : 0.0;
  return shape == "mesh" ? 0.0 : (shape == "sphere" ? 2.0 * part["radius"].as_double() : part["height"].as_double()) * scale;
}

const ObjectConfig& config_at(const ObjectConfig& top, const Keys& object) {
  const ObjectConfig *out = &top, *whole = &top;  // whole = 모양을 든 물건
  for (std::size_t i = 0; i + 1 < object.size(); i += 2) {
    const auto& list = object[i] == "one_of" ? out->one_of : out->own_objects ? out->objects : whole->objects;
    out = &*std::find_if(list.begin(), list.end(), [&](const auto& one) { return one.name == object[i + 1]; });
    if (object[i] != "one_of") whole = out;
  }
  return *out;
}

// 물건 기준 (m) 의 삼각형 꼭짓점
void corners_of(const SolidPart& part, std::vector<std::array<double, 3>>& out) {
  Transform at;
  at.translation = {part.x, part.y, part.z0};
  at.rotation = srf_engine::math::from_rpy(0.0, part.pitch, part.yaw);
  for (const auto i : part.mesh->indices) {
    const auto& p = part.mesh->positions[i];
    const auto q = srf_engine::math::apply(at, srf_engine::msgs::Point{p[0], p[1], p[2]});
    out.push_back({q.x, q.y, q.z});
  }
}

Json part_of(const collision::Fit& fit, double scale) {
  Json out = Json::object(), pose = Json::object();
  double tall = fit.size[2] / scale;
  if (fit.kind == collision::Fit::Kind::Box) {
    Json size = Json::array();
    for (const double one : fit.size) size.push(std::max(1e-4, tidy(one / scale)));
    out["shape"] = "box", out["size"] = size;
  } else {
    const auto axis = static_cast<std::size_t>(fit.axis);
    const bool ball = fit.kind == collision::Fit::Kind::Sphere;
    out["shape"] = ball ? "sphere" : "cylinder";
    out["radius"] = std::max(1e-4, tidy(fit.size[ball ? 0 : (axis + 1) % 3] / 2.0 / scale));
    if (!ball) {
      tall = fit.size[axis] / scale, out["height"] = std::max(1e-4, tidy(tall));
      if (axis != 2) pose["pitch"] = std::round(M_PI / 2 * 1e6) / 1e6;
      if (axis == 1) pose["yaw"] = std::round(M_PI / 2 * 1e6) / 1e6;
    }
  }
  pose["x"] = tidy(fit.center[0] / scale), pose["y"] = tidy(fit.center[1] / scale), pose["z"] = tidy(fit.center[2] / scale - tall / 2.0);
  out["visible"] = false, out["pose"] = pose;
  return out;
}

std::vector<Keys> cover(Documents& documents, const std::string& path, const Keys& at, const std::string& tag) {
  const Keys object = at.size() > 1 && at[at.size() - 2] != "objects" && at[at.size() - 2] != "one_of" ? Keys(at.begin(), at.end() - 2) : at;  // 모양 (one_of) 의 부품이면 그 모양에
  const ObjectConfig top = ObjectConfig::load(path, documents.paths(), documents.texts());
  const ObjectConfig& config = config_at(top, object);
  const double scale = place_of(documents.effective(path), object).scale;
  std::vector<std::array<double, 3>> corners;
  for (const auto& [name, part] : config.parts)
    if (part.shape == SolidShape::Mesh && part.mesh && (!is_part(at) || name == at.back())) corners_of(part, corners);
  if (corners.empty()) throw Error("srf-simulator.editor.nothing_to_cover");
  std::vector<Keys> out;
  for (const auto& fit : collision::fit_collision(corners).shapes) {
    out.push_back(plus(object, {"parts", free_name(documents.shown(path, object)["parts"], "solid")}));
    documents.set(path, out.back(), part_of(fit, scale), tag);
  }
  return out;
}

bool solid(const Json& part) { return part["shape"].is_string() && part["shape"].as_string() != "mesh" && part["collides"].as_bool(true) && part["sensed"].as_bool(true); }

void make_dynamic(Documents& documents, const std::string& path, const Keys& at, const std::string& tag) {
  const Json object = documents.shown(path, at);
  if (!dynamic(object)) documents.set(path, plus(at, {"body_type"}), Json("dynamic"), tag);
  if (!object["mass"].is_number()) {  // 부피에서 어림한다: 속이 덜 찬 나무쯤 (300 kg/m³)
    double volume = 0.0;
    const auto add = [&](const Json& part) {
      const auto& size = part["size"].as_array();
      const double r = part["radius"].as_double();
      volume += size.size() == 3 ? size[0].as_double() * size[1].as_double() * size[2].as_double() : M_PI * r * r * (part["shape"].as_string() == "sphere" ? 4.0 / 3.0 * r : part["height"].as_double());
    };
    if (solid(object)) add(object);
    for (const auto& [_, part] : object["parts"].as_object()) if (solid(part)) add(part);
    documents.set(path, plus(at, {"mass"}), Json(volume > 0.0 ? std::max(0.01, std::round(volume * 300.0 * 100.0) / 100.0) : 1.0), tag);
  }
  const auto& parts = object["parts"].as_object();
  if (!solid(object) && std::none_of(parts.begin(), parts.end(), [](const auto& part) { return solid(part.second); }) &&
      std::any_of(parts.begin(), parts.end(), [](const auto& part) { return part.second["shape"].as_string() == "mesh"; }))
    (void)cover(documents, path, at, tag);  // 움직이는 것은 부딪히는 모양이 있어야 한다
}
void make_static(Documents& documents, const std::string& path, const Keys& at, const std::string& tag) {
  const Json object = documents.shown(path, at);
  if (dynamic(object)) documents.set(path, plus(at, {"body_type"}), Json("static"), tag);
  for (const char* key : {"mass", "grip_friction", "grip_stiffness"}) if (!object[key].is_null()) documents.remove(path, plus(at, {key}), tag);
}

// 움직이는 물건인가. 모양 (one_of) 의 자리면 그것을 든 물건을 본다
bool moving(const Documents& documents, const std::string& path, Keys at) {
  if (at.size() > 1 && at[at.size() - 2] == "one_of") at.resize(at.size() - 2);
  return dynamic(documents.shown(path, at));
}

// 붙이는 규칙 (config.cpp 의 check_joint) 을 안쪽까지 맞춘다
void settle(Documents& documents, const std::string& path, const Keys& at, const std::string& tag) {
  const Json object = documents.shown(path, at);
  const bool moves = moving(documents, path, at);
  for (const auto& [name, child] : object["objects"].as_object()) {
    if (child.is_null()) continue;
    const Keys here = plus(at, {"objects", name});
    const std::string type = child["joint"]["type"].as_string();
    if (type == "fixed" && !moves) make_static(documents, path, here, tag);
    else if (!type.empty() || moves) make_dynamic(documents, path, here, tag);
    settle(documents, path, here, tag);
  }
}

void write_joint(Documents& documents, const std::string& path, const Keys& at, std::optional<JointType> type, const std::string& tag) {
  if (at.empty()) throw Error("srf-simulator.editor.nothing_to_join");
  const Json old = documents.shown(path, plus(at, {"joint"}));
  if (!type) {
    if (!old.is_null()) documents.remove(path, plus(at, {"joint"}), tag);
  } else {
    static const std::pair<JointType, const char*> kNames[] = {{JointType::Fixed, "fixed"}, {JointType::Revolute, "revolute"}, {JointType::Continuous, "continuous"}, {JointType::Prismatic, "prismatic"}};
    const bool slides = *type == JointType::Prismatic, slid = old["type"].as_string() == "prismatic", moved = !old["axis"].is_null();
    Json next = Json::object();
    next["type"] = std::find_if(std::begin(kNames), std::end(kNames), [&](const auto& one) { return one.first == *type; })->second;
    if (*type != JointType::Fixed) {
      Json axis = Json::array();
      for (const double one : slides ? std::array{1.0, 0.0, 0.0} : std::array{0.0, 0.0, 1.0}) axis.push(one);
      next["axis"] = moved ? old["axis"] : axis;
      if (*type != JointType::Continuous) {
        Json limit = Json::object();
        limit["lower"] = 0.0, limit["upper"] = slides ? 0.3 : std::round(M_PI / 2 * 1e4) / 1e4;
        next["limit"] = old["limit"].is_object() && slides == slid ? old["limit"] : limit;
      }
      if (slides == slid) for (const char* key : {"damping", "friction", "stiffness", "position"}) if (!old[key].is_null()) next[key] = old[key];
      if (next.contains("limit") && next.contains("position") && next["position"].is_number()) next["position"] = std::clamp(next["position"].as_double(), next["limit"]["lower"].as_double(), next["limit"]["upper"].as_double());
    }
    documents.set(path, plus(at, {"joint"}), next, tag);
    const Json now = documents.shown(path, plus(at, {"joint"}));
    for (const auto& [key, value] : now.as_object())  // 물려받은 칸은 null 로
      if (!value.is_null() && !next.contains(key)) documents.remove(path, plus(at, {"joint", key}), tag);
  }
  settle(documents, path, Keys(at.begin(), at.end() - 2), tag);
}

Keys carry(Documents& documents, const std::string& path, const Keys& from, const Keys& into, const std::string& tag) {
  const bool part = is_part(from);
  const Keys above(from.begin(), from.end() - 2);
  if (into == above) return from;
  if (into.size() >= from.size() && std::equal(from.begin(), from.end(), into.begin())) throw Error("srf-simulator.editor.not_into_itself");
  const Json object = documents.shown(path, above);
  if (part) for (const auto& [_, shape] : object["one_of"].as_object())
    if (shape["parts"].contains(from.back())) throw Error("srf-simulator.editor.part_has_other_shapes", from.back().c_str());
  const Json& root = documents.effective(path);
  const Json seen = documents.shown(path, from);
  const Place to = place_of(root, into), was = place_of(root, part ? above : from);
  Json value = value_at(documents, path, from);
  const double ratio = (part ? was.scale : was.outer) / to.scale;
  if (part) {
    const double half = height_of(seen) / 2.0;
    ObjectPose at = pose_at(seen["pose"], 1.0);
    at.z += half;
    at = pose_of(compose(inverse(to.now), compose(was.now, transform_of({at.x * was.scale, at.y * was.scale, at.z * was.scale, 0.0, at.pitch, at.yaw}))));
    if (std::fabs(at.roll) > 1e-3) throw Error("srf-simulator.editor.part_has_no_roll", from.back().c_str());
    at.z -= half * was.scale;
    value["pose"] = write_pose(transform_of(at), to.scale);
  } else {
    const auto moved = motion(joint_of(seen["joint"], was.outer));
    value["pose"] = write_pose(compose(inverse(to.now), compose(was.now, inverse(moved))), to.scale);
    if (ratio != 1.0 && seen["joint"]["type"].as_string() == "prismatic") {
      Json joint = seen["joint"];
      if (joint["position"].is_number()) joint["position"] = tidy(joint["position"].as_double() * ratio);
      Json limit = joint["limit"];
      for (const char* key : {"lower", "upper"}) limit[key] = tidy(limit[key].as_double() * ratio);
      joint["limit"] = limit, value["joint"] = joint;
    }
  }
  if (std::fabs(ratio - 1.0) > 1e-9) value["scale"] = tidy((seen["scale"].is_number() ? seen["scale"].as_double() : 1.0) * ratio);
  const std::string kind = part ? "parts" : "objects";
  const Keys out = plus(into, {kind, free_name(documents.shown(path, into)[kind], from.back())});
  documents.set(path, out, value, tag);
  documents.remove(path, from, tag);
  if (!part && !seen["joint"].is_object() && moving(documents, path, into)) write_joint(documents, path, out, JointType::Fixed, tag);
  settle(documents, path, into, tag);
  return out;
}

std::string tag_of(const char* what, const Keys& at) {  // 부를 때마다 다르게: 이어서 한 일도 따로 되돌린다
  static int count = 0;
  return std::string(what) + " " + (at.empty() ? "" : at.back()) + " " + std::to_string(count++);
}
}  // namespace

JointType joint_type(const std::string& name) {
  return name == "revolute" ? JointType::Revolute : name == "continuous" ? JointType::Continuous : name == "prismatic" ? JointType::Prismatic : JointType::Fixed;
}

Keys object_of(Keys at) {
  while (!at.empty() && at[at.size() - 2] != "objects") at.resize(at.size() - 2);
  return at;
}

void set_joint(Documents& documents, const std::string& path, const Keys& at, std::optional<JointType> type) { write_joint(documents, path, at, type, tag_of("joint", at)); }

Keys move_into(Documents& documents, const std::string& path, const Keys& from, const Keys& into) { return carry(documents, path, from, into, tag_of("move", from)); }

Keys separate(Documents& documents, const std::string& path, const Keys& part, JointType type) {
  if (!is_part(part)) throw Error("srf-simulator.editor.nothing_to_join");
  const std::string tag = tag_of("separate", part);
  const Keys above(part.begin(), part.end() - 2);
  const Json now = documents.shown(path, above), pose = now["parts"][part.back()]["pose"];
  const Keys made = plus(above, {"objects", free_name(now["objects"], part.back())});
  Json object = Json::object(), at = Json::object();
  for (const char* key : {"x", "y", "z"}) if (pose[key].as_double() != 0.0) at[key] = pose[key];  // 원점 = 부품의 자리
  object["pose"] = at, object["contact_shadow"] = "none";
  documents.set(path, made, object, tag);
  try {
    (void)carry(documents, path, part, made, tag);
    write_joint(documents, path, made, type, tag);
  } catch (...) {  // 반만 적힌 채로 두지 않는다
    documents.undo(path);
    throw;
  }
  return made;
}

void move_origin(Documents& documents, const std::string& path, const Keys& at, const ObjectPose& pose) {
  const Json& root = documents.effective(path);
  const Json object = documents.shown(path, at);
  if (object["shape"].is_string()) throw Error("srf-simulator.editor.shape_without_a_part");  // 옮길 자리가 따로 없다
  const Place place = place_of(root, at);
  const ObjectPose old = pose_at(object["pose"], 1.0);
  // 안의 것들이 거꾸로 갈 만큼 (이 물건 기준, 파일의 값)
  const auto turn = compose(transform_of({0, 0, 0, old.roll, old.pitch, old.yaw}), [&] { auto m = motion(joint_of(object["joint"], 1.0)); m.translation = {}; return m; }());
  auto by = srf_engine::math::rotate(srf_engine::math::conjugate(turn.rotation), srf_engine::msgs::Vector3{old.x - pose.x, old.y - pose.y, old.z - pose.z});
  const double ratio = place.outer / place.scale;
  const std::pair<const char*, double> moves[] = {{"x", by.x * ratio}, {"y", by.y * ratio}, {"z", by.z * ratio}};
  const std::pair<const char*, double> goal[] = {{"x", pose.x}, {"y", pose.y}, {"z", pose.z}};
  Json mine = Documents::at(documents.written(path), at);  // 칸이 많다 (다른 모양마다 수십 개): 모아서 한 번에 적는다
  if (!mine.is_object()) mine = Json::object();
  const auto put = [&](const Keys& where, double value) {
    Json* node = &mine;
    for (const auto& key : where) node = &(*node)[key];
    *node = Json(tidy(value));
  };
  for (const auto& [key, value] : goal) put({"pose", key}, value);
  const auto shift = [&](const Keys& where, const Json& now, bool all) {  // all = 안 적은 칸도 (one_of 는 적은 칸만: 나머지는 위에서 물려받는다)
    if (now.is_null()) return;
    all = all || (now.contains("pose") && now["pose"].is_null());
    for (const auto& [key, value] : moves) if ((all || now["pose"].contains(key)) && tidy(value) != 0.0) put(plus(where, {"pose", key}), now["pose"][key].as_double() + value);
  };
  for (const auto& [name, one] : object["parts"].as_object()) shift({"parts", name}, one, true);
  for (const auto& [name, one] : object["objects"].as_object()) shift({"objects", name}, one, true);
  for (const auto& [name, one] : object["lights"].as_object()) {
    Json to = Json::array();
    for (std::size_t i = 0; i < 3; ++i) to.push(tidy((one["position"].as_array().size() == 3 ? one["position"].as_array()[i].as_double() : 0.0) + moves[i].second));
    mine["lights"][name]["position"] = to;
  }
  for (const auto& [shape, other] : object["one_of"].as_object())
    for (const char* kind : {"parts", "objects"})
      for (const auto& [name, one] : other[kind].as_object()) shift({"one_of", shape, kind, name}, one, !object[kind].contains(name));
  documents.set(path, at, mine, tag_of("origin", at));
}

void set_path(Documents& documents, const std::string& path, const Keys& at, bool on) {
  const std::string tag = "path " + at.back() + (on ? " on" : " off");
  if (!on) {
    documents.remove(path, plus(at, {"path"}), tag);
    return;
  }
  const Json object = documents.shown(path, at);
  const double x = object["pose"]["x"].as_double(), y = object["pose"]["y"].as_double(), yaw = object["pose"]["yaw"].as_double();
  Json points = Json::array();
  for (const double ahead : {2.0, 0.0}) {
    Json one = Json::object();
    one["x"] = std::round((x + ahead * std::cos(yaw)) * 1e4) / 1e4, one["y"] = std::round((y + ahead * std::sin(yaw)) * 1e4) / 1e4;
    points.push(one);
  }
  if (!object["animation"].is_null()) documents.remove(path, plus(at, {"animation"}), tag);  // 둘 가운데 하나다
  make_dynamic(documents, path, at, tag);
  documents.set(path, plus(at, {"path", "points"}), points, tag);
}

namespace {
// 물려받은 칸 가운데 next 에 없는 것은 null 로 뺀다: 그 위에 겹치면 옛 키가 섞인다
Json instead_of(const Json& old, Json next) {
  for (const auto& [key, value] : old.as_object()) {
    if (value.is_null()) continue;
    if (!next.contains(key)) next[key] = Json();
    else if (value.is_object() && next[key].is_object()) next[key] = instead_of(value, next[key]);
  }
  return next;
}
}  // namespace

void set_animation(Documents& documents, const std::string& path, const Keys& at, Motion motion) {
  static int count = 0;
  const std::string tag = "animation " + std::to_string(count++);
  const Keys whole = object_of(at);
  const Json object = documents.shown(path, whole);
  const Json &joint = object["joint"], &limit = joint["limit"];
  const std::string type = joint["type"].as_string();
  const bool jointed = !type.empty() && type != "fixed";
  Json from = Json(0.0), to = Json(6.2832);
  if (motion == Motion::Swing) from = limit.is_object() ? limit["lower"] : Json(-1.5708), to = limit.is_object() ? limit["upper"] : Json(1.5708);
  Json next = Json::object();
  if (jointed) {
    next["keyframes"]["from"] = from, next["keyframes"]["to"] = to;
  } else {
    const std::string track = motion == Motion::Lift ? "z" : "yaw";
    next["keyframes"]["from"][track] = 0.0, next["keyframes"]["to"][track] = motion == Motion::Lift ? Json(0.3) : to;
  }
  if (motion == Motion::Blank) {
    next = Json::object();
    if (jointed) next["keyframes"]["from"] = joint["position"].as_double();
    else for (const char* track : {"x", "y", "z"}) next["keyframes"]["from"][track] = 0.0;
  }
  next["duration"] = 2.0, next["iteration_count"] = Json("infinite");
  if (motion == Motion::Swing || motion == Motion::Lift) next["direction"] = Json("alternate");
  next["timing_function"] = Json(motion == Motion::Spin ? "linear" : "ease-in-out");
  if (documents.inherited(path, plus(at, {"animation"}))) {
    documents.forget(path, plus(at, {"animation"}), tag);  // 밑에 깔린 값이 보인다
    next = instead_of(documents.shown(path, plus(at, {"animation"})), next);
  } else if (!documents.shown(path, plus(at, {"animation"})).is_null()) {
    documents.remove(path, plus(at, {"animation"}), tag);
  }
  if (!object["path"].is_null()) documents.remove(path, plus(whole, {"path"}), tag);  // 둘 가운데 하나다
  if (!jointed) make_dynamic(documents, path, whole, tag);
  documents.set(path, plus(at, {"animation"}), next, tag);
}

std::vector<Keys> add_collision(Documents& documents, const std::string& path, const Keys& at) { return cover(documents, path, at, tag_of("collision", at)); }

}  // namespace srf_simulator::editor
