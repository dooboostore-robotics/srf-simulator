#include "fields.hpp"

#include <algorithm>

#include "srf_engine/util/i18n/text.hpp"

namespace srf_simulator::editor {

using srf_engine::i18n::tr_later;

namespace {
const std::vector<Field> kNone;
const std::vector<Field> kPose{{"x", tr_later("srf-simulator.field.x"), "0"},         {"y", tr_later("srf-simulator.field.y"), "0"},
                               {"z", tr_later("srf-simulator.field.z"), "0"},         {"roll", tr_later("srf-simulator.field.roll"), "0"},
                               {"pitch", tr_later("srf-simulator.field.pitch"), "0"}, {"yaw", tr_later("srf-simulator.field.yaw"), "0"}};
const std::vector<Field> kPart{{"pose", tr_later("srf-simulator.field.pose"), "{x: 0, y: 0, z: 0}"},
                               {"shape", tr_later("srf-simulator.field.shape"), "box"},
                               {"size", tr_later("srf-simulator.field.size"), "[0.1, 0.1, 0.1]"},
                               {"radius", tr_later("srf-simulator.field.radius"), "0.05"},
                               {"height", tr_later("srf-simulator.field.height"), "0.1"},
                               {"mesh", tr_later("srf-simulator.field.mesh"), ""},
                               {"scale", tr_later("srf-simulator.field.scale"), "1"},
                               {"color", tr_later("srf-simulator.field.color"), "[0.7, 0.7, 0.7]"},
                               {"texture", tr_later("srf-simulator.field.texture"), ""},
                               {"texture_size", tr_later("srf-simulator.field.texture_size"), "1"},
                               {"gloss", tr_later("srf-simulator.field.gloss"), "0.2"},
                               {"roughness", tr_later("srf-simulator.field.roughness"), "0.6"},
                               {"metallic", tr_later("srf-simulator.field.metallic"), "1"},
                               {"opacity", tr_later("srf-simulator.field.opacity"), "0.5"},
                               {"contrast", tr_later("srf-simulator.field.contrast"), "1"},
                               {"emission", tr_later("srf-simulator.field.emission"), "1"},
                               {"collides", tr_later("srf-simulator.field.collides"), "false"},
                               {"visible", tr_later("srf-simulator.field.visible"), "false"},
                               {"sensed", tr_later("srf-simulator.field.sensed"), "false"},
                               {"scanned", tr_later("srf-simulator.field.scanned"), "true"},
                               {"overhead", tr_later("srf-simulator.field.overhead"), "true"},
                               {"density", tr_later("srf-simulator.field.density"), "1"}};
const std::vector<Field> kSurface{{"friction", tr_later("srf-simulator.field.friction"), "0.6"},
                                  {"torsional_friction", tr_later("srf-simulator.field.torsional_friction"), "0.005"},
                                  {"rolling_friction", tr_later("srf-simulator.field.rolling_friction"), "0.0001"},
                                  {"restitution", tr_later("srf-simulator.field.restitution"), "0.3"},
                                  {"contact_time", tr_later("srf-simulator.field.contact_time"), "0.02"}};
const std::vector<Field> kObject = [] {
  std::vector<Field> out{{"pose", tr_later("srf-simulator.field.pose"), "{x: 0, y: 0}"},
                         {"seed", tr_later("srf-simulator.field.seed"), "0"},
                         {"body_type", tr_later("srf-simulator.field.body_type"), "dynamic"},
                         {"mass", tr_later("srf-simulator.field.mass"), "1"}};
  out.insert(out.end(), kSurface.begin(), kSurface.end());
  for (const Field& field : {Field{"grip_friction", tr_later("srf-simulator.field.grip_friction"), "0.8"},
                             Field{"grip_stiffness", tr_later("srf-simulator.field.grip_stiffness"), "20000"},
                             Field{"parts", tr_later("srf-simulator.field.parts"), "{body: {shape: box, size: [0.1, 0.1, 0.1]}}"},
                             Field{"objects", tr_later("srf-simulator.field.objects"), "{}"},
                             Field{"one_of", tr_later("srf-simulator.field.one_of"), "{}"},
                             Field{"lights", tr_later("srf-simulator.field.lights"), "{light_1: {position: [0, 0, 1]}}"},
                             Field{"contact_shadow", tr_later("srf-simulator.field.contact_shadow"), "none"},
                             Field{"articulated", tr_later("srf-simulator.field.articulated"), "false"},
                             Field{"joint", tr_later("srf-simulator.field.joint"), "{type: fixed}"},
                             Field{"soft", tr_later("srf-simulator.field.soft"), "{stiffness: 700, core: 0.85, yield: 0.008}"},
                             Field{"limp", tr_later("srf-simulator.field.limp"), "{cell: 0.028, stiffness: 0.002}"},
                             Field{"animation", tr_later("srf-simulator.field.animation"), "{duration: 2, iteration_count: infinite, direction: alternate, timing_function: ease-in-out, keyframes: {from: {z: 0}, to: {z: 0.3}}}"},
                             Field{"path", tr_later("srf-simulator.field.path"), "{speed: 1, points: [{x: 1, y: 0}, {x: 0, y: 0}]}"},
                             Field{"belt", tr_later("srf-simulator.field.belt"), "{speed: 0.35}"},
                             Field{"about", tr_later("srf-simulator.field.about"), "{source: \"\", license: \"\"}"}})
    out.push_back(field);
  for (const Field& field : kPart) if (std::string(field.name) != "pose") out.push_back(field);  // 부품이 하나면 물건에 바로 적는다
  return out;
}();
const std::vector<Field> kWorld{{"gravity", tr_later("srf-simulator.field.gravity"), "9.81"},
                                {"seed", tr_later("srf-simulator.field.seed"), "0"},
                                {"ground", tr_later("srf-simulator.field.ground"), "{friction: 0.6}"},
                                {"lighting", tr_later("srf-simulator.field.lighting"), "{key: 0.52, fill: 0.15}"},
                                {"objects", tr_later("srf-simulator.field.objects"), "{}"},
                                {"robots", tr_later("srf-simulator.field.robots"), "{}"},
                                {"one_of", tr_later("srf-simulator.field.one_of"), "{}"}};
const std::vector<Field> kLayout = [] {  // 다른 배치가 적을 수 있는 칸
  std::vector<Field> out;
  for (const Field& field : kWorld) if (const std::string name = field.name; name == "ground" || name == "lighting" || name == "objects" || name == "robots") out.push_back(field);
  return out;
}();
// 로봇: 몸 (urdf · 자리) 과 움직이는 법. 값은 물려받은 로봇 파일에 있고 여기서 덮는다
const std::vector<Field> kRobot{{"pose", tr_later("srf-simulator.field.pose"), "{x: 0, y: 0}"},
                                {"body", tr_later("srf-simulator.field.body"), "{}"},
                                {"drive", tr_later("srf-simulator.field.drive"), "{}"},
                                {"lidar", tr_later("srf-simulator.field.lidar"), "{}"},
                                {"imu", tr_later("srf-simulator.field.imu"), "{}"},
                                {"arm", tr_later("srf-simulator.field.arm"), "{}"},
                                {"legs", tr_later("srf-simulator.field.legs"), "{}"},
                                {"fly", tr_later("srf-simulator.field.fly"), "{}"},
                                {"noise", tr_later("srf-simulator.field.noise"), "{}"},
                                {"command_delay", tr_later("srf-simulator.field.command_delay"), "0.02"},
                                {"status_delay", tr_later("srf-simulator.field.status_delay"), "0.02"},
                                {"current_ratio", tr_later("srf-simulator.field.current_ratio"), "1"}};
const std::vector<Field> kLighting{{"key", tr_later("srf-simulator.field.key"), "0.52"},
                                   {"fill", tr_later("srf-simulator.field.fill"), "0.15"},
                                   {"key_direction", tr_later("srf-simulator.field.key_direction"), "[-0.35, -0.25, -1]"},
                                   {"fill_direction", tr_later("srf-simulator.field.fill_direction"), "[0.6, 0.4, -0.5]"},
                                   {"sky", tr_later("srf-simulator.field.sky"), "[0.63, 0.64, 0.65]"},
                                   {"ground", tr_later("srf-simulator.field.ground_light"), "[0.5, 0.5, 0.49]"},
                                   {"background", tr_later("srf-simulator.field.background"), "[0.55, 0.57, 0.6]"}};
const std::vector<Field> kJoint{{"type", tr_later("srf-simulator.field.type"), "fixed"},
                                {"axis", tr_later("srf-simulator.field.axis"), "[1, 0, 0]"},
                                {"limit", tr_later("srf-simulator.field.limit"), "{lower: 0, upper: 1}"},
                                {"position", tr_later("srf-simulator.field.position"), "0"},
                                {"damping", tr_later("srf-simulator.field.damping"), "0"},
                                {"friction", tr_later("srf-simulator.field.friction"), "0"},
                                {"stiffness", tr_later("srf-simulator.field.stiffness"), "0"},
                                {"walk", tr_later("srf-simulator.field.walk"), "{distance: 1.4, positions: [-0.4, 0.4]}"}};
const std::vector<Field> kDrive{{"tire_friction", tr_later("srf-simulator.field.tire_friction"), "1"},
                                {"tire", tr_later("srf-simulator.field.tire"), "{elasticity: 3, thickness: 0.004}"}};
const std::vector<Field> kTire{{"elasticity", tr_later("srf-simulator.field.elasticity"), "3"},
                               {"thickness", tr_later("srf-simulator.field.thickness"), "0.004"}};
const std::vector<Field> kSoft{{"stiffness", tr_later("srf-simulator.field.stiffness"), "700"},
                               {"core", tr_later("srf-simulator.field.core"), "0.85"},
                               {"yield", tr_later("srf-simulator.field.yield"), "0.008"},
                               {"residue", tr_later("srf-simulator.field.residue"), "0.3"}};
const std::vector<Field> kLimp{{"cell", tr_later("srf-simulator.field.cell"), "0.028"},
                               {"stiffness", tr_later("srf-simulator.field.stiffness"), "0.002"}};
const std::vector<Field> kPath{{"points", tr_later("srf-simulator.field.points"), "[{x: 1, y: 0}, {x: 0, y: 0}]"},
                               {"speed", tr_later("srf-simulator.field.speed"), "1"},
                               {"turn_speed", tr_later("srf-simulator.field.turn_speed"), "1.5"},
                               {"stop_distance", tr_later("srf-simulator.field.stop_distance"), "0.7"},
                               {"loop", tr_later("srf-simulator.field.loop"), "false"},
                               {"on", tr_later("srf-simulator.field.on"), "false"}};
const std::vector<Field> kAnimation{{"duration", tr_later("srf-simulator.field.duration"), "1"},
                                    {"delay", tr_later("srf-simulator.field.delay"), "0"},
                                    {"iteration_count", tr_later("srf-simulator.field.iteration_count"), "infinite"},
                                    {"direction", tr_later("srf-simulator.field.direction"), "alternate"},
                                    {"timing_function", tr_later("srf-simulator.field.timing_function"), "ease-in-out"},
                                    {"fill_mode", tr_later("srf-simulator.field.fill_mode"), "both"},
                                    {"play_state", tr_later("srf-simulator.field.play_state"), "running"},
                                    {"keyframes", tr_later("srf-simulator.field.keyframes"), "{}"}};
const std::vector<Field> kLight{{"position", tr_later("srf-simulator.field.position_3d"), "[0, 0, 1]"},
                                {"color", tr_later("srf-simulator.field.color"), "[1, 0.95, 0.88]"},
                                {"intensity", tr_later("srf-simulator.field.intensity"), "1"},
                                {"range", tr_later("srf-simulator.field.range"), "6"}};
const std::vector<Field> kShape = [] {
  std::vector<Field> out{{"parts", tr_later("srf-simulator.field.parts"), "{}"},
                         {"lights", tr_later("srf-simulator.field.lights"), "{}"},
                         {"contact_shadow", tr_later("srf-simulator.field.contact_shadow"), "none"},
                         {"animation", tr_later("srf-simulator.field.animation"), "{duration: 2, iteration_count: infinite, keyframes: {from: {z: 0}, 50%: {z: 0.3}}}"},
                         {"objects", tr_later("srf-simulator.field.objects"), "{}"}};
  for (const Field& field : kPart) if (std::string(field.name) != "pose") out.push_back(field);  // 모양을 바로 적은 물건
  return out;
}();
}  // namespace

const std::vector<Field>& fields_of(const Keys& at, Whole whole) {
  if (at.empty()) return whole == Whole::World ? kWorld : kObject;
  const std::string& last = at.back();
  const std::string above = at.size() > 1 ? at[at.size() - 2] : std::string();
  if (above == "parts") return kPart;
  if (above == "objects") return kObject;
  if (above == "robots") return kRobot;
  if (above == "one_of") return whole == Whole::World && at.size() == 2 ? kLayout : kShape;
  if (above == "lights") return kLight;
  if (last == "pose") return kPose;
  if (last == "joint") return kJoint;
  if (last == "soft") return kSoft;
  if (last == "limp") return kLimp;
  if (last == "drive") return kDrive;
  if (last == "path") return kPath;
  if (last == "animation") return kAnimation;
  if (last == "ground") return kSurface;
  if (last == "lighting") return kLighting;
  return kNone;
}

const char* label_of(const std::string& name) {
  for (const auto* list : {&kPose, &kObject, &kWorld, &kLighting, &kJoint, &kSoft, &kLimp, &kPath, &kAnimation, &kLight, &kRobot, &kDrive, &kTire})
    for (const auto& field : *list) if (name == field.name) return field.label;
  if (name == "lower") return tr_later("srf-simulator.field.lower");
  if (name == "upper") return tr_later("srf-simulator.field.upper");
  if (name == "urdf") return tr_later("srf-simulator.field.urdf");
  if (name == "extends") return tr_later("srf-simulator.field.extends");
  return "";
}

std::vector<std::string> choices_of(const std::string& name, const Keys& at) {
  if (name == "body_type") return {"static", "dynamic"};
  if (name == "shape") return {"box", "cylinder", "sphere", "capsule", "mesh"};
  if (name == "contact_shadow") return {"footprint", "edge", "none"};
  if (name == "type" && !at.empty() && at.back() == "joint") return {"fixed", "revolute", "continuous", "prismatic"};
  if (!at.empty() && at.back() == "animation") {
    if (name == "direction") return {"normal", "reverse", "alternate", "alternate-reverse"};
    if (name == "fill_mode") return {"none", "forwards", "backwards", "both"};
    if (name == "play_state") return {"running", "paused"};
    if (name == "timing_function") return {"linear", "ease", "ease-in", "ease-out", "ease-in-out", "step-end"};
  }
  return {};
}

bool stands_on_floor(const srf_engine::Json& object) { return object.contains("urdf") && !object["urdf"].is_null(); }

const char* choice_label(const std::string& choice) {
  if (choice == "static") return tr_later("srf-simulator.choice.static");
  if (choice == "dynamic") return tr_later("srf-simulator.choice.dynamic");
  if (choice == "box") return tr_later("srf-simulator.choice.box");
  if (choice == "cylinder") return tr_later("srf-simulator.choice.cylinder");
  if (choice == "sphere") return tr_later("srf-simulator.choice.sphere");
  if (choice == "capsule") return tr_later("srf-simulator.choice.capsule");
  if (choice == "mesh") return tr_later("srf-simulator.choice.mesh");
  if (choice == "footprint") return tr_later("srf-simulator.choice.footprint");
  if (choice == "edge") return tr_later("srf-simulator.choice.edge");
  if (choice == "none") return tr_later("srf-simulator.choice.none");
  if (choice == "fixed") return tr_later("srf-simulator.choice.fixed");
  if (choice == "revolute") return tr_later("srf-simulator.choice.revolute");
  if (choice == "continuous") return tr_later("srf-simulator.choice.continuous");
  if (choice == "normal") return tr_later("srf-simulator.choice.normal");
  if (choice == "reverse") return tr_later("srf-simulator.choice.reverse");
  if (choice == "alternate") return tr_later("srf-simulator.choice.alternate");
  if (choice == "alternate-reverse") return tr_later("srf-simulator.choice.alternate_reverse");
  if (choice == "forwards") return tr_later("srf-simulator.choice.forwards");
  if (choice == "backwards") return tr_later("srf-simulator.choice.backwards");
  if (choice == "both") return tr_later("srf-simulator.choice.both");
  if (choice == "running") return tr_later("srf-simulator.choice.running");
  if (choice == "paused") return tr_later("srf-simulator.choice.paused");
  if (choice == "linear") return tr_later("srf-simulator.choice.linear");
  if (choice == "ease") return tr_later("srf-simulator.choice.ease");
  if (choice == "ease-in") return tr_later("srf-simulator.choice.ease_in");
  if (choice == "ease-out") return tr_later("srf-simulator.choice.ease_out");
  if (choice == "ease-in-out") return tr_later("srf-simulator.choice.ease_in_out");
  if (choice == "step-end") return tr_later("srf-simulator.choice.step_end");
  if (choice == "infinite") return tr_later("srf-simulator.choice.infinite");
  if (choice == "prismatic") return tr_later("srf-simulator.choice.prismatic");
  return "";
}

bool takes_file(const std::string& name) { return name == "mesh" || name == "texture" || name == "urdf"; }
bool names_things(const std::string& name) { return name == "parts" || name == "objects" || name == "one_of" || name == "lights" || name == "robots"; }

}  // namespace srf_simulator::editor
