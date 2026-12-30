#pragma once
#include <array>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/config_file.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_simulator/config/seed.hpp"
#include "srf_simulator/config/limp_config.hpp"
#include "srf_simulator/config/soft_config.hpp"
#include "srf_simulator/object_physics.hpp"
#include "srf_simulator/objects/solid/solid_part.hpp"

namespace srf_simulator {

using Packages = std::map<std::string, std::string>;  // package 이름 → 폴더
using Paths = srf_engine::yaml::Paths;  // 설정 파일의 경로를 푸는 데 쓰는 것: packages 와 base
using Texts = std::map<std::string, std::string>;     // 경로 → 디스크 대신 읽을 글 (아직 저장하지 않은 문서)

// 앱의 표 (AppConfig::packages()) 에 이 라이브러리의 data 폴더를 srf_simulator 로 더한다. 앱이 같은 이름을 적었으면 std::runtime_error
Paths with_simulator_package(Paths paths);

// 자리: 밑면 가운데 (m), 방향 (rad)
struct ObjectPose {
  double x = 0.0, y = 0.0, z = 0.0, roll = 0.0, pitch = 0.0, yaw = 0.0;
  bool operator==(const ObjectPose&) const = default;
};

// 고정 · 밀리고 집힌다. (스스로 움직이는 kinematic 은 아직 없다: 파일에 적으면 말하고 멈춘다)
enum class BodyType { Static, Dynamic };

// 부모와의 관계 (URDF 의 joint 와 같은 말, 다만 자식 쪽에 적는다). 원점 = 이 물건의 pose
enum class JointType { Fixed, Revolute, Continuous, Prismatic };
// 되풀이하는 관절 움직임: length 가 한 바퀴이고, 그동안 positions 를 차례로 지나 처음으로 돌아온다 (사이는 부드럽게 잇는다)
struct CycleConfig {
  double length = 1.0;
  std::vector<double> positions;  // rad · m
  [[nodiscard]] double at(double turns) const;  // turns = 돈 바퀴 수
  bool operator==(const CycleConfig&) const = default;
};
struct JointConfig {
  JointType type = JointType::Fixed;
  std::array<double, 3> axis{1.0, 0.0, 0.0};
  std::optional<double> lower, upper;  // rad · m. Revolute · Prismatic 이면 있어야 한다
  double damping = 0.0, friction = 0.0;  // N·m·s/rad · N·m (Prismatic 은 N·s/m · N)
  double position = 0.0;                 // 처음 값: 0 = pose 그대로, 열어 둔 서랍 = 0.2
  double stiffness = 0.0;                // N·m/rad · N/m: position 으로 되돌리는 용수철 (저절로 닫히는 문)
  // 정해진 대로 움직인다 (걷는 사람의 다리): 걸음마다 각과 빠르기를 써 넣는다. 서면 0.3 초쯤에 걸쳐 물건의 animation (없으면 position) 으로
  std::optional<CycleConfig> walk;       // length = 맨 위 물건이 path 를 따라 간 거리 (m)
  bool operator==(const JointConfig&) const = default;
};

// 시간에 따라 정해진 대로 움직인다. 말과 뜻은 CSS 의 animation 과 같다. 힘으로 가는 것이 아니라 자리와 빠르기를 써 넣는다: 밀리지 않고 남을 민다
//   값이 정해지지 않은 동안 (fill_mode 가 안 채우는 앞 · 뒤) 은 물리에 맡긴다: 관절은 풀리고, 물건은 떨어진다
struct AnimationConfig {
  enum class Direction { Normal, Reverse, Alternate, AlternateReverse };
  enum class FillMode { None, Forwards, Backwards, Both };
  struct Keyframe {
    double at = 0.0;                       // 0 = from, 1 = to
    std::map<std::string, double> values;  // 관절로 붙은 물건: "" = 관절의 값 (rad · m). 아니면 pose 에서 옮긴 x · y · z (m) · roll · pitch · yaw (rad)
    std::string timing_function;           // 여기서 다음 키까지의 속도 곡선. "" = 아래의 전체 것
    bool operator==(const Keyframe&) const = default;
  };
  std::vector<Keyframe> keyframes;  // at 의 차례
  double duration = 1.0, delay = 0.0;  // s. 음수 delay = 도중에서 시작
  double iteration_count = 1.0;        // infinite = 무한대
  Direction direction = Direction::Normal;
  FillMode fill_mode = FillMode::None;
  bool running = true;  // play_state
  std::string timing_function = "ease";
  bool operator==(const AnimationConfig&) const = default;

  struct Moment {
    double progress;  // keyframes 의 어디 (0 – 1)
    double round;     // 몇 바퀴째
  };
  [[nodiscard]] std::optional<Moment> moment(double time) const;  // 없음 = 물리에 맡긴다
  [[nodiscard]] double value(const std::string& track, double base, double progress) const;
  static std::optional<std::array<double, 4>> curve(const std::string& timing_function);  // cubic-bezier 의 두 점. step-end 와 모르는 이름 = 없음
  static std::optional<double> eased(const std::string& timing_function, double x);       // 시간의 x (0 – 1) 만큼 지났을 때 간 만큼 (0 – 1, 넘을 수도 있다). 모르는 이름 = 없음
};

// 길을 따라 움직이는 물건 (걷는 사람 · 지게차): 걸음마다 길 위의 자리와 빠르기를 몸에 써 넣는다. 스스로 힘을 내는 것이 아니라 정해진 대로 가고, 밀리지 않으며, 남은 민다
//   앞이 막히면 선다: 로봇이나 다른 움직이는 것이 앞면에서 stop_distance 안 (옆으로는 45° 씩 벌어진다) 에 있거나, 무엇이든 1 cm 넘게 파고들면
struct PathConfig {
  struct Point {
    double x = 0.0, y = 0.0;  // 월드 (m)
    double wait = 0.0;        // 다다라서 쉬는 시간 (s)
    bool reverse = false;     // 이 점까지 뒤로 간다 (지게차: 돌지 않고 물러난다)
    bool operator==(const Point&) const = default;
  };
  std::vector<Point> points;    // 놓인 자리에서 첫 점으로 가며 시작한다. 비면 그 자리에 서 있다
  double speed = 1.0;           // m/s
  double turn_speed = 1.5;      // rad/s: 제자리에서 다음 점 쪽으로 돈 다음 간다
  double stop_distance = 0.7;   // m
  bool loop = true;             // 끝 점 다음은 첫 점. false = 끝 점에서 선다
  bool on = true;               // false = 그 자리에 서 있다
  bool operator==(const PathConfig&) const = default;
};

// 도는 벨트: 자리는 그대로이고 윗면만 +x 로 흐른다 (위에 놓인 것을 마찰로 나른다). x 방향 prismatic 관절로 틀에 단 물건에 적는다
struct BeltConfig {
  double speed = 0.35;   // m/s. 0 = 선다, 음수 = 거꾸로
  bool recycle = false;  // 끝까지 간 물건을 처음 자리로 되돌린다 (순간 이동). 로봇이 닿아 있는 것 · 처음 자리가 막힌 것은 그대로 둔다
  bool operator==(const BeltConfig&) const = default;
};

// 자리 셈: 자리 ↔ 변환, 관절이 position 만큼 간 변환 (안 붙은 것 · fixed 는 제자리). 안의 물건의 자리 = 부모 · transform_of(pose) · motion(joint)
srf_engine::msgs::Transform transform_of(const ObjectPose& at);
ObjectPose pose_of(const srf_engine::msgs::Transform& t);
srf_engine::msgs::Transform motion(const JointConfig& joint);
srf_engine::msgs::Transform offset_of(const AnimationConfig& animation, double progress);  // 관절 없는 물건이 pose 에서 간 만큼

// URDF 의 link 하나에 덮는 값. 비운 칸은 URDF (또는 로봇 클래스) 의 값
struct LinkConfig {
  std::optional<double> mass, friction;                        // kg (관성도 같은 비율), 닿는 모든 것과의 마찰
  std::optional<double> x, y, z;                               // 부모 기준 자리 (URDF 의 joint origin)
  std::optional<double> radius;                                // 둥근 부딪힘 모양의 반지름. z 를 안 적으면 밑면이 그 높이에 남는다
  std::optional<std::string> shape;                            // "ellipsoid" = 원통 바퀴의 닿는 면을 둥글게 (원통은 닿는 자리가 폭의 두 끝을 오간다)
  std::optional<double> encoder_offset;                        // rad: 읽는 각 − 참 각 (혼 조립 · 원점 잡기 오차)
  std::optional<double> joint_damping, joint_friction, joint_position;  // 이 link 를 움직이는 관절
  std::optional<double> motor_gain, motor_force;               // 그 관절의 모터: 게인 (속도 항도 같은 비율), 최대 힘 (N·m · N)
  bool operator==(const LinkConfig&) const = default;
};
using LinkConfigs = std::map<std::string, LinkConfig>;  // link 이름 →
LinkConfigs merged(LinkConfigs base, const LinkConfigs& over);

// 물건 하나: 모양 (부품, 또는 로봇의 urdf) · 움직이나 · 물성 · 자리. 물건 파일이거나 월드 파일의 objects 한 칸. 값과 파일만 안다
// 가져온 모델의 출처와 라이선스: 적어 두기만 한다
struct AboutConfig {
  std::string source, license;
  bool operator==(const AboutConfig&) const = default;
};

struct ObjectConfig {
  std::string name;                // 월드에서의 이름 (물건 파일이면 파일 이름)
  std::vector<std::string> files;  // 물려받은 물건 파일의 이름 (my_can, my_can_crushed: 먼 것부터). 물성 파일이 이 이름으로 찾는다
  BodyType body_type = BodyType::Static;
  ObjectPhysics physics;           // mass 도 여기. Dynamic 이면 mass 가 있어야 한다
  ObjectPose pose;
  double scale = 1.0;              // 크기 배율: 모양 · 빛 · 안의 물건 (자리 · 크기 · 미는 관절의 거리) 까지. 읽을 때 이미 곱했다 — 여기 있는 길이는 모두 실제 m 이고, 저장할 때 나눠서 적는다. 무게는 그대로
  std::vector<std::pair<std::string, SolidPart>> parts;  // 이름 "" = 물건 칸에 바로 적은 모양 하나 (shape: box …)
  std::vector<ObjectConfig> one_of;          // 다른 모양들 (저마다 name · parts · lights · contact_shadow · animation · objects 만). 파일에는 위의 모양에서 다른 칸만 적고, 여기에는 합친 것이 있다
  std::optional<Seed> seed;                  // 모양을 고르는 수. 없음 = 월드의 seed 와 이름에서, 월드에도 없으면 0 (위의 모양 그대로)
  std::optional<SoftConfig> soft;            // 있으면 눌린다. stiffness · core · yield 는 있어야 한다
  std::optional<LimpConfig> limp;            // 있으면 접히고 구겨진다 (soft 와 같이 못 쓴다)
  std::vector<Light> lights;
  ContactShadow contact_shadow = ContactShadow::Footprint;
  bool articulated = true;           // false = 나와 안의 물건들의 관절을 놓인 각 그대로 굳힌다 (걸음이 싸진다: 의자를 많이 놓을 때)
  std::optional<AnimationConfig> animation;  // 움직이는 관절로 붙은 물건, 또는 월드에 바로 놓은 Dynamic
  std::optional<PathConfig> path;    // 있으면 길을 따라 움직인다
  std::optional<BeltConfig> belt;    // 있으면 윗면이 흐른다
  std::optional<JointConfig> joint;  // 없음 = 부모에 안 붙었다 (자리만 부모 기준, body_type 대로 간다)
  std::vector<ObjectConfig> objects;  // 안의 물건들: pose 는 이 물건 기준. 월드에서의 이름은 "부모/자식"
  bool own_objects = false;           // one_of 의 모양일 때: true = 안의 물건이 위의 모양과 다르다 (objects 에 합친 것이 다 있다), false = 위의 objects 를 같이 쓴다
  AboutConfig about;
  std::string urdf;                              // 푼 경로. 부품 · 안의 물건 대신 URDF 의 link 와 joint 가 나무다
  Packages packages;                             // urdf 안의 package:// 를 푸는 표 (load 가 받은 것). 파일에는 안 적는다
  LinkConfigs links;                             // urdf 일 때 파일의 objects: link 이름 → 덮는 값
  std::string source;                            // 물려받은 가장 가까운 물건 파일 ("" = 없음): 저장할 때 extends 로 살린다
  std::map<std::string, std::string> from_file;  // 물성 칸 → 그 값을 적은 파일 이름 (덮을 때 로그에)

  // 이 seed 의 모양: 0 = 나, 1 부터 one_of 의 차례대로. 개수를 넘으면 처음부터 다시 센다
  [[nodiscard]] const ObjectConfig& shape(std::uint32_t number) const {
    const std::size_t at = number % (1 + one_of.size());
    return at == 0 ? *this : one_of[at - 1];
  }
  [[nodiscard]] const std::vector<ObjectConfig>& inside(std::uint32_t number) const { return shape(number).own_objects ? shape(number).objects : objects; }  // 그 모양에 든 물건들

  static ObjectConfig load(const std::string& path, const Paths& paths, const Texts& texts = {});
  static ObjectConfig from(const srf_engine::ConfigNode& node, const std::string& name);
  // 파일에 적힐 맵 (file: 적을 파일 — 경로가 그 기준이 되고, 파일 없는 메시는 그 옆 meshes/ 에 쓴다)
  [[nodiscard]] srf_engine::Json to_json(const std::string& file, const Paths& paths) const;

  // mesh · 그림은 그 파일 기준 상대 경로나 package:// 로 적는다. 파일이 없는 메시 (코드가 만든 것) 는 옆에 OBJ 로 쓴다
  void save(const std::string& path, const Paths& paths) const;
  void save_changes(const std::string& path, const std::string& base, const Paths& paths) const;  // extends: base + 다른 칸만
};

}  // namespace srf_simulator
