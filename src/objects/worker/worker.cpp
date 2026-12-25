#include "srf_simulator/objects/worker/worker.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

using namespace fittings;

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kHip = 0.93, kKnee = 0.45, kStep = 0.72;  // m: 엉덩이 높이, 허벅지 길이, 한 걸음

// 타원 단면을 이은 몸통 · 팔다리: 마디마다 {높이, 앞뒤 가운데, 앞뒤 반지름, 옆 반지름}
std::shared_ptr<const Mesh> limb(const std::vector<std::array<double, 4>>& rings, int segments = 16) {
  std::vector<Vec2f> profile{{0.0, rings.front()[0]}};
  for (const auto& r : rings) profile.push_back({1.0, r[0]});
  profile.push_back({0.0, rings.back()[0]});
  Mesh out = *warped(*lathe(profile, segments), [&](Vec3f p) {
    std::size_t i = 0;
    while (i + 2 < rings.size() && p[2] > rings[i + 1][0]) ++i;
    const auto &a = rings[i], &b = rings[i + 1];
    const double t = std::clamp((p[2] - a[0]) / (b[0] - a[0]), 0.0, 1.0);
    return Vec3f{a[1] + t * (b[1] - a[1]) + p[0] * (a[2] + t * (b[2] - a[2])), p[1] * (a[3] + t * (b[3] - a[3])), p[2]};
  });
  smooth_normals(out, 1.0);
  return std::make_shared<const Mesh>(std::move(out));
}
}  // namespace

Worker::Worker(Piece piece, Task task, unsigned seed) : Solid(make_parts(piece, seed), 43.4), task_(task), beat_(6.283 * (seed % 97U) / 97.0) {
  if (task_ == Task::Any) task_ = std::array{Task::Stand, Task::Sort, Task::Step}[seed % 3U];
}

std::vector<SolidPart> Worker::make_parts(Piece piece, unsigned seed) {
  Variation v(seed);
  const Color skins[] = {{0.72, 0.5, 0.36}, {0.62, 0.41, 0.28}, {0.42, 0.26, 0.17}, {0.8, 0.6, 0.46}}, shirts[] = {{0.12, 0.2, 0.36}, {0.3, 0.31, 0.33}, {0.17, 0.24, 0.2}}, hats[] = {{0.85, 0.62, 0.04}, {0.85, 0.85, 0.82}, {0.08, 0.2, 0.5}, {0.85, 0.28, 0.03}};
  const Color skin = v.shade(skins[v.pick(4)], 0.06), shirt = v.shade(shirts[v.pick(3)], 0.08), pants = v.shade({0.08, 0.1, 0.16}, 0.1), hat = hats[(seed + seed / 4U) % 4U];
  const Color vest = seed / 2U % 2U == 0U ? Color{0.9, 0.3, 0.03} : Color{0.62, 0.8, 0.05}, tape{0.8, 0.81, 0.8}, black{0.07, 0.065, 0.06};
  const double girth = v.uniform(0.94, 1.1);
  const Surface cloth{"fabric_3", 0.25}, knit{"fabric_1", 0.2}, rubber{"rubber", 0.1, 0.15}, shell{.texture = "", .gloss = 0.7, .roughness = 0.3}, reflective{.texture = "", .gloss = 0.9, .roughness = 0.35}, face{.texture = "", .gloss = 0.1, .roughness = 0.65};
  std::vector<SolidPart> parts;
  switch (piece) {
    case Piece::Thigh:  // 원점 = 엉덩이 관절
      parts.push_back(mesh_part(limb({{-kKnee - 0.02, 0.0, 0.058, 0.056}, {-0.3, 0.0, 0.07, 0.066}, {-0.1, 0.0, 0.086, 0.082}, {0.03, -0.01, 0.09, 0.085}}, 14), 0, 0, 0, pants).with(cloth));
      parts.push_back(hidden(capsule(0, 0, 0.07, -kKnee, kKnee, pants)));
      return parts;
    case Piece::Shin: {  // 원점 = 무릎. 발바닥은 바닥에서 2 cm: 디디는 힘은 없다 (몸은 길이 나른다)
      const double sole = -(kHip - kKnee) + 0.02;
      parts.push_back(mesh_part(limb({{sole + 0.07, -0.01, 0.062, 0.058}, {-0.3, -0.012, 0.058, 0.055}, {-0.12, -0.012, 0.066, 0.06}, {0.0, 0.0, 0.06, 0.057}, {0.03, 0.0, 0.045, 0.045}}, 14), 0, 0, 0, pants).with(cloth));
      Pile shoe;
      shoe.add(limb({{sole + 0.012, 0.045, 0.142, 0.048}, {sole + 0.045, 0.045, 0.138, 0.049}, {sole + 0.075, 0.015, 0.1, 0.046}, {sole + 0.12, -0.01, 0.062, 0.05}, {sole + 0.15, -0.01, 0.06, 0.054}}, 18));
      parts.push_back(shoe.part({0.17, 0.1, 0.055}, {"leather_1", 0.15, 0.25}));
      parts.push_back(mesh_part(limb({{sole, 0.045, 0.146, 0.051}, {sole + 0.016, 0.045, 0.148, 0.052}}, 18), 0, 0, 0, black).with(rubber));
      parts.push_back(hidden(capsule(-0.01, 0, 0.055, sole + 0.07, -sole - 0.07, pants)));
      parts.push_back(hidden(box(0.045, 0, 0.14, 0.048, sole, 0.08, black)));
      return parts;
    }
    case Piece::Arm: {  // 원점 = 어깨. 팔꿈치는 조금 굽어 있다
      const Vec3f wrist{0.085, 0.0, -0.51};
      parts.push_back(mesh_part(limb({{-0.29, 0.0, 0.044, 0.042}, {-0.12, 0.0, 0.052, 0.05}, {-0.02, 0.0, 0.06, 0.056}, {0.02, 0.0, 0.055, 0.05}, {0.045, 0.0, 0.038, 0.034}, {0.056, 0.0, 0.016, 0.014}}, 14), 0, 0, 0, shirt).with(cloth));
      Pile fore, glove;
      fore.add(limb({{0.0, 0.0, 0.034, 0.033}, {0.13, 0.0, 0.041, 0.039}, {0.25, 0.0, 0.043, 0.042}}, 14), wrist[0], 0, wrist[2], 0, -0.355);
      glove.add(limb({{-0.13, 0.03, 0.022, 0.014}, {-0.1, 0.022, 0.03, 0.02}, {-0.05, 0.005, 0.034, 0.022}, {-0.01, 0.0, 0.036, 0.034}, {0.03, 0.0, 0.041, 0.04}}, 12), wrist[0], 0, wrist[2], 0, -0.355);
      glove.add(limb({{-0.05, 0.0, 0.01, 0.01}, {0.0, 0.0, 0.013, 0.012}}, 8), wrist[0] + 0.05, 0, wrist[2] - 0.02, 0, -1.0);
      parts.push_back(fore.part(shirt, cloth)), parts.push_back(glove.part({0.45, 0.42, 0.36}, knit));
      parts.push_back(hidden_rod({0, 0, 0}, {wrist[0] + 0.035, 0, wrist[2] - 0.07}, 0.05, shirt));  // 어깨에서 손끝까지 막대 하나
      return parts;
    }
    case Piece::Body: break;
  }
  const double g = girth;
  parts.push_back(mesh_part(limb({{0.86, 0.0, 0.07 * g, 0.13 * g}, {0.92, 0.0, 0.115 * g, 0.165 * g}, {1.0, 0.0, 0.115 * g, 0.16 * g}, {1.03, 0.0, 0.112 * g, 0.156 * g}}, 22), 0, 0, 0, pants).with(cloth));
  parts.push_back(mesh_part(limb({{1.0, 0.0, 0.118 * g, 0.164 * g}, {1.02, 0.0, 0.12 * g, 0.166 * g}, {1.045, 0.0, 0.118 * g, 0.163 * g}}, 22), 0, 0, 0, black).with({"leather_1", 0.1, 0.4}));  // 허리띠
  parts.push_back(mesh_part(limb({{1.03, 0.0, 0.11 * g, 0.155 * g}, {1.2, 0.0, 0.118 * g, 0.165 * g}, {1.34, 0.0, 0.122 * g, 0.178 * g}, {1.42, -0.005, 0.105, 0.185}, {1.47, -0.01, 0.075, 0.12}, {1.5, -0.005, 0.056, 0.06}}, 22), 0, 0, 0, shirt).with(cloth));
  Pile yoke;  // 두 어깨를 잇는 한 겹: 소매가 여기서 나온다 (팔은 이 속에서 돈다)
  yoke.add(limb({{-0.262, 0.0, 0.03, 0.028}, {-0.25, 0.0, 0.054, 0.05}, {-0.215, 0.0, 0.067, 0.063}, {-0.14, 0.0, 0.074, 0.068}, {0.0, 0.0, 0.08, 0.07}, {0.14, 0.0, 0.074, 0.068}, {0.215, 0.0, 0.067, 0.063}, {0.25, 0.0, 0.054, 0.05}, {0.262, 0.0, 0.03, 0.028}}, 20), -0.004, 0, 1.408, 0, 0, kPi / 2.0);
  for (const double side : {-1.0, 1.0}) yoke.add(limb({{-0.11, 0.0, 0.056, 0.052}, {-0.05, 0.0, 0.062, 0.057}, {0.0, 0.0, 0.066, 0.062}}, 16), 0, side * 0.21, 1.41);
  parts.push_back(yoke.part(shirt, cloth));
  const auto wrap = [&](double z) {  // 조끼 겉의 반지름
    const double t = (z - 1.06) / 0.28;
    return std::array<double, 2>{(0.126 + 0.012 * t) * g, (0.17 + 0.014 * t) * g};
  };
  parts.push_back(mesh_part(limb({{1.06, 0.0, wrap(1.06)[0], wrap(1.06)[1]}, {1.34, 0.0, wrap(1.34)[0], wrap(1.34)[1]}, {1.415, -0.004, 0.115, 0.17}, {1.455, -0.008, 0.088, 0.128}}, 22), 0, 0, 0, vest).with({"fabric_4", 0.25, 0.1}));
  Pile bands;
  for (const double z : {1.13, 1.25}) bands.add(limb({{z, 0.0, wrap(z)[0] + 0.003, wrap(z)[1] + 0.003}, {z + 0.05, 0.0, wrap(z + 0.05)[0] + 0.003, wrap(z + 0.05)[1] + 0.003}}, 22));
  for (const double side : {-1.0, 1.0}) for (const double face_x : {-1.0, 1.0}) bands.add(bar({face_x * 0.131 * g, side * 0.085, 1.3}, {face_x * 0.108, side * 0.085, 1.42}, 0.025, 0.003, 0.001));
  parts.push_back(bands.part(tape, reflective));
  parts.push_back(mesh_part(limb({{1.46, -0.005, 0.055, 0.055}, {1.56, 0.005, 0.052, 0.052}}, 14), 0, 0, 0, skin).with(face));
  Pile head;  // 턱 · 뺨 · 이마, 코, 귀
  head.add(limb({{1.52, 0.03, 0.045, 0.035}, {1.55, 0.024, 0.075, 0.056}, {1.6, 0.015, 0.09, 0.07}, {1.66, 0.01, 0.095, 0.076}, {1.7, 0.005, 0.095, 0.078}, {1.74, 0.0, 0.08, 0.066}}, 20));
  head.add(limb({{1.605, 0.112, 0.012, 0.014}, {1.65, 0.1, 0.006, 0.008}}, 8));
  for (const double side : {-1.0, 1.0}) head.add(rounded_box(0.016, 0.007, 0.028, 0.006, 1), 0.0, side * 0.077, 1.635);
  parts.push_back(head.part(skin, face));
  Pile eyes;
  for (const double side : {-1.0, 1.0}) eyes.add(rounded_box(0.004, 0.012, 0.005, 0.003, 1), 0.099, side * 0.031, 1.65, side * 0.32);
  eyes.add(rounded_box(0.003, 0.02, 0.003, 0.002, 1), 0.1, 0, 1.575);
  parts.push_back(eyes.part({0.09, 0.06, 0.05}, face));
  Pile helmet, strap;
  helmet.add(limb({{1.685, 0.0, 0.128, 0.106}, {1.72, 0.0, 0.122, 0.1}, {1.765, 0.0, 0.098, 0.08}, {1.79, 0.0, 0.055, 0.045}, {1.797, 0.0, 0.02, 0.016}}, 26));
  helmet.add(limb({{1.68, 0.03, 0.15, 0.108}, {1.69, 0.026, 0.146, 0.106}}, 26));  // 챙
  helmet.add(rounded_box(0.1, 0.012, 0.007, 0.006, 1), 0, 0, 1.787);
  parts.push_back(helmet.part(v.shade(hat, 0.05), shell));
  for (const double side : {-1.0, 1.0}) strap.add(tube({{0.01, side * 0.082, 1.69}, {0.02, side * 0.074, 1.6}, {0.045, side * 0.03, 1.53}, {0.05, 0.0, 1.517}}, 0.004, 6));
  parts.push_back(strap.part(black, rubber));
  parts.push_back(hidden(box(0, 0, 0.115, 0.165, 0.88, 0.57, shirt))), parts.push_back(hidden(sphere(0.0, 0, 0.12, 1.66, skin)));
  return parts;
}

void Worker::tick(double time, double dt) {
  Solid::tick(time, dt);
  if (dt <= 0.0) return;
  const bool walking = travelled() > 0.0;  // 길을 가면 무엇이든 걷는다
  const double ease = 0.06 * std::sin(beat_);  // 서 있는 모습도 번호마다 조금 다르다
  const bool step = task_ == Task::Step && !walking;  // 한 발 내디딘 채
  const double before = walked_, turn = step ? 1.1 : kPi * travelled() / kStep, rate = kPi * (travelled() - before) / kStep / dt;
  walked_ = travelled();
  stride_ = step ? 0.8 : std::clamp(stride_ + (walked_ > before ? 3.0 : -3.0) * dt, 0.0, 1.0);
  for (const double side : {-1.0, 1.0}) {
    const std::string leg = side > 0.0 ? "left_thigh" : "right_thigh", arm = side > 0.0 ? "left_arm" : "right_arm";
    const double swing = side * std::sin(turn), fast = side * std::cos(turn);  // 이 다리가 앞에 있는 정도, 앞으로 가는 정도
    drive_joint(leg, -0.42 * stride_ * swing, -0.42 * stride_ * fast * rate);
    drive_joint(leg + "/shin", 0.95 * stride_ * std::max(0.0, fast), fast > 0.0 ? -0.95 * stride_ * swing * rate : 0.0);
    if (task_ == Task::Sort && !walking) {
      const double pace = 1.6, phase = pace * time + beat_ + (side > 0.0 ? 0.0 : 2.2);
      drive_joint(arm, -0.72 - 0.3 * std::sin(phase), -0.3 * pace * std::cos(phase));
    } else {
      drive_joint(arm, 0.38 * stride_ * swing + side * ease - 0.05, 0.38 * stride_ * fast * rate);
    }
  }
}
}  // namespace srf_simulator
