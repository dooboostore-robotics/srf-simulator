#include "srf_simulator/objects/wheelie_bin/wheelie_bin.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"
#include <map>
#include <stdexcept>

namespace srf_simulator {

using namespace fittings;

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

WheelieBin::WheelieBin(const std::string& label, double width, double depth, double height, Piece piece, unsigned seed) : Solid(make_parts(label, width, depth, height, piece, seed), 40.0) {}

std::vector<SolidPart> WheelieBin::make_parts(const std::string& label, double width, double depth, double height, Piece piece, unsigned seed) {
  Variation v(seed);
  const std::map<std::string, Color> paints{{"plastic", {0.05, 0.16, 0.42}}, {"glass", {0.05, 0.25, 0.09}}, {"paper", {0.3, 0.17, 0.07}}, {"can", {0.68, 0.45, 0.03}}, {"general", {0.24, 0.26, 0.28}}};
  const auto found = paints.find(label);
  if (found == paints.end()) throw std::runtime_error("label: plastic, glass, paper, can, general 가운데 하나를 적는다: " + label);
  const Color paint = v.shade(found->second, 0.1), lid{0.07, 0.07, 0.08}, dark{0.06, 0.06, 0.065}, zinc{0.55, 0.56, 0.58};
  const Surface plastic{"plastic_1", 0.35, 0.35}, metal{"metal_2", 0.2, 0.55};
  const double hw = width / 2.0, hd = depth / 2.0, wheel = std::min(0.08, height * 0.09), low = 2.0 * wheel + 0.035, rim_z = height - 0.05;
  std::vector<SolidPart> parts;
  if (piece == Piece::Lid) {  // 원점 = 경첩 (뒤 테두리 위), 앞 (−y) 으로 덮는다
    Mesh cover = *warped(*pad(hw + 0.015, hd + 0.015, 0.018, 0.014, 0.12), [=](Vec3f p) { return Vec3f{p[0], p[1], p[2] + 0.045 * (1.0 - std::pow(p[0] / hw, 2.0)) * (1.0 - std::pow(p[1] / hd, 4.0))}; });
    smooth_normals(cover, 0.8);
    parts.push_back(mesh_part(std::make_shared<const Mesh>(std::move(cover)), 0, -hd, 0.02, lid).with(plastic));
    Pile grips;
    for (const double x : {-0.55, 0.55}) grips.add(tube({{x * hw - 0.09, -depth - 0.01, 0.02}, {x * hw - 0.08, -depth - 0.045, 0.025}, {x * hw + 0.08, -depth - 0.045, 0.025}, {x * hw + 0.09, -depth - 0.01, 0.02}}, 0.01, 8));
    for (const double x : {-0.7, 0.0, 0.7}) grips.add(tube({{x * hw - 0.05, 0.02, 0.0}, {x * hw + 0.05, 0.02, 0.0}}, 0.016, 10));
    parts.push_back(grips.part(dark, plastic));
    parts.push_back(hidden(box(0, -hd, hw + 0.01, hd + 0.01, 0.002, 0.045, lid)));
    return parts;
  }
  const double taper = 0.1;  // 바닥이 이만큼 좁다
  const auto narrow = [=](double z) { return 1.0 - taper * std::clamp((rim_z - z) / (rim_z - low), 0.0, 1.0); };
  Pile shell, black, steel;
  Mesh tub = *warped(*pad(hw - 0.03, hd - 0.03, (rim_z - low) / 2.0, 0.05, 0.16), [=](Vec3f p) {
    const double k = narrow(p[2] + (rim_z + low) / 2.0);
    return Vec3f{p[0] * k, p[1] * k, p[2]};
  });
  smooth_normals(tub, 0.8);
  shell.add(std::make_shared<const Mesh>(std::move(tub)), 0, 0, (rim_z + low) / 2.0);
  for (const double s : {-1.0, 1.0}) {
    shell.add(rounded_box(hw, 0.022, 0.035, 0.012, 2), 0, s * (hd - 0.022), rim_z), shell.add(rounded_box(0.022, hd, 0.035, 0.012, 2), s * (hw - 0.022), 0, rim_z);
    for (int i = 0; i < 3; ++i) {  // 옆면의 세로 리브
      const double y = (hd - 0.12) * (i - 1.0) * 0.8;
      shell.add(bar({s * (hw - 0.03) * narrow(low + 0.1), y * narrow(low + 0.1), low + 0.1}, {s * (hw - 0.03) * narrow(rim_z - 0.05), y, rim_z - 0.05}, 0.012, 0.02, 0.006));
    }
    steel.add(tube({{s * (hw - 0.02), -0.12, rim_z - 0.1}, {s * (hw + 0.04), -0.11, rim_z - 0.1}, {s * (hw + 0.04), 0.11, rim_z - 0.1}, {s * (hw - 0.02), 0.12, rim_z - 0.1}}, 0.011, 8));
    for (const double y : {-1.0, 1.0}) {  // 캐스터
      const double cx = s * (hw * (1.0 - taper) - 0.12), cy = y * (hd * (1.0 - taper) - 0.12);
      black.add(tyre(wheel, 0.02, wheel * 0.6, 18), cx, cy, wheel, v.uniform(-0.6, 0.6)), steel.add(tube({{cx, cy - 0.028, wheel}, {cx, cy + 0.028, wheel}}, wheel * 0.55, 14));
      for (const double side : {-1.0, 1.0}) steel.add(rounded_box(wheel * 0.4, 0.002, wheel * 0.62, 0.001, 1), cx, cy + side * 0.031, wheel * 1.4);
      steel.add(rounded_box(0.05, 0.045, 0.004, 0.002, 1), cx, cy, 2.0 * wheel + 0.01), black.add(lathe({{0.03, 0.0}, {0.03, 0.02}, {0.0, 0.02}}, 14), cx, cy, 2.0 * wheel + 0.014);
      parts.push_back(hidden(sphere(cx, cy, wheel, wheel, dark)));
    }
  }
  parts.push_back(shell.part(paint, plastic)), parts.push_back(black.part(dark, {"rubber", 0.1, 0.15})), parts.push_back(steel.part(zinc, metal));
  const double tall = std::min(0.3, 0.36 * height), z = low + 0.55 * (rim_z - low), lean = std::atan2(taper * hd, rim_z - low);
  SolidPart plate = mesh_part(warped(*image_quad(1.5 * tall, tall), [=](Vec3f p) { return Vec3f{p[0] - p[2] * std::sin(lean), p[1], p[2]}; }), 0, -(hd - 0.03) * narrow(z) - 0.002, z, {0.92, 0.92, 0.9}, -kPi / 2.0).with({"label_" + label + ".png", 1.0, 0.3});
  parts.push_back(plate.rough(0.45));
  for (const double s : {-1.0, 1.0}) parts.push_back(hidden(box(s * (hw - 0.05), 0, 0.05, hd - 0.03, low, rim_z - low + 0.03, paint))), parts.push_back(hidden(box(0, s * (hd - 0.06), hw - 0.1, 0.05, low, rim_z - low + 0.03, paint)));
  parts.push_back(hidden(box(0, 0, hw - 0.1, hd - 0.1, low, 0.04, paint)));
  return parts;
}
}  // namespace srf_simulator
