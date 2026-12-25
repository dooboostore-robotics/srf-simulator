#include "srf_simulator/objects/sign/sign.hpp"

#include <cmath>

#include "srf_simulator/objects/solid/fittings.hpp"
#include "srf_simulator/objects/solid/variation.hpp"
#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

using namespace fittings;

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

Sign::Sign(const std::string& image, double width, double hang, unsigned seed) : Solid(make_parts(image, width, hang, seed), 0.0) {}

std::vector<SolidPart> Sign::make_parts(const std::string& image, double width, double hang, unsigned seed) {
  Variation v(seed);
  const double hw = width / 2.0, hh = width / 8.0, tone = v.uniform(0.85, 1.0);
  const Color alloy{0.55, 0.56, 0.57};
  std::vector<SolidPart> parts;
  parts.push_back(mesh_part(rounded_box(0.0015, hw + 0.008, hh + 0.008, 0.001, 1), 0.0015, 0, hh, alloy).with({"brushed_metal", 0.3, 0.5}).metal());
  const auto picture = [&](double x, double yaw) {
    SolidPart plate = mesh_part(image_quad(2.0 * hw, 2.0 * hh), x, 0, hh, {tone, tone, tone}, yaw).with({"sign_" + image + ".png", 1.0, 0.35}).rough(0.4);
    parts.push_back(plate);
  };
  picture(0.0035, 0.0);
  Pile steel;
  if (hang > 0.0) {
    picture(-0.0005, kPi);
    for (const double s : {-1.0, 1.0}) steel.add(tube({{0.0015, s * hw * 0.8, 2.0 * hh}, {0.0015, s * hw * 0.8, 2.0 * hh + hang}}, 0.004, 8));
  }
  for (const double sy : {-1.0, 1.0}) for (const double sz : {-1.0, 1.0}) steel.add(bolt(0.005), 0.0036, sy * (hw - 0.018), hh + sz * (hh - 0.018), 0, kPi / 2.0);
  parts.push_back(steel.part({0.7, 0.71, 0.72}, {"brushed_metal", 0.1, 0.6}).metal());
  parts.push_back(hidden(box(0.0015, 0, 0.004, hw, 0.0, 2.0 * hh, alloy)));
  return parts;
}
}  // namespace srf_simulator
