#include "srf_simulator/object_physics.hpp"

#include "srf_engine/util/i18n/error.hpp"

#include <cmath>
#include <stdexcept>

namespace srf_simulator {

namespace {
void need(const std::optional<double>& value, double least, double most, const std::string& where, const char* name) {
  if (value && !(*value >= least && *value <= most))
    throw srf_engine::i18n::ErrorOf<std::invalid_argument>("srf-simulator.object_physics.takes_a_number_from_to", where.c_str(), name, *value, least, most);
}
}  // namespace

void check(const SurfacePhysics& surface, const std::string& where) {
  need(surface.friction, 0.001, 10.0, where, "friction");
  need(surface.torsional_friction, 0.0, 1.0, where, "torsional_friction");
  need(surface.rolling_friction, 0.0, 1.0, where, "rolling_friction");
  need(surface.restitution, 0.0, 0.95, where, "restitution");
  need(surface.contact_time, 0.004, 1.0, where, "contact_time");  // 아래 끝 = 물리 걸음 (2 ms) 의 두 배: MuJoCo 가 그보다 작게는 안 받는다
}

void check(const ObjectPhysics& object, const std::string& where) {
  check(static_cast<const SurfacePhysics&>(object), where);
  need(object.mass, 1e-4, 1e4, where, "mass");
  need(object.grip_friction, 0.001, 10.0, where, "grip_friction");
  need(object.grip_stiffness, 1.0, 1e7, where, "grip_stiffness");
}

SurfacePhysics merged(const SurfacePhysics& base, const SurfacePhysics& over) {
  SurfacePhysics out = base;
  for (const auto field : {&SurfacePhysics::friction, &SurfacePhysics::torsional_friction, &SurfacePhysics::rolling_friction, &SurfacePhysics::restitution, &SurfacePhysics::contact_time})
    if (over.*field) out.*field = over.*field;
  return out;
}

ObjectPhysics merged(const ObjectPhysics& base, const ObjectPhysics& over) {
  ObjectPhysics out = base;
  static_cast<SurfacePhysics&>(out) = merged(static_cast<const SurfacePhysics&>(base), static_cast<const SurfacePhysics&>(over));
  if (over.mass) out.mass = over.mass;
  if (over.grip_friction) out.grip_friction = over.grip_friction;
  if (over.grip_stiffness) out.grip_stiffness = over.grip_stiffness;
  return out;
}

}  // namespace srf_simulator
