#include "srf_simulator/config/generator.hpp"

#include <cmath>
#include <stdexcept>

#include "srf_simulator/objects/solid/solid.hpp"

namespace srf_simulator {

using srf_engine::Json;

Seed Seed::parse(const std::string& text) {
  if (text == "random") return {std::nullopt, true};
  const bool digits = !text.empty() && text.size() <= 10 && text.find_first_not_of("0123456789") == std::string::npos;
  if (!digits || std::stoull(text) > 0xffffffffULL) throw std::runtime_error("0 – 4294967295 의 정수나 random 을 적는다: " + text);
  return {static_cast<std::uint32_t>(std::stoull(text)), false};
}

std::uint32_t seed_for(std::uint32_t world_seed, const std::string& name) {
  std::uint32_t hash = 2166136261U;
  const auto add = [&](unsigned char byte) { hash = (hash ^ byte) * 16777619U; };
  for (int shift = 0; shift < 32; shift += 8) add(static_cast<unsigned char>(world_seed >> shift));
  for (const char c : name) add(static_cast<unsigned char>(c));
  return hash;
}

Json check(const Generators& generators, const GeneratorConfig& config, const std::string& where) {
  const auto fail = [&](const std::string& why) { throw std::runtime_error(where + ": generator: " + why); };
  const auto known = [](const auto& names) {
    std::string out;
    for (const auto& [name, value] : names) out += (out.empty() ? "" : ", ") + name;
    return out.empty() ? std::string("없음") : out;
  };
  if (generators.empty()) fail("표가 비었다: World 에 library_generators() 를 넘긴다");
  const auto found = generators.find(config.name);
  if (found == generators.end()) fail("모르는 이름이다: " + config.name + " (아는 것: " + known(generators) + ")");
  Json out = found->second.options;
  for (const auto& [name, value] : config.options.as_object()) {
    if (!out.contains(name)) fail(config.name + " 에 없는 칸이다: " + name + " (아는 것: " + known(out.as_object()) + ")");
    const Json usual = out[name];
    if (value.type() != usual.type() || (usual.is_array() && value.as_array().size() != usual.as_array().size())) fail(name + ": " + usual.dump() + " 같은 값을 적는다: " + value.dump());
    if (usual.is_array()) for (const auto& item : value.as_array()) if (!item.is_number()) fail(name + ": 수를 적는다: " + value.dump());
    if (usual.is_number() && (!std::isfinite(value.as_double()) || (usual.as_double() > 0.0 && value.as_double() <= 0.0))) fail(name + ": 0 보다 커야 한다: " + value.dump());
    out[name] = value;
  }
  return out;
}

std::unique_ptr<Solid> generate(const Generators& generators, const GeneratorConfig& config, std::uint32_t seed, const std::string& where) {
  const Json options = check(generators, config, where);
  try {
    return generators.at(config.name).make(options, seed);
  } catch (const std::exception& error) {
    throw std::runtime_error(where + ": generator " + config.name + ": " + error.what());
  }
}

}  // namespace srf_simulator
