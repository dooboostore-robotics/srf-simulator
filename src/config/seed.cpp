#include "srf_simulator/config/seed.hpp"

#include "srf_engine/util/i18n/error.hpp"

namespace srf_simulator {

Seed Seed::parse(const std::string& text) {
  if (text == "random") return {std::nullopt, true};
  const bool digits = !text.empty() && text.size() <= 10 && text.find_first_not_of("0123456789") == std::string::npos;
  if (!digits || std::stoull(text) > 0xffffffffULL) throw srf_engine::i18n::Error("srf-simulator.seed.takes_a_whole_number_from", text.c_str());
  return {static_cast<std::uint32_t>(std::stoull(text)), false};
}

std::uint32_t seed_for(std::uint32_t world_seed, const std::string& name) {
  std::uint32_t hash = 2166136261U;
  const auto add = [&](unsigned char byte) { hash = (hash ^ byte) * 16777619U; };
  for (int shift = 0; shift < 32; shift += 8) add(static_cast<unsigned char>(world_seed >> shift));
  for (const char c : name) add(static_cast<unsigned char>(c));
  return hash;
}

}  // namespace srf_simulator
