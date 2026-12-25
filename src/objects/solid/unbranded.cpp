#include <array>
#include <string>
#include <utility>

#include "srf_simulator/objects/solid/wear.hpp"

namespace srf_simulator {

std::vector<SolidPart> unbranded(std::vector<SolidPart> parts, unsigned seed) {
  const std::string which = std::to_string(seed % 3U + 1U);
  const std::array<std::pair<const char*, std::string>, 5> pictures{{{"coca_cola_250ml_wrap", "plain_can_" + which + ".jpg"},
                                                                     {"pokemon_soda_220ml_wrap", "plain_bottle_" + which + ".png"},
                                                                     {"emong_190ml_front", "plain_carton_" + which + "_front.jpg"},
                                                                     {"emong_190ml_side", "plain_carton_" + which + "_side.jpg"},
                                                                     {"emong_190ml_top", "plain_carton_" + which + "_top.jpg"}}};
  for (auto& part : parts)
    for (const auto& [branded, plain] : pictures) if (part.surface.texture.find(branded) != std::string::npos) { part.surface.texture = plain; break; }
  return parts;
}

}  // namespace srf_simulator
