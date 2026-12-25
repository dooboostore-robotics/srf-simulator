#include "gallery/entry.hpp"

#include <array>

namespace gallery {

// 천장 물건은 눈 높이를 낮게 두고 위를 바라본다 (눈 높이 < 바라보는 높이)
void add_building(std::vector<Entry>& out) {
  const std::vector<Entry> table = {
      {"door", 3.6, 1.6, 1.0},
      {"wall_segment", 5.0, 1.6, 1.2},
      {"window_wall", 6.0, 1.6, 1.3},
      {"glass_partition", 6.0, 1.6, 1.3},
      {"mural_wall", 6.0, 1.6, 1.4},
      {"white_column", 6.0, 1.5, 1.4},
      {"pillar", 6.0, 1.5, 1.3},
      {"partition", 3.0, 1.2, 0.7},
      {"poster_partition", 4.0, 1.4, 0.8},
      {"slat_partition", 3.5, 1.4, 0.8},
      {"brick_wall", 3.5, 1.2, 0.5},
      {"step_platform", 6.0, 2.6, 0.3},
      {"gabion", 3.2, 1.2, 0.4},
      {"acoustic_ceiling", 4.0, 1.4, 2.9, 0.0, 0.0},
      {"ceiling_grid", 4.0, 1.4, 2.9, 0.0, 0.0},
      {"ceiling_light", 1.8, 1.4, 2.9},
      {"ceiling_diffuser", 1.4, 1.4, 2.9},
      {"ceiling_speaker", 1.4, 1.4, 2.9},
      {"smoke_detector", 1.2, 1.4, 2.9},
      {"sprinkler", 0.5, 2.6, 2.9},
      {"exit_sign", 1.6, 1.4, 2.7},
      {"pendant_light", 3.0, 1.5, 2.2},
      {"parquet_floor", 3.2, 2.6, 0.0},
      {"carpet_floor", 3.2, 2.6, 0.0},
      {"floor_tape", 3.2, 2.6, 0.0},
      {"wavy_floor", 3.2, 2.6, 0.0},
  };
  out.insert(out.end(), table.begin(), table.end());
}

}  // namespace gallery
