#include "gallery/entry.hpp"

#include <array>

#include "srf_simulator/objects/acoustic_ceiling/acoustic_ceiling.hpp"
#include "srf_simulator/objects/brick_wall/brick_wall.hpp"
#include "srf_simulator/objects/carpet_floor/carpet_floor.hpp"
#include "srf_simulator/objects/ceiling_diffuser/ceiling_diffuser.hpp"
#include "srf_simulator/objects/ceiling_grid/ceiling_grid.hpp"
#include "srf_simulator/objects/ceiling_light/ceiling_light.hpp"
#include "srf_simulator/objects/ceiling_speaker/ceiling_speaker.hpp"
#include "srf_simulator/objects/door/door.hpp"
#include "srf_simulator/objects/exit_sign/exit_sign.hpp"
#include "srf_simulator/objects/floor_tape/floor_tape.hpp"
#include "srf_simulator/objects/gabion/gabion.hpp"
#include "srf_simulator/objects/glass_partition/glass_partition.hpp"
#include "srf_simulator/objects/mural_wall/mural_wall.hpp"
#include "srf_simulator/objects/parquet_floor/parquet_floor.hpp"
#include "srf_simulator/objects/partition/partition.hpp"
#include "srf_simulator/objects/pendant_light/pendant_light.hpp"
#include "srf_simulator/objects/pillar/pillar.hpp"
#include "srf_simulator/objects/poster_partition/poster_partition.hpp"
#include "srf_simulator/objects/slat_partition/slat_partition.hpp"
#include "srf_simulator/objects/smoke_detector/smoke_detector.hpp"
#include "srf_simulator/objects/sprinkler/sprinkler.hpp"
#include "srf_simulator/objects/step_platform/step_platform.hpp"
#include "srf_simulator/objects/wall_segment/wall_segment.hpp"
#include "srf_simulator/objects/wavy_floor/wavy_floor.hpp"
#include "srf_simulator/objects/white_column/white_column.hpp"
#include "srf_simulator/objects/window_wall/window_wall.hpp"

namespace gallery {

// 천장 물건은 눈 높이를 낮게 두고 위를 바라본다 (눈 높이 < 바라보는 높이)
void add_building(std::vector<Entry>& out) {
  const std::vector<Entry> table = {
      {"door", OBJ(Door, 0.95, 2.1, 0.12, seed), 3.6, 1.6, 1.0},
      {"wall_segment", OBJ(WallSegment, 3.0, 0.12, 2.6, (std::array<double, 3>{0.85, 0.84, 0.8}), seed), 5.0, 1.6, 1.2},
      {"window_wall", OBJ(WindowWall, 4.0, 2.9, seed), 6.0, 1.6, 1.3},
      {"glass_partition", OBJ(GlassPartition, 4.0, 2.6, seed), 6.0, 1.6, 1.3},
      {"mural_wall", OBJ(MuralWall, 4.0, 2.9, seed), 6.0, 1.6, 1.4},
      {"white_column", OBJ(WhiteColumn, 2.9, seed), 6.0, 1.5, 1.4},
      {"pillar", OBJ(Pillar, 0.25, 2.6, seed), 6.0, 1.5, 1.3},
      {"partition", OBJ(Partition, 1.6, seed), 3.0, 1.2, 0.7},
      {"poster_partition", OBJ(PosterPartition, 2.4, 1.6, seed), 4.0, 1.4, 0.8},
      {"slat_partition", OBJ(SlatPartition, 2.0, 1.6, seed), 3.5, 1.4, 0.8},
      {"brick_wall", OBJ(BrickWall, 2.4, 0.2, 1.2, seed), 3.5, 1.2, 0.5},
      {"step_platform", OBJ(StepPlatform, 4.0, 2.4, 0.45, seed), 6.0, 2.6, 0.3},
      {"gabion", OBJ(Gabion, 1.8, 0.5, 0.9, seed), 3.2, 1.2, 0.4},
      {"acoustic_ceiling", OBJ(AcousticCeiling, 4.0, 3.0, 2.9, seed), 4.0, 1.4, 2.9, 0.0, 0.0},
      {"ceiling_grid", OBJ(CeilingGrid, 4.0, 3.0, 2.9, seed), 4.0, 1.4, 2.9, 0.0, 0.0},
      {"ceiling_light", OBJ(CeilingLight, 2.9, seed), 1.8, 1.4, 2.9},
      {"ceiling_diffuser", OBJ(CeilingDiffuser, 2.9, seed), 1.4, 1.4, 2.9},
      {"ceiling_speaker", OBJ(CeilingSpeaker, 2.9, seed), 1.4, 1.4, 2.9},
      {"smoke_detector", OBJ(SmokeDetector, 2.9, seed), 1.2, 1.4, 2.9},
      {"sprinkler", OBJ(Sprinkler, 2.9, seed), 0.5, 2.6, 2.9},
      {"exit_sign", OBJ(ExitSign, 2.7, seed), 1.6, 1.4, 2.7},
      {"pendant_light", OBJ(PendantLight, 1.6, 2.9, 0.8, seed), 3.0, 1.5, 2.2},
      {"parquet_floor", OBJ(ParquetFloor, 4.0, 3.0, seed), 3.2, 2.6, 0.0},
      {"carpet_floor", OBJ(CarpetFloor, 3.0, 3.0, seed), 3.2, 2.6, 0.0},
      {"floor_tape", OBJ(FloorTape, 2.4, 2.0, seed), 3.2, 2.6, 0.0},
      {"wavy_floor", OBJ(WavyFloor, 3.0, 3.0, std::string("parquet"), 1.2, 0.0, 0.0, seed), 3.2, 2.6, 0.0},
  };
  out.insert(out.end(), table.begin(), table.end());
}

}  // namespace gallery
