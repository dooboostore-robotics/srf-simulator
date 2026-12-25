// 라이브러리의 물건을 파일의 generator 이름으로 부르는 표. 새 물건은 여기 한 줄 + data/objects/<이름>.yaml
#include <array>
#include <stdexcept>

#include "srf_engine/util/yaml.hpp"
#include "srf_simulator/config/generator.hpp"
#include "srf_simulator/objects/acoustic_ceiling/acoustic_ceiling.hpp"
#include "srf_simulator/objects/acrylic_wall/acrylic_wall.hpp"
#include "srf_simulator/objects/arc_desk/arc_desk.hpp"
#include "srf_simulator/objects/bale/bale.hpp"
#include "srf_simulator/objects/baler/baler.hpp"
#include "srf_simulator/objects/barrel/barrel.hpp"
#include "srf_simulator/objects/bench/bench.hpp"
#include "srf_simulator/objects/bollard/bollard.hpp"
#include "srf_simulator/objects/bookshelf/bookshelf.hpp"
#include "srf_simulator/objects/box_stack/box_stack.hpp"
#include "srf_simulator/objects/brick_wall/brick_wall.hpp"
#include "srf_simulator/objects/cabinet/cabinet.hpp"
#include "srf_simulator/objects/cardboard_box/cardboard_box.hpp"
#include "srf_simulator/objects/carpet_floor/carpet_floor.hpp"
#include "srf_simulator/objects/ceiling_diffuser/ceiling_diffuser.hpp"
#include "srf_simulator/objects/ceiling_grid/ceiling_grid.hpp"
#include "srf_simulator/objects/ceiling_light/ceiling_light.hpp"
#include "srf_simulator/objects/ceiling_speaker/ceiling_speaker.hpp"
#include "srf_simulator/objects/chair/chair.hpp"
#include "srf_simulator/objects/coca_cola_can/coca_cola_can.hpp"
#include "srf_simulator/objects/conveyor/conveyor.hpp"
#include "srf_simulator/objects/crate/crate.hpp"
#include "srf_simulator/objects/desk/desk.hpp"
#include "srf_simulator/objects/desk_lamp/desk_lamp.hpp"
#include "srf_simulator/objects/door/door.hpp"
#include "srf_simulator/objects/emong_carton/emong_carton.hpp"
#include "srf_simulator/objects/exit_sign/exit_sign.hpp"
#include "srf_simulator/objects/fire_extinguisher/fire_extinguisher.hpp"
#include "srf_simulator/objects/floor_damage/floor_damage.hpp"
#include "srf_simulator/objects/floor_outlet/floor_outlet.hpp"
#include "srf_simulator/objects/floor_tape/floor_tape.hpp"
#include "srf_simulator/objects/forklift/forklift.hpp"
#include "srf_simulator/objects/gabion/gabion.hpp"
#include "srf_simulator/objects/gable_house/gable_house.hpp"
#include "srf_simulator/objects/glass_partition/glass_partition.hpp"
#include "srf_simulator/objects/grass_hill/grass_hill.hpp"
#include "srf_simulator/objects/hedge/hedge.hpp"
#include "srf_simulator/objects/hopper/hopper.hpp"
#include "srf_simulator/objects/jumbo_bag/jumbo_bag.hpp"
#include "srf_simulator/objects/laptop/laptop.hpp"
#include "srf_simulator/objects/litter/litter.hpp"
#include "srf_simulator/objects/maze_pillar/maze_pillar.hpp"
#include "srf_simulator/objects/mesh_cage/mesh_cage.hpp"
#include "srf_simulator/objects/monitor/monitor.hpp"
#include "srf_simulator/objects/mural_wall/mural_wall.hpp"
#include "srf_simulator/objects/office_chair/office_chair.hpp"
#include "srf_simulator/objects/olive_tree/olive_tree.hpp"
#include "srf_simulator/objects/pallet/pallet.hpp"
#include "srf_simulator/objects/parquet_floor/parquet_floor.hpp"
#include "srf_simulator/objects/partition/partition.hpp"
#include "srf_simulator/objects/pedestal/pedestal.hpp"
#include "srf_simulator/objects/pendant_light/pendant_light.hpp"
#include "srf_simulator/objects/pillar/pillar.hpp"
#include "srf_simulator/objects/planter/planter.hpp"
#include "srf_simulator/objects/pokemon_soda_bottle/pokemon_soda_bottle.hpp"
#include "srf_simulator/objects/poster_partition/poster_partition.hpp"
#include "srf_simulator/objects/potted_plant/potted_plant.hpp"
#include "srf_simulator/objects/ramp/ramp.hpp"
#include "srf_simulator/objects/reception_counter/reception_counter.hpp"
#include "srf_simulator/objects/recycling_bin/recycling_bin.hpp"
#include "srf_simulator/objects/roller_shutter/roller_shutter.hpp"
#include "srf_simulator/objects/rug/rug.hpp"
#include "srf_simulator/objects/shop_block/shop_block.hpp"
#include "srf_simulator/objects/sign/sign.hpp"
#include "srf_simulator/objects/slat_partition/slat_partition.hpp"
#include "srf_simulator/objects/smoke_detector/smoke_detector.hpp"
#include "srf_simulator/objects/sorting_basket/sorting_basket.hpp"
#include "srf_simulator/objects/sprinkler/sprinkler.hpp"
#include "srf_simulator/objects/steel_column/steel_column.hpp"
#include "srf_simulator/objects/step_platform/step_platform.hpp"
#include "srf_simulator/objects/stool/stool.hpp"
#include "srf_simulator/objects/street_lamp/street_lamp.hpp"
#include "srf_simulator/objects/striped_pillar/striped_pillar.hpp"
#include "srf_simulator/objects/table/table.hpp"
#include "srf_simulator/objects/tower_block/tower_block.hpp"
#include "srf_simulator/objects/town_ground/town_ground.hpp"
#include "srf_simulator/objects/wall_segment/wall_segment.hpp"
#include "srf_simulator/objects/water_tank/water_tank.hpp"
#include "srf_simulator/objects/wavy_floor/wavy_floor.hpp"
#include "srf_simulator/objects/wheelie_bin/wheelie_bin.hpp"
#include "srf_simulator/objects/white_column/white_column.hpp"
#include "srf_simulator/objects/window_wall/window_wall.hpp"
#include "srf_simulator/objects/workbench/workbench.hpp"
#include "srf_simulator/objects/worker/worker.hpp"

namespace srf_simulator {

namespace {
using srf_engine::Json;

std::array<double, 3> color(const Json& o) {
  const auto& c = o["color"].as_array();
  return {c[0].as_double(), c[1].as_double(), c[2].as_double()};
}

template <class T>
T one_of(const Json& o, const std::string& key, const std::map<std::string, T>& choices) {
  if (const auto found = choices.find(o[key].as_string()); found != choices.end()) return found->second;
  std::string names;
  for (const auto& [name, value] : choices) names += (names.empty() ? "" : ", ") + name;
  throw std::runtime_error(key + ": " + names + " 가운데 하나를 적는다: " + o[key].as_string());
}
}  // namespace

#define N(key) o[key].as_double()
#define B(key) o[key].as_bool()
#define MADE(Type, usual, ...) \
  { srf_engine::yaml::parse(usual), []([[maybe_unused]] const Json& o, std::uint32_t seed) -> std::unique_ptr<Solid> { return std::make_unique<Type>(__VA_ARGS__); } }

Generators library_generators() {
  return {
      {"desk", MADE(Desk, "{width: 2.0, depth: 0.8, color: [0.95, 0.95, 0.94]}", N("width"), N("depth"), color(o), seed)},
      {"arc_desk", MADE(ArcDesk, "{radius: 5.0, from_deg: 25, to_deg: 155, depth: 0.8}", N("radius"), N("from_deg"), N("to_deg"), N("depth"), seed)},
      {"table", MADE(Table, "{width: 2.8, depth: 1.2}", N("width"), N("depth"), seed)},
      {"bench", MADE(Bench, "{length: 1.6, depth: 0.24}", N("length"), N("depth"), seed)},
      {"chair", MADE(Chair, "{radius: 0.18, seat_height: 0.45}", N("radius"), N("seat_height"), seed)},
      {"office_chair", MADE(OfficeChair, "{seat_height: 0.45, piece: whole}", N("seat_height"), seed, (one_of<OfficeChair::Piece>(o, "piece", {{"whole", OfficeChair::Piece::Whole}, {"base", OfficeChair::Piece::Base}, {"seat", OfficeChair::Piece::Seat}, {"caster", OfficeChair::Piece::Caster}, {"wheel", OfficeChair::Piece::Wheel}})))},
      {"cabinet", MADE(Cabinet, "{width: 0.6, depth: 1.0, height: 1.0}", N("width"), N("depth"), N("height"), seed)},
      {"bookshelf", MADE(Bookshelf, "{width: 0.4, depth: 0.8, height: 1.8}", N("width"), N("depth"), N("height"), seed)},
      {"pedestal", MADE(Pedestal, "{}", seed)},
      {"reception_counter", MADE(ReceptionCounter, "{length: 3.0, depth: 0.6}", N("length"), N("depth"), seed)},
      {"laptop", MADE(Laptop, "{}", 0.0, seed)},
      {"monitor", MADE(Monitor, "{}", 0.0, seed)},
      {"desk_lamp", MADE(DeskLamp, "{}", 0.0, seed)},
      {"planter", MADE(Planter, "{radius: 0.2, height: 0.5}", N("radius"), N("height"), seed)},
      {"potted_plant", MADE(PottedPlant, "{scale: 1.0}", N("scale"), seed)},
      {"crate", MADE(Crate, "{side: 0.45, height: 0.4}", N("side"), N("height"), seed)},
      {"barrel", MADE(Barrel, "{radius: 0.3, height: 1.1}", N("radius"), N("height"), seed)},
      {"stool", MADE(Stool, "{radius: 0.2, height: 0.45}", N("radius"), N("height"), seed, true)},
      {"rug", MADE(Rug, "{length: 1.6, width: 1.0, wavy: false, floor_x: 0.0, floor_y: 0.0}", N("length"), N("width"), N("floor_x"), N("floor_y"), seed, B("wavy"))},
      {"litter", MADE(Litter, "{spread: 0.8}", N("spread"), seed)},
      {"floor_outlet", MADE(FloorOutlet, "{target_x: 0.8, target_y: 0.0, desk_height: 0.75}", N("target_x"), N("target_y"), N("desk_height"), seed)},
      {"floor_damage", MADE(FloorDamage, "{size: 0.8}", N("size"), seed)},
      {"olive_tree", MADE(OliveTree, "{}", seed)},
      {"forklift", MADE(Forklift, "{width: 1.1, height: 0}", N("width"), N("height"), seed)},
      {"forklift_forks", MADE(ForkliftForks, "{length: 0, spread: 0}", N("length"), N("spread"), seed)},
      {"forklift_wheel", MADE(ForkliftWheel, "{radius: 0.228, width: 0.15}", N("radius"), N("width"))},
      {"conveyor", MADE(Conveyor, "{length: 0, width: 0, height: 0.86}", N("length"), N("width"), N("height"), seed)},
      {"conveyor_belt", MADE(ConveyorBelt, "{length: 0, width: 0, speed: 0.35, recycle: false}", N("length"), N("width"), N("speed"), B("recycle"), seed)},
      {"worker", MADE(Worker, "{piece: body, task: any}", (one_of<Worker::Piece>(o, "piece", {{"body", Worker::Piece::Body}, {"thigh", Worker::Piece::Thigh}, {"shin", Worker::Piece::Shin}, {"arm", Worker::Piece::Arm}})), one_of<Worker::Task>(o, "task", {{"stand", Worker::Task::Stand}, {"sort", Worker::Task::Sort}, {"step", Worker::Task::Step}, {"any", Worker::Task::Any}}), seed)},
      {"jumbo_bag", MADE(JumboBag, "{side: 0.95, height: 0.9}", N("side"), N("height"), seed)},
      {"pallet", MADE(Pallet, "{length: 1.1, width: 1.1}", N("length"), N("width"), seed)},
      {"box_stack", MADE(BoxStack, "{length: 1.08, width: 0.96, box_height: 0.31, levels: 2}", N("length"), N("width"), N("box_height"), static_cast<int>(N("levels")), seed)},
      {"bale", MADE(Bale, "{material: cardboard, side: 1.1, height: 1.1}", (one_of<Bale::Material>(o, "material", {{"cardboard", Bale::Material::Cardboard}, {"pet", Bale::Material::Pet}, {"can", Bale::Material::Can}})), N("side"), N("height"), seed)},
      {"steel_column", MADE(SteelColumn, "{width: 0.35, height: 6.0}", N("width"), N("height"), seed)},
      {"bollard", MADE(Bollard, "{radius: 0.057, height: 0.9}", N("radius"), N("height"), seed)},
      {"roller_shutter", MADE(RollerShutter, "{width: 2.5, height: 3.5, open: 0.0}", N("width"), N("height"), N("open"), seed)},
      {"sign", MADE(Sign, "{image: exit, width: 1.2, hang: 0.0}", o["image"].as_string(), N("width"), N("hang"), seed)},
      {"hopper", MADE(Hopper, "{side: 1.2, height: 2.1}", N("side"), N("height"), seed)},
      {"baler", MADE(Baler, "{side: 2.5, height: 3.0}", N("side"), N("height"), seed)},
      {"wheelie_bin", MADE(WheelieBin, "{label: plastic, width: 1.1, depth: 0.95, height: 1.15, piece: body}", o["label"].as_string(), N("width"), N("depth"), N("height"), (one_of<WheelieBin::Piece>(o, "piece", {{"body", WheelieBin::Piece::Body}, {"lid", WheelieBin::Piece::Lid}})), seed)},
      {"sorting_basket", MADE(SortingBasket, "{length: 0.4, width: 0.3, height: 0.15, color: [0.05, 0.16, 0.42]}", N("length"), N("width"), N("height"), color(o), seed)},
      {"mesh_cage", MADE(MeshCage, "{length: 1.2, width: 1.0, height: 1.6}", N("length"), N("width"), N("height"), seed)},
      {"workbench", MADE(Workbench, "{depth: 0.7, width: 1.4, height: 0.9}", N("depth"), N("width"), N("height"), seed)},
      {"fire_extinguisher", MADE(FireExtinguisher, "{}", seed)},
      {"door", MADE(Door, "{width: 0.95, height: 2.1, wall_thickness: 0.12}", N("width"), N("height"), N("wall_thickness"), seed)},
      {"wall_segment", MADE(WallSegment, "{length: 3.0, thickness: 0.12, height: 2.6, color: [0.85, 0.84, 0.8]}", N("length"), N("thickness"), N("height"), color(o), seed)},
      {"window_wall", MADE(WindowWall, "{length: 4.0, level: 2.9}", N("length"), N("level"), seed)},
      {"glass_partition", MADE(GlassPartition, "{length: 4.0, level: 2.6}", N("length"), N("level"), seed)},
      {"mural_wall", MADE(MuralWall, "{length: 4.0, level: 2.9}", N("length"), N("level"), seed)},
      {"white_column", MADE(WhiteColumn, "{level: 2.9}", N("level"), seed)},
      {"pillar", MADE(Pillar, "{radius: 0.25, height: 2.6}", N("radius"), N("height"), seed)},
      {"partition", MADE(Partition, "{length: 1.6}", N("length"), seed)},
      {"poster_partition", MADE(PosterPartition, "{length: 2.4, height: 1.6}", N("length"), N("height"), seed)},
      {"slat_partition", MADE(SlatPartition, "{length: 2.0, height: 1.6}", N("length"), N("height"), seed)},
      {"brick_wall", MADE(BrickWall, "{length: 2.4, thickness: 0.2, height: 1.2}", N("length"), N("thickness"), N("height"), seed)},
      {"step_platform", MADE(StepPlatform, "{width: 4.0, depth: 2.4, height: 0.45}", N("width"), N("depth"), N("height"), seed)},
      {"gabion", MADE(Gabion, "{length: 1.8, depth: 0.5, height: 0.9}", N("length"), N("depth"), N("height"), seed)},
      {"acoustic_ceiling", MADE(AcousticCeiling, "{width: 4.0, depth: 3.0, level: 2.9}", N("width"), N("depth"), N("level"), seed)},
      {"ceiling_grid", MADE(CeilingGrid, "{width: 4.0, depth: 3.0, level: 2.9}", N("width"), N("depth"), N("level"), seed)},
      {"ceiling_light", MADE(CeilingLight, "{level: 2.9}", N("level"), seed)},
      {"ceiling_diffuser", MADE(CeilingDiffuser, "{level: 2.9}", N("level"), seed)},
      {"ceiling_speaker", MADE(CeilingSpeaker, "{level: 2.9}", N("level"), seed)},
      {"smoke_detector", MADE(SmokeDetector, "{level: 2.9}", N("level"), seed)},
      {"sprinkler", MADE(Sprinkler, "{level: 2.9}", N("level"), seed)},
      {"exit_sign", MADE(ExitSign, "{level: 2.7}", N("level"), seed)},
      {"pendant_light", MADE(PendantLight, "{length: 1.6, level: 2.9, hang: 0.8}", N("length"), N("level"), N("hang"), seed)},
      {"parquet_floor", MADE(ParquetFloor, "{width: 4.0, depth: 3.0}", N("width"), N("depth"), seed)},
      {"carpet_floor", MADE(CarpetFloor, "{width: 3.0, depth: 3.0}", N("width"), N("depth"), seed)},
      {"floor_tape", MADE(FloorTape, "{width: 2.4, depth: 2.0}", N("width"), N("depth"), seed)},
      {"wavy_floor", MADE(WavyFloor, "{width: 3.0, depth: 3.0, texture: parquet, texture_size: 1.2}", N("width"), N("depth"), o["texture"].as_string(), N("texture_size"), 0.0, 0.0, seed)},
      {"gable_house", MADE(GableHouse, "{width: 2.0, depth: 1.6, wall_height: 1.2, rise: 0.6}", N("width"), N("depth"), N("wall_height"), N("rise"), seed)},
      {"tower_block", MADE(TowerBlock, "{width: 1.8, depth: 1.8, height: 5.0}", N("width"), N("depth"), N("height"), seed)},
      {"shop_block", MADE(ShopBlock, "{width: 1.4, depth: 1.8, height: 0.9}", N("width"), N("depth"), N("height"), seed)},
      {"water_tank", MADE(WaterTank, "{radius: 0.5, height: 1.2}", N("radius"), N("height"), seed)},
      {"street_lamp", MADE(StreetLamp, "{height: 1.6}", N("height"), seed)},
      {"hedge", MADE(Hedge, "{length: 3.0, height: 0.4, thickness: 0.1}", N("length"), N("height"), N("thickness"), seed)},
      {"town_ground", MADE(TownGround, "{width: 12.0, depth: 12.0}", N("width"), N("depth"), seed)},
      {"grass_hill", MADE(GrassHill, "{radius: 0.3, height: 0.12}", N("radius"), N("height"), seed)},
      {"ramp", MADE(Ramp, "{length: 0.6, width: 0.4, height: 0.1}", N("length"), N("width"), N("height"), seed)},
      {"striped_pillar", MADE(StripedPillar, "{radius: 0.08, height: 0.5}", N("radius"), N("height"), seed)},
      {"coca_cola_can", MADE(CocaColaCan, "{crushed: false, brand: true}", B("crushed"), seed, B("brand"))},
      {"pokemon_soda_bottle", MADE(PokemonSodaBottle, "{label: true, crushed: false, fill: 0.0, brand: true}", !B("label"), B("crushed"), N("fill"), seed, B("brand"))},
      {"emong_carton", MADE(EmongCarton, "{flavor: choco, crushed: false, brand: true}", (one_of<EmongCarton::Flavor>(o, "flavor", {{"choco", EmongCarton::Flavor::Choco}, {"matcha", EmongCarton::Flavor::Matcha}})), B("crushed"), seed, B("brand"))},
      {"cardboard_box", MADE(CardboardBox, "{crushed: false}", seed, B("crushed"))},
      {"recycling_bin", MADE(RecyclingBin, "{tag_id: 30}", static_cast<int>(N("tag_id")), seed)},
      {"acrylic_wall", MADE(AcrylicWall, "{length: 0.6, height: 0.3, thickness: 0.012}", N("length"), N("height"), N("thickness"), seed)},
      {"maze_pillar", MADE(MazePillar, "{type: connector, size: 0.04, height: 0.305}", (one_of<MazePillar::Kind>(o, "type", {{"connector", MazePillar::Kind::Connector}, {"profile", MazePillar::Kind::Profile}})), N("size"), N("height"), seed)},
  };
}

}  // namespace srf_simulator
