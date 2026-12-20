// 사무기기 · 소품 (노트북 · 모니터 · 스탠드 · 화분 · 올리브 · 상자 · 드럼통 · 의자 · 러그 · 잡동사니 · 바닥 콘센트 · 바닥 손상) 이 seed 마다 모양이 실제로 다른지 — 8 seed 중 6 가지 이상
#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>

#include "srf_engine/msgs.hpp"
#include "srf_simulator/objects/barrel/barrel.hpp"
#include "srf_simulator/objects/crate/crate.hpp"
#include "srf_simulator/objects/desk_lamp/desk_lamp.hpp"
#include "srf_simulator/objects/floor_damage/floor_damage.hpp"
#include "srf_simulator/objects/floor_outlet/floor_outlet.hpp"
#include "srf_simulator/objects/laptop/laptop.hpp"
#include "srf_simulator/objects/litter/litter.hpp"
#include "srf_simulator/objects/monitor/monitor.hpp"
#include "srf_simulator/objects/olive_tree/olive_tree.hpp"
#include "srf_simulator/objects/planter/planter.hpp"
#include "srf_simulator/objects/potted_plant/potted_plant.hpp"
#include "srf_simulator/objects/rug/rug.hpp"
#include "srf_simulator/objects/stool/stool.hpp"
#include "test_framework.hpp"
#include "variation.hpp"

namespace {

using Made = std::unique_ptr<srf_simulator::WorldObject>;

// 발자국의 가장 먼 점 (원점에서 수평 거리): 보이는 부품의 점들을 자리 · 기울기대로 옮겨 잰다 (상자 모서리 8 개, 원기둥 · 구 · 캡슐은 둘레, 메시는 모든 점)
void reach_point(const srf_engine::msgs::Transform& t, double lx, double ly, double lz, double& reach) {
  const auto& q = t.rotation;
  // 쿼터니언 회전: p' = p + 2w (q × p) + 2 q × (q × p)
  const double cx = q.y * lz - q.z * ly, cy = q.z * lx - q.x * lz, cz = q.x * ly - q.y * lx;
  const double dx = q.y * cz - q.z * cy, dy = q.z * cx - q.x * cz;
  const double x = t.translation.x + lx + 2.0 * (q.w * cx + dx), y = t.translation.y + ly + 2.0 * (q.w * cy + dy);
  reach = std::max(reach, std::hypot(x, y));
}

double footprint_radius(const srf_simulator::WorldObject& object) {
  std::vector<srf_simulator::RobotVisual> visuals;
  object.visuals(visuals);
  double reach = 0.0;
  for (const auto& v : visuals) {
    if (v.decal) continue;
    if (v.mesh) {
      for (const auto& p : v.mesh->positions) reach_point(v.transform, p[0], p[1], p[2], reach);
    } else if (v.type == srf_simulator::RobotVisualType::Box) {
      for (int i = 0; i < 8; ++i) {
        reach_point(v.transform, (i & 1 ? 0.5 : -0.5) * v.size[0], (i & 2 ? 0.5 : -0.5) * v.size[1], (i & 4 ? 0.5 : -0.5) * v.size[2], reach);
      }
    } else {
      for (int i = 0; i < 16; ++i) {
        const double a = 2.0 * 3.14159265358979323846 * i / 16.0;
        reach_point(v.transform, v.radius * std::cos(a), v.radius * std::sin(a), 0.0, reach);
      }
    }
  }
  return reach;
}

}  // namespace

SRF_TEST(devices_look_different_by_seed) {
  using namespace srf_simulator;
  constexpr int kMin = 6, kSeeds = 8;
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<Laptop>(0.0, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<Monitor>(0.0, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<DeskLamp>(0.0, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<Planter>(0.2, 0.5, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<PottedPlant>(1.0, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<OliveTree>(s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<Crate>(0.45, 0.4, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<Barrel>(0.3, 1.1, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<Stool>(0.2, 0.45, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<Rug>(1.6, 1.0, 0.0, 0.0, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<Litter>(0.8, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<FloorOutlet>(0.8, 0.0, 0.75, s); }, kSeeds) >= kMin);
  CHECK(variation::distinct_looks([](unsigned s) -> Made { return std::make_unique<FloorDamage>(0.8, s); }, kSeeds) >= kMin);
}

// 생성자 인자로 정해지는 바닥 크기는 seed 가 ±5 % 이상 바꾸지 않는다 (발자국 바깥 반지름 상한 기준)
SRF_TEST(devices_footprint_stays_near_parameters) {
  using namespace srf_simulator;
  constexpr double kSlack = 0.05;
  const auto within = [&](double nominal, const std::function<Made(unsigned)>& make) {
    for (unsigned s = 0; s < 8; ++s) {
      const double r = footprint_radius(*make(s));
      CHECK(r <= nominal * (1.0 + kSlack) + 0.01);
    }
  };
  within(0.45 / 2.0 * std::sqrt(2.0), [](unsigned s) -> Made { return std::make_unique<Crate>(0.45, 0.4, s); });
  within(0.3, [](unsigned s) -> Made { return std::make_unique<Barrel>(0.3, 1.1, s); });
  within(0.2, [](unsigned s) -> Made { return std::make_unique<Stool>(0.2, 0.45, s); });
  within(std::hypot(0.8, 0.5), [](unsigned s) -> Made { return std::make_unique<Rug>(1.6, 1.0, 0.0, 0.0, s); });
  within(0.8, [](unsigned s) -> Made { return std::make_unique<FloorDamage>(0.8, s); });
}
