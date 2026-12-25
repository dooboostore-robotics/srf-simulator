#pragma once
// 갤러리 표의 한 줄: 물건 파일의 이름 (data/objects/<이름>.yaml), 카메라 (거리 · 높이 · 바라보는 높이, m)
#include <memory>
#include <vector>

#include "srf_simulator/world.hpp"

namespace gallery {

struct Entry {
  const char* name;
  double distance;  // 카메라 거리 (m)
  double eye_z;     // 카메라 높이
  double look_z;    // 바라보는 높이
  double look_x = 0.0, look_y = 0.0;  // 바라보는 점의 x · y (물체 가운데가 원점에서 많이 벗어날 때: 호 책상)

  // 파일의 generator 가 만든 것 그대로 (자리 · 물성은 안 얹었다). 열기구만 코드에서: 물리 몸이 없어 물건 파일이 없다
  [[nodiscard]] std::unique_ptr<srf_simulator::WorldObject> make(unsigned seed) const;
  [[nodiscard]] std::unique_ptr<srf_simulator::World> world(unsigned seed) const;  // 그 물건 하나와 안의 물건들 (지게차의 포크)
};

// 그룹마다 파일 하나 (gallery/<그룹>.cpp). 새 오브젝트는 물건 파일을 쓰고 자기 그룹 파일에 한 줄 더한다
void add_furniture(std::vector<Entry>& out);  // 책상 · 의자 · 수납 · 접수대
void add_devices(std::vector<Entry>& out);    // 노트북 · 모니터 · 스탠드 · 화분 · 상자 · 러그 · 바닥 소품
void add_building(std::vector<Entry>& out);   // 문 · 벽 · 칸막이 · 기둥 · 천장 · 바닥
void add_town(std::vector<Entry>& out);       // 집 · 빌딩 · 가로등 · 울타리 · 열기구 · 언덕 · 경사로
void add_items(std::vector<Entry>& out);      // 캔 · 페트병 · 종이팩 · 골판지 상자 · 수거함 · 미로 부품

}  // namespace gallery
