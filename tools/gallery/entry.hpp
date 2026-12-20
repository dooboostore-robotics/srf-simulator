#pragma once
// 갤러리 표의 한 줄: 이름, seed 로 만드는 식, 카메라 (거리 · 높이 · 바라보는 높이, m)
#include <functional>
#include <memory>
#include <vector>

#include "srf_simulator/world.hpp"

namespace gallery {

using Factory = std::function<std::unique_ptr<srf_simulator::WorldObject>(unsigned)>;

struct Entry {
  const char* name;
  Factory make;
  double distance;  // 카메라 거리 (m)
  double eye_z;     // 카메라 높이
  double look_z;    // 바라보는 높이
  double look_x = 0.0, look_y = 0.0;  // 바라보는 점의 x · y (물체 가운데가 원점에서 많이 벗어날 때: 호 책상)
};

// OBJ(Type, 생성자 인자…) — 인자 안에서 `seed` 를 쓴다
#define OBJ(Type, ...) [](unsigned seed) -> std::unique_ptr<srf_simulator::WorldObject> { return std::make_unique<srf_simulator::Type>(__VA_ARGS__); }

// 그룹마다 파일 하나 (gallery/<그룹>.cpp). 새 오브젝트는 자기 그룹 파일에 한 줄 더한다
void add_furniture(std::vector<Entry>& out);  // 책상 · 의자 · 수납 · 접수대
void add_devices(std::vector<Entry>& out);    // 노트북 · 모니터 · 스탠드 · 화분 · 상자 · 러그 · 바닥 소품
void add_building(std::vector<Entry>& out);   // 문 · 벽 · 칸막이 · 기둥 · 천장 · 바닥
void add_town(std::vector<Entry>& out);       // 집 · 빌딩 · 가로등 · 울타리 · 열기구 · 언덕 · 경사로
void add_items(std::vector<Entry>& out);      // 캔 · 페트병 · 종이팩 · 골판지 상자 · 수거함 · 미로 부품

}  // namespace gallery
