#pragma once
// SimulatorView 가 한 프레임의 장면을 GPU 로 넘기는 정점 묶음 (Qt 의 비공개 헤더에 기대지 않는 순수 자료).
//   batches: 조명을 받는 면, 표면 그림 (파일 경로) 마다 하나 (빈 이름 = 그림 없음). normal 이 0 이면 조명 없이 색 그대로 (바닥 등)
//   lines · points: 색 그대로
#include <QMatrix4x4>
#include <QVector3D>

#include <map>
#include <string>
#include <vector>

namespace srf_simulator {

struct GpuVertex {
  float x, y, z;
  float nx, ny, nz;
  float r, g, b, a;
  float u, v;       // 그림 좌표 (되풀이: 1 이 그림 한 장)
  float gloss;      // 반사광 0 ~ 1
  float emission;   // 스스로 빛남 0 ~ 1
  float metallic;   // 금속성 0 ~ 1
};

// 점광원 하나 (셰이더로 넘긴다): 자리 · 닿는 거리 · 색 × 밝기
struct GpuLight {
  float x, y, z, range;
  float r, g, b, unused;
};
inline constexpr int kMaxGpuLights = 32;

struct GpuScene {
  std::map<std::string, std::vector<GpuVertex>> batches;
  std::map<std::string, std::vector<GpuVertex>> decals;  // 곱해 그리는 판 (접촉 그림자): 불투명한 것 다음에 그린다
  std::vector<GpuVertex> lines;
  std::vector<GpuVertex> points;
  std::vector<GpuLight> lights;  // 눈에서 가까운 것부터 kMaxGpuLights 개까지
  QMatrix4x4 matrix;  // 투영 × 시점 (OpenGL 규약: 클립 z ∈ [-1, 1]). 그리는 쪽이 RHI 별 보정을 곱한다
  QVector3D eye;
};

}  // namespace srf_simulator
