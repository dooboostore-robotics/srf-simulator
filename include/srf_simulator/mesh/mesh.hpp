#pragma once
// 화면용 삼각형 메시 (지역 좌표, m) 와 그것을 만드는 생성기들. 굴곡 있는 실제 물체 (의자 · 책상 · 화분 · 관 …) 를 상자 · 원기둥 조합 대신 이것으로 그린다.
//   충돌 (물리) 은 메시를 쓰지 않는다 — 물체가 따로 단순한 모양 (상자 · 캡슐) 을 둔다 (실제 로봇의 visual / collision 과 같다).
//   uv 는 m 단위 (그리는 쪽이 texture_size 로 나눈다).
#include <array>
#include <cstdint>
#include <memory>
#include <vector>

namespace srf_simulator {

struct Mesh {
  std::vector<std::array<float, 3>> positions;
  std::vector<std::array<float, 3>> normals;
  std::vector<std::array<float, 2>> uvs;
  std::vector<std::uint32_t> indices;  // 삼각형 셋씩

  void append(const Mesh& other);  // 다른 메시를 이어 붙인다
};

using Vec3f = std::array<double, 3>;
using Vec2f = std::array<double, 2>;

// 모서리 · 꼭짓점이 반지름 r 로 둥근 상자 (반폭 hx · hy · hz, 가운데가 원점). steps = 둥근 부분 조각 수
std::shared_ptr<const Mesh> rounded_box(double hx, double hy, double hz, double r, int steps = 4);

// 회전체: profile = (반지름, 높이) 점들을 아래에서 위로. z 축 둘레로 돌린다 (화분 · 갓 · 기둥 · 바퀴)
std::shared_ptr<const Mesh> lathe(const std::vector<Vec2f>& profile, int segments = 40);

// 단면 스윕: section (닫힌 2D 다각형, 반시계, 단면 좌표 x = 경로의 '옆', y = 경로의 '위' 방향) 을 path 를 따라 민다.
//   up = 단면 y 가 향할 기준 방향 (경로와 나란하지 않게). caps = 양끝을 막는다. 관 (원 단면) · 곡선 책상 판 (둥근 직사각형 단면) 등
std::shared_ptr<const Mesh> sweep(const std::vector<Vec3f>& path, const std::vector<Vec2f>& section, Vec3f up = {0, 0, 1}, bool caps = true);

// 울퉁불퉁한 구: 반지름을 seed 로 흔든다 (bumpiness = 반지름에 대한 비율, 0 = 매끈한 구). 구겨진 종이 · 돌 · 잎 덩어리
std::shared_ptr<const Mesh> lumpy_sphere(double radius, double bumpiness, unsigned seed, int rings = 10);
// 찌그러뜨린 사본: 점마다 seed 로 amount (m) 만큼 흔들고 법선을 다시 구한다 (구겨진 포장지 · 찌그러진 캔 · 깨진 조각)
std::shared_ptr<const Mesh> crumple(const Mesh& mesh, double amount, unsigned seed);

// 단면 모양 도우미
std::vector<Vec2f> circle_section(double r, int segments = 16);
std::vector<Vec2f> rounded_rect_section(double half_w, double half_h, double r, int steps = 4);

// 경로 도우미: 3차 베지어 (n 조각) · 원호 (가운데, 반지름, 시작 · 끝 각 rad, 높이 z)
std::vector<Vec3f> bezier(Vec3f p0, Vec3f p1, Vec3f p2, Vec3f p3, int n = 24);
std::vector<Vec3f> arc(Vec3f center, double radius, double from, double to, int n = 48);

}  // namespace srf_simulator
