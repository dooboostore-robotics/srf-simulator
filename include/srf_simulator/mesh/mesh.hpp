#pragma once
// 화면용 삼각형 메시 (지역 좌표, m) 와 그것을 만드는 생성기들. 굴곡 있는 실제 물체 (의자 · 책상 · 화분 · 관 …) 를 상자 · 원기둥 조합 대신 이것으로 그린다.
//   충돌 (물리) 은 대개 단순한 모양 (상자 · 캡슐) 을 따로 둔다 (실제 로봇의 visual / collision 과 같다). 메시로 부딪히면 그것을 감싸는 볼록한 모양이다.
//   uv 는 m 단위 (그리는 쪽이 texture_size 로 나눈다).
#include <array>
#include <functional>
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
  [[nodiscard]] double volume() const;  // 닫힌 메시의 부피 (m³)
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
// 둘레에 그림 한 장을 감는 기둥 옆면 (캔 · 병 몸통): 아래면 z = 0 ~ 윗면 z = height. 그림 좌표는 0..1 (Surface 크기 1 로 쓴다):
//   u = 한 바퀴 (+x 에서 시작해 반시계 — 밖에서 보면 왼쪽 → 오른쪽), v = 위 0 → 아래 1. 옆면만 (윗면 · 아랫면은 lathe 로 따로 닫는다).
//   sides 가 8 이하면 각기둥 (5 = 5각 PET — 면마다 평평한 법선, 꼭짓점은 lathe(…, sides) 와 같은 각).
//   radius_scale (각 rad, 높이 비율 0 아래 ~ 1 위) → 반지름 배율: 찌그러진 모양 (비우면 곧은 기둥). 위아래 끝 (t = 0 · 1) 은 1 이어야 뚜껑 · 바닥과 이어진다
std::shared_ptr<const Mesh> wrapped_prism(double bottom_radius, double top_radius, double height, int sides = 32,
                                          const std::function<double(double, double)>& radius_scale = {});

// 접힌 자국 (구김선): 선분 a–b 에서 width 안의 점을 법선 반대쪽 (안으로) 으로 민다 — 선 위에서 depth, 멀어질수록 곧게 줄어 (V 자) 날카로운 접힘과
//   평평한 면이 생긴다 (종이팩 · 골판지 · 캔이 눌린 모양). a == b 면 점으로 눌린 자국 (각뿔). 지역 좌표 (m)
struct Crease {
  Vec3f a, b;
  double depth = 0.002, width = 0.01;
};
//   pin > 0: 판의 가장자리 (메시 넓은 두 축의 끝) 에서 pin 만큼 안쪽까지는 덜 민다 — 판 가장자리가 옆 판과 붙어 있는 것처럼
std::shared_ptr<const Mesh> creased(const Mesh& mesh, const std::vector<Crease>& creases, double pin = 0.0);
// 찌그러뜨린 사본: 점마다 seed 로 amount (m) 만큼 흔들고 법선을 다시 구한다 (구겨진 포장지 · 찌그러진 캔 · 깨진 조각)
std::shared_ptr<const Mesh> crumple(const Mesh& mesh, double amount, unsigned seed, double frequency = 8.0);  // frequency: 1 m 에 물결 수 (작은 물건은 크게)

// 면을 cell (m) 격자로 나눈 상자 (반폭 hx · hy · hz, 가운데가 원점): warped 로 휘게 할 바탕. 모서리는 날카롭다, 그림 좌표는 면의 왼쪽 아래에서 m
std::shared_ptr<const Mesh> grid_box(double hx, double hy, double hz, double cell);
// 점마다 map 으로 옮기고 법선을 다시 구한 사본
std::shared_ptr<const Mesh> warped(const Mesh& mesh, const std::function<Vec3f(Vec3f)>& map);

// 꼭짓점 법선을 면 법선의 평균으로 다시 구한다: 같은 자리의 꼭짓점 (이음매 · 조각난 삼각형) 은 지금 법선이 crease (rad) 안으로 비슷할 때만 이어
//   둥근 면은 매끄럽고 그보다 꺾인 모서리는 날카롭다. 자리 · 삼각형은 그대로 (깊이 · 광선이 안 바뀐다)
void smooth_normals(Mesh& mesh, double crease = 0.7);

// 단면 모양 도우미
std::vector<Vec2f> circle_section(double r, int segments = 16);
std::vector<Vec2f> rounded_rect_section(double half_w, double half_h, double r, int steps = 4);

// 경로 도우미: 3차 베지어 (n 조각) · 원호 (가운데, 반지름, 시작 · 끝 각 rad, 높이 z)
std::vector<Vec3f> bezier(Vec3f p0, Vec3f p1, Vec3f p2, Vec3f p3, int n = 24);
std::vector<Vec3f> arc(Vec3f center, double radius, double from, double to, int n = 48);

}  // namespace srf_simulator
