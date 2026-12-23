#include "srf_simulator/objects/floor_tape/floor_tape.hpp"

#include <algorithm>

#include "srf_simulator/objects/solid/variation.hpp"

namespace srf_simulator {

FloorTape::FloorTape(double width, double depth, unsigned seed, double strip, int style, int lines) : Solid(make_parts(width, depth, seed, strip, style, lines), 0) {
  contact_shadow_ = ContactShadow::None;
}

// seed 마다: 색 (올리브 · 노랑 · 빨강 · 흰색) · 띠 모양 (끊이지 않는 띠 · 긴 토막 띠 · 빗금 경고 띠 (hazard 그림)).
//   토막 띠는 한 변마다 0.2 m 토막 + 0.1 m 틈
std::vector<SolidPart> FloorTape::make_parts(double width, double depth, unsigned seed, double strip, int style_choice, int lines_choice) {
  Variation v(seed);
  const int style = style_choice >= 0 ? style_choice : v.pick(3);  // 0 끊이지 않음 · 1 토막 · 2 빗금 (경고)
  const Color color = style == 2 ? Color{1.0, 1.0, 1.0} : std::array<Color, 4>{Color{0.46, 0.45, 0.38}, Color{0.85, 0.7, 0.15}, Color{0.7, 0.15, 0.12}, Color{0.9, 0.9, 0.88}}[static_cast<std::size_t>(v.pick(4))];
  const auto shaded = v.shade(color, 0.03);
  const double z0 = 0.0006, h = 0.0008;  // 두께 0.8 mm, 윗면 1 mm
  const double dash = v.chance(0.5) ? 0.2 : 0.35, gap = dash / 2.0;  // 토막 길이 (seed)
  const bool double_line = lines_choice >= 0 ? lines_choice == 2 : v.chance(0.5);  // 두 줄 (나란히 한 줄 더, 안쪽 2.5 띠 폭)
  std::vector<SolidPart> parts;
  // 한 변 (길이 len, 중심 cx · cy 에서 x 또는 y 방향) 을 띠로 깐다
  const auto side = [&](double cx, double cy, double len, bool along_x) {
    const auto piece = [&](double c, double l) {
      const double sx = along_x ? l : strip, sy = along_x ? strip : l;
      const double px = along_x ? cx + c : cx, py = along_x ? cy : cy + c;  // c = 변 가운데에서 떨어진 자리
      SolidPart part = box(px, py, sx / 2.0, sy / 2.0, z0, h, shaded, false);
      part.sensed = false;  // 그리기만
      if (style == 2) part.surface = Surface{"hazard.png", 0.3, 0.0, 1.0, 1.0, roughness::kPlastic};  // 빗금 그림 (데칼처럼 한 번 붙는다)
      parts.push_back(part);
    };
    if (style != 1) {
      piece(0.0, len);
      return;
    }
    for (double s = -len / 2.0; s < len / 2.0 - 1e-9; s += dash + gap) {
      const double e = std::min(s + dash, len / 2.0);
      piece((s + e) / 2.0, e - s);
    }
  };
  side(width / 2.0, 0.0, width, true);
  side(width / 2.0, depth, width, true);
  side(0.0, depth / 2.0, depth, false);
  side(width, depth / 2.0, depth, false);
  if (double_line) {  // 안쪽 줄: 바깥 줄에서 2.5 띠 폭만큼 들어온다 (토막 띠도 같은 자리)
    const double in = 2.5 * strip;
    side(width / 2.0, in, width - 2 * in, true);
    side(width / 2.0, depth - in, width - 2 * in, true);
    side(in, depth / 2.0, depth - 2 * in, false);
    side(width - in, depth / 2.0, depth - 2 * in, false);
  }
  return parts;
}

}  // namespace srf_simulator
