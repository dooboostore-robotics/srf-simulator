#pragma once

// 노멀맵 · 거칠기의 식 한 벌: 로봇 카메라 (render/gpu_renderer.cpp) · 진실 창 (scene/gpu_scene_view.cpp, view/render/gpu_surface.cpp) 셰이더가 같이 쓴다.
//   #version 줄 바로 뒤에 붙인다 (GLSL 120 부터 된다 — 그림 읽기는 부르는 쪽이 한다). CPU 렌더러 (scene_renderer.cpp shade()) 도 같은 식이다 — 고치면 같이 고친다
namespace srf_simulator::render {

constexpr const char* kSurfaceGlsl = R"GLSL(
// 법선 n (단위, 보는 쪽) 을 노멀맵 값 texel (0..1) 로 기울인다. p · uv = 이 화소의 자리 · 그림 좌표.
//   접선을 따로 두지 않고 화면 미분에서 u · v 가 커지는 방향을 구한다 → 뒤집힌 · 되풀이되는 uv, 돌아간 물체에서도 맞다
vec3 bump(vec3 n, vec3 p, vec2 uv, vec3 texel) {
  vec3 dp1 = dFdx(p), dp2 = dFdy(p);
  vec2 d1 = dFdx(uv), d2 = dFdy(uv);
  vec3 a = cross(dp2, n), b = cross(n, dp1);
  vec3 along_u = a * d1.x + b * d2.x;
  vec3 along_v = a * d1.y + b * d2.y;
  float size = max(dot(along_u, along_u), dot(along_v, along_v));
  if (size <= 0.0) return n;  // 그림 좌표가 없는 면
  float k = sign(dot(dp1, a)) * inversesqrt(size);  // sign: 화면 행이 위로 가든 아래로 가든 (framebuffer 방향) 같게
  vec3 m = texel * 2.0 - 1.0;
  return normalize((along_u * m.x - along_v * m.y) * k + n * m.z);  // OpenGL 규약: 초록 = 그림 위쪽, v 는 그림 아래쪽으로 커진다
}
// 거칠기 0 (매끈: 반사가 좁고 밝다) ~ 1 (거칠다: 넓고 약하다) 로 재질의 반사 세기 · 날카로움을 바꾼다
void roughen(float rough, inout float specular, inout float shininess) {
  shininess = max(shininess * mix(1.6, 0.15, rough), 1.0);
  specular *= mix(1.4, 0.15, rough);
}
)GLSL";

}  // namespace srf_simulator::render
