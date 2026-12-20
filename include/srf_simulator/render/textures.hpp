#pragma once

// 텍스처: 실제 사진 · 재질 그림에서 만든 이미지. 이름 = <접두사>/<경로> (예: photo/coca-cola-250ml/can_wrap).
//   접두사마다 폴더 · 확장자를 앱 (월드) 이 set_root 로 알린다 (recycling-ws: photo → simulator/assets/photos, .png).
//   이름으로 한 번 읽고 캐시한다 (스레드 안전). 모르는 이름 · 없는 파일은 분홍 (바로 알아챈다).
#include <memory>
#include <string>

#include "srf_simulator/render/scene_renderer.hpp"

class QImage;

namespace srf_simulator::textures {

// 접두사 (예: "photo") → 그림 폴더 · 확장자 (예: ".png"). 같은 접두사를 다시 부르면 바꾼다
void set_root(const std::string& prefix, const std::string& directory, const std::string& extension);

// 이름: <접두사>/<경로>  (예: photo/coca-cola-250ml/can_wrap → <폴더>/coca-cola-250ml/can_wrap.png), 또는 / 로 시작하는 파일 경로 그대로
std::shared_ptr<const render::Texture> get(const std::string& name);

// 같은 그림의 대비 k 배 사본 (RGB 를 평균 둘레로 k 배: k < 1 이면 흐려진다, 1 이면 get 과 같은 그림). 같은 (이름, k) 는 한 번만 만들어 공유한다
std::shared_ptr<const render::Texture> contrast(const std::string& name, float k);

// QImage → Texture (RGBA8).
std::shared_ptr<render::Texture> from_image(const QImage& image);

}  // namespace srf_simulator::textures
