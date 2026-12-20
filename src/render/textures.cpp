#include "srf_simulator/render/textures.hpp"

#include <QImage>
#include <QString>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <utility>
#include <mutex>
#include <string>

namespace srf_simulator::textures {

namespace {

struct Root {
  std::string directory, extension;
};
std::mutex& roots_mutex() {
  static std::mutex mutex;
  return mutex;
}
std::map<std::string, Root>& roots() {
  static std::map<std::string, Root> table;
  return table;
}

// <접두사>/<경로> → <접두사의 폴더>/<경로><확장자>. 없거나 모르는 이름은 분홍으로 보여 바로 알아챈다.
QImage make(const std::string& name) {
  if (!name.empty() && name.front() == '/') {  // 파일 경로 그대로 (물체 화면 조각 RobotVisual::texture)
    const QImage image(QString::fromStdString(name));
    if (!image.isNull()) return image.convertToFormat(QImage::Format_RGBA8888);
  }
  const auto slash = name.find('/');
  if (slash != std::string::npos) {
    Root root;
    {
      std::lock_guard<std::mutex> lock(roots_mutex());
      const auto found = roots().find(name.substr(0, slash));
      if (found != roots().end()) root = found->second;
    }
    if (!root.directory.empty()) {
      const QImage image(QString::fromStdString(root.directory + "/" + name.substr(slash + 1) + root.extension));
      if (!image.isNull()) return image.convertToFormat(QImage::Format_RGBA8888);
    }
  }
  QImage missing(8, 8, QImage::Format_RGBA8888);
  missing.fill(QColor(255, 0, 255));
  return missing;
}

}  // namespace

void set_root(const std::string& prefix, const std::string& directory, const std::string& extension) {
  std::lock_guard<std::mutex> lock(roots_mutex());
  roots()[prefix] = Root{directory, extension};
}

std::shared_ptr<render::Texture> from_image(const QImage& image) {
  const QImage rgba = image.convertToFormat(QImage::Format_RGBA8888);
  auto texture = std::make_shared<render::Texture>();
  texture->width = rgba.width();
  texture->height = rgba.height();
  texture->rgba.resize(static_cast<std::size_t>(rgba.width()) * static_cast<std::size_t>(rgba.height()) * 4);
  for (int y = 0; y < rgba.height(); ++y) {
    std::memcpy(&texture->rgba[static_cast<std::size_t>(y) * static_cast<std::size_t>(rgba.width()) * 4],
                rgba.constScanLine(y), static_cast<std::size_t>(rgba.width()) * 4);
  }
  return texture;
}

std::shared_ptr<const render::Texture> get(const std::string& name) {
  static std::mutex mutex;
  static std::map<std::string, std::shared_ptr<const render::Texture>> cache;
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (const auto found = cache.find(name); found != cache.end()) {
      return found->second;
    }
  }
  auto texture = from_image(make(name));  // 잠금 밖에서 읽는다 (느릴 수 있다)
  std::lock_guard<std::mutex> lock(mutex);
  return cache.emplace(name, std::move(texture)).first->second;
}

std::shared_ptr<const render::Texture> contrast(const std::string& name, float k) {
  if (k == 1.0F) return get(name);
  static std::mutex mutex;
  static std::map<std::pair<std::string, int>, std::shared_ptr<const render::Texture>> cache;
  const auto key = std::make_pair(name, static_cast<int>(std::lround(k * 10000.0F)));  // 대비는 1e-4 단위로 묶는다
  std::lock_guard<std::mutex> lock(mutex);
  if (const auto found = cache.find(key); found != cache.end()) return found->second;
  const auto source = get(name);
  auto out = std::make_shared<render::Texture>(*source);
  const std::size_t n = out->rgba.size() / 4;  // RGB 만 (알파는 그대로)
  if (n == 0) return cache.emplace(key, std::move(out)).first->second;
  double mean[3] = {0, 0, 0};
  for (std::size_t i = 0; i < n; ++i)
    for (std::size_t c = 0; c < 3; ++c) mean[c] += out->rgba[i * 4 + c];
  for (auto& m : mean) m /= static_cast<double>(n);
  for (std::size_t i = 0; i < n; ++i)
    for (std::size_t c = 0; c < 3; ++c) {
      auto& v = out->rgba[i * 4 + c];
      v = static_cast<std::uint8_t>(std::clamp(mean[c] + (v - mean[c]) * k, 0.0, 255.0));
    }
  return cache.emplace(key, std::move(out)).first->second;
}

}  // namespace srf_simulator::textures
