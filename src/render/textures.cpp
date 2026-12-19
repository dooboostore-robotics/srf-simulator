#include "srf_simulator/render/textures.hpp"

#include <QImage>
#include <QString>

#include <cstring>
#include <map>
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

}  // namespace srf_simulator::textures
