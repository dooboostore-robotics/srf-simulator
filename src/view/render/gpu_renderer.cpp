#include "srf_simulator/view/render/gpu_renderer.hpp"

#include <QImage>
#include <QRect>
#include <QWidget>

#ifdef SRF_SIMULATOR_GPU
#include <QByteArray>
#include <QVector2D>

#include <algorithm>
#include <cmath>

#include "gpu_scene.hpp"
#include "gpu_surface.hpp"
#include "srf_engine/math.hpp"
#endif

namespace srf_simulator {

#ifdef SRF_SIMULATOR_GPU

struct GpuRenderer::Impl {
  GpuScene scene;
  GpuSurface* surface = nullptr;  // 부모 위젯의 자식 (부모가 지우지만 먼저 버릴 때는 아래서 deleteLater)
};

GpuRenderer::GpuRenderer() : impl_(std::make_unique<Impl>()) {}

std::unique_ptr<GpuRenderer> GpuRenderer::create(QWidget* parent) {
  if (qgetenv("SRF_SIM_RENDER").toLower() == "cpu") return nullptr;  // 사용자가 CPU 를 골랐다
  std::unique_ptr<GpuRenderer> renderer(new GpuRenderer());
  renderer->impl_->surface = new GpuSurface(renderer->impl_->scene, parent);
  connect(renderer->impl_->surface, &QRhiWidget::renderFailed, renderer.get(), &GpuRenderer::failed);
  connect(renderer->impl_->surface, &QRhiWidget::frameSubmitted, renderer.get(), &GpuRenderer::frame_submitted);
  renderer->impl_->surface->show();
  return renderer;
}

GpuRenderer::~GpuRenderer() {
  if (impl_ && impl_->surface != nullptr) {
    impl_->surface->hide();
    impl_->surface->deleteLater();
  }
}

void GpuRenderer::update() { impl_->surface->update(); }
void GpuRenderer::set_geometry(const QRect& rect) { impl_->surface->setGeometry(rect); }
QImage GpuRenderer::grab() { return impl_->surface->grabFramebuffer(); }

void GpuRenderer::build(const OrbitCamera& camera, const Scene& scene_in, const SimulatorSnapshot* snapshot, bool show_scan) {
  constexpr double kPi = 3.14159265358979323846;
  GpuScene& scene = impl_->scene;
  for (auto& [texture, vertices] : scene.batches) vertices.clear();
  for (auto& [texture, vertices] : scene.decals) vertices.clear();  // 그림별 버퍼는 남겨 둔다 (다음 프레임에 다시 쓴다)
  scene.lines.clear();
  scene.points.clear();
  scene.matrix = camera.matrix();
  scene.eye = camera.eye();
  const auto vertex = [](const QVector3D& p, const QVector3D& n, const QColor& c, QVector2D uv = {}, float gloss = 0.0F, float emission = 0.0F, float metallic = 0.0F) {
    return GpuVertex{p.x(), p.y(), p.z(), n.x(), n.y(), n.z(), static_cast<float>(c.redF()), static_cast<float>(c.greenF()),
                     static_cast<float>(c.blueF()), 1.0F, uv.x(), uv.y(), gloss, emission, metallic};
  };
  // 빛: 눈에서 가까운 것부터 kMaxGpuLights 개
  scene.lights.clear();
  if (snapshot != nullptr) {
    std::vector<const Light*> near;
    for (const auto& light : snapshot->lights) near.push_back(&light);
    const QVector3D eye = camera.eye();
    const auto distance = [&](const Light* l) {
      return (QVector3D(static_cast<float>(l->position.x), static_cast<float>(l->position.y), static_cast<float>(l->position.z)) - eye).lengthSquared();
    };
    std::sort(near.begin(), near.end(), [&](const Light* a, const Light* b) { return distance(a) < distance(b); });
    if (near.size() > static_cast<std::size_t>(kMaxGpuLights)) near.resize(kMaxGpuLights);
    for (const Light* l : near) {
      scene.lights.push_back(GpuLight{static_cast<float>(l->position.x), static_cast<float>(l->position.y), static_cast<float>(l->position.z),
                                      static_cast<float>(l->range), static_cast<float>(l->color[0] * l->intensity),
                                      static_cast<float>(l->color[1] * l->intensity), static_cast<float>(l->color[2] * l->intensity), 0.0F});
    }
  }
  auto& plain = scene.batches[std::string()];
  const auto line = [&](const QVector3D& a, const QVector3D& b, const QColor& color) {
    scene.lines.push_back(vertex(a, {}, color));
    scene.lines.push_back(vertex(b, {}, color));
  };
  const QColor floor_color(17, 21, 28);
  const auto over_floor = [&](const QColor& c) {  // 반투명 선을 바닥색 위에 미리 섞는다 (선은 불투명으로 그린다)
    const double a = c.alphaF();
    return QColor::fromRgbF(c.redF() * a + floor_color.redF() * (1.0 - a), c.greenF() * a + floor_color.greenF() * (1.0 - a),
                            c.blueF() * a + floor_color.blueF() * (1.0 - a));
  };

  // 바닥
  // 기본 바닥 · 격자는 지면보다 몇 mm 아래: 빈 월드에서는 보이고, 월드에 실제 바닥 (마루 · 카펫 …) 이 있으면 그 밑에 가린다
  constexpr float kFloor = 12.0F, kFloorZ = -0.006F, kGridZ = -0.003F;
  const QVector3D f0(-kFloor, -kFloor, kFloorZ), f1(kFloor, -kFloor, kFloorZ), f2(kFloor, kFloor, kFloorZ), f3(-kFloor, kFloor, kFloorZ);
  for (const auto* p : {&f0, &f1, &f2, &f0, &f2, &f3}) plain.push_back(vertex(*p, {}, floor_color));
  // 격자와 축
  constexpr double kStep = 0.5;
  constexpr int kHalf = 20;
  const float extent = static_cast<float>(kHalf * kStep);
  for (int i = -kHalf; i <= kHalf; ++i) {
    const float coordinate = static_cast<float>(i * kStep);
    const QColor color = over_floor(i % 2 == 0 ? QColor(70, 78, 92, 65) : QColor(55, 62, 74, 40));
    line({coordinate, -extent, kGridZ}, {coordinate, extent, kGridZ}, color);
    line({-extent, coordinate, kGridZ}, {extent, coordinate, kGridZ}, color);
  }
  line({-10.0F, 0.0F, kGridZ}, {10.0F, 0.0F, kGridZ}, over_floor(QColor(230, 90, 90, 140)));
  line({0.0F, -10.0F, kGridZ}, {0.0F, 10.0F, kGridZ}, over_floor(QColor(90, 220, 120, 140)));

  // 면 (벽 · 물체 · 로봇): 깊이 버퍼가 가리니 정렬하지 않는다. 법선은 점마다 (곡면) 또는 면의 방향
  for (const auto& face : scene_in.faces()) {
    const auto& pts = face.points;
    if (pts.size() < 3) continue;
    QVector3D flat = QVector3D::crossProduct(pts[1] - pts[0], pts[2] - pts[0]);
    flat.normalize();
    const bool smooth = face.normals.size() == pts.size();
    const bool textured = !face.texture.empty() && face.uvs.size() == pts.size();
    auto& out = face.decal ? scene.decals[face.texture] : textured ? scene.batches[face.texture] : plain;
    const bool unlit = face.decal;  // 곱하는 판은 조명 없이 그림 그대로 (법선 0)
    const auto at = [&](std::size_t i) {
      if (unlit) return vertex(pts[i], {}, face.fill, textured ? face.uvs[i] : QVector2D(), 0.0F, 0.0F);
      return vertex(pts[i], smooth ? face.normals[i] : flat, face.fill, textured ? face.uvs[i] : QVector2D(), face.gloss, face.emission, face.metallic);
    };
    for (std::size_t i = 1; i + 1 < pts.size(); ++i) {
      out.push_back(at(0));
      out.push_back(at(i));
      out.push_back(at(i + 1));
    }
    if (face.outline.alpha() == 0 || face.decal) continue;  // 실제 물체 · 곡면: 윤곽 없음
    for (std::size_t i = 0; i < pts.size(); ++i) line(pts[i], pts[(i + 1) % pts.size()], face.outline);
  }

  // 메시 물체: 물체마다 회전을 한 번 구해 정점을 바로 옮긴다 (면 객체를 만들지 않는다)
  for (const auto& draw : scene_in.meshes()) {
    const Mesh& mesh = *draw.mesh;
    const bool textured = !draw.texture.empty() && mesh.uvs.size() == mesh.positions.size();
    auto& out = textured ? scene.batches[draw.texture] : plain;
    const auto& q = draw.transform.rotation;
    const auto& t = draw.transform.translation;
    // 회전 행렬 (행 우선)
    const double xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z, xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z, wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
    const float r[9] = {static_cast<float>(1 - 2 * (yy + zz)), static_cast<float>(2 * (xy - wz)), static_cast<float>(2 * (xz + wy)),
                        static_cast<float>(2 * (xy + wz)), static_cast<float>(1 - 2 * (xx + zz)), static_cast<float>(2 * (yz - wx)),
                        static_cast<float>(2 * (xz - wy)), static_cast<float>(2 * (yz + wx)), static_cast<float>(1 - 2 * (xx + yy))};
    const float tile = std::max(1e-3F, draw.texture_size);
    const float cr = static_cast<float>(draw.fill.redF()), cg = static_cast<float>(draw.fill.greenF()), cb = static_cast<float>(draw.fill.blueF());
    out.reserve(out.size() + mesh.indices.size());
    for (const std::uint32_t i : mesh.indices) {
      const auto& p = mesh.positions[i];
      const auto& n = mesh.normals[i];
      GpuVertex vtx{};
      vtx.x = r[0] * p[0] + r[1] * p[1] + r[2] * p[2] + static_cast<float>(t.x);
      vtx.y = r[3] * p[0] + r[4] * p[1] + r[5] * p[2] + static_cast<float>(t.y);
      vtx.z = r[6] * p[0] + r[7] * p[1] + r[8] * p[2] + static_cast<float>(t.z);
      vtx.nx = r[0] * n[0] + r[1] * n[1] + r[2] * n[2];
      vtx.ny = r[3] * n[0] + r[4] * n[1] + r[5] * n[2];
      vtx.nz = r[6] * n[0] + r[7] * n[1] + r[8] * n[2];
      vtx.r = cr, vtx.g = cg, vtx.b = cb, vtx.a = 1.0F;
      if (textured) vtx.u = mesh.uvs[i][0] / tile, vtx.v = mesh.uvs[i][1] / tile;
      vtx.gloss = draw.gloss;
      vtx.emission = draw.emission;
      vtx.metallic = draw.metallic;
      out.push_back(vtx);
    }
  }

  if (snapshot == nullptr) return;
  // 로봇 방향 화살표
  const srf_engine::msgs::Transform base{{snapshot->robot_pose.x, snapshot->robot_pose.y, 0.0}, srf_engine::math::from_yaw(snapshot->robot_pose.theta)};
  const auto at = [&](double x, double y) {
    const auto p = srf_engine::math::apply(base, srf_engine::msgs::Vector3{x, y, 0.03});
    return QVector3D(static_cast<float>(p.x), static_cast<float>(p.y), 0.03F);
  };
  const QColor arrow(80, 235, 255);
  line(at(0.0, 0.0), at(0.45, 0.0), arrow);
  line(at(0.45, 0.0), at(0.32, 0.09), arrow);
  line(at(0.45, 0.0), at(0.32, -0.09), arrow);
  // 라이다 (진실)
  if (show_scan && !snapshot->scan_ranges.empty()) {
    const double increment = 2.0 * kPi / static_cast<double>(snapshot->scan_ranges.size());
    for (std::size_t i = 0; i < snapshot->scan_ranges.size(); ++i) {
      const float range = snapshot->scan_ranges[i];
      if (!std::isfinite(range)) continue;
      const double angle = snapshot->scan_pose.theta + static_cast<double>(i) * increment;
      scene.points.push_back(vertex({static_cast<float>(snapshot->scan_pose.x + range * std::cos(angle)),
                                     static_cast<float>(snapshot->scan_pose.y + range * std::sin(angle)), 0.132F},
                                    {}, QColor(255, 80, 80)));
    }
  }
}

#else  // GPU 없이 빌드: 만들 수 없다

struct GpuRenderer::Impl {};
GpuRenderer::GpuRenderer() = default;
std::unique_ptr<GpuRenderer> GpuRenderer::create(QWidget*) { return nullptr; }
GpuRenderer::~GpuRenderer() = default;
void GpuRenderer::build(const OrbitCamera&, const Scene&, const SimulatorSnapshot*, bool) {}
void GpuRenderer::update() {}
void GpuRenderer::set_geometry(const QRect&) {}
QImage GpuRenderer::grab() { return {}; }

#endif

}  // namespace srf_simulator
