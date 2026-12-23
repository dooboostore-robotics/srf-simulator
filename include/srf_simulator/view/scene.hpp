#pragma once

#include <QColor>
#include <QVector2D>
#include <QVector3D>

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_simulator/snapshot.hpp"
#include "srf_simulator/world.hpp"

namespace srf_simulator {

// 한 프레임에 그릴 볼록 다각형 면 하나 (벽 · 물체 · 로봇 조각을 상자 · 원기둥으로 쪼갠 것)
struct Face {
  std::vector<QVector3D> points;
  QColor fill;
  QColor outline;      // 투명 (alpha 0) 이면 윤곽을 긋지 않는다 (곡면 · 실제 물체)
  float depth = 0.0F;  // 눈에서 면 중심까지 거리² (CPU 렌더러가 먼 것부터 그린다)
  std::vector<QVector3D> normals;  // 점마다 법선 (곡면은 부드럽게). 비면 면의 방향
  std::vector<QVector2D> uvs;      // 점마다 그림 좌표 (= m / texture_size). texture 가 있을 때만
  std::string texture;             // 표면 그림 파일 경로 (비면 단색)
  float gloss = 0.0F;              // 반사광 0 ~ 1
  float emission = 0.0F;           // 스스로 빛남 0 ~ 1
  float metallic = 0.0F;           // 금속성 0 ~ 1
  bool decal = false;              // 곱해 그리기 (접촉 그림자)
};

// 천장 (overhead) 보이기: Auto = 카메라가 천장보다 높이 올라가 위에서 내려다보면 숨긴다 · Show = 늘 보인다 · Hide = 늘 숨긴다
enum class CeilingMode { Auto, Show, Hide };

// 월드의 벽과 스냅샷의 물체 · 로봇 모양을 면으로 모은다. 렌더러 (CPU · GPU) 는 이 면만 보고 그린다.
class Scene {
 public:
  explicit Scene(std::vector<Wall> walls) : walls_(std::move(walls)) {}

  void assemble(const SimulatorSnapshot* snapshot, const QVector3D& eye, CeilingMode ceiling = CeilingMode::Auto);
  [[nodiscard]] const std::vector<Face>& faces() const { return faces_; }

  // 메시 물체 (의자 · 책상 …): 삼각형이 많아 면으로 쪼개지 않고 그대로 둔다 — GPU 는 바로 정점으로 옮기고, CPU 는 mesh_faces() 로 면을 받는다
  struct MeshDraw {
    std::shared_ptr<const Mesh> mesh;
    srf_engine::msgs::Transform transform;
    QColor fill;
    std::string texture;
    float texture_size = 1.0F, gloss = 0.0F, emission = 0.0F, metallic = 0.0F;
  };
  [[nodiscard]] const std::vector<MeshDraw>& meshes() const { return meshes_; }
  [[nodiscard]] std::vector<Face> mesh_faces() const;  // CPU 렌더러용 (느리다)

 private:
  // 면의 겉모습: 색 · 윤곽 · 그림 · 광택 · 금속성
  struct Look {
    QColor fill, outline;
    std::string texture;
    float texture_size = 1.0F, gloss = 0.0F, emission = 0.0F, metallic = 0.0F;
    bool decal = false;  // 곱해 그리기 (접촉 그림자)
  };
  Face& add_face(const std::vector<QVector3D>& points, const Look& look);
  void add_box(const srf_engine::msgs::Transform& transform, const std::array<double, 3>& size, const Look& look);
  void add_cylinder(const srf_engine::msgs::Transform& transform, double radius, double length, int segments, const Look& look);
  void add_sphere(const srf_engine::msgs::Transform& transform, double radius, int segments, const Look& look);
  void add_mesh(const srf_engine::msgs::Transform& transform, const Mesh& mesh, const Look& look);
  void add_decal(const srf_engine::msgs::Transform& transform, double size_x, double size_y, const Look& look);  // 바닥에 눕힌 판, 그림 좌표 0 ~ 1
  void add_capsule(const srf_engine::msgs::Transform& transform, double radius, double length, int segments, const Look& look);
  // 구 띠 (위도 from ~ to, 가운데가 z = center_z) — 구 · 캡슐 반구가 같이 쓴다
  void add_sphere_band(const srf_engine::msgs::Transform& transform, double radius, double center_z, double from, double to, int segments, int rings,
                       const Look& look);

  std::vector<Wall> walls_;
  std::vector<Face> faces_;
  std::vector<MeshDraw> meshes_;
  QVector3D eye_;
};

}  // namespace srf_simulator
