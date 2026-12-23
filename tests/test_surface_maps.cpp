// 노멀맵 · 거칠기 (render/surface_glsl.hpp, scene_renderer.cpp bump()): 굴곡의 방향, 하이라이트 너비, GPU = CPU, 깊이 · 번호는 그대로, 재질이 들어오는 길
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "gallery/entry.hpp"
#include "srf_simulator/objects/solid/solid.hpp"
#include "srf_simulator/render/gpu_renderer.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "test_framework.hpp"

namespace {
using namespace srf_simulator;
using render::Vec3;

// 화소마다 color(x, y) (0..1, y 는 그림 위쪽이 +) 를 담은 n × n 그림. x · y = 그림 가운데에서 −1 ~ 1
template <class F>
std::shared_ptr<const render::Texture> image(int n, F color) {
  auto t = std::make_shared<render::Texture>();
  t->width = t->height = n;
  for (int row = 0; row < n; ++row)
    for (int col = 0; col < n; ++col) {
      const std::array<double, 3> c = color((col + 0.5) / n * 2.0 - 1.0, 1.0 - (row + 0.5) / n * 2.0);
      for (const double v : c) t->rgba.push_back(static_cast<std::uint8_t>(std::lround(std::clamp(v, 0.0, 1.0) * 255.0)));
      t->rgba.push_back(255);
    }
  return t;
}
std::shared_ptr<const render::Texture> even(double v) {
  return image(2, [v](double, double) { return std::array<double, 3>{v, v, v}; });
}
// 가운데가 볼록한 노멀맵 (OpenGL 규약): 왼쪽 비탈은 왼쪽을, 위쪽 비탈은 위를 본다
std::shared_ptr<const render::Texture> dome() {
  return image(64, [](double x, double y) {
    const double r = std::hypot(x, y), k = r < 0.9 ? 0.7 : 0.0, nz = std::sqrt(1.0 - k * k * r * r);
    return std::array<double, 3>{0.5 + 0.5 * k * x, 0.5 + 0.5 * k * y, 0.5 + 0.5 * nz};
  });
}

// 1 m 판 (y = 0, 앞 = −y). mirror_u · mirror_v: 그림이 좌우 · 위아래로 뒤집힌 그림 좌표
std::shared_ptr<const render::Mesh> plate(bool mirror_u = false, bool mirror_v = false) {
  auto mesh = std::make_shared<render::Mesh>();
  const auto corner = [&](float x, float z) { return std::pair{render::F3{x, 0, z}, render::UV{mirror_u ? 0.5F - x : x + 0.5F, mirror_v ? z + 0.5F : 0.5F - z}}; };
  const auto a = corner(-0.5F, -0.5F), b = corner(0.5F, -0.5F), c = corner(0.5F, 0.5F), d = corner(-0.5F, 0.5F);
  const render::F3 n{0, -1, 0};
  mesh->add({a.first, b.first, c.first}, {n, n, n}, {a.second, b.second, c.second});
  mesh->add({a.first, c.first, d.first}, {n, n, n}, {a.second, c.second, d.second});
  mesh->finish();
  return mesh;
}

render::Instance instance(std::shared_ptr<const render::Mesh> mesh, const render::Pose& pose, const render::Material& material, int id = -1) {
  render::Instance out;
  out.mesh = std::move(mesh), out.pose = pose, out.material = material, out.id = id;
  return out;
}

render::Camera camera_at(Vec3 eye) {
  render::Camera camera;
  camera.width = 240, camera.height = 240;
  camera.set_fov(1.0);
  camera.world_from_optical = render::Pose::scale_free_look(eye, {0, 0, 0});
  return camera;
}

render::RenderOptions plain_options() {
  render::RenderOptions options;
  options.vignette = 0.0F;
  options.ids = true;
  return options;
}

// CPU 와 (있으면) GPU 로 그려 각각 check 에 넘긴다
template <class F>
void on_both(const render::Camera& camera, const std::vector<render::Instance>& scene, const render::Lighting& light, const render::RenderOptions& options, F check) {
  render::Frame cpu, gpu;
  render::render(camera, scene, light, cpu, options);
  check(cpu);
  if (render::render_camera(camera, scene, light, gpu, options) != "cpu") check(gpu);
}

int red(const render::Frame& f, int x, int y) { return f.rgb[static_cast<std::size_t>((y * f.width + x) * 3)]; }
}  // namespace

// 볼록한 무늬는 그림이 뒤집히든 되풀이되든 돌아가든, 앞에서 보든 뒤에서 보든 빛이 오는 쪽 비탈이 밝다
SRF_TEST(normal_map_bumps_are_bright_on_the_side_of_the_light) {
  struct Case {
    bool mirror_u, mirror_v;
    float repeat_u, repeat_v;
    double turn;  // 판을 앞 방향 둘레로 돌린 각
    double eye_y;
  };
  for (const Case& c : {Case{false, false, 1, 1, 0, -1}, Case{true, false, 1, 1, 0, -1}, Case{false, true, 1, 1, 0, -1}, Case{true, true, 3, 2, 0, -1}, Case{false, false, 2, 3, 0.6, -1},
                        Case{true, false, 2, 2, 2.5, -1}, Case{false, false, 1, 1, 0, 1}, Case{false, true, 2, 1, 1.1, 1}}) {
    render::Material material;
    material.color = {0.6F, 0.6F, 0.6F}, material.specular = 0.0F;
    material.normal_map = dome();
    material.uv_scale = {c.repeat_u, c.repeat_v};
    const auto pose = render::Pose::axis_angle({0, 1, 0}, c.turn);
    const auto camera = camera_at({0, c.eye_y, 0});
    for (const Vec3 from : {Vec3{-1, 0, 0}, Vec3{0, 0, 1}, Vec3{1, 0, 0}, Vec3{0, 0, -1}}) {  // 빛이 오는 쪽 (왼쪽 · 위 · 오른쪽 · 아래)
      render::Lighting light;
      light.key_direction = {-from.x, -c.eye_y, -from.z};  // 보는 쪽에서 비스듬히
      light.key = 0.8F, light.fill = 0.0F;
      light.sky = light.ground = {0.2F, 0.2F, 0.2F};
      on_both(camera, {instance(plate(c.mirror_u, c.mirror_v), pose, material)}, light, plain_options(), [&](const render::Frame& frame) {
        double lit = 0, shade = 0;
        int lit_n = 0, shade_n = 0;
        for (int y = 0; y < frame.height; ++y)
          for (int x = 0; x < frame.width; ++x) {
            const double z = frame.depth_mm[static_cast<std::size_t>(y * frame.width + x)] / 1000.0;
            if (z <= 0.0) continue;
            const Vec3 at = pose.inverse().apply(camera.world_from_optical.apply({(x + 0.5 - camera.cx) / camera.fx * z, (y + 0.5 - camera.cy) / camera.fy * z, z}));
            const double u = (at.x + 0.5) * c.repeat_u, v = (at.z + 0.5) * c.repeat_v;  // 볼록한 곳 하나 = 한 칸, 가운데가 정점
            const Vec3 offset = pose.rotate({u - std::floor(u) - 0.5, 0, v - std::floor(v) - 0.5});
            const double side = offset.x * from.x + offset.z * from.z, across = std::abs(offset.x * from.z - offset.z * from.x);
            if (across > 0.15) continue;
            if (side > 0.15 && side < 0.4) lit += red(frame, x, y), ++lit_n;
            if (side < -0.15 && side > -0.4) shade += red(frame, x, y), ++shade_n;
          }
        CHECK(lit_n > 500 && shade_n > 500);
        CHECK(lit / lit_n > shade / shade_n + 15.0);
      });
    }
  }
}

SRF_TEST(roughness_widens_the_highlight) {
  render::Lighting light;
  light.key_direction = {0, 1, 0}, light.key = 0.5F, light.fill = 0.0F;
  light.background = {0, 0, 0};
  const auto camera = camera_at({0, -1, 0});
  render::Material material = render::solid({0, 0, 0}, 0.4F, 100.0F);
  const auto width_and_peak = [&](const render::Material& m, bool gpu) {  // 가운데 줄에서 정점의 절반보다 밝은 화소 수
    render::Frame frame;
    if (gpu) render::render_camera(camera, {instance(plate(), {}, m)}, light, frame, plain_options());
    else render::render(camera, {instance(plate(), {}, m)}, light, frame, plain_options());
    int peak = 0, width = 0;
    for (int x = 0; x < frame.width; ++x) peak = std::max(peak, red(frame, x, 120));
    for (int x = 0; x < frame.width; ++x) width += red(frame, x, 120) * 2 > peak;
    return std::pair{width, peak};
  };
  for (const bool gpu : {false, true}) {
    const auto unset = width_and_peak(material, gpu);
    material.roughness = 0.0F;
    const auto smooth = width_and_peak(material, gpu);
    material.roughness = 1.0F;
    const auto rough = width_and_peak(material, gpu);
    CHECK(smooth.first < unset.first && unset.first < rough.first);
    CHECK(rough.first > smooth.first * 2);
    CHECK(smooth.second > unset.second && unset.second > rough.second * 3);
    // 숫자 하나 = 그 값만 있는 맵, 맵이 있으면 맵을 쓴다
    material.rough_map = even(1.0), material.roughness = 0.0F;
    CHECK(width_and_peak(material, gpu) == rough);
    material.rough_map = even(0.0), material.roughness.reset();
    CHECK(width_and_peak(material, gpu) == smooth);
    material.rough_map = nullptr;
  }
}

SRF_TEST(surface_maps_match_between_cpu_and_gpu_and_leave_depth_alone) {
  render::Material material;
  material.color = {0.5F, 0.4F, 0.35F}, material.specular = 0.4F, material.shininess = 40.0F;
  material.uv_scale = {3.0F, 3.0F};
  const auto bare = material;
  material.normal_map = dome();
  material.rough_map = image(64, [](double x, double y) { return std::array<double, 3>{0.5 + 0.4 * std::sin(6 * x) * std::cos(6 * y), 0, 0}; });
  const auto scene = [](const render::Material& m) {
    const auto tilted = render::Pose::rpy({0.1, 0, 0.05}, {0.5, 0.3, 0.8});
    return std::vector{instance(render::make_box(0.4, 0.3, 0.25), tilted, m, 1), instance(render::make_cylinder(0.12, 0.4), render::Pose::rpy({-0.35, 0, 0}, {0.4, 0.2, 0}), m, 2)};
  };
  const auto camera = camera_at({0.2, -1.1, 0.5});
  auto options = plain_options();
  render::Frame with, without, off;
  render::render(camera, scene(material), {}, with, options);
  render::render(camera, scene(bare), {}, without, options);
  CHECK(with.rgb != without.rgb);
  CHECK(with.depth_mm == without.depth_mm);
  CHECK(with.ids == without.ids);
  options.surface_maps = false;
  render::render(camera, scene(material), {}, off, options);
  CHECK(off.rgb == without.rgb);

  options.surface_maps = true;
  render::Frame gpu, gpu_without, gpu_off;
  if (render::render_camera(camera, scene(material), {}, gpu, options) == "cpu") return;  // GPU 가 없는 기계
  render::render_camera(camera, scene(bare), {}, gpu_without, options);
  CHECK(gpu.depth_mm == gpu_without.depth_mm);
  CHECK(gpu.ids == gpu_without.ids);
  options.surface_maps = false;
  render::render_camera(camera, scene(material), {}, gpu_off, options);
  CHECK(gpu_off.rgb == gpu_without.rgb);
  // 허용 오차: 평균 0.5 / 255, 3 넘게 다른 값 1 % (가장자리 화소 덮임 · 그림 보간 정밀도)
  double sum = 0;
  std::size_t far = 0;
  for (std::size_t i = 0; i < gpu.rgb.size(); ++i) {
    const int d = std::abs(gpu.rgb[i] - with.rgb[i]);
    sum += d, far += d > 3;
  }
  std::printf("  GPU - CPU: mean %.3f, > 3: %.3f %%\n", sum / static_cast<double>(gpu.rgb.size()), 100.0 * static_cast<double>(far) / static_cast<double>(gpu.rgb.size()));
  CHECK(sum / static_cast<double>(gpu.rgb.size()) < 0.5);
  CHECK(static_cast<double>(far) / static_cast<double>(gpu.rgb.size()) < 0.01);
}

// 물체의 표면 (Surface) → RobotVisual → 카메라 재질: 그림 옆의 맵이 붙고, 거칠기 숫자를 주면 거칠기 맵 대신 그 값
SRF_TEST(surface_maps_and_roughness_reach_the_camera_material) {
  const auto material = [](const Surface& surface) {
    const Solid solid({box(0, 0, 0.1, 0.1, 0, 0.1, {1, 1, 1}).with(surface)}, 0.0);
    std::vector<RobotVisual> visuals;
    solid.visuals(visuals);
    std::vector<render::Instance> instances;
    render::add_visual_instances(visuals, -1, instances);
    return instances.back().material;
  };
  Surface surface{"plastic_1", 0.3, 0.5};
  const auto mapped = material(surface);
  CHECK(mapped.normal_map && mapped.rough_map && !mapped.roughness);
  surface.roughness = 0.2;
  const auto fixed = material(surface);
  CHECK(fixed.normal_map && !fixed.rough_map && fixed.roughness == 0.2F);
}

// 제공하는 물체 전부 (갤러리 표 × seed 8): 그림 파일이 있고 (없으면 분홍으로 그려진다), 겉면마다 거칠기 (맵 또는 숫자) 가 있다
SRF_TEST(every_provided_object_has_its_images_and_a_roughness) {
  std::vector<gallery::Entry> entries;
  gallery::add_furniture(entries), gallery::add_devices(entries), gallery::add_building(entries), gallery::add_town(entries), gallery::add_items(entries);
  CHECK(entries.size() > 50);
  for (const auto& entry : entries) {
    bool images = true, rough = true;
    for (unsigned seed = 0; seed < 8; ++seed) {
      World world;
      auto* object = world.add(entry.make(seed), srf_engine::msgs::Pose2D{0.0, 0.0, 0.0});
      std::vector<RobotVisual> visuals;
      object->visuals(visuals);
      for (const auto& v : visuals) images = images && (v.texture.empty() || std::filesystem::exists(v.texture));
      std::vector<render::Instance> instances;
      render::add_visual_instances(visuals, -1, instances);
      for (const auto& i : instances) rough = rough && (i.material.blend == render::Blend::Multiply || i.material.rough_map || i.material.roughness);
    }
    if (!images || !rough) std::printf("  %s: %s\n", entry.name, images ? "거칠기 없음" : "그림 없음");
    CHECK(images && rough);
  }
}

// 둥근 면은 점마다 법선이 이어지고 (면마다 하나가 아니다), 꺾인 모서리는 날카롭게 남는다
SRF_TEST(round_surfaces_have_smooth_normals_and_edges_stay_sharp) {
  const auto ball = render::make_lumpy_sphere(0.2, 0.0, 0);
  for (std::size_t t = 0; t < ball->positions.size(); ++t)
    for (std::size_t k = 0; k < 3; ++k) {
      const auto &p = ball->positions[t][k], &n = ball->normals[t][k];
      CHECK(std::hypot(n.x - p.x / 0.2F, n.y - p.y / 0.2F, n.z - p.z / 0.2F) < 1e-3F);
    }
  // 삼각형이 따로 떨어진 원기둥 (STL 처럼): 옆면은 매끄럽고 뚜껑은 평평하다
  const auto can = render::make_cylinder(0.1, 0.3, 24);
  Mesh soup;
  for (const auto& tri : can->positions) {
    const auto &a = tri[0], &b = tri[1], &c = tri[2];
    const float ux = b.x - a.x, uy = b.y - a.y, uz = b.z - a.z, vx = c.x - a.x, vy = c.y - a.y, vz = c.z - a.z;
    std::array<float, 3> n{uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx};
    const float length = std::hypot(n[0], n[1], n[2]);
    for (auto& v : n) v /= length;
    for (const auto& p : tri) {
      soup.indices.push_back(static_cast<std::uint32_t>(soup.positions.size()));
      soup.positions.push_back({p.x, p.y, p.z});
      soup.normals.push_back(n);
    }
  }
  const auto flat = soup.normals;
  smooth_normals(soup);
  for (std::size_t i = 0; i < soup.positions.size(); ++i) {
    const auto &p = soup.positions[i], &n = soup.normals[i];
    if (std::abs(flat[i][2]) > 0.5F) CHECK(std::abs(n[2]) > 0.999F);
    else CHECK(std::hypot(n[0] - p[0] / 0.1F, n[1] - p[1] / 0.1F, n[2]) < 0.05F);
  }
}
