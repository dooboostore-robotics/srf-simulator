#include "gpu_surface.hpp"

#include <rhi/qrhi.h>
#include <rhi/qshaderbaker.h>

#include <QByteArray>
#include <QDebug>
#include <QImage>
#include <map>
#include <string>
#include <algorithm>
#include <array>
#include <cstring>

#include "srf_engine/util/i18n/text.hpp"
#include "../../render/surface_glsl.hpp"
#include "gpu_scene.hpp"

namespace srf_simulator {

namespace i18n = srf_engine::i18n;

namespace {

// 정점 하나: 위치 · 법선 · 색 · 그림 좌표 · 광택 · 스스로 빛남 · 금속성. 법선이 0 이면 조명 없이 색 그대로 (바닥 · 선 · 점)
constexpr const char* kVertexShader = R"(#version 440
layout(location = 0) in vec3 position;
layout(location = 1) in vec3 normal;
layout(location = 2) in vec4 color;
layout(location = 3) in vec2 uv;
layout(location = 4) in float gloss;
layout(location = 5) in float emission;
layout(location = 6) in float metallic;
layout(location = 0) out vec3 v_world;
layout(location = 1) out vec3 v_normal;
layout(location = 2) out vec4 v_color;
layout(location = 3) out vec2 v_uv;
layout(location = 4) out float v_gloss;
layout(location = 5) out float v_emission;
layout(location = 6) out float v_metallic;
layout(std140, binding = 0) uniform Ubuf { mat4 mvp; vec4 eye; vec4 sun_dir; vec4 sun_color; vec4 sky; vec4 ground; vec4 light_pos[32]; vec4 light_col[32]; };
out gl_PerVertex { vec4 gl_Position; float gl_PointSize; };
void main() {
  v_world = position;
  v_normal = normal;
  v_color = color;
  v_uv = uv;
  v_gloss = gloss;
  v_emission = emission;
  v_metallic = metallic;
  gl_Position = mvp * vec4(position, 1.0);
  gl_PointSize = 4.0;
}
)";

// 빛 계산은 선형 공간에서 (색 · 그림은 sRGB → 선형으로 바꿔 쓴다): 하늘 · 바닥 반사 (위가 밝은 주변광) + 창으로 드는 해 + 점광원들
//   (거리 제곱으로 약해지고 range 에서 0) · Blinn-Phong 반사광 + 스스로 빛남. 끝에 ACES 톤 매핑과 감마 (사진처럼 밝은 곳이 하얗게 날지 않게)
const std::string kFragmentShader = std::string("#version 440\n") + render::kSurfaceGlsl + R"(
layout(location = 0) in vec3 v_world;
layout(location = 1) in vec3 v_normal;
layout(location = 2) in vec4 v_color;
layout(location = 3) in vec2 v_uv;
layout(location = 4) in float v_gloss;
layout(location = 5) in float v_emission;
layout(location = 6) in float v_metallic;
layout(location = 0) out vec4 frag_color;
layout(std140, binding = 0) uniform Ubuf { mat4 mvp; vec4 eye; vec4 sun_dir; vec4 sun_color; vec4 sky; vec4 ground; vec4 light_pos[32]; vec4 light_col[32]; };
layout(binding = 1) uniform sampler2D tex;
layout(binding = 2) uniform sampler2D normal_tex;  // 미세 굴곡 (OpenGL 규약 노멀 맵, 없으면 평평)
layout(binding = 3) uniform sampler2D rough_tex;   // 거칠기 (없으면 0.5)
layout(binding = 4) uniform sampler2D metallic_tex;  // 금속성 (없으면 0). v_metallic 이 음수일 때 쓴다
vec3 to_linear(vec3 c) { return pow(max(c, vec3(0.0)), vec3(2.2)); }
vec3 aces(vec3 x) { return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0); }
void main() {
  float len = length(v_normal);
  if (len < 0.5) {  // 조명 없는 것 (기본 바닥 · 선 · 점): 색 그대로
    frag_color = vec4(v_color.rgb * texture(tex, v_uv).rgb, v_color.a);
    return;
  }
  vec3 base = to_linear(v_color.rgb) * to_linear(texture(tex, v_uv).rgb);
  vec3 n = v_normal / len;
  vec3 view = normalize(eye.xyz - v_world);
  if (dot(n, view) < 0.0) n = -n;  // 두 면 다 보이게: 보는 쪽으로 뒤집는다
  n = bump(n, v_world, v_uv, texture(normal_tex, v_uv).xyz);
  float rough = texture(rough_tex, v_uv).r;
  float gloss = clamp(v_gloss * (1.5 - rough), 0.0, 1.0);  // 거칠기 맵이 부위마다 광택을 바꾼다 (결 · 긁힘 · 마모)
  float shininess = 8.0 + 160.0 * gloss;
  vec3 light = mix(ground.rgb, sky.rgb, n.z * 0.5 + 0.5) * sky.w;
  vec3 spec = vec3(0.0);
  vec3 to_sun = normalize(-sun_dir.xyz);
  vec3 sun = sun_color.rgb * sun_dir.w;
  vec3 reflected = metal_ambient(base, n, view, vec3(0.0, 0.0, 1.0), sky.rgb * sky.w, ground.rgb * sky.w, shininess) + sun * metal_light(base, n, view, to_sun, shininess);
  light += sun * max(dot(n, to_sun), 0.0);
  spec += sun * pow(max(dot(n, normalize(to_sun + view)), 0.0), shininess);
  int count = int(eye.w);
  for (int i = 0; i < 32; ++i) {
    if (i >= count) break;
    vec3 d = light_pos[i].xyz - v_world;
    float dist = max(length(d), 0.05);
    vec3 l = d / dist;
    float fall = clamp(1.0 - pow(dist / light_pos[i].w, 4.0), 0.0, 1.0);
    vec3 c = light_col[i].rgb * (fall * fall / (dist * dist + 1.0));
    light += c * max(dot(n, l), 0.0);
    reflected += c * metal_light(base, n, view, l, shininess);
    spec += c * pow(max(dot(n, normalize(l + view)), 0.0), shininess);
  }
  vec3 color = mix(base * light + spec * gloss * 0.8, reflected, v_metallic < 0.0 ? texture(metallic_tex, v_uv).r : v_metallic) + base * v_emission * 3.0;
  color = aces(color * 1.1);
  frag_color = vec4(pow(color, vec3(1.0 / 2.2)), v_color.a);
}
)";

// 실내 기본 환경 (빛이 없는 월드도 보이게): 하늘빛 (위) · 바닥 반사 (아래) · 창으로 드는 해
constexpr float kSky[4] = {0.78F, 0.84F, 0.95F, 0.55F};  // 색 · 세기
constexpr float kGround[4] = {0.45F, 0.36F, 0.30F, 0.0F};
constexpr float kSunDir[4] = {-0.55F, -0.25F, -0.80F, 0.55F};  // 해가 비추는 방향 · 세기
constexpr float kSunColor[4] = {1.0F, 0.95F, 0.86F, 0.0F};

QShader bake(const char* source, QShader::Stage stage) {
  QShaderBaker baker;
  baker.setGeneratedShaderVariants({QShader::StandardShader});
  baker.setGeneratedShaders({
      {QShader::SpirvShader, QShaderVersion(100)},
      {QShader::MslShader, QShaderVersion(12)},
      {QShader::HlslShader, QShaderVersion(50)},
      {QShader::GlslShader, QShaderVersion(330)},
      {QShader::GlslShader, QShaderVersion(300, QShaderVersion::GlslEs)},
  });
  baker.setSourceString(QByteArray(source), stage);
  const QShader shader = baker.bake();
  if (!shader.isValid()) qWarning().noquote() << i18n::tr("srf-simulator.gpu_surface.srf_simulator_the_shader_cannot") << baker.errorMessage();
  return shader;
}

}  // namespace

// 유니폼 (std140): mvp · eye (+ 빛 개수) · 해 방향 · 해 색 · 하늘 · 바닥 · 빛 자리 [32] · 빛 색 [32]
constexpr int kUniformFloats = 16 + 4 * 5 + 8 * kMaxGpuLights;
constexpr int kUniformBytes = kUniformFloats * 4;

struct GpuSurface::Resources {
  QRhi* rhi = nullptr;
  std::unique_ptr<QRhiBuffer> uniform;
  std::unique_ptr<QRhiSampler> sampler;
  std::unique_ptr<QRhiGraphicsPipeline> triangles, textured, decal, lines, points;  // decal: 아래 색에 곱한다 (접촉 그림자), 깊이를 쓰지 않는다  // textured: 윤곽선이 없는 그림 면 — 깊이 바이어스 없이 (비스듬히 봐도 격자가 비치지 않게)
  struct Stream {
    std::unique_ptr<QRhiBuffer> buffer;
    qsizetype capacity = 0;  // 정점 수
  };
  // 그림 하나: 텍스처 + 그와 묶인 바인딩 + 그 그림의 면 정점 버퍼. 빈 이름 = 흰 1×1 (그림 없는 면 · 선 · 점)
  struct Material {
    std::array<std::unique_ptr<QRhiTexture>, 4> textures;  // 색 · 노멀 · 거칠기 · 금속성
    std::unique_ptr<QRhiShaderResourceBindings> bindings;
    Stream stream, decal_stream;
    std::array<QImage, 4> pending;  // 아직 GPU 로 올리지 않은 그림
  };
  std::map<std::string, Material> materials;
  Stream line_stream, point_stream;
  QShader vertex, fragment;

  // 그림 (파일 경로) → 재질. 처음 보면 파일을 읽어 만든다: 색 <이름>.jpg + 같은 자리의 <이름>_normal.jpg · <이름>_rough.jpg · <이름>_metallic.jpg (없으면 평평 · 0.5 · 0).
  //   색 그림을 못 읽으면 흰색으로 그리고 한 번만 알린다
  Material& material(const std::string& path) {
    auto found = materials.find(path);
    if (found != materials.end()) return found->second;
    Material& m = materials[path];
    const auto load = [&](const std::string& file, QColor fallback, bool warn) {
      QImage image;
      if (!file.empty()) {
        image.load(QString::fromStdString(file));
        if (image.isNull() && warn) qWarning().noquote() << i18n::tr("srf-simulator.gpu_surface.srf_simulator_cannot_read_the") << QString::fromStdString(file);
      }
      if (image.isNull()) {
        image = QImage(1, 1, QImage::Format_RGBA8888);
        image.fill(fallback);
      }
      return image.convertToFormat(QImage::Format_RGBA8888);
    };
    const auto companion = [&](const char* suffix) {
      const auto dot = path.rfind('.');
      return path.empty() || dot == std::string::npos ? std::string() : path.substr(0, dot) + suffix + path.substr(dot);
    };
    m.pending = {load(path, Qt::white, true), load(companion("_normal"), QColor(128, 128, 255), false), load(companion("_rough"), QColor(128, 128, 128), false), load(companion("_metallic"), Qt::black, false)};
    for (std::size_t i = 0; i < m.textures.size(); ++i) {
      m.textures[i].reset(rhi->newTexture(QRhiTexture::RGBA8, m.pending[i].size(), 1, QRhiTexture::MipMapped | QRhiTexture::UsedWithGenerateMips));
      m.textures[i]->create();
    }
    m.bindings.reset(rhi->newShaderResourceBindings());
    m.bindings->setBindings({QRhiShaderResourceBinding::uniformBuffer(0, QRhiShaderResourceBinding::VertexStage | QRhiShaderResourceBinding::FragmentStage,
                                                                      uniform.get()),
                             QRhiShaderResourceBinding::sampledTexture(1, QRhiShaderResourceBinding::FragmentStage, m.textures[0].get(), sampler.get()),
                             QRhiShaderResourceBinding::sampledTexture(2, QRhiShaderResourceBinding::FragmentStage, m.textures[1].get(), sampler.get()),
                             QRhiShaderResourceBinding::sampledTexture(3, QRhiShaderResourceBinding::FragmentStage, m.textures[2].get(), sampler.get()),
                             QRhiShaderResourceBinding::sampledTexture(4, QRhiShaderResourceBinding::FragmentStage, m.textures[3].get(), sampler.get())});
    m.bindings->create();
    return m;
  }
};

GpuSurface::GpuSurface(const GpuScene& scene, QWidget* parent) : QRhiWidget(parent), scene_(scene) {
  setSampleCount(4);
  setAttribute(Qt::WA_TransparentForMouseEvents);  // 입력은 SimulatorView 가 받는다
  const QByteArray api = qgetenv("SRF_SIM_RHI").toLower();
  if (api == "metal") setApi(Api::Metal);
  else if (api == "vulkan") setApi(Api::Vulkan);
  else if (api == "d3d11") setApi(Api::Direct3D11);
  else if (api == "d3d12") setApi(Api::Direct3D12);
  else if (api == "opengl") setApi(Api::OpenGL);
}

GpuSurface::~GpuSurface() = default;

void GpuSurface::releaseResources() { res_.reset(); }

void GpuSurface::initialize(QRhiCommandBuffer*) {
  if (res_ && res_->rhi != rhi()) res_.reset();  // 장치가 바뀌었다 (창이 다른 화면으로 등)
  if (!res_) {
    res_ = std::make_unique<Resources>();
    res_->rhi = rhi();
    res_->vertex = bake(kVertexShader, QShader::VertexStage);
    res_->fragment = bake(kFragmentShader.c_str(), QShader::FragmentStage);
    res_->uniform.reset(rhi()->newBuffer(QRhiBuffer::Dynamic, QRhiBuffer::UniformBuffer, kUniformBytes));
    res_->uniform->create();
    // 되풀이 (Repeat) + 밉맵: 넓은 바닥 · 벽에 그림이 반복되고, 멀리서 보면 자글거리지 않는다
    res_->sampler.reset(rhi()->newSampler(QRhiSampler::Linear, QRhiSampler::Linear, QRhiSampler::Linear, QRhiSampler::Repeat, QRhiSampler::Repeat));
    res_->sampler->create();
  }
  QRhiShaderResourceBindings* layout_bindings = res_->material(std::string()).bindings.get();  // 모든 재질이 같은 배치 (uniform + 그림 하나)
  // 파이프라인은 렌더 타깃 (표본 수 · 형식) 에 묶인다: 없거나 바뀌었으면 다시 만든다
  const auto make = [&](QRhiGraphicsPipeline::Topology topology, bool depth_write, bool biased, bool multiply = false) {
    std::unique_ptr<QRhiGraphicsPipeline> pipeline(rhi()->newGraphicsPipeline());
    pipeline->setShaderStages({{QRhiShaderStage::Vertex, res_->vertex}, {QRhiShaderStage::Fragment, res_->fragment}});
    QRhiVertexInputLayout layout;
    layout.setBindings({{sizeof(GpuVertex)}});
    layout.setAttributes({{0, 0, QRhiVertexInputAttribute::Float3, offsetof(GpuVertex, x)},
                          {0, 1, QRhiVertexInputAttribute::Float3, offsetof(GpuVertex, nx)},
                          {0, 2, QRhiVertexInputAttribute::Float4, offsetof(GpuVertex, r)},
                          {0, 3, QRhiVertexInputAttribute::Float2, offsetof(GpuVertex, u)},
                          {0, 4, QRhiVertexInputAttribute::Float, offsetof(GpuVertex, gloss)},
                          {0, 5, QRhiVertexInputAttribute::Float, offsetof(GpuVertex, emission)},
                          {0, 6, QRhiVertexInputAttribute::Float, offsetof(GpuVertex, metallic)}});
    pipeline->setVertexInputLayout(layout);
    pipeline->setShaderResourceBindings(layout_bindings);
    pipeline->setRenderPassDescriptor(renderTarget()->renderPassDescriptor());
    pipeline->setSampleCount(sampleCount());
    pipeline->setTopology(topology);
    pipeline->setCullMode(QRhiGraphicsPipeline::None);
    pipeline->setDepthTest(true);
    pipeline->setDepthWrite(depth_write);
    pipeline->setDepthOp(QRhiGraphicsPipeline::LessOrEqual);
    if (multiply) {  // 결과 = 아래 색 × 그림 색 (흰색이면 그대로)
      QRhiGraphicsPipeline::TargetBlend blend;
      blend.enable = true;
      blend.srcColor = QRhiGraphicsPipeline::DstColor;
      blend.dstColor = QRhiGraphicsPipeline::Zero;
      blend.srcAlpha = QRhiGraphicsPipeline::Zero;
      blend.dstAlpha = QRhiGraphicsPipeline::One;
      pipeline->setTargetBlends({blend});
    }
    if (biased) {  // 면을 살짝 뒤로 밀어 같은 자리의 선 (격자 · 윤곽) 이 앞에 보이게 한다
      pipeline->setDepthBias(2);
      pipeline->setSlopeScaledDepthBias(2.0F);
    }
    if (!pipeline->create()) qWarning() << i18n::tr("srf-simulator.gpu_surface.srf_simulator_cannot_make_the");
    return pipeline;
  };
  res_->triangles = make(QRhiGraphicsPipeline::Triangles, true, true);
  res_->textured = make(QRhiGraphicsPipeline::Triangles, true, false);
  res_->decal = make(QRhiGraphicsPipeline::Triangles, false, false, true);
  res_->lines = make(QRhiGraphicsPipeline::Lines, false, false);
  res_->points = make(QRhiGraphicsPipeline::Points, false, false);
}

void GpuSurface::render(QRhiCommandBuffer* cb) {
  if (!res_) return;
  QRhiResourceUpdateBatch* updates = rhi()->nextResourceUpdateBatch();
  std::array<float, kUniformFloats> uniforms{};
  const QMatrix4x4 mvp = rhi()->clipSpaceCorrMatrix() * scene_.matrix;  // 백엔드마다 다른 클립 공간 (Metal · Vulkan 은 y 가 아래, z ∈ [0, 1])
  std::memcpy(uniforms.data(), mvp.constData(), 64);
  const int lights = std::min<int>(kMaxGpuLights, static_cast<int>(scene_.lights.size()));
  uniforms[16] = scene_.eye.x(), uniforms[17] = scene_.eye.y(), uniforms[18] = scene_.eye.z(), uniforms[19] = static_cast<float>(lights);
  std::memcpy(&uniforms[20], kSunDir, 16);
  std::memcpy(&uniforms[24], kSunColor, 16);
  std::memcpy(&uniforms[28], kSky, 16);
  std::memcpy(&uniforms[32], kGround, 16);
  for (int i = 0; i < lights; ++i) {
    const GpuLight& l = scene_.lights[static_cast<std::size_t>(i)];
    float* pos = &uniforms[static_cast<std::size_t>(36 + 4 * i)];
    float* col = &uniforms[static_cast<std::size_t>(36 + 4 * kMaxGpuLights + 4 * i)];
    pos[0] = l.x, pos[1] = l.y, pos[2] = l.z, pos[3] = l.range;
    col[0] = l.r, col[1] = l.g, col[2] = l.b, col[3] = 0.0F;
  }
  updates->updateDynamicBuffer(res_->uniform.get(), 0, kUniformBytes, uniforms.data());

  const auto upload = [&](Resources::Stream& stream, const std::vector<GpuVertex>& vertices) {
    if (vertices.empty()) return;
    const auto count = static_cast<qsizetype>(vertices.size());
    if (!stream.buffer || stream.capacity < count) {
      stream.capacity = std::max<qsizetype>(count * 2, 1024);
      stream.buffer.reset(rhi()->newBuffer(QRhiBuffer::Dynamic, QRhiBuffer::VertexBuffer, stream.capacity * static_cast<qsizetype>(sizeof(GpuVertex))));
      stream.buffer->create();
    }
    updates->updateDynamicBuffer(stream.buffer.get(), 0, count * static_cast<qsizetype>(sizeof(GpuVertex)), vertices.data());
  };
  const auto upload_textures = [&](Resources::Material& m) {  // 처음 쓰는 그림: GPU 로 올리고 밉맵을 만든다
    for (std::size_t i = 0; i < m.textures.size(); ++i) {
      if (m.pending[i].isNull()) continue;
      updates->uploadTexture(m.textures[i].get(), m.pending[i]);
      updates->generateMips(m.textures[i].get());
      m.pending[i] = QImage();
    }
  };
  Resources::Material& white = res_->material(std::string());
  for (const auto& [path, vertices] : scene_.batches) {
    Resources::Material& m = res_->material(path);
    upload_textures(m);
    upload(m.stream, vertices);
  }
  for (const auto& [path, vertices] : scene_.decals) {
    Resources::Material& m = res_->material(path);
    upload_textures(m);
    upload(m.decal_stream, vertices);
  }
  upload_textures(white);
  upload(res_->line_stream, scene_.lines);
  upload(res_->point_stream, scene_.points);

  const QSize size = renderTarget()->pixelSize();
  cb->beginPass(renderTarget(), QColor(8, 11, 16), {1.0F, 0}, updates);
  cb->setViewport({0.0F, 0.0F, static_cast<float>(size.width()), static_cast<float>(size.height())});
  const auto draw = [&](QRhiGraphicsPipeline* pipeline, QRhiShaderResourceBindings* bindings, Resources::Stream& stream, std::size_t count) {
    if (count == 0 || !stream.buffer) return;
    cb->setGraphicsPipeline(pipeline);
    cb->setShaderResources(bindings);
    const QRhiCommandBuffer::VertexInput input(stream.buffer.get(), 0);
    cb->setVertexInput(0, 1, &input);
    cb->draw(static_cast<quint32>(count));
  };
  for (const auto& [path, vertices] : scene_.batches) {
    Resources::Material& m = res_->material(path);
    draw(path.empty() ? res_->triangles.get() : res_->textured.get(), m.bindings.get(), m.stream, vertices.size());
  }
  for (const auto& [path, vertices] : scene_.decals) {
    Resources::Material& m = res_->material(path);
    draw(res_->decal.get(), m.bindings.get(), m.decal_stream, vertices.size());
  }
  draw(res_->lines.get(), white.bindings.get(), res_->line_stream, scene_.lines.size());
  draw(res_->points.get(), white.bindings.get(), res_->point_stream, scene_.points.size());
  cb->endPass();
}

}  // namespace srf_simulator
