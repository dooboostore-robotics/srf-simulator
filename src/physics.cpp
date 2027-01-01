#include "srf_engine/util/i18n/error.hpp"
#include "srf_simulator/physics.hpp"

#include "srf_simulator/mesh/mesh.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <tuple>

namespace srf_simulator {

namespace i18n = srf_engine::i18n;

double Pose3D::yaw() const {
  const double w = q[0], x = q[1], y = q[2], z = q[3];
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

namespace {
// MuJoCo 치명 오류는 기본으로 "Press Enter" 를 띄우고 프로세스를 끝낸다 → 예외로 바꿔 시뮬레이터가 멈추지 않게
[[noreturn]] void throw_error(const char* message) { throw std::runtime_error(std::string("MuJoCo: ") + message); }

// 이 형상이 own (그 로봇의 어느 몸이든) 과 같은 로봇의 것인가
bool of_robot(const mjModel* model, int geom, int own) { return own >= 0 && model->body_rootid[model->geom_bodyid[geom]] == model->body_rootid[own]; }

// 첫 형상까지 거리 (없으면 +inf). own 의 로봇은 지나친다
double first_hit(const mjModel* model, const mjData* data, const double* from, const double* dir, const std::array<unsigned char, 6>& groups, int own) {
  constexpr double kNone = std::numeric_limits<double>::infinity();
  if (model == nullptr || data == nullptr) return kNone;
  double passed = 0.0;  // 자기 몸을 지나온 거리
  for (int hits = 0; hits < 64; ++hits) {
    const double at[3] = {from[0] + passed * dir[0], from[1] + passed * dir[1], from[2] + passed * dir[2]};
    int geom = -1;
    const mjtNum distance = mj_ray(model, data, at, dir, groups.data(), 1, -1, &geom);
    if (distance < 0.0) return kNone;
    passed += distance;
    if (!of_robot(model, geom, own)) return passed;
    passed += 1e-4;  // 맞은 면 바로 뒤에서 다시
  }
  return kNone;
}
}  // namespace

Physics::Physics(double timestep) : timestep_(timestep) {
  mju_user_error = throw_error;
  spec_ = mj_makeSpec();
  if (spec_ == nullptr) throw i18n::Error("srf-simulator.physics.mujoco_cannot_make_a_spec");
  spec_->option.timestep = timestep;
  spec_->compiler.degree = 0;  // 각도는 라디안 (URDF·srf 가 다 라디안이다 — 기본값 도(°)로 읽으면 관절 한계가 1/57 이 된다)
  spec_->option.integrator = mjINT_IMPLICITFAST;  // 위치 모터(높은 강성)도 안정하게
  spec_->option.cone = mjCONE_ELLIPTIC;  // 쥐기: 타원 마찰 원뿔 + 높은 impratio 가 미끄러짐을 덜 흘린다
  spec_->option.impratio = 10.0;
  spec_->option.noslip_iterations = 3;
  // 볼록 모양끼리 (원기둥 받침이 상자 상판 · 바닥에 놓인 것) 접점을 여럿 잡는다: 하나뿐이면 받침이 흔들려 물체가 떨고 기어간다 (MuJoCo multi-CCD)
  spec_->option.enableflags |= mjENBL_MULTICCD;
  spec_->memory = 256u << 20;  // 접촉·제약 메모리 (물품이 많이 겹쳐도 넘치지 않게)  // 쥔 물체가 마찰 안에서 미끄러져 흘러내리지 않게 (MuJoCo 쥐기 권장)
  mjs_setString(spec_->modelname, "srf");
}

Physics::~Physics() {
  if (data_ != nullptr) mj_deleteData(data_);
  if (spec_ != nullptr) mj_deleteSpec(spec_);
}

mjsBody* Physics::world_body() { return mjs_findBody(spec_, "world"); }

mjsGeom* Physics::add_mesh_geom(mjsBody* body, const Mesh& mesh) {
  const std::string name = "scan_mesh_" + std::to_string(meshes_added_++);
  mjsMesh* asset = mjs_addMesh(spec_, nullptr);
  mjs_setString(asset->name, name.c_str());
  mjs_setFloat(asset->uservert, mesh.positions.front().data(), static_cast<int>(3 * mesh.positions.size()));
  const std::vector<int> faces(mesh.indices.begin(), mesh.indices.end());
  mjs_setInt(asset->userface, faces.data(), static_cast<int>(faces.size()));
  asset->inertia = mjMESH_INERTIA_SHELL;  // 얇은 벽도 된다 (부피로 재면 얇은 메시를 거절한다) — 고정 형상이라 값은 안 쓴다
  mjsGeom* g = mjs_addGeom(body, nullptr);
  g->type = mjGEOM_MESH;
  mjs_setString(g->meshname, name.c_str());
  g->contype = g->conaffinity = 0;
  g->group = kEnvironmentGroup;
  return g;
}

namespace {
// 두 형상이 만날 때 MuJoCo 가 쓰는 값 (mj_contactParam) 을 pair 에 적는다: priority 가 높은 쪽 통째로, 같으면 마찰은 큰 값 · 단단함은 평균
void mix(const mjsGeom& a, const mjsGeom& b, mjsPair& pair) {
  const mjsGeom& first = b.priority > a.priority ? b : a;
  const mjsGeom& second = a.priority == b.priority ? b : first;
  pair.condim = std::max(first.condim, second.condim);
  constexpr int kGeomFriction[] = {0, 0, 1, 2, 2};
  for (int i = 0; i < 5; ++i) pair.friction[i] = std::max(first.friction[kGeomFriction[i]], second.friction[kGeomFriction[i]]);
  for (int i = 0; i < mjNREF; ++i) pair.solref[i] = (first.solref[i] + second.solref[i]) / 2.0;
  for (int i = 0; i < mjNIMP; ++i) pair.solimp[i] = (first.solimp[i] + second.solimp[i]) / 2.0;
}

std::vector<mjsBody*> bodies(mjsBody* root) {
  std::vector<mjsBody*> out{root};
  for (std::size_t i = 0; i < out.size(); ++i)
    for (mjsElement* e = mjs_firstChild(out[i], mjOBJ_BODY, false); e != nullptr; e = mjs_nextChild(out[i], e, false)) out.push_back(mjs_asBody(e));
  return out;
}

// 감쇠비 → 튕김. 접촉은 밀기만 하므로 용수철이 다 펴지기 전, 힘이 0 이 될 때 떨어진다 (그래서 반 주기의 exp(−π ζ/√(1−ζ²)) 보다 크다)
double rebound(double damping) {
  const double s = std::abs(1.0 - damping * damping), root = std::sqrt(s);
  if (root < 1e-6) return std::exp(-2.0);
  return std::exp(-2.0 * damping / root * (damping < 1.0 ? std::atan2(root, damping) : std::atanh(root / damping)));
}

// 튕김 → 감쇠비 (rebound 의 반대)
double damping_of(double restitution) {
  double low = 0.0, high = 20.0;
  for (int i = 0; i < 60; ++i) {
    const double middle = (low + high) / 2.0;
    (rebound(middle) > restitution ? low : high) = middle;
  }
  return low;
}

// 적힌 칸만 바꾼다
void write(const SurfacePhysics& surface, mjsPair& pair) {
  if (surface.friction) pair.friction[0] = pair.friction[1] = *surface.friction;
  if (surface.torsional_friction) pair.friction[2] = *surface.torsional_friction, pair.condim = std::max(pair.condim, 4);  // 비틀림은 condim 4, 구름은 6 에서만 듣는다
  if (surface.rolling_friction) pair.friction[3] = pair.friction[4] = *surface.rolling_friction, pair.condim = 6;
  if (surface.restitution || surface.contact_time) {
    // 용수철 · 감쇠: 고유 진동수는 1 / contact_time, 감쇠비는 튕김에서. solref = (timeconst, dampratio), timeconst × dampratio = 1 / 진동수
    //   튕김만 적었으면 단단하게 (0.005): 무르면 파묻힌 채 튀기 시작해 바닥에서 잰 높이가 모자란다 (0.02 면 30 cm 에서 0.3 → 0.22)
    const double time = surface.contact_time.value_or(surface.restitution ? 0.005 : pair.solref[0] * pair.solref[1]);
    const double damping = surface.restitution ? damping_of(std::max(*surface.restitution, 0.02)) : 1.0;  // 0 은 감쇠비가 끝없다
    pair.solref[0] = time / damping, pair.solref[1] = damping;
  }
}
}  // namespace

void Physics::set_object_physics(const std::vector<mjsGeom*>& geoms, const ObjectPhysics& object, bool ready, bool own_friction, bool pads) {
  bool any = false;
  for (mjsGeom* geom : geoms) {
    std::string name = mjs_getString(geom->name);
    if (object == ObjectPhysics{} && !ready && object_physics_.count(geom) == 0) continue;  // 정한 것이 없으면 모델을 건드리지 않는다 (이름도 안 붙인다)
    if (name.empty()) name = "object_geom_" + std::to_string(geoms_named_++), mjs_setString(geom->name, name.c_str()), changed();
    auto& entry = object_physics_.try_emplace(geom, ObjectValues{{}, false, geom->friction[0], geom->priority}).first->second;
    entry.values = object;
    entry.ready = entry.ready || ready;
    entry.own_friction = own_friction, entry.pads = pads;
    // 적은 값은 안 적은 상대를 이기고, 둘 다 적었으면 큰 값이다 (MuJoCo 의 priority). 큰 값 쓰기만으로는 미끄러운 물건을 못 적는다: 안 적은 책상의 값이 더 크다
    geom->friction[0] = own_friction ? *object.friction : entry.friction, geom->priority = own_friction ? 1 : entry.priority;
    if (const int id = dirty_ || model_ == nullptr ? -1 : mj_name2id(model_.get(), mjOBJ_GEOM, name.c_str()); id >= 0)
      model_->geom_friction[3 * id] = geom->friction[0], model_->geom_priority[id] = geom->priority;
    any = true;
  }
  if (any) sync_pairs();
}

void Physics::set_surface_physics(mjsGeom* geom, const SurfacePhysics& surface) {
  mjsGeom plain;
  mjs_defaultGeom(&plain);
  mjsPair values;
  mjs_defaultPair(&values);
  mix(plain, plain, values);
  write(surface, values);
  geom->condim = values.condim;
  geom->friction[0] = values.friction[0], geom->friction[1] = values.friction[2], geom->friction[2] = values.friction[3];
  for (int i = 0; i < mjNREF; ++i) geom->solref[i] = values.solref[i];
  geom->priority = surface == SurfacePhysics{} ? 0 : 1;  // 적은 값이 상대보다 작아도 듣게 (같은 priority 면 큰 마찰이 이긴다)
  std::string name = mjs_getString(geom->name);
  if (name.empty()) name = "surface_geom_" + std::to_string(geoms_named_++), mjs_setString(geom->name, name.c_str()), changed();
  if (dirty_ || model_ == nullptr) return;
  const int id = mj_name2id(model_.get(), mjOBJ_GEOM, name.c_str());
  model_->geom_condim[id] = geom->condim, model_->geom_priority[id] = geom->priority;
  for (int i = 0; i < 3; ++i) model_->geom_friction[3 * id + i] = geom->friction[i];
  for (int i = 0; i < mjNREF; ++i) model_->geom_solref[mjNREF * id + i] = geom->solref[i];
}

void Physics::set_gravity(double down) {
  spec_->option.gravity[2] = -down;
  if (model_ != nullptr) model_->opt.gravity[2] = -down;
}

void Physics::scale_body_mass(const std::string& name, double ratio) {
  if (dirty_ || model_ == nullptr) return;
  const int id = this->body(name);
  model_->body_mass[id] *= ratio;
  for (int i = 0; i < 3; ++i) model_->body_inertia[3 * id + i] *= ratio;
  mjData* scratch = mj_makeData(model_.get());  // mj_setConst 는 상태를 처음 자리로 되돌린다: 도는 data_ 를 주지 않는다
  mj_setConst(model_.get(), scratch);
  mj_deleteData(scratch);
}

void Physics::push(mjsGeom* geom) {
  if (dirty_ || model_ == nullptr) return;
  const int id = mjs_getId(geom->element);
  model_->geom_priority[id] = geom->priority;
  for (int i = 0; i < 3; ++i) model_->geom_friction[3 * id + i] = geom->friction[i];
  sync_pairs();  // 패드의 마찰은 물건과의 짝에 섞여 있다
}

void Physics::push(mjsJoint* joint) {
  if (dirty_ || model_ == nullptr) return;
  const int dof = model_->jnt_dofadr[mjs_getId(joint->element)];
  model_->dof_damping[dof] = joint->damping, model_->dof_frictionloss[dof] = joint->frictionloss;
}

void Physics::push(mjsActuator* motor) {
  if (dirty_ || model_ == nullptr) return;
  const int id = mjs_getId(motor->element);
  model_->actuator_gainprm[mjNGAIN * id] = motor->gainprm[0];
  for (int k = 0; k < 3; ++k) model_->actuator_biasprm[mjNBIAS * id + k] = motor->biasprm[k];
  for (int k = 0; k < 2; ++k) model_->actuator_forcerange[2 * id + k] = motor->forcerange[k];
}

void Physics::add_grip_body(const std::string& body) {
  if (grip_bodies_.insert(body).second) sync_pairs();
}

std::vector<int> Physics::grips() const {
  std::vector<int> out;
  for (const auto& name : grip_bodies_)
    if (const int id = body(name); id >= 0) out.push_back(id);
  return out;
}

namespace {
constexpr double kHardest = 0.004;  // s, solref: 물리 걸음 (2 ms) 의 두 배. MuJoCo 가 그보다 작게는 안 받는다
}

void Physics::sync_pairs() {
  static const std::string kPrefix = "object_pair_";
  struct Wanted {
    std::string a, b;
    mjsPair values;
    double stiffness = 0.0;
  };
  if (dirty_) {  // 몸을 떼거나 붙인 뒤: 남아 있는 형상만. 이름 찾기 (mjs_findElement) 는 다시 만들기 전에는 새 이름을 모르므로 쓰지 않는다
    std::set<const mjsGeom*> live;
    floor_ = nullptr;
    grip_pads_.clear();
    for (mjsBody* body : bodies(world_body())) {
      const bool grips = grip_bodies_.count(mjs_getString(body->name)) > 0;
      for (mjsElement* e = mjs_firstChild(body, mjOBJ_GEOM, false); e != nullptr; e = mjs_nextChild(body, e, false)) {
        mjsGeom* geom = mjs_asGeom(e);
        live.insert(geom);
        if (std::string("floor") == mjs_getString(geom->name)) floor_ = geom;
        if (grips && (geom->contype != 0 || geom->conaffinity != 0)) grip_pads_.push_back(geom);
      }
    }
    std::erase_if(object_physics_, [&](const auto& entry) { return live.count(entry.first) == 0; });
  }
  std::vector<Wanted> wanted;
  for (const auto& [geom, entry] : object_physics_) {
    // 바닥 · 패드와의 값은 적은 friction 이 없을 때의 형상에서 섞는다: 쥐는 마찰은 friction 으로 안 바뀐다
    mjsGeom plain = *geom;
    plain.friction[0] = entry.friction, plain.priority = entry.priority;
    const auto want = [&](const mjsGeom* other) -> mjsPair& {
      wanted.push_back({mjs_getString(geom->name), mjs_getString(other->name), {}, 0.0});
      mjs_defaultPair(&wanted.back().values);
      mix(plain, *other, wanted.back().values);
      return wanted.back().values;
    };
    const SurfacePhysics& surface = entry.values;
    if (floor_ != nullptr && (entry.ready || surface != SurfacePhysics{})) write(surface, want(floor_));
    if (!entry.pads || (!entry.ready && !entry.values.grip_friction && !entry.values.grip_stiffness && !entry.own_friction)) continue;
    for (mjsGeom* pad : grip_pads_) {
      if (std::string(mjs_getString(pad->name)).empty()) mjs_setString(pad->name, ("grip_pad_" + std::to_string(geoms_named_++)).c_str()), changed();
      mjsPair& pair = want(pad);
      if (entry.values.grip_friction) pair.friction[0] = pair.friction[1] = *entry.values.grip_friction;
      if (entry.values.grip_stiffness) wanted.back().stiffness = *entry.values.grip_stiffness, pair.solref[0] = kHardest, pair.solref[1] = 1.0;
    }
  }
  // object_physics_ 는 주소 순서라 돌릴 때마다 다르다. 짝의 순서가 바뀌면 푸는 순서도 바뀌어 같은 씨에서 물건이 다른 자리에 멈춘다
  std::sort(wanted.begin(), wanted.end(), [](const Wanted& one, const Wanted& other) { return std::tie(one.a, one.b) < std::tie(other.a, other.b); });
  std::vector<std::pair<std::string, std::string>> keys;
  for (const auto& w : wanted) keys.emplace_back(w.a, w.b);
  const auto ours = [&] {  // 이름 → 지금 spec 에 있는 우리 짝 (떼어 낸 몸의 짝은 MuJoCo 가 이미 지웠다)
    std::map<std::string, mjsPair*> found;
    for (mjsElement* e = mjs_firstElement(spec_, mjOBJ_PAIR); e != nullptr; e = mjs_nextElement(spec_, e))
      if (const std::string name = mjs_getString(mjs_asPair(e)->name); name.rfind(kPrefix, 0) == 0) found[name] = mjs_asPair(e);
    return found;
  };
  if (keys != pairs_ || ours().size() != keys.size()) {  // 짝이 늘거나 줄었다: 다시 만든다
    for (const auto& [name, pair] : ours()) mjs_delete(pair->element);
    for (std::size_t i = 0; i < keys.size(); ++i) {
      mjsPair* pair = mjs_addPair(spec_, nullptr);
      mjs_setString(pair->name, (kPrefix + std::to_string(i)).c_str());
      mjs_setString(pair->geomname1, keys[i].first.c_str()), mjs_setString(pair->geomname2, keys[i].second.c_str());
    }
    pairs_ = std::move(keys);
    changed();
  }
  const auto pairs = ours();
  const bool live = !dirty_ && model_ != nullptr;  // 값만 바뀌었으면 도는 모델에 바로 쓴다
  for (std::size_t i = 0; i < wanted.size(); ++i) {
    const std::string name = kPrefix + std::to_string(i);
    const mjsPair& from = wanted[i].values;
    mjsPair* to = pairs.at(name);
    const int id = live ? mj_name2id(model_.get(), mjOBJ_PAIR, name.c_str()) : -1;
    to->condim = from.condim;
    if (id >= 0) model_->pair_dim[id] = from.condim;
    for (int k = 0; k < 5; ++k) {
      to->friction[k] = from.friction[k];
      if (id >= 0) model_->pair_friction[5 * id + k] = from.friction[k];
    }
    for (int k = 0; k < mjNREF; ++k) {
      to->solref[k] = from.solref[k];
      if (id >= 0) model_->pair_solref[mjNREF * id + k] = from.solref[k];
    }
    for (int k = 0; k < mjNIMP; ++k) {
      to->solimp[k] = from.solimp[k];
      if (id >= 0) model_->pair_solimp[mjNIMP * id + k] = from.solimp[k];
    }
  }
  stiff_.clear();
  for (std::size_t i = 0; i < wanted.size(); ++i) if (wanted[i].stiffness > 0.0) stiff_.emplace_back(kPrefix + std::to_string(i), wanted[i].stiffness);
  if (live) stiffen(*model_);
}

// 닿는 점 하나를 용수철로. MuJoCo 의 접촉력 = 깊이 × 둘이 함께 느끼는 무게 / ((1 − d) × 시간²): 무게는 모델을 만들어야 나오니 거기서 d (solimp) 를 푼다
void Physics::stiffen(mjModel& model) const {
  for (const auto& [name, stiffness] : stiff_) {
    const int id = mj_name2id(&model, mjOBJ_PAIR, name.c_str());
    const double give = model.body_invweight0[2 * model.geom_bodyid[model.pair_geom1[id]]] + model.body_invweight0[2 * model.geom_bodyid[model.pair_geom2[id]]];
    const double d = std::clamp(1.0 - 1.0 / (give * stiffness * kHardest * kHardest), mjMINIMP, mjMAXIMP);
    model.pair_solimp[mjNIMP * id] = model.pair_solimp[mjNIMP * id + 1] = d;
  }
}

bool Physics::compile(std::string& error) {
  if (!dirty_ && model_ != nullptr) return true;
  sync_pairs();
  mjModel* model = mj_compile(spec_, nullptr);
  if (model == nullptr) {
    error = mjs_getError(spec_);
    return false;
  }
  stiffen(*model);
  mjData* data = mj_makeData(model);
  // 새 위치 모터는 관절이 놓인 자리에서 시작한다: 첫 명령은 다음 tick 에 오는데, 그 사이 0 으로 당기면 선 로봇이 튀어 오른다
  for (int a = 0; a < model->nu; ++a)
    if (model->actuator_trntype[a] == mjTRN_JOINT && model->actuator_biasprm[a * mjNBIAS + 1] != 0.0) data->ctrl[a] = data->qpos[model->jnt_qposadr[model->actuator_trnid[2 * a]]];
  if (model_ != nullptr) {
    // 있던 관절 (같은 이름) 의 자세·속도, 모터 명령, 시각을 새 모델로 옮긴다 — 몸을 더하고 빼도 나머지는 그대로 간다
    data->time = data_->time;
    for (int j = 0; j < model->njnt; ++j) {
      const char* name = mj_id2name(model, mjOBJ_JOINT, j);
      const int old = name != nullptr ? mj_name2id(model_.get(), mjOBJ_JOINT, name) : -1;
      if (old < 0 || model_->jnt_type[old] != model->jnt_type[j]) continue;
      const int nq = model->jnt_type[j] == mjJNT_FREE ? 7 : model->jnt_type[j] == mjJNT_BALL ? 4 : 1;
      const int nv = model->jnt_type[j] == mjJNT_FREE ? 6 : model->jnt_type[j] == mjJNT_BALL ? 3 : 1;
      for (int k = 0; k < nq; ++k) data->qpos[model->jnt_qposadr[j] + k] = data_->qpos[model_->jnt_qposadr[old] + k];
      for (int k = 0; k < nv; ++k) data->qvel[model->jnt_dofadr[j] + k] = data_->qvel[model_->jnt_dofadr[old] + k];
    }
    for (int a = 0; a < model->nu; ++a) {
      const char* name = mj_id2name(model, mjOBJ_ACTUATOR, a);
      if (const int old = name != nullptr ? mj_name2id(model_.get(), mjOBJ_ACTUATOR, name) : -1; old >= 0) data->ctrl[a] = data_->ctrl[old];
    }
    mj_deleteData(data_);
  }
  model_.reset(model, mj_deleteModel);
  data_ = data;
  mj_forward(model_.get(), data_);
  dirty_ = false;
  return true;
}

namespace {
// mj_step 과 같되 껍질 (flex) 의 접촉을 둘 고친다.
//   1. MuJoCo 3.3.0 은 껍질 요소에 닿은 힘을 네 꼭짓점에 나눌 때 몫의 합이 아니라 길이를 1 로 맞춘다 (mj_elemBodyWeight 의 mju_normalize, 4.0.0 에서 고쳐졌다):
//      물건이 받는 힘이 로봇이 준 힘의 1–2 배가 된다. 닿은 자리에서 가장 가까운 꼭짓점의 접촉으로 바꾸면 몫이 1 이다. 힘이 걸리는 자리는 그대로다
//   2. 껍질은 층층이 쌓은 조각이라, 파고든 패드의 모서리가 층 사이의 안쪽 면 (겉에 없는 면) 에 턱처럼 걸린다: 축 방향으로 미는 접촉은 양 끝이 아니면 뺀다
//   shortcut: 껍질이 있는 모델은 제약을 두 번 만든다. MuJoCo 를 4.0.0 뒤로 올리면 1 은 지운다 (2 는 그때 다시 잰다)
static_assert(mjVERSION_HEADER == 330, "MuJoCo changed: measure again whether both corrections of step_with_flex are still needed (test soft_grip_friction_is_what_is_written)");
bool inside_seam(const mjModel* model, const mjData* data, const mjContact& contact, int flex) {
  if (model->flex_interp[flex] == 0) return false;
  const int first = model->flex_nodeadr[flex], last = first + model->flex_nodenum[flex] - 1;  // 낮은 모서리 · 높은 모서리
  const int body = model->body_parentid[model->flex_nodebodyid[first]];
  const mjtNum axis[3] = {data->xmat[9 * body + 2], data->xmat[9 * body + 5], data->xmat[9 * body + 8]};
  const double at = mju_dot3(contact.pos, axis), low = mju_dot3(data->xpos + 3 * model->flex_nodebodyid[first], axis), high = mju_dot3(data->xpos + 3 * model->flex_nodebodyid[last], axis);
  return std::abs(mju_dot3(contact.frame, axis)) > 0.99 && at > low + 0.003 && at < high - 0.003;  // 껍질은 옆으로만 눌려 층 사이의 면은 늘 축에 수직이다. 겉의 비탈 (병 어깨) 은 여기 안 든다
}

void step_with_flex(const mjModel* model, mjData* data) {
  mj_step1(model, data);
  bool found = false;
  int kept = 0;
  for (int c = 0; c < data->ncon; ++c) {
    mjContact contact = data->contact[c];
    bool seam = false;
    for (const int side : {0, 1}) {
      if (contact.elem[side] < 0) continue;
      const int flex = contact.flex[side], corners = model->flex_dim[flex] + 1;
      const int* vertices = model->flex_elem + model->flex_elemdataadr[flex] + corners * contact.elem[side];
      const auto distance = [&](int vertex) { return mju_dist3(contact.pos, data->flexvert_xpos + 3 * (model->flex_vertadr[flex] + vertex)); };
      contact.vert[side] = *std::min_element(vertices, vertices + corners, [&](int a, int b) { return distance(a) < distance(b); });
      contact.elem[side] = -1, found = true, seam = seam || inside_seam(model, data, contact, flex);
    }
    if (!seam) data->contact[kept++] = contact;
  }
  if (found) {
    const mjContact last = data->contact[std::max(kept - 1, 0)];
    data->ncon = std::max(kept - 1, 0), mj_addContact(model, data, &last);  // 만들어 둔 제약의 자리를 비운다
    data->ncon = kept;
    mj_makeConstraint(model, data);
    mj_projectConstraint(model, data);
    mj_fwdVelocity(model, data);
  }
  mj_step2(model, data);
}

// 따로 노는 물건의 빠르기를 막는다 (100 m/s · 100 rad/s, 게임 엔진들의 기본값과 같다).
//   가벼운 물건 (13 g 의 캔) 이 한 걸음에 반 라디안 넘게 돌면 회전의 적분이 힘을 만들어 내, 저 혼자 빨라지다가 온 세상의 계산이 깨진다
void limit_speeds(const mjModel* model, mjData* data) {
  for (int j = 0; j < model->njnt; ++j) {
    if (model->jnt_type[j] != mjJNT_FREE) continue;
    mjtNum* speed = data->qvel + model->jnt_dofadr[j];
    for (mjtNum* part : {speed, speed + 3}) if (const mjtNum fast = mju_norm3(part); fast > 100.0) mju_scl3(part, part, 100.0 / fast);
  }
}
}  // namespace

void Physics::step(double dt) {
  if (dirty_) {
    std::string error;
    if (!compile(error)) throw i18n::Error("srf-simulator.physics.mujoco_compile", error.c_str());
  }
  if (model_ == nullptr) return;
  carry_ += dt;
  while (carry_ >= timestep_ * 0.5) {
    model_->nflex > 0 ? step_with_flex(model_.get(), data_) : mj_step(model_.get(), data_);
    limit_speeds(model_.get(), data_);
    carry_ -= timestep_;
  }
}

int Physics::body(const std::string& name) const { return model_ ? mj_name2id(model_.get(), mjOBJ_BODY, name.c_str()) : -1; }
int Physics::joint(const std::string& name) const { return model_ ? mj_name2id(model_.get(), mjOBJ_JOINT, name.c_str()) : -1; }
int Physics::actuator(const std::string& name) const {
  return model_ ? mj_name2id(model_.get(), mjOBJ_ACTUATOR, name.c_str()) : -1;
}

Pose3D Physics::body_pose(int id) const {
  Pose3D pose;
  if (data_ == nullptr || id < 0 || id >= model_->nbody) return pose;
  pose.x = data_->xpos[3 * id];
  pose.y = data_->xpos[3 * id + 1];
  pose.z = data_->xpos[3 * id + 2];
  for (int k = 0; k < 4; ++k) pose.q[static_cast<std::size_t>(k)] = data_->xquat[4 * id + k];
  return pose;
}

void Physics::place(const std::string& name, const Pose3D& pose) {
  const int id = body(name);
  if (id < 0) return;
  const int joint_id = model_->body_jntadr[id];
  if (joint_id < 0 || model_->jnt_type[joint_id] != mjJNT_FREE) return;
  mjtNum* q = data_->qpos + model_->jnt_qposadr[joint_id];
  q[0] = pose.x;
  q[1] = pose.y;
  q[2] = pose.z;
  for (int k = 0; k < 4; ++k) q[3 + k] = pose.q[static_cast<std::size_t>(k)];
  mjtNum* v = data_->qvel + model_->jnt_dofadr[joint_id];
  for (int k = 0; k < 6; ++k) v[k] = 0.0;
  mj_forward(model_.get(), data_);
}

void Physics::set_geom_pose(const std::string& name, const std::array<double, 3>& pos, const std::array<double, 4>& quat) {
  if (mjsElement* element = mjs_findElement(spec_, mjOBJ_GEOM, name.c_str()); element != nullptr) {
    mjsGeom* geom = mjs_asGeom(element);
    for (int k = 0; k < 3; ++k) geom->pos[k] = pos[static_cast<std::size_t>(k)];
    for (int k = 0; k < 4; ++k) geom->quat[k] = quat[static_cast<std::size_t>(k)];
  }
  if (model_ == nullptr) return;
  const int id = mj_name2id(model_.get(), mjOBJ_GEOM, name.c_str());
  if (id < 0) return;
  if (model_->geom_type[id] == mjGEOM_MESH) {  // 컴파일된 메시 형상의 자리는 메시 무게 중심 기준이라 다르다 → 다시 컴파일한다
    changed();
    return;
  }
  for (int k = 0; k < 3; ++k) model_->geom_pos[3 * id + k] = pos[static_cast<std::size_t>(k)];
  for (int k = 0; k < 4; ++k) model_->geom_quat[4 * id + k] = quat[static_cast<std::size_t>(k)];
  mj_forward(model_.get(), data_);
}

std::optional<double> Physics::spring(const std::string& name) const {
  const int id = dirty_ ? -1 : joint(name);
  if (id < 0) return std::nullopt;
  return data_->qpos[model_->jnt_qposadr[id]];
}

void Physics::set_spring(const std::string& name, double stiffness, double rest, double damping, double armature) {
  const int id = dirty_ ? -1 : joint(name);
  if (id < 0) return;
  const int dof = model_->jnt_dofadr[id];
  model_->jnt_stiffness[id] = stiffness, model_->qpos_spring[model_->jnt_qposadr[id]] = rest, model_->dof_damping[dof] = damping, model_->dof_armature[dof] = armature;
}

void Physics::shrink_geom(const std::string& name, double by) {
  const mjsElement* element = mjs_findElement(spec_, mjOBJ_GEOM, name.c_str());
  const int id = model_ && !dirty_ ? mj_name2id(model_.get(), mjOBJ_GEOM, name.c_str()) : -1;
  if (element == nullptr || id < 0) return;
  const double radius = mjs_asGeom(const_cast<mjsElement*>(element))->size[0];
  model_->geom_size[3 * id] = std::max(0.1 * radius, radius - by);
  if (model_->geom_type[id] == mjGEOM_ELLIPSOID) model_->geom_size[3 * id + 1] = model_->geom_size[3 * id];
}

void Physics::enable_actuator(const std::string& name, bool enabled) {
  const int id = actuator(name);
  const mjsElement* element = mjs_findElement(spec_, mjOBJ_ACTUATOR, name.c_str());
  if (id < 0 || element == nullptr) return;
  const mjsActuator* spec = mjs_asActuator(const_cast<mjsElement*>(element));
  model_->actuator_gainprm[mjNGAIN * id] = enabled ? spec->gainprm[0] : 0.0;
  for (int k = 0; k < 3; ++k) model_->actuator_biasprm[mjNBIAS * id + k] = enabled ? spec->biasprm[k] : 0.0;
}

double Physics::ray(const std::array<double, 3>& from, const std::array<double, 3>& dir,
                    const std::array<unsigned char, 6>& groups, int own) const {
  return first_hit(model_.get(), data_, from.data(), dir.data(), groups, own);
}

}  // namespace srf_simulator

namespace srf_simulator {

RaySnapshot::RaySnapshot(const Physics& physics) : model_(physics.model_) {
  if (model_ == nullptr) return;
  data_ = mj_makeData(model_.get());
  mj_copyData(data_, model_.get(), physics.data());
}

RaySnapshot::~RaySnapshot() {
  if (data_ != nullptr) mj_deleteData(data_);
}

double RaySnapshot::ray(const std::array<double, 3>& from, const std::array<double, 3>& dir, const std::array<unsigned char, 6>& groups, int own) const {
  return first_hit(model_.get(), data_, from.data(), dir.data(), groups, own);
}

void RaySnapshot::rays(const std::array<double, 3>& from, const std::vector<double>& dirs, const std::array<unsigned char, 6>& groups, double cutoff, std::vector<double>& out, int own) {
  const int n = static_cast<int>(dirs.size() / 3);
  out.assign(static_cast<std::size_t>(n), std::numeric_limits<double>::infinity());
  if (model_ == nullptr || data_ == nullptr || n == 0) return;
  std::vector<int> geoms(static_cast<std::size_t>(n));
  std::vector<mjtNum> distances(static_cast<std::size_t>(n));
  mj_multiRay(model_.get(), data_, from.data(), dirs.data(), groups.data(), 1, -1, geoms.data(), distances.data(), n, cutoff);
  for (std::size_t i = 0; i < out.size(); ++i) {
    if (distances[i] < 0.0) continue;
    out[i] = of_robot(model_.get(), geoms[i], own) ? first_hit(model_.get(), data_, from.data(), &dirs[3 * i], groups, own) : distances[i];
    if (out[i] > cutoff) out[i] = std::numeric_limits<double>::infinity();
  }
}

}  // namespace srf_simulator
