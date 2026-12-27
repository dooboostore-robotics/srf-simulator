#pragma once
// GOD 모드: 도는 세상에 사람이 끼어드는 손. 월드의 물체 하나로 있어 화면 · 로봇의 카메라 · 라이다가 다 본다 (실제로 사람이 손을 넣은 것처럼).
//   화면 스레드가 GodLink 에 커서의 광선과 단추를 적고, 시뮬레이션 스레드의 tick 이 그것으로 손을 움직인다.
//   힘은 모두 물리로 낸다: 손은 1 kg 의 몸이고, 누르기 · 치기 · 들기는 접촉과 구속이다.
#include <array>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "srf_simulator/world.hpp"

namespace srf_simulator {

struct GodInput {
  // Hand · Hammer: 치고 누른다 · Wind: 미는 바람 · Drop: 물건을 떨어뜨린다 · Quake: 땅을 흔든다 · Water: 물을 붓는다 · Rain: 비가 온다. 집기 (grab) 는 어느 도구에서나 손이다
  enum class Tool { Hand, Hammer, Wind, Drop, Quake, Water, Rain };
  Tool tool = Tool::Hand;
  double strength = 20.0;               // N: 누르는 힘. 치기는 이 힘 × 0.1 s 의 충격 (망치는 3 배), 들기는 이 힘의 10 배까지, 바람은 0.1 m² 가 받는 힘, 지진은 1 N = 0.1 m/s²
  std::array<double, 3> eye{}, look{};  // 커서가 가리키는 광선 (look 의 길이 1)
  bool present = false;                 // 커서가 화면 안에 있다
  bool push = false;                    // 누르고 있다 (손 · 망치 · 바람 · 지진 · 물 · 비)
  bool grab = false;                    // 집고 있다
  double lift = 0.0;                    // 집은 것을 더 들어 올린 높이 (m)
  int strikes = 0;                      // 지금까지 친 (떨어뜨린) 횟수: 늘면 한 번 한다
  std::shared_ptr<const ObjectConfig> object;               // 떨어뜨릴 물건
  std::shared_ptr<const std::vector<RobotVisual>> preview;  // 그 물건의 모습 (원점에 놓인)
};

struct GodState {
  unsigned ticks = 0;    // 손이 움직인 걸음 수 (안 늘면 시뮬레이션이 멈춰 있다)
  bool movable = false;  // 커서가 움직일 수 있는 것 위에 있다 (아니면 바닥 · 벽 · 허공)
  double force = 0.0;    // 지금 닿아서 누르는 힘 (N, 잰 값)
  double held = 0.0;     // 집은 것의 무게 (kg). 0 = 안 집었다
  bool too_heavy = false;  // 지금 힘으로는 못 든다
};

struct GodLink {
  std::mutex mutex;
  GodInput input;
  GodState state;
};

class God final : public WorldObject {
 public:
  explicit God(std::shared_ptr<GodLink> link);

  void tick(double time, double dt) override;
  void sync(const Physics& physics) override;
  void visuals(std::vector<RobotVisual>& out) const override;
  void detach(Physics& physics) override;
  [[nodiscard]] std::string kind() const override { return "god"; }

 private:
  using Vec = std::array<double, 3>;
  using Quat = std::array<double, 4>;
  enum class Mode { Hover, Press, Strike, Grab };

  void attach(Physics& physics);
  void point(Physics& physics);  // 커서의 광선이 닿은 곳과 그 면의 방향
  void grab(Physics& physics);
  void hold(Physics& physics, double dt);
  void blow(Physics& physics);
  void drop();
  void add_water(Physics& physics);
  void pour(Physics& physics, double dt);  // 물방울을 내보내고, 오래된 것은 거둔다
  // 손을 물리 모델에 적는다: 자세 · 크기 · 부딪히는가 · 모터 (가고 싶은 자리로 당기는 용수철 · 감쇠 · 힘 한계)
  void apply(Physics& physics, bool collide, double kp, double kv, double limit, const Vec& want);
  void put(Physics& physics, const Vec& at, const Vec& velocity);

  std::shared_ptr<GodLink> link_;
  GodInput input_;
  bool attached_ = false;
  Mode mode_ = Mode::Hover;
  int strikes_ = 0;
  double clock_ = 0.0;   // 지금 하는 일을 시작한 뒤의 시간
  double time_ = 0.0;
  double scale_ = 1.0;   // 먼 데서는 손도 크고, 가까이서는 작다
  double curl_ = 0.2;    // 손가락을 굽힌 정도 (그림)
  double tilt_ = 0.0;    // 치려고 젖힌 각 (그림)
  bool on_surface_ = false, movable_ = false;
  Vec hit_{}, normal_{0.0, 0.0, 1.0};
  Vec at_{};             // 손의 자리 (손바닥 · 망치 면의 가운데)
  Quat turn_{1.0, 0.0, 0.0, 0.0};
  Vec start_{}, plane_{};  // 누르기 · 집기를 시작한 자리와 끄는 면
  std::string held_body_;
  bool welded_ = false;    // 통째로 잡았나 (아니면 관절이 있는 것을 한 점에서)
  std::array<double, 10> grip_{};  // 집은 것의 자리 (손에서 본 위치 · 방향, 또는 두 점)
  double held_mass_ = 0.0;
  double lift_from_ = 0.0;
  bool blowing_ = false;
  int dropped_ = 0;
  struct Bead {  // 물방울 하나. 액체 계산이 아니라 작은 공이다: 부딪혀 튀고 흐르지만 고이는 수면은 없다
    double age = -1.0;  // 나온 뒤의 시간 (s). 음수 = 쉬고 있다
    Vec at{}, velocity{};
  };
  std::vector<Bead> beads_;  // 비면 아직 물을 안 썼다: 모델에도 없다
  std::size_t next_bead_ = 0;
  double owed_ = 0.0;        // 아직 안 내보낸 물방울 (한 걸음에 하나가 안 될 때)
};

}  // namespace srf_simulator
