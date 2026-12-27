#pragma once
// 물건 안의 물건을 잇고 · 떼고 · 옮기고, 보이는 모양에서 충돌 모양을 만든다. 문서의 글만 고친다 (창 없이).
//   부르는 것 하나 = 되돌리기 한 번. 못 하는 일이면 srf_engine::i18n::Error
#include <optional>
#include <string>
#include <vector>

#include "documents.hpp"
#include "srf_simulator/config/object_config.hpp"

namespace srf_simulator::editor {

// 이 자리가 든 물건: 부품이면 그것이 든 물건, 물건이면 자신. {} = 문서의 물건
[[nodiscard]] Keys object_of(Keys at);

[[nodiscard]] JointType joint_type(const std::string& name);  // 파일의 이름 → 종류. 모르면 고정

// 관절의 종류를 바꾼다. nullopt = 붙어 있지 않다. 필요한 칸 (축 · 범위 · body_type · mass · 충돌 모양) 도 맞춘다
void set_joint(Documents& documents, const std::string& path, const Keys& at, std::optional<JointType> type);

// 부품이나 물건을 다른 물건 안으로: 보이는 자리는 그대로다. 새 자리를 돌려준다
Keys move_into(Documents& documents, const std::string& path, const Keys& from, const Keys& into);

// 부품을 떼어 관절로 붙은 물건으로 만든다. 새 물건의 자리를 돌려준다
Keys separate(Documents& documents, const std::string& path, const Keys& part, JointType type);

// 관절의 자리 (물건의 원점) 만 옮긴다: 모양은 보이는 자리에 그대로. pose = 새로 적을 x · y · z
void move_origin(Documents& documents, const std::string& path, const Keys& at, const ObjectPose& pose);

// 다니는 길 (월드의 물건): 지금 자리와 그 앞 2 m 를 오간다. false = 없앤다
void set_path(Documents& documents, const std::string& path, const Keys& at, bool on);
// 애니메이션 (물건의 animation): 처음 넣는 모습. 없애기 = documents.remove
//   Swing = 관절이 범위의 양끝을 오간다, Spin = 한 방향으로 계속 돈다, Lift = 30 cm 오르내린다 (관절이 없는 물건)
enum class Motion { Blank, Swing, Spin, Lift };  // Blank = 원래 자리의 키 하나: 나머지는 끌어서 찍는다
// at = 물건, 또는 그 모양 하나: 그 모양일 때만 그렇게 움직인다
void set_animation(Documents& documents, const std::string& path, const Keys& at, Motion motion);

// 보이는 모양에 맞춘 충돌 모양들을 더한다. at = 부품 하나, 또는 물건 (보이기만 하는 부품 모두). 더한 부품들을 돌려준다
std::vector<Keys> add_collision(Documents& documents, const std::string& path, const Keys& at);

}  // namespace srf_simulator::editor
