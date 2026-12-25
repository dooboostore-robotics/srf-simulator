#pragma once
// 설정 파일의 칸들 (docs/config.md): 편집기가 무엇을 더할 수 있고 어떻게 고치는지. 읽기 · 검사는 src/config 가 한다
#include <string>
#include <vector>

#include "documents.hpp"

namespace srf_simulator::editor {

struct Field {
  const char* name;
  const char* label;  // 번역 키
  const char* usual;  // 새로 더할 때 적는 값 (YAML). "" = 창이 묻는다 (파일)
};

// 이 자리의 맵에 적을 수 있는 칸. whole: 문서 전체가 무엇인가
enum class Whole { World, Object };
[[nodiscard]] const std::vector<Field>& fields_of(const Keys& at, Whole whole);
[[nodiscard]] const char* label_of(const std::string& name);  // 번역 키. 모르는 칸 (이름을 붙인 것) 은 ""
[[nodiscard]] std::vector<std::string> choices_of(const std::string& name, const Keys& at);  // 고르는 칸의 값들
[[nodiscard]] bool stands_on_floor(const srf_engine::Json& object);  // 로봇의 몸 (urdf): 자리에 x · y · yaw 만 적는다
[[nodiscard]] const char* choice_label(const std::string& choice);  // 번역 키
[[nodiscard]] bool takes_file(const std::string& name);
// 이름을 붙인 것들의 맵인가 (parts · objects · one_of · lights): 그 안의 칸은 이름이다
[[nodiscard]] bool names_things(const std::string& name);

}  // namespace srf_simulator::editor
