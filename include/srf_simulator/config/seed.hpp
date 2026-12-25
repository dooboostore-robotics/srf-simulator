#pragma once
#include <cstdint>
#include <optional>
#include <string>

namespace srf_simulator {

// 고르게 하는 수. 파일에 숫자나 random 을 적는다. random 이면 World 가 켤 때 하나 뽑아 number 에 두고, 저장하면 그 숫자가 적힌다
struct Seed {
  std::optional<std::uint32_t> number;
  bool random = false;
  static Seed parse(const std::string& text);  // "7" · "random" (명령줄의 --seed). 다른 글이면 std::runtime_error
};
// 물건에는 seed 가 없고 월드에 있을 때: 월드의 seed 와 물건의 이름 (부모/자식) 에서 (월드에도 없으면 0 = 첫 모양). 컴퓨터 · 컴파일러가 달라도 같다 (FNV-1a)
std::uint32_t seed_for(std::uint32_t world_seed, const std::string& name);

}  // namespace srf_simulator
