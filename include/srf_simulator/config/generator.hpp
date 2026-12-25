#pragma once
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>

#include "srf_engine/util/json.hpp"

namespace srf_simulator {

class Solid;

// 고르게 하는 수. 파일에 숫자나 random 을 적는다. random 이면 World 가 켤 때 하나 뽑아 number 에 두고, 저장하면 그 숫자가 적힌다
struct Seed {
  std::optional<std::uint32_t> number;
  bool random = false;
  static Seed parse(const std::string& text);  // "7" · "random" (명령줄의 --seed). 다른 글이면 std::runtime_error
};
// 물건에 seed 를 안 적었을 때: 월드의 seed 와 물건의 이름 (부모/자식) 에서. 컴퓨터 · 컴파일러가 달라도 같다 (FNV-1a)
std::uint32_t seed_for(std::uint32_t world_seed, const std::string& name);

// 물건 파일의 generator: {name: coca_cola_can, crushed: true} — 부품을 적는 대신 코드가 모양을 만든다
struct GeneratorConfig {
  std::string name;
  srf_engine::Json options = srf_engine::Json::object();  // 적은 칸만
};

// 앱이 World 에 넘기는 표의 한 줄. options = 받는 칸과 보통 값 (make 는 다 채운 것을 받는다)
struct Generator {
  srf_engine::Json options;
  std::function<std::unique_ptr<Solid>(const srf_engine::Json& options, std::uint32_t seed)> make;
};
using Generators = std::map<std::string, Generator>;

Generators library_generators();  // 이 라이브러리의 물건들 (srf_simulator::assets). 앱은 여기에 자기 것을 더해 넘긴다

// 모르는 이름 · 칸, 종류가 다른 값, 보통 값이 0 보다 큰데 0 이하인 수면 까닭을 말하고 std::runtime_error. 다 채운 options 를 돌려준다
srf_engine::Json check(const Generators& generators, const GeneratorConfig& config, const std::string& where);
std::unique_ptr<Solid> generate(const Generators& generators, const GeneratorConfig& config, std::uint32_t seed, const std::string& where);

}  // namespace srf_simulator
