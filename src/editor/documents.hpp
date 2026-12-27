#pragma once
// 편집기가 들고 있는 파일들: 글 (YAML) 그대로. 값 하나를 고쳐도 글의 그 줄만 바뀐다 (yaml::update: 주석이 남는다).
//   저장 전의 글은 texts() 로 설정 읽기에 넘긴다 — 물건을 고치면 그것을 물려받는 월드에 바로 보인다
#include <QObject>

#include <filesystem>
#include <map>
#include <set>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/util/json.hpp"
#include "srf_simulator/config/world_config.hpp"

namespace srf_simulator::editor {

using Keys = std::vector<std::string>;  // 문서 안의 자리: {"objects", "desk", "pose", "x"}

class Documents : public QObject {
  Q_OBJECT

 public:
  explicit Documents(Packages packages) : packages_(std::move(packages)) {}

  [[nodiscard]] const Packages& packages() const { return packages_; }
  void set_packages(Packages packages);

  // 파일의 이름 (정규 경로). 처음이면 읽는다. package:// 도 받는다
  std::string open(const std::string& path);
  std::string create(const std::string& path, const std::string& text);  // 아직 디스크에 없는 새 문서

  [[nodiscard]] bool built_in(const std::string& path) const;  // 라이브러리가 주는 파일: 다른 이름으로만 저장한다
  [[nodiscard]] bool modified(const std::string& path) const;
  [[nodiscard]] bool on_disk(const std::string& path) const;
  [[nodiscard]] std::vector<std::string> modified() const;
  [[nodiscard]] const std::string& text(const std::string& path) const;
  [[nodiscard]] Texts texts() const;  // 저장하지 않은 것들

  // tag: 같은 tag 로 이어서 고친 것은 되돌리기 한 번으로 친다 (끌기). 빈 tag = 늘 따로
  void set_text(const std::string& path, const std::string& text, const std::string& tag = {});
  void set(const std::string& path, const Keys& at, const srf_engine::Json& value, const std::string& tag = {});
  void remove(const std::string& path, const Keys& at, const std::string& tag = {});  // 물려받은 칸이면 null 을 적는다
  void forget(const std::string& path, const Keys& at, const std::string& tag = {});  // 이 파일에 적은 것만 지운다: 물려받은 값이 있으면 그 값이 된다
  void rename(const std::string& path, const Keys& at, const std::string& name, const std::string& tag = {});
  void revert(const std::string& path);  // 디스크의 글로 (되돌리기로 다시 살릴 수 있다)
  void undo(const std::string& path);
  void redo(const std::string& path);

  [[nodiscard]] srf_engine::Json written(const std::string& path) const;    // 이 파일에 적힌 것
  [[nodiscard]] const srf_engine::Json& effective(const std::string& path) const;  // extends 까지 합친 것 (경로는 적힌 그대로)
  [[nodiscard]] static const srf_engine::Json& at(const srf_engine::Json& root, const Keys& keys);  // 없으면 null

  // 보이는 값: one_of 의 모양 안은 물건 자신의 모양에서 물려받은 것까지. 그 모양이 뺀 부품은 null
  [[nodiscard]] srf_engine::Json shown(const std::string& path, const Keys& at) const;
  [[nodiscard]] static srf_engine::Json seen(const srf_engine::Json& root, const Keys& at);
  // 이 파일에 적은 것을 지워도 남는가 (extends 에서든, 물건 자신의 모양에서든)
  [[nodiscard]] bool inherited(const std::string& path, const Keys& at) const;
  // 이 seed 가 고르는 모양의 이름. "" = 물건 자신의 모양
  [[nodiscard]] static std::vector<std::string> shapes_of(const srf_engine::Json& object);
  [[nodiscard]] static std::string shape_of(const srf_engine::Json& object, std::uint32_t seed);

  void save(const std::string& path);
  // 새 자리에 쓴다. 쓰는 것을 모두 (물려받는 물건 · 메시 · 그림 · 로봇의 urdf — 프로그램에 든 것도) 그 폴더에 복사해, 폴더째 옮기거나 남에게 줘도 열린다.
  //   쓰는 파일이 있으면 <이름>/<이름>.yaml 로 쓴다 (고른 폴더의 이름이 이미 그것이면 그대로). 돌려주는 것이 쓴 자리다. 앞 문서는 고치기 전으로 돌아간다 (새 문서면 없어진다)
  std::string save_as(const std::string& path, const std::string& target);
  // 문서 안의 extends 가운데 from 을 물려받는 것을 to 로. 바뀐 개수
  int retarget(const std::string& path, const std::string& from, const std::string& to);
  // 월드에 바로 적힌 물건 (extends 없음) 을 folder 의 제 파일 <이름>.yaml 로 떼고, 월드는 그것을 물려받게 한다. 자리 · 길 · 움직임은 월드에 남는다. 새 파일을 돌려준다
  std::string take_out(const std::string& path, const Keys& at, const std::string& folder);
  [[nodiscard]] int uses(const std::string& path, const std::string& file) const;

 signals:
  void changed(const QString& path);  // 글이 바뀌었다 · 저장했다. "" = package 표가 바뀌었다
  void moved(const QString& from, const QString& to);  // 다른 이름으로 저장했다: 열어 둔 창은 새 파일을 이어서 고친다

 private:
  struct Document {
    std::string text;
    std::optional<std::string> saved;  // 디스크의 글. 없음 = 새 문서
    std::vector<std::string> undo, redo;
    std::string tag;
  };
  [[nodiscard]] std::string name(const std::string& path) const;
  [[nodiscard]] Document& find(const std::string& path);
  [[nodiscard]] const Document& find(const std::string& path) const;

  struct Dump {
    std::filesystem::path folder;
    bool world = false;
    std::map<std::string, std::string> made;  // 물려받는 파일 → 새 자리
    std::set<std::string> written;
  };
  [[nodiscard]] std::string gather(const std::string& from, const std::string& to, Dump& dump) const;
  [[nodiscard]] std::string text_at(const std::string& path) const;  // 연 문서면 그 글, 아니면 디스크
  [[nodiscard]] srf_engine::Json written_at(const std::string& path) const;

  Packages packages_;
  void touched(const QString& path);

  mutable std::map<std::string, srf_engine::Json> effective_;  // 물려받은 것까지 읽은 것. 무엇이든 바뀌면 비운다
  std::map<std::string, Document> documents_;
};

bool is_picture(const std::string& path);  // 겉면에 입히는 그림 (png · jpg)
bool is_companion(const std::string& path);  // 다른 그림 옆의 노멀 · 거칠기 · 금속 맵: 그 그림을 따라다닌다

// 월드 파일인가 물건 파일인가: 폴더가 아니라 글을 본다
bool is_world(Documents& documents, const std::string& path);

}  // namespace srf_simulator::editor
