#pragma once
// 편집기가 들고 있는 파일들: 글 (YAML) 그대로. 값 하나를 고쳐도 글의 그 줄만 바뀐다 (yaml::update: 주석이 남는다).
//   저장 전의 글은 texts() 로 설정 읽기에 넘긴다 — 물건을 고치면 그것을 물려받는 월드에 바로 보인다
#include <QObject>

#include <map>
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
  void forget(const std::string& path, const Keys& at);  // 이 파일에 적은 것만 지운다: 물려받은 값이 있으면 그 값이 된다
  void rename(const std::string& path, const Keys& at, const std::string& name, const std::string& tag = {});
  void revert(const std::string& path);  // 디스크의 글로 (되돌리기로 다시 살릴 수 있다)
  void undo(const std::string& path);
  void redo(const std::string& path);

  [[nodiscard]] srf_engine::Json written(const std::string& path) const;    // 이 파일에 적힌 것
  [[nodiscard]] const srf_engine::Json& effective(const std::string& path) const;  // extends 까지 합친 것 (경로는 적힌 그대로)
  [[nodiscard]] static const srf_engine::Json& at(const srf_engine::Json& root, const Keys& keys);  // 없으면 null

  void save(const std::string& path);
  // 새 자리에 쓴다: 상대 경로 (그림 · 메시 · extends) 는 새 자리에 맞게 고쳐 적는다. 앞 문서는 고치기 전으로 돌아간다 (새 문서면 없어진다)
  std::string save_as(const std::string& path, const std::string& target);
  // 문서 안의 extends 가운데 from 을 물려받는 것을 to 로. 바뀐 개수
  int retarget(const std::string& path, const std::string& from, const std::string& to);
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

  Packages packages_;
  void touched(const QString& path);

  mutable std::map<std::string, srf_engine::Json> effective_;  // 물려받은 것까지 읽은 것. 무엇이든 바뀌면 비운다
  std::map<std::string, Document> documents_;
};

}  // namespace srf_simulator::editor
