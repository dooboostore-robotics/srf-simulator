#include "documents.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <functional>
#include <sstream>

#include "srf_engine/util/i18n.hpp"
#include "srf_engine/util/yaml.hpp"

namespace srf_simulator::editor {

namespace fs = std::filesystem;
namespace yaml = srf_engine::yaml;
using srf_engine::Json;

namespace {
void put(Json& node, const Keys& at, std::size_t i, const std::optional<Json>& value) {
  if (i + 1 < at.size()) return put(node[at[i]], at, i + 1, value);
  if (value) {
    node[at[i]] = *value;
    return;
  }
  Json kept = Json::object();
  for (const auto& [key, old] : node.as_object()) if (key != at[i]) kept[key] = old;
  node = kept;
}

Json parsed(const std::string& text) {
  Json out = yaml::parse(text);
  return out.is_object() ? out : Json::object();
}

// 경로를 적는 칸의 글마다 (어느 깊이든)
Json each_path(const Json& node, const std::function<std::string(const std::string& key, const std::string& value)>& change) {
  if (!node.is_object()) return node;
  Json out = Json::object();
  for (const auto& [key, value] : node.as_object()) {
    const bool path = key == "extends" || key == "mesh" || key == "texture" || key == "urdf" || key == "srdf";
    if (path && value.is_string()) {
      out[key] = Json(change(key, value.as_string()));
    } else if (path && value.is_array()) {
      Json list = Json::array();
      for (const auto& one : value.as_array()) list.push(one.is_string() ? Json(change(key, one.as_string())) : one);
      out[key] = list;
    } else {
      out[key] = each_path(value, change);
    }
  }
  return out;
}

void write(const std::string& path, const std::string& text) {
  fs::create_directories(fs::path(path).parent_path());
  const std::string part = path + ".part";
  std::ofstream file(part, std::ios::binary);
  file << text;
  file.close();
  if (!file) throw srf_engine::i18n::Error("srf-simulator.editor.cannot_write", path.c_str());
  fs::rename(part, path);
}
}  // namespace

std::string Documents::name(const std::string& path) const {
  return fs::weakly_canonical(fs::absolute(srf_engine::yaml::resolve_path(path, "", packages_))).string();
}
Documents::Document& Documents::find(const std::string& path) { return documents_.at(name(path)); }
const Documents::Document& Documents::find(const std::string& path) const { return documents_.at(name(path)); }

void Documents::touched(const QString& path) {
  effective_.clear();
  emit changed(path);
}

void Documents::set_packages(Packages packages) {
  packages_ = std::move(packages);
  touched({});
}

std::string Documents::open(const std::string& path) {
  const std::string key = name(path);
  if (documents_.count(key) > 0) return key;
  std::ifstream file(key, std::ios::binary);
  if (!file) throw srf_engine::i18n::Error("srf-simulator.editor.cannot_open", key.c_str());
  std::stringstream text;
  text << file.rdbuf();
  documents_[key] = {text.str(), text.str(), {}, {}, {}};
  return key;
}

std::string Documents::create(const std::string& path, const std::string& text) {
  const std::string key = name(path);
  documents_[key] = {text, std::nullopt, {}, {}, {}};
  touched(QString::fromStdString(key));
  return key;
}

bool Documents::built_in(const std::string& path) const {
  const auto inside = fs::path(name(path)).lexically_relative(fs::weakly_canonical(packages_.at("srf_simulator")));
  return !inside.empty() && *inside.begin() != "..";
}
bool Documents::modified(const std::string& path) const {
  const auto found = documents_.find(name(path));
  return found != documents_.end() && (found->second.saved ? found->second.text != *found->second.saved : !found->second.undo.empty());
}
bool Documents::on_disk(const std::string& path) const {
  const auto found = documents_.find(name(path));
  return found == documents_.end() || found->second.saved.has_value();
}
std::vector<std::string> Documents::modified() const {
  std::vector<std::string> out;
  for (const auto& [path, document] : documents_) if (modified(path)) out.push_back(path);
  return out;
}
const std::string& Documents::text(const std::string& path) const { return find(path).text; }

Texts Documents::texts() const {
  Texts out;
  for (const auto& [path, document] : documents_) if (document.text != document.saved) out[path] = document.text;
  return out;
}

void Documents::set_text(const std::string& path, const std::string& text, const std::string& tag) {
  Document& document = find(path);
  if (document.text == text) return;
  if (tag.empty() || tag != document.tag) document.undo.push_back(document.text);
  document.tag = tag;
  document.redo.clear();
  document.text = text;
  touched(QString::fromStdString(name(path)));
}

void Documents::set(const std::string& path, const Keys& at, const Json& value, const std::string& tag) {
  Json root = written(path);
  put(root, at, 0, value);
  set_text(path, yaml::update(text(path), root), tag);
}

void Documents::remove(const std::string& path, const Keys& at, const std::string& tag) {
  Json root = written(path);
  put(root, at, 0, std::nullopt);
  Texts texts = this->texts();
  texts[name(path)] = yaml::update(text(path), root);
  // 지워도 물려받은 것이 남는다: null 로 뺀다
  if (!Documents::at(yaml::load(name(path), packages_, {}, texts), at).is_null()) put(root, at, 0, Json());
  set_text(path, yaml::update(text(path), root), tag);
}

void Documents::forget(const std::string& path, const Keys& at) {
  Json root = written(path);
  put(root, at, 0, std::nullopt);
  set_text(path, yaml::update(text(path), root));
}

void Documents::rename(const std::string& path, const Keys& at, const std::string& name, const std::string& tag) {
  Keys to = at;
  to.back() = name;
  if (at == to) return;
  set_text(path, yaml::move(text(path), at, to), tag);
}

void Documents::revert(const std::string& path) {
  if (const auto saved = find(path).saved) set_text(path, *saved);
}
void Documents::undo(const std::string& path) {
  Document& document = find(path);
  if (document.undo.empty()) return;
  document.redo.push_back(std::exchange(document.text, document.undo.back()));
  document.undo.pop_back();
  document.tag.clear();
  touched(QString::fromStdString(name(path)));
}
void Documents::redo(const std::string& path) {
  Document& document = find(path);
  if (document.redo.empty()) return;
  document.undo.push_back(std::exchange(document.text, document.redo.back()));
  document.redo.pop_back();
  document.tag.clear();
  touched(QString::fromStdString(name(path)));
}

Json Documents::written(const std::string& path) const { return parsed(text(path)); }
const Json& Documents::effective(const std::string& path) const {
  const std::string key = name(path);
  const auto found = effective_.find(key);
  return found != effective_.end() ? found->second : effective_.emplace(key, yaml::load(key, packages_, {}, texts())).first->second;
}

const Json& Documents::at(const Json& root, const Keys& keys) {
  const Json* node = &root;
  for (const auto& key : keys) node = &(*node)[key];
  return *node;
}

void Documents::save(const std::string& path) {
  if (built_in(path)) throw srf_engine::i18n::Error("srf-simulator.editor.is_built_in", name(path).c_str());
  Document& document = find(path);
  write(name(path), document.text);
  document.saved = document.text;
  document.tag.clear();
  touched(QString::fromStdString(name(path)));
}

std::string Documents::save_as(const std::string& path, const std::string& target) {
  const std::string from = name(path), to = name(target);
  if (from == to) return save(path), to;
  if (built_in(to)) throw srf_engine::i18n::Error("srf-simulator.editor.is_built_in", to.c_str());
  const Json rewritten = each_path(written(from), [&](const std::string&, const std::string& value) {
    return value.rfind("package://", 0) == 0 ? value : srf_engine::portable_path(yaml::resolve_path(value, from, packages_), to, packages_);
  });
  const std::string text = yaml::update(this->text(from), rewritten);
  write(to, text);
  documents_[to] = {text, text, {}, {}, {}};
  Document& old = documents_.at(from);
  if (old.saved) old = {*old.saved, old.saved, {}, {}, {}};
  else documents_.erase(from);
  effective_.clear();
  emit moved(QString::fromStdString(from), QString::fromStdString(to));
  touched(QString::fromStdString(to));
  return to;
}

int Documents::uses(const std::string& path, const std::string& file) const {
  int count = 0;
  const std::string from = name(path), wanted = name(file);
  (void)each_path(written(path), [&](const std::string& key, const std::string& value) {
    if (key == "extends" && name(yaml::resolve_path(value, from, packages_)) == wanted) ++count;
    return value;
  });
  return count;
}

int Documents::retarget(const std::string& path, const std::string& from, const std::string& to) {
  int count = 0;
  const std::string own = name(path), old = name(from);
  const Json next = each_path(written(path), [&](const std::string& key, const std::string& value) {
    if (key != "extends" || name(yaml::resolve_path(value, own, packages_)) != old) return value;
    ++count;
    return srf_engine::portable_path(name(to), own, packages_);
  });
  if (count > 0) set_text(path, yaml::update(text(path), next));
  return count;
}

}  // namespace srf_simulator::editor
