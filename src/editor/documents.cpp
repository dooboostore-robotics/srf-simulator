#include "documents.hpp"

#include "fields.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <functional>
#include <sstream>

#include "srf_engine/util/i18n.hpp"
#include "srf_engine/util/yaml.hpp"
#include "srf_simulator/robots/robot_descriptions.hpp"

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

std::string free_folder(const fs::path& wanted) {  // 있으면 이름_2 …
  fs::path out = wanted;
  for (int i = 2; fs::exists(out); ++i) out = wanted.string() + "_" + std::to_string(i);
  return out.string();
}

bool same_file(const fs::path& a, const fs::path& b) {
  if (fs::equivalent(a, b)) return true;
  if (fs::file_size(a) != fs::file_size(b)) return false;
  std::ifstream one(a, std::ios::binary), two(b, std::ios::binary);
  return std::equal(std::istreambuf_iterator<char>(one), {}, std::istreambuf_iterator<char>(two));
}

std::string read(const std::string& path) {
  std::stringstream text;
  text << std::ifstream(path, std::ios::binary).rdbuf();
  return text.str();
}

// folder 에 복사한다. 이름이 같은 다른 파일이 있으면 이름_2 로. suffixes: 함께 다니는 것 (그림의 _normal · _rough). 새 자리를 돌려준다
std::string copied(const fs::path& from, const fs::path& folder, const std::vector<std::string>& suffixes) {
  const auto file = [&](const fs::path& in, const std::string& stem, const std::string& suffix) { return in / (stem + suffix + from.extension().string()); };
  const std::string own = from.stem().string();
  std::string stem = own;
  const auto taken = [&] {
    return std::any_of(suffixes.begin(), suffixes.end(), [&](const std::string& suffix) {
      const fs::path of = file(from.parent_path(), own, suffix), to = file(folder, stem, suffix);
      return fs::exists(to) && (!fs::exists(of) || !same_file(of, to));
    });
  };
  for (int i = 2; taken(); ++i) stem = own + "_" + std::to_string(i);
  fs::create_directories(folder);
  for (const auto& suffix : suffixes)
    if (const fs::path of = file(from.parent_path(), own, suffix), to = file(folder, stem, suffix); fs::exists(of) && !fs::exists(to)) fs::copy_file(of, to);
  return file(folder, stem, "").string();
}

const std::vector<std::string> kMaps{"", "_normal", "_rough", "_metallic"};  // 그림과 그 옆의 맵

// 쓴 파일 옆의 허락 글도 따라간다
void bring_license(const fs::path& from, const fs::path& to) {
  for (const char* file : {"LICENSE", "LICENSE.txt", "LICENSE.md"}) if (fs::is_regular_file(from / file)) (void)copied(from / file, to, {""});
}

std::string copy_into(const std::string& file, const fs::path& folder, bool picture = false) {
  bring_license(fs::path(file).parent_path(), folder);
  return copied(file, folder, picture ? kMaps : std::vector<std::string>{""});
}

// urdf 와 그 메시를 ROS 패키지 하나로: <robots>/<이름>_description/urdf/<이름>.urdf · meshes/. 안의 경로는 모두 package://<이름>_description/meshes/…
std::string copy_urdf(const std::string& file, const fs::path& robots, const Packages& packages) {
  const std::string stem = fs::path(file).stem().string(), package = stem + "_description", folder = fs::path(file).parent_path().string();
  std::string text = read(file);
  for (std::size_t at = 0; (at = text.find("filename=\"", at)) != std::string::npos;) {
    at += 10;
    const std::size_t comment = text.rfind("<!--", at), end = text.find('"', at);
    if (end == std::string::npos) break;
    if (comment != std::string::npos && text.find("-->", comment) > at) continue;
    const std::string mesh = srf_simulator::robots::resolve_package_path(folder, text.substr(at, end - at), packages);
    if (!fs::exists(mesh)) continue;
    const std::string to = "package://" + package + "/meshes/" + fs::path(copy_into(mesh, robots / package / "meshes")).filename().string();
    text.replace(at, end - at, to);
  }
  const std::string to = (robots / package / "urdf" / (stem + ".urdf")).string();
  bring_license(folder, robots / package);
  write(to, text);
  return to;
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
  if (inherited(path, at)) put(root, at, 0, Json());  // 지워도 물려받은 것이 남는다: null 로 뺀다
  set_text(path, yaml::update(text(path), root), tag);
}

bool Documents::inherited(const std::string& path, const Keys& at) const {
  Json root = written(path);
  put(root, at, 0, std::nullopt);
  Texts texts = this->texts();
  texts[name(path)] = yaml::update(text(path), root);
  return !seen(yaml::load(name(path), packages_, {}, texts), at).is_null();
}

// one_of 의 모양 (월드에서는 배치) 은 그것을 든 물건 · 월드에서 다른 칸만 적은 것이다 (config.cpp 의 one_of 와 같은 셈)
Json Documents::seen(const Json& root, const Keys& at) {
  for (std::size_t i = 0; i + 1 < at.size(); i += 2) {
    if (at[i] != "one_of") continue;  // 월드의 배치 안에 다시 물건의 모양이 있을 수 있다
    const auto split = at.begin() + static_cast<std::ptrdiff_t>(i);
    const Json object = Documents::at(root, Keys(at.begin(), split));
    Json base = Json::object();
    for (const Whole whole : {Whole::World, Whole::Object})  // 겹치는 이름의 뜻이 같다
      for (const Field& field : fields_of({"one_of", at[i + 1]}, whole))
        if (std::string(field.name) != "scale" && object.contains(field.name)) base[field.name] = object[field.name];
    return seen(yaml::merge(base, object["one_of"][at[i + 1]]), Keys(split + 2, at.end()));
  }
  return Documents::at(root, at);
}

Json Documents::shown(const std::string& path, const Keys& at) const { return seen(effective(path), at); }

std::vector<std::string> Documents::shapes_of(const Json& object) {
  std::vector<std::string> out;
  for (const auto& [name, shape] : object["one_of"].as_object()) if (!shape.is_null()) out.push_back(name);
  return out;
}
std::string Documents::shape_of(const Json& object, std::uint32_t seed) {
  const auto names = shapes_of(object);
  const std::size_t at = seed % (1 + names.size());
  return at == 0 ? std::string() : names[at - 1];
}

void Documents::forget(const std::string& path, const Keys& at, const std::string& tag) {
  Json root = written(path);
  put(root, at, 0, std::nullopt);
  set_text(path, yaml::update(text(path), root), tag);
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

// from 의 글을 to 에 적을 글로: 쓰는 파일을 모두 folder 에 모으고 그것을 가리키게 고친다
//   <folder>/objects/ 물려받는 물건 · worlds/ 물려받는 월드 · meshes/<물건>/ · textures/ · robots/<이름>_description/ (urdf 와 그 메시)
std::string Documents::gather(const std::string& from, const std::string& to, Dump& dump) const {
  const fs::path& folder = dump.folder;
  const Json before = written_at(from);
  const auto here = [&](const std::string& path) { return fs::path(path).lexically_relative(fs::path(to).parent_path()).generic_string(); };
  const std::string own = fs::path(to).stem().string();
  // 물려받는 파일: 두 군데서 써도 한 벌
  const auto inherited = [&](const std::string& file, bool world) {
    if (const auto found = dump.made.find(file); found != dump.made.end()) return found->second;
    const fs::path wanted = folder / (world ? "worlds" : "objects") / fs::path(file).stem();
    for (int i = 1;; ++i) {
      const std::string copy = wanted.string() + (i == 1 ? "" : "_" + std::to_string(i)) + ".yaml";
      if (!dump.written.insert(copy).second) continue;  // 이번에 적은 다른 파일의 자리다
      const std::string text = gather(file, copy, dump);
      if (fs::exists(copy) && read(copy) != text) continue;
      write(copy, text);
      return dump.made[file] = copy;
    }
  };
  const Json rewritten = each_path(before, [&](const std::string& key, const std::string& value) {
    const std::string file = name(yaml::resolve_path(value, from, packages_));
    if (!fs::exists(file) && documents_.count(file) == 0) return srf_engine::portable_path(file, to, packages_);  // 없는 파일: 까닭은 열 때 보인다
    if (key == "texture") return here(copy_into(file, folder / "textures", true));
    if (key == "mesh") return here(copy_into(file, folder / "meshes" / own));
    if (key == "srdf") return here(copy_into(file, folder / "robots"));
    if (key == "urdf") return here(copy_urdf(file, folder / "robots", packages_));
    return here(inherited(file, dump.world && before["extends"].is_string() && before["extends"].as_string() == value));
  });
  bring_license(fs::path(from).parent_path(), fs::path(to).parent_path());
  return yaml::update(text_at(from), rewritten);
}

std::string Documents::text_at(const std::string& path) const {
  const auto found = documents_.find(path);
  return found != documents_.end() ? found->second.text : read(path);
}
Json Documents::written_at(const std::string& path) const { return parsed(text_at(path)); }

std::string Documents::save_as(const std::string& path, const std::string& target) {
  const std::string from = name(path);
  std::string to = name(target);
  if (from == to) return save(path), to;
  if (built_in(to)) throw srf_engine::i18n::Error("srf-simulator.editor.is_built_in", to.c_str());
  // 쓰는 파일이 있으면 그것만의 폴더에: 폴더째 남에게 줄 수 있다
  bool alone = true;
  (void)each_path(written(from), [&](const std::string&, const std::string& value) { return alone = false, value; });
  if (const fs::path wanted(to); !alone && wanted.parent_path().filename() != wanted.stem()) to = (fs::path(free_folder(wanted.parent_path() / wanted.stem())) / wanted.filename()).string();
  Dump dump{fs::path(to).parent_path(), is_world(*this, from), {}, {}};
  const std::string text = gather(from, to, dump);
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

std::string Documents::take_out(const std::string& path, const Keys& at, const std::string& folder) {
  const std::string own = name(path);
  std::string to;
  for (int i = 1; to.empty() || fs::exists(to) || documents_.count(to) > 0; ++i) to = name((fs::path(folder) / (at.back() + (i == 1 ? "" : "_" + std::to_string(i)) + ".yaml")).string());
  const Json before = Documents::at(written(own), at);
  Json object = Json::object(), stays = Json::object();
  stays["extends"] = srf_engine::portable_path(to, own, packages_);
  for (const auto& [key, value] : before.as_object())
    (key == "pose" || key == "path" || key == "animation" ? stays : object)[key] = value;
  object = each_path(object, [&](const std::string&, const std::string& value) { return srf_engine::portable_path(name(yaml::resolve_path(value, own, packages_)), to, packages_); });
  const std::string text = yaml::update("", object);
  write(to, text);
  documents_[to] = {text, text, {}, {}, {}};
  set(own, at, stays);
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

bool is_world(Documents& documents, const std::string& path) {
  const Json& all = documents.effective(documents.open(path));
  const bool object = all.contains("parts") || all.contains("shape") || all.contains("body_type") || all.contains("urdf");
  return !object && (all.contains("objects") || all.contains("robots") || all.contains("lighting") || all.contains("gravity") || all.contains("ground"));
}

bool is_picture(const std::string& path) {
  std::string kind = fs::path(path).extension().string();
  std::transform(kind.begin(), kind.end(), kind.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return kind == ".png" || kind == ".jpg" || kind == ".jpeg";
}

bool is_companion(const std::string& path) {
  const fs::path file(path);
  const std::string stem = file.stem().string();
  return std::any_of(kMaps.begin() + 1, kMaps.end(), [&](const std::string& map) {
    return stem.ends_with(map) && fs::exists(file.parent_path() / (stem.substr(0, stem.size() - map.size()) + file.extension().string()));
  });
}

}  // namespace srf_simulator::editor
