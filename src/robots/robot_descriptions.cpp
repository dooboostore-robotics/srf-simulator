#include "srf_simulator/robots/robot_descriptions.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string_view>

#include "srf_engine/app_config.hpp"
#include "srf_engine/util/i18n.hpp"

namespace srf_simulator::robots {

std::string robots_directory() { return SRF_SIMULATOR_ROBOTS; }

std::string robot_description(const std::string& relative) {
  std::ifstream file(robots_directory() + "/" + relative);
  std::stringstream text;
  text << file.rdbuf();
  return text.str();
}

std::string resolve_package_path(const std::string& urdf_dir, const std::string& filename, const std::map<std::string, std::string>& packages) {
  constexpr std::string_view kPackage = "package://";
  if (const auto given = srf_engine::resolve_package_uri(packages, filename)) return (std::filesystem::path(urdf_dir) / *given).string();
  const std::string rest = filename.substr(kPackage.size()), package = rest.substr(0, rest.find('/')), relative = rest.substr(std::min(rest.size(), package.size() + 1));
  const std::filesystem::path own = std::filesystem::path(urdf_dir).parent_path();
  if (own.filename() == package) return (own / relative).string();
  for (const auto& maker : std::filesystem::directory_iterator(robots_directory()))
    if (std::filesystem::is_directory(maker.path() / package)) return (maker.path() / package / relative).string();
  std::string known = own.filename().string();
  for (const auto& [name, folder] : packages) known += ", " + name;
  throw srf_engine::i18n::Error("unknown package: %s (known: %s). Write the folder of %s under packages in app.yaml", filename.c_str(), known.c_str(), package.c_str());
}

std::string resolve_packages(std::string urdf, const std::string& urdf_dir, const std::map<std::string, std::string>& packages) {
  for (std::size_t at = urdf.find("package://"); at != std::string::npos; at = urdf.find("package://", at)) {
    if (const std::size_t comment = urdf.rfind("<!--", at); comment != std::string::npos && urdf.find("-->", comment) > at) {  // a comment is not a path
      at = urdf.find("-->", at);
      continue;
    }
    const std::size_t end = urdf.find('"', at);
    const std::string path = resolve_package_path(urdf_dir, urdf.substr(at, end - at), packages);
    urdf.replace(at, end - at, path);
    at += path.size();
  }
  return urdf;
}

}  // namespace srf_simulator::robots
