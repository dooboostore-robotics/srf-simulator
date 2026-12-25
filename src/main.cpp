// 월드와 물건을 만들고 고치는 창 (srf_simulator_editor). 처음에는 좌표계만 있는 빈 공간이다.
//   srf_simulator_editor [월드.yaml | 물건.yaml] [--package 이름=폴더]... [--lang ko|en]
#include <QApplication>
#include <QMessageBox>
#include <QSettings>

#include <cstdio>
#include <string>

#include "editor/documents.hpp"
#include "editor/windows.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/util/i18n.hpp"

int main(int argc, char** argv) {
  namespace i18n = srf_engine::i18n;
  using namespace srf_simulator;
  QApplication qt(argc, argv);
  QApplication::setOrganizationName("dooboostore-robotics");
  QApplication::setApplicationName("srf_simulator_editor");
  QApplication::setApplicationDisplayName("srf simulator");
  srf_simulator::editor::dress(qt);
  try {
    std::string language, file;
    Packages packages;
    const QVariantMap saved = QSettings().value("packages").toMap();
    for (auto it = saved.begin(); it != saved.end(); ++it) packages[it.key().toStdString()] = it.value().toString().toStdString();
    for (int i = 1; i < argc; ++i) {
      const std::string a = argv[i];
      if (a == "--lang" && i + 1 < argc) {
        language = argv[++i];
      } else if (a == "--package" && i + 1 < argc) {
        const std::string value = argv[++i];
        const auto at = value.find('=');
        if (at == std::string::npos || at == 0 || at + 1 == value.size()) throw i18n::Error("srf-simulator.world.package_takes_name_folder", value.c_str());
        packages[value.substr(0, at)] = value.substr(at + 1);
      } else if (a.rfind("--", 0) == 0 || !file.empty()) {
        throw i18n::Error("srf-simulator.world.unknown_argument", a.c_str());
      } else {
        file = a;
      }
    }
    i18n::set_language(i18n::choose_language(language));

    srf_engine::App app;
    srf_engine::Node node(app.context(), "simulator_editor");
    editor::Documents documents(with_simulator_package(packages));
    editor::MainWindow window(documents, node);
    window.show();
    if (!file.empty()) window.open(file);
    return QApplication::exec();
  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s\n", i18n::local_message(error).c_str());
    return 1;
  }
}
