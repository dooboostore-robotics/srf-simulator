cmake_minimum_required(VERSION 3.25)
project(srf_simulator VERSION 0.0.1 LANGUAGES CXX)

# srf_engine::srf_engine (and srf_viz::qt for the demo app) come from the parent project, or from checkouts next to this repo
# (SRF_ENGINE_DIR, SRF_VIZ_DIR) when it is built on its own.
if(NOT TARGET srf_engine::srf_engine)
  set(SRF_ENGINE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-engine" CACHE PATH "srf-engine checkout (fetched from GitHub when missing)")
  set(SRF_ENGINE_GIT_TAG "main" CACHE STRING "srf-engine branch or tag to fetch when there is no checkout")
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
  set(SRF_BUILD_TESTS OFF)
  set(SRF_BUILD_BENCH OFF)
  if(EXISTS "${SRF_ENGINE_DIR}/CMakeLists.txt")
    add_subdirectory(${SRF_ENGINE_DIR} srf_engine_build)
  else()  # not next to this repo: fetch it once on the first configure
    include(FetchContent)
    FetchContent_Declare(srf_engine GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-engine.git GIT_TAG ${SRF_ENGINE_GIT_TAG} GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(srf_engine)
  endif()
  option(SRF_SIMULATOR_BUILD_DEMO "Build the demo app (needs srf-viz's Qt viewer, Qt6)" ON)
  find_package(Qt6 6.4 QUIET COMPONENTS Core Gui Widgets)
  if(SRF_SIMULATOR_BUILD_DEMO AND Qt6_FOUND)
    # The demo's second window is srf-viz's Qt viewer (srf_viz::qt): next to this repo, or fetched once like the engine.
    set(SRF_VIZ_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-viz" CACHE PATH "srf-viz checkout (demo app only; fetched from GitHub when missing)")
    set(SRF_VIZ_GIT_TAG "main" CACHE STRING "srf-viz branch or tag to fetch when there is no checkout")
    set(SRF_BUILD_VIZ_WEB OFF)  # only the Qt viewer library
    set(SRF_BUILD_VIZ_TUI OFF)
    if(EXISTS "${SRF_VIZ_DIR}/CMakeLists.txt")
      add_subdirectory(${SRF_VIZ_DIR} srf_viz_build)
    else()
      include(FetchContent)
      FetchContent_Declare(srf_viz GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-viz.git GIT_TAG ${SRF_VIZ_GIT_TAG} GIT_SHALLOW TRUE)
      FetchContent_MakeAvailable(srf_viz)
    endif()
  endif()
endif()
get_target_property(SRF_ENGINE_SOURCE_DIR srf_engine SOURCE_DIR)
if(NOT DEFINED SRF_BUILD_EXAMPLES)
  set(SRF_BUILD_EXAMPLES ON)
endif()
option(SRF_SIMULATOR_BUILD_TESTS "Build srf_simulator tests" ${PROJECT_IS_TOP_LEVEL})

# The demo app and the tests run odometry / EKF / robot_state_publisher (srf-localization brings srf-tf).
# srf_localization::srf_localization (odometry, EKF): from the parent project, or a srf-localization checkout next to this repo.
if(NOT TARGET srf_localization::srf_localization)
  set(SRF_LOCALIZATION_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-localization" CACHE PATH "srf-localization checkout (fetched from GitHub when missing)")
  if(EXISTS "${SRF_LOCALIZATION_DIR}/CMakeLists.txt")
    add_subdirectory(${SRF_LOCALIZATION_DIR} srf_localization_build)
  else()
    include(FetchContent)
    FetchContent_Declare(srf_localization GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-localization.git GIT_TAG main GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(srf_localization)
  endif()
endif()

find_package(Threads REQUIRED)

# 3D 강체 물리: MuJoCo (접촉·마찰·관절·모터). 설치된 것을 먼저 쓰고, 없으면 고정 버전을 받아 mujoco 라이브러리만 빌드한다
#   (EXCLUDE_FROM_ALL: 예제·플러그인은 빌드하지 않는다 — sdf 플러그인은 새 clang 에서 -Werror 로 깨진다)
find_package(mujoco 3.3 CONFIG QUIET)
if(NOT mujoco_FOUND)
  include(FetchContent)
  FetchContent_Declare(mujoco
    GIT_REPOSITORY https://github.com/google-deepmind/mujoco.git
    GIT_TAG 3.3.0
    GIT_SHALLOW TRUE
    EXCLUDE_FROM_ALL)
  set(MUJOCO_BUILD_EXAMPLES OFF CACHE INTERNAL "")
  set(MUJOCO_BUILD_SIMULATE OFF CACHE INTERNAL "")
  set(MUJOCO_BUILD_TESTS OFF CACHE INTERNAL "")
  set(MUJOCO_TEST_PYTHON_UTIL OFF CACHE INTERNAL "")
  # MuJoCo 3.3.0 pulls in qhull, whose cmake_minimum_required is older than CMake 4 accepts.
  if(CMAKE_VERSION VERSION_GREATER_EQUAL 4.0 AND NOT DEFINED CMAKE_POLICY_VERSION_MINIMUM)
    set(CMAKE_POLICY_VERSION_MINIMUM 3.5)
  endif()
  FetchContent_MakeAvailable(mujoco)
  # MuJoCo turns on -Werror for GCC/Clang; newer GCC/glibc (C23 const strchr) warn in 3.3.0's engine_print.c.
  # Keep the warnings, don't fail our build on them (the physics version stays pinned).
  if(TARGET mujoco)
    target_compile_options(mujoco PRIVATE -Wno-error)
  endif()
  message(STATUS "srf/simulator: MuJoCo 3.3.0 (받아서 빌드)")
endif()

# 물리/월드 + 런타임: Qt 없이도 빌드된다. 구체 로봇/월드는 assets 라이브러리에 둔다.
add_library(srf_simulator_core STATIC
  src/world.cpp
  src/god.cpp
  src/mesh/mesh.cpp
  src/mesh/collision_fit.cpp src/mesh/collision_fit.hpp
  src/runner.cpp
  src/snapshot.cpp
  src/simulator.cpp
  src/physics.cpp
  src/object_physics.cpp
  src/mesh/mesh_io.cpp
  src/config/config.cpp
  src/config/animation.cpp
  src/config/seed.cpp
  src/objects/solid/mover.cpp
  src/objects/solid/soft_shell.cpp
  src/objects/solid/limp_body.cpp
  src/objects/solid/solid.cpp
  src/objects/solid/texture_path.cpp
  src/objects/urdf/urdf_object.cpp
  src/robots/robot_descriptions.cpp
)
add_library(srf_simulator::srf_simulator ALIAS srf_simulator_core)
target_compile_definitions(srf_simulator_core PRIVATE SRF_SIMULATOR_ROBOTS="${CMAKE_CURRENT_SOURCE_DIR}/data/robots" SRF_SIMULATOR_TEXTURES="${CMAKE_CURRENT_SOURCE_DIR}/data/textures")

target_include_directories(srf_simulator_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(srf_simulator_core PUBLIC srf_engine::srf_engine Threads::Threads mujoco::mujoco)
target_compile_features(srf_simulator_core PUBLIC cxx_std_20)
target_compile_options(srf_simulator_core PRIVATE -Wall -Wextra -Wpedantic)

# 바로 쓸 수 있는 로봇. 물건 · 월드는 data/ 의 설정 파일이다
add_library(srf_simulator_assets STATIC
  src/robots/wheeled_robot.cpp
  src/robots/flying_robot.cpp
  src/robots/urdf_robot_visualizer.cpp
  src/robots/robot_builder.cpp
  src/robots/urdf_export.cpp
)
add_library(srf_simulator::assets ALIAS srf_simulator_assets)
target_include_directories(srf_simulator_assets
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(srf_simulator_assets PUBLIC srf_simulator::srf_simulator)
target_compile_features(srf_simulator_assets PUBLIC cxx_std_20)
target_compile_options(srf_simulator_assets PRIVATE -Wall -Wextra -Wpedantic)

# 진실(월드/로봇) 화면과 시뮬레이터 실행기: Qt6가 필요하다.
find_package(Qt6 6.4 QUIET COMPONENTS Core Gui Widgets)
if(Qt6_FOUND)
  if(APPLE AND TARGET WrapOpenGL::WrapOpenGL)
    get_target_property(_srf_simulator_wrap_libs WrapOpenGL::WrapOpenGL INTERFACE_LINK_LIBRARIES)
    if(_srf_simulator_wrap_libs)
      list(FILTER _srf_simulator_wrap_libs EXCLUDE REGEX "AGL")
      set_target_properties(WrapOpenGL::WrapOpenGL PROPERTIES
        INTERFACE_LINK_LIBRARIES "${_srf_simulator_wrap_libs}")
    endif()
  endif()
  set(CMAKE_AUTOMOC ON)
  # 진실 화면: window/ (창) · view/ (화면 부품 — 카메라 · 장면 · 입력 · HUD) · view/render/ (CPU · GPU 렌더러)
  # 3D 장면 렌더러 (카메라 영상 · 진실 화면이 같이 쓴다): 삼각형 메시 + 재질 (텍스처 · 광택 · 투명 · 발광 · 곱하기 데칼) + 빛.
  #   CPU 래스터는 늘 되고, GPU 는 리눅스 EGL (cuda → gpu) · 맥 CGL (mps). 텍스처 읽기에 QImage 를 쓴다 (화면은 필요 없다)
  add_library(srf_simulator_render STATIC
    src/render/scene_renderer.cpp
    src/render/collada_file.cpp
    src/render/gpu_renderer.cpp
    src/render/textures.cpp
    src/render/scene_source.cpp
    src/render/surface_instance.cpp
    include/srf_simulator/render/scene_source.hpp
    include/srf_simulator/render/surface_instance.hpp
    include/srf_simulator/render/scene_renderer.hpp
    include/srf_simulator/render/collada_file.hpp
    include/srf_simulator/render/gpu_renderer.hpp
    include/srf_simulator/render/textures.hpp)
  add_library(srf_simulator::render ALIAS srf_simulator_render)
  target_include_directories(srf_simulator_render PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
  target_link_libraries(srf_simulator_render PUBLIC srf_simulator_core Qt6::Gui)  # 코어: World · 물체 화면 조각 (scene_source)
  target_compile_features(srf_simulator_render PUBLIC cxx_std_20)
  # USD 파일 가져오기 · 내보내기 (편집기의 File 메뉴): 읽는 이는 LightUSD (tinyusdz, Apache-2.0). 읽는 데 드는 부분 (src/next) 만 빌드하고 다른 라이브러리는 필요 없다
  option(SRF_SIMULATOR_USD "Import and export USD files (.usd .usda .usdc .usdz) in the editor" ON)
  if(SRF_SIMULATOR_USD)
    include(FetchContent)
    FetchContent_Declare(lightusd
      URL https://github.com/lighttransport/tinyusdz/archive/a596dad9366a079892de8b003a7793188b34551a.tar.gz  # v1.0.0
      SOURCE_SUBDIR src/next
      EXCLUDE_FROM_ALL)
    set(LIGHTUSD_NEXT_BUILD_TOOLS OFF CACHE INTERNAL "")
    set(LIGHTUSD_NEXT_WITH_ALLOCATOR OFF CACHE INTERNAL "")
    set(CMAKE_AUTOMOC OFF)
    FetchContent_MakeAvailable(lightusd)
    set(CMAKE_AUTOMOC ON)
    add_library(srf_simulator_usd STATIC src/usd/usd_import.cpp src/usd/usd_export.cpp
      include/srf_simulator/usd/usd_import.hpp include/srf_simulator/usd/usd_export.hpp)
    add_library(srf_simulator::usd ALIAS srf_simulator_usd)
    target_link_libraries(srf_simulator_usd PUBLIC srf_simulator_core PRIVATE srf_simulator_robots srf_simulator_render Qt6::Gui lightusd_next)
    target_compile_features(srf_simulator_usd PUBLIC cxx_std_20)
    target_compile_definitions(srf_simulator_usd PUBLIC SRF_SIMULATOR_USD=1)
    target_compile_definitions(srf_simulator_usd PRIVATE QT_NO_KEYWORDS)  # LightUSD 의 이름 slots 와 겹친다
    target_compile_options(srf_simulator_usd PRIVATE -Wall -Wextra -Wpedantic)
  endif()
  # 팔 달린 로봇 (srf-simulator 가 주는 로봇 중 자기 충돌 검사가 STL 메시를 읽는 것 — render 의 메시 읽기를 쓴다):
  #   robotis/open_manipulator_x · robotis/turtlebot3_manipulation
  add_library(srf_simulator_robots STATIC
    src/robots/arm_collision.cpp
    src/robots/arm.cpp
    src/robots/arm_robot.cpp
    src/robots/urdf_convert.cpp)
  add_library(srf_simulator::robots ALIAS srf_simulator_robots)
  target_link_libraries(srf_simulator_robots PUBLIC srf_simulator_assets srf_simulator_render)
  target_compile_features(srf_simulator_robots PUBLIC cxx_std_20)
  target_compile_options(srf_simulator_robots PRIVATE -Wall -Wextra -Wpedantic)
  # 오브젝트 갤러리: 같은 오브젝트를 seed 별로 나란히 그린 사진 (seed 마다 형태가 달라지는지 눈으로 본다)
  add_executable(srf_simulator_object_gallery tools/object_gallery.cpp)
  target_link_libraries(srf_simulator_object_gallery PRIVATE srf_simulator::assets srf_simulator_render Qt6::Gui)
  target_compile_options(srf_simulator_object_gallery PRIVATE -Wall -Wextra -Wpedantic)
  add_executable(srf_simulator_world tools/world.cpp)
  target_link_libraries(srf_simulator_world PRIVATE srf_simulator_robots srf_simulator_render Qt6::Gui)
  target_compile_options(srf_simulator_world PRIVATE -Wall -Wextra -Wpedantic)
  if(APPLE)
    find_library(SRF_SIMULATOR_OPENGL_FRAMEWORK OpenGL)
    if(SRF_SIMULATOR_OPENGL_FRAMEWORK)
      target_link_libraries(srf_simulator_render PUBLIC ${SRF_SIMULATOR_OPENGL_FRAMEWORK})
      target_compile_definitions(srf_simulator_render PRIVATE SRF_SIMULATOR_GPU_CGL)
    endif()
  else()
    find_package(OpenGL QUIET COMPONENTS OpenGL EGL)
    if(OpenGL_OpenGL_FOUND AND OpenGL_EGL_FOUND)
      target_link_libraries(srf_simulator_render PUBLIC OpenGL::OpenGL OpenGL::EGL)
      target_compile_definitions(srf_simulator_render PRIVATE SRF_SIMULATOR_GPU_EGL)
    endif()
  endif()

  # 진실 화면 (렌더 인스턴스 장면): GPU (OpenGL) 화면 + CPU (같은 렌더러) 대체 + Ctrl+마우스 장면 편집 · 패널을 붙이는 창.
  #   장면은 SharedScene (시뮬레이션 스레드가 채운다). 카메라와 같은 렌더러 · 같은 장면 데이터라 카메라 영상과 같아 보인다
  find_package(Qt6 6.4 QUIET COMPONENTS OpenGL OpenGLWidgets)
  if(TARGET Qt6::OpenGLWidgets)
    add_library(srf_simulator_scene STATIC
      src/scene/scene_view.cpp
      src/scene/gpu_scene_view.cpp
      src/scene/god_control.cpp
      include/srf_simulator/scene/god_control.hpp
      include/srf_simulator/scene/scene_view.hpp
      include/srf_simulator/scene/gpu_scene_view.hpp
      include/srf_simulator/scene/shared_scene.hpp
      include/srf_simulator/scene/scene_pick.hpp
      include/srf_simulator/scene/scene_edit.hpp
      include/srf_simulator/scene/sim_ui_plugin.hpp)
    add_library(srf_simulator::scene ALIAS srf_simulator_scene)
    target_include_directories(srf_simulator_scene PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
    target_link_libraries(srf_simulator_scene PUBLIC srf_simulator_render srf_simulator_core Qt6::Widgets Qt6::OpenGL Qt6::OpenGLWidgets)
    target_compile_features(srf_simulator_scene PUBLIC cxx_std_20)
    # 월드 · 물건 편집기
    add_executable(srf_simulator_editor
      src/main.cpp
      src/editor/documents.cpp src/editor/documents.hpp
      src/editor/connect.cpp src/editor/connect.hpp
      src/editor/fields.cpp
      src/editor/drawing.cpp
      src/editor/bones.cpp src/editor/bones.hpp
      src/editor/inspector.cpp src/editor/inspector.hpp
      src/editor/library.cpp src/editor/library.hpp
      src/editor/outline.cpp src/editor/outline.hpp
      src/editor/stage.cpp src/editor/stage.hpp
      src/editor/timeline.cpp src/editor/timeline.hpp src/editor/curve.cpp src/editor/curve.hpp
      src/editor/windows.cpp src/editor/windows.hpp)
    target_link_libraries(srf_simulator_editor PRIVATE srf_simulator_scene srf_simulator_robots $<TARGET_NAME_IF_EXISTS:srf_simulator_usd>)
    target_compile_options(srf_simulator_editor PRIVATE -Wall -Wextra -Wpedantic)
  else()
    message(STATUS "srf/simulator: Qt6 OpenGLWidgets 가 없어 진실 화면 (srf_simulator::scene) 은 건너뛴다")
  endif()

  add_library(srf_simulator_qt STATIC
    src/window/simulator_window.cpp
    src/view/simulator_view.cpp
    src/view/orbit_camera.cpp
    src/view/scene.cpp
    src/view/teleop.cpp
    src/view/object_drag.cpp
    src/view/hud.cpp
    src/view/render/cpu_renderer.cpp
    src/view/render/gpu_renderer.cpp
    include/srf_simulator/simulator_window.hpp
    include/srf_simulator/window/simulator_window.hpp
    include/srf_simulator/view/simulator_view.hpp
    include/srf_simulator/view/orbit_camera.hpp
    include/srf_simulator/view/scene.hpp
    include/srf_simulator/view/teleop.hpp
    include/srf_simulator/view/object_drag.hpp
    include/srf_simulator/view/hud.hpp
    include/srf_simulator/view/render/cpu_renderer.hpp
    include/srf_simulator/view/render/gpu_renderer.hpp
  )
  add_library(srf_simulator::qt ALIAS srf_simulator_qt)
  target_include_directories(srf_simulator_qt
    PUBLIC
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
      $<INSTALL_INTERFACE:include>
  )
  target_link_libraries(srf_simulator_qt PUBLIC
    srf_simulator::srf_simulator Qt6::Core Qt6::Gui Qt6::Widgets)
  target_compile_options(srf_simulator_qt PRIVATE -Wall -Wextra -Wpedantic)

  # GPU 렌더링 (Qt RHI: Metal · D3D · Vulkan · OpenGL): Qt 6.7 이상 + ShaderTools 가 있을 때만. 없으면 CPU (QPainter) 만으로 빌드한다
  option(SRF_SIMULATOR_GPU "Render the truth view on the GPU with Qt RHI when available" ON)
  if(SRF_SIMULATOR_GPU AND Qt6_VERSION VERSION_GREATER_EQUAL 6.7)
    find_package(Qt6 6.7 QUIET OPTIONAL_COMPONENTS ShaderTools GuiPrivate ShaderToolsPrivate)
    if(TARGET Qt6::ShaderTools AND TARGET Qt6::GuiPrivate AND TARGET Qt6::ShaderToolsPrivate)
      target_sources(srf_simulator_qt PRIVATE src/view/render/gpu_surface.cpp src/view/render/gpu_surface.hpp src/view/render/gpu_scene.hpp)
      target_include_directories(srf_simulator_qt PRIVATE src/view/render)  # gpu_surface.hpp · gpu_scene.hpp (공개하지 않는 내부 헤더)
      target_link_libraries(srf_simulator_qt PUBLIC Qt6::ShaderTools Qt6::GuiPrivate Qt6::ShaderToolsPrivate)
      target_compile_definitions(srf_simulator_qt PUBLIC SRF_SIMULATOR_GPU=1)
      message(STATUS "srf/simulator: GPU 렌더링 (Qt RHI) 켬 — SRF_SIM_RENDER=cpu 로 CPU 로 강제할 수 있다")
    else()
      message(STATUS "srf/simulator: Qt ShaderTools/GuiPrivate 가 없어 CPU 렌더링만")
    endif()
  endif()

  if(SRF_BUILD_EXAMPLES AND TARGET srf_viz::qt)
    add_executable(srf_simulator
      examples/demo/main.cpp
      examples/demo/robot_bridge_node.cpp
      examples/demo/map_publisher_node.cpp
    )
    target_include_directories(srf_simulator PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/examples/demo)
    target_link_libraries(srf_simulator PRIVATE
      srf_simulator::assets
      srf_simulator::qt
      srf_viz::qt
      srf_localization::srf_localization
    )
    target_compile_definitions(srf_simulator PRIVATE
      SRF_SIMULATOR_URDF="${CMAKE_CURRENT_SOURCE_DIR}/data/robots/robotis/turtlebot3_description/urdf/turtlebot3_waffle_pi.urdf"
    )
    target_compile_options(srf_simulator_core PRIVATE -Wall -Wextra -Wpedantic)
  endif()
else()
  message(STATUS "srf/simulator: Qt6를 찾지 못해 SimulatorWindow/앱은 건너뛴다")
endif()

# Tests use the engine's test framework (srf-engine/tests).
if((SRF_SIMULATOR_BUILD_TESTS OR SRF_BUILD_TESTS) AND TARGET srf_simulator::render)  # 시험은 render 가 있어야 (Pi 크로스 빌드엔 Qt · GL 없음)
  enable_testing()
  file(GLOB _srf_simulator_test_sources CONFIGURE_DEPENDS tests/test_*.cpp)  # 시험 파일마다 SRF_TEST
  add_executable(srf_simulator_tests
    ${_srf_simulator_test_sources}
    ${SRF_ENGINE_SOURCE_DIR}/tests/test_main.cpp
    src/editor/documents.cpp src/editor/documents.hpp  # 편집기의 문서 (창 없이)
    src/editor/connect.cpp src/editor/connect.hpp
    src/editor/fields.cpp src/editor/fields.hpp
  )
  target_include_directories(srf_simulator_tests PRIVATE ${SRF_ENGINE_SOURCE_DIR}/tests)
  target_link_libraries(srf_simulator_tests PRIVATE srf_simulator::assets srf_simulator::render srf_simulator::robots srf_localization::srf_localization $<TARGET_NAME_IF_EXISTS:srf_simulator_usd>)
  target_compile_definitions(srf_simulator_tests PRIVATE
    SRF_SIMULATOR_URDF="${CMAKE_CURRENT_SOURCE_DIR}/data/robots/robotis/turtlebot3_description/urdf/turtlebot3_waffle_pi.urdf"
  )
  target_compile_options(srf_simulator_tests PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME srf_simulator_tests COMMAND srf_simulator_tests)
endif()

install(TARGETS srf_simulator_core srf_simulator_assets ARCHIVE DESTINATION lib)
if(Qt6_FOUND)
  install(TARGETS srf_simulator_qt ARCHIVE DESTINATION lib)
endif()
install(DIRECTORY include/ DESTINATION include)

# artifacts/lang 을 글이 있는 라이브러리에 (데모 · 도구는 이들을 통해 받는다)
srf_engine_translations(srf_simulator_core)
