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
  src/runner.cpp
  src/snapshot.cpp
  src/simulator.cpp
  src/physics.cpp
)
add_library(srf_simulator::srf_simulator ALIAS srf_simulator_core)

target_include_directories(srf_simulator_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(srf_simulator_core PUBLIC srf_engine::srf_engine Threads::Threads mujoco::mujoco)
target_compile_features(srf_simulator_core PUBLIC cxx_std_20)
target_compile_options(srf_simulator_core PRIVATE -Wall -Wextra -Wpedantic)

# 바로 쓸 수 있는 월드/오브젝트/ROS 어댑터. 앱은 필요한 것만 골라 쓰거나
# 자기 월드/로봇을 만들어 Simulator에 직접 넣으면 된다.
add_library(srf_simulator_assets STATIC
  src/worlds/maze_world.cpp
  src/worlds/room_world.cpp
  src/objects/puck.cpp
  src/objects/obstacle.cpp
  src/robots/turtlebot/turtlebot.cpp
  src/robots/drone/drone.cpp
  src/robots/turtlebot_manipulator/turtlebot_manipulator.cpp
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
  add_library(srf_simulator_qt STATIC
    src/simulator_window.cpp
    include/srf_simulator/simulator_window.hpp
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
      SRF_SIMULATOR_URDF="${CMAKE_CURRENT_SOURCE_DIR}/data/turtlebot.urdf"
    )
    target_compile_options(srf_simulator_core PRIVATE -Wall -Wextra -Wpedantic)
  endif()
else()
  message(STATUS "srf/simulator: Qt6를 찾지 못해 SimulatorWindow/앱은 건너뛴다")
endif()

# Tests use the engine's test framework (srf-engine/tests).
if(SRF_SIMULATOR_BUILD_TESTS OR SRF_BUILD_TESTS)
  enable_testing()
  add_executable(srf_simulator_tests
    tests/test_sim.cpp
    ${SRF_ENGINE_SOURCE_DIR}/tests/test_main.cpp
  )
  target_include_directories(srf_simulator_tests PRIVATE ${SRF_ENGINE_SOURCE_DIR}/tests)
  target_link_libraries(srf_simulator_tests PRIVATE srf_simulator::assets srf_localization::srf_localization)
  target_compile_definitions(srf_simulator_tests PRIVATE
    SRF_SIMULATOR_URDF="${CMAKE_CURRENT_SOURCE_DIR}/data/turtlebot.urdf"
  )
  target_compile_options(srf_simulator_tests PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME srf_simulator_tests COMMAND srf_simulator_tests)
endif()

install(TARGETS srf_simulator_core srf_simulator_assets ARCHIVE DESTINATION lib)
if(Qt6_FOUND)
  install(TARGETS srf_simulator_qt ARCHIVE DESTINATION lib)
endif()
install(DIRECTORY include/ DESTINATION include)
