cmake_minimum_required(VERSION 3.16)
project(uav_sword_brain LANGUAGES CXX)

# 2단계 C++ 두뇌. 계산 코어(sword_core)는 소켓·드론 라이브러리를 쓰지 않는다.
option(BRAIN_BUILD_TESTS "gtest 시험 빌드" ON)
option(BRAIN_WITH_CRAZYFLIE "Crazyflie 백엔드 (crazyflie-link-cpp, libusb 필요)" OFF)
option(BRAIN_WERROR "경고를 오류로" OFF)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_library(brain_warnings INTERFACE)
if(MSVC)
  # /fp:precise 는 곱셈-덧셈을 합치지 않는다 -> Python 판과 같은 순서로 계산
  target_compile_options(brain_warnings INTERFACE /W4 /utf-8 /fp:precise /permissive-)
  target_compile_definitions(brain_warnings INTERFACE _CRT_SECURE_NO_WARNINGS NOMINMAX)
  if(BRAIN_WERROR)
    target_compile_options(brain_warnings INTERFACE /WX)
  endif()
else()
  # -ffp-contract=off: FMA 로 합치지 않음 (Python 판과 같은 반올림)
  target_compile_options(brain_warnings INTERFACE -Wall -Wextra -Wpedantic -Wshadow -ffp-contract=off)
  if(BRAIN_WERROR)
    target_compile_options(brain_warnings INTERFACE -Werror)
  endif()
endif()

add_library(sword_core STATIC
  src/packet.cpp
  src/sword_logic.cpp
  src/filters.cpp
  src/safety.cpp
  src/brain.cpp
  src/sinks.cpp
)
target_include_directories(sword_core PUBLIC include)
target_link_libraries(sword_core PRIVATE brain_warnings)

find_package(Threads REQUIRED)

add_executable(sword_brain src/main_brain.cpp src/udp.cpp)
target_link_libraries(sword_brain PRIVATE sword_core brain_warnings Threads::Threads)
if(WIN32)
  target_link_libraries(sword_brain PRIVATE ws2_32)
endif()

add_executable(sword_replay src/main_replay.cpp)
target_link_libraries(sword_replay PRIVATE sword_core brain_warnings)

if(BRAIN_WITH_CRAZYFLIE)
  include(FetchContent)
  set(BUILD_PYTHON_BINDINGS OFF CACHE BOOL "" FORCE)
  set(BUILD_CPP_EXAMPLES OFF CACHE BOOL "" FORCE)
  FetchContent_Declare(cflink
    GIT_REPOSITORY https://github.com/bitcraze/crazyflie-link-cpp.git
    GIT_TAG 598dea123326652e8e82ea642abaff3496e922fe
    GIT_SUBMODULES libusb   # Windows 에서만 libusb 를 같이 빌드. pybind11 은 받지 않음
  )
  FetchContent_MakeAvailable(cflink)
  target_sources(sword_brain PRIVATE src/crazyflie_sink.cpp)
  target_include_directories(sword_brain PRIVATE ${cflink_SOURCE_DIR}/include)
  target_compile_definitions(sword_brain PRIVATE BRAIN_HAVE_CRAZYFLIE)
  target_link_libraries(sword_brain PRIVATE crazyflieLinkCpp)
endif()

if(BRAIN_BUILD_TESTS)
  enable_testing()
  find_package(GTest QUIET)
  if(NOT GTest_FOUND)
    include(FetchContent)
    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
    set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(googletest
      URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.tar.gz
      URL_HASH SHA256=8ad598c73ad796e0d8280b082cebd82a630d73e73cd3c70057938a6501bba5d7
    )
    FetchContent_MakeAvailable(googletest)
  endif()
  include(GoogleTest)

  add_executable(brain_tests
    test/test_packet.cpp
    test/test_parity.cpp
    test/test_filters.cpp
    test/test_safety_brain.cpp
    test/test_crtp.cpp
  )
  target_link_libraries(brain_tests PRIVATE sword_core brain_warnings GTest::gtest_main)
  target_compile_definitions(brain_tests PRIVATE BRAIN_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
  gtest_discover_tests(brain_tests DISCOVERY_TIMEOUT 60)

  # 실시간 경로가 메모리를 새로 잡지 않는지 (전역 operator new 를 바꿔 세므로 따로 실행 파일)
  add_executable(realtime_tests test/test_realtime.cpp)
  target_link_libraries(realtime_tests PRIVATE sword_core brain_warnings GTest::gtest_main)
  target_compile_definitions(realtime_tests PRIVATE BRAIN_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
  gtest_discover_tests(realtime_tests DISCOVERY_TIMEOUT 60)
endif()
