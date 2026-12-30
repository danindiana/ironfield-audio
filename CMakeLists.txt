cmake_minimum_required(VERSION 3.24)
project(ironfield_audio VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(IAE_BUILD_GUI "Build standalone graphical Audio Laboratory (SDL3 + OpenGL3 + Dear ImGui)" ON)
option(IAE_BUILD_DEMO "Build standalone synthetic moving-vehicle demo" ON)
option(IAE_BUILD_TESTS "Build Catch2 v3 regression test suite" ON)
option(IAE_BUILD_BENCHMARKS "Build 100/1k/10k virtualization benchmarks" ON)
option(IAE_BUILD_TOOLS "Build offline procedural sound asset factory" ON)
option(IAE_ENABLE_SDL3_AUDIO "Enable SDL3 native Linux PipeWire/PulseAudio/ALSA audio backend" ON)
option(IAE_ENABLE_CUDA_BENCH "Enable optional offline CUDA batch spectral benchmark" OFF)
option(IAE_ENABLE_SANITIZERS "Enable ASan + UBSan for C++ targets" OFF)
option(IAE_ENABLE_TSAN "Enable ThreadSanitizer (TSan) for C++ targets" OFF)

if(IAE_ENABLE_SANITIZERS AND IAE_ENABLE_TSAN)
  message(FATAL_ERROR "Cannot enable both ASan/UBSan and TSan simultaneously")
endif()

if(IAE_ENABLE_SANITIZERS)
  if(IAE_ENABLE_CUDA_BENCH)
    message(WARNING "Disabling CUDA bench because IAE_ENABLE_SANITIZERS=ON")
    set(IAE_ENABLE_CUDA_BENCH OFF)
  endif()
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -g)
  add_link_options(-fsanitize=address,undefined)
elseif(IAE_ENABLE_TSAN)
  add_compile_options(-fsanitize=thread -fno-omit-frame-pointer -g)
  add_link_options(-fsanitize=thread)
endif()

# Enforce deterministic IEEE-754 arithmetic for offline waveform regression tests
foreach(_iae_flag_var
  CMAKE_CXX_FLAGS
  CMAKE_CXX_FLAGS_RELEASE
  CMAKE_CXX_FLAGS_RELWITHDEBINFO
  CMAKE_CXX_FLAGS_MINSIZEREL
  CMAKE_CXX_FLAGS_DEBUG)
  if(${_iae_flag_var} MATCHES "-ffast-math|-Ofast")
    message(FATAL_ERROR "Ironfield Audio Engine forbids -ffast-math / -Ofast in ${_iae_flag_var}")
  endif()
endforeach()

set(IAE_STRICT_FP_FLAGS -ffp-contract=off -fno-fast-math -fexcess-precision=standard)
set(IAE_WARN_FLAGS -Wall -Wextra -Wpedantic)

include(FetchContent)
set(FETCHCONTENT_UPDATES_DISCONNECTED ON)

# Reuse sibling local FetchContent source cache when available so offline builds succeed immediately
set(_SIBLING_DEPS "${CMAKE_CURRENT_SOURCE_DIR}/../ironfield/build/_deps")
macro(iae_declare_dep NAME SUBDIR REPO TAG)
  if(EXISTS "${_SIBLING_DEPS}/${SUBDIR}")
    FetchContent_Declare(${NAME} SOURCE_DIR "${_SIBLING_DEPS}/${SUBDIR}")
  else()
    FetchContent_Declare(${NAME} GIT_REPOSITORY ${REPO} GIT_TAG ${TAG} GIT_SHALLOW TRUE)
  endif()
endmacro()

if(NOT TARGET nlohmann_json::nlohmann_json)
  iae_declare_dep(nlohmann_json nlohmann_json-src https://github.com/nlohmann/json.git v3.11.3)
  FetchContent_MakeAvailable(nlohmann_json)
endif()

if(IAE_BUILD_TESTS)
  iae_declare_dep(Catch2 catch2-src https://github.com/catchorg/Catch2.git v3.8.0)
  FetchContent_MakeAvailable(Catch2)
endif()

set(IAE_HAS_SDL3 OFF)
if(IAE_ENABLE_SDL3_AUDIO OR IAE_BUILD_GUI)
  set(SDL_TEST_LIBRARY OFF CACHE BOOL "" FORCE)
  set(SDL_TESTS OFF CACHE BOOL "" FORCE)
  set(SDL_EXAMPLES OFF CACHE BOOL "" FORCE)
  set(SDL_SHARED OFF CACHE BOOL "" FORCE)
  set(SDL_STATIC ON CACHE BOOL "" FORCE)
  iae_declare_dep(SDL3 sdl3-src https://github.com/libsdl-org/SDL.git release-3.2.8)
  FetchContent_MakeAvailable(SDL3)
  set(IAE_HAS_SDL3 ON)
endif()

if(IAE_BUILD_GUI)
  iae_declare_dep(imgui imgui-src https://github.com/ocornut/imgui.git v1.91.8)
  FetchContent_Populate(imgui)
  find_package(OpenGL REQUIRED)
  add_library(iae_imgui STATIC
    "${imgui_SOURCE_DIR}/imgui.cpp"
    "${imgui_SOURCE_DIR}/imgui_draw.cpp"
    "${imgui_SOURCE_DIR}/imgui_tables.cpp"
    "${imgui_SOURCE_DIR}/imgui_widgets.cpp"
    "${imgui_SOURCE_DIR}/backends/imgui_impl_sdl3.cpp"
    "${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp"
  )
  target_include_directories(iae_imgui PUBLIC
    "${imgui_SOURCE_DIR}"
    "${imgui_SOURCE_DIR}/backends"
  )
  target_link_libraries(iae_imgui PUBLIC SDL3::SDL3 OpenGL::GL)
endif()

find_package(Threads REQUIRED)

# Optional FFTW3f for offline tools
find_package(PkgConfig QUIET)
set(IAE_HAS_FFTW3F OFF)
if(PkgConfig_FOUND)
  pkg_check_modules(FFTW3F QUIET fftw3f)
  if(FFTW3F_FOUND)
    set(IAE_HAS_FFTW3F ON)
    message(STATUS "IAE: Found FFTW3f ${FFTW3F_VERSION}")
  endif()
endif()

# =============================================================================
# Core Real-Time Audio Library (libiae_core) — Zero mandatory GUI/GPU deps
# =============================================================================
add_library(iae_core STATIC
  src/dsp/dsp_primitives.cpp
  src/streaming/wav_io.cpp
  src/streaming/audio_streaming.cpp
  src/mixer/audio_mixer.cpp
  src/spatial/spatializer.cpp
  src/spatial/virtualizer.cpp
  src/acoustics/acoustics_engine.cpp
  src/vehicles/vehicle_profile.cpp
  src/vehicles/vehicle_audio.cpp
  src/environment/environment_audio.cpp
  src/effects/effects_audio.cpp
  src/dialogue/dialogue_system.cpp
  src/core/audio_device.cpp
  src/core/audio_engine.cpp
)

target_include_directories(iae_core PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/src"
)

target_compile_options(iae_core PRIVATE ${IAE_STRICT_FP_FLAGS} ${IAE_WARN_FLAGS})
target_link_libraries(iae_core PUBLIC
  nlohmann_json::nlohmann_json
  Threads::Threads
  ${CMAKE_DL_LIBS}
)

if(IAE_HAS_SDL3 AND IAE_ENABLE_SDL3_AUDIO)
  target_compile_definitions(iae_core PUBLIC IAE_HAS_SDL3_AUDIO=1)
  target_link_libraries(iae_core PUBLIC SDL3::SDL3)
endif()

# =============================================================================
# Standalone Synthetic Moving-Vehicle Demo (Mandatory Deliverable Sec. 32)
# =============================================================================
if(IAE_BUILD_DEMO)
  add_executable(iae_demo apps/demo_main.cpp)
  target_compile_options(iae_demo PRIVATE ${IAE_STRICT_FP_FLAGS} ${IAE_WARN_FLAGS})
  target_link_libraries(iae_demo PRIVATE iae_core)
endif()

# =============================================================================
# Standalone Graphical Audio Laboratory (Directive Sec. 27)
# =============================================================================
if(IAE_BUILD_GUI AND IAE_HAS_SDL3)
  add_executable(iae_audio_lab apps/audio_lab_main.cpp)
  target_compile_options(iae_audio_lab PRIVATE ${IAE_STRICT_FP_FLAGS} ${IAE_WARN_FLAGS})
  target_link_libraries(iae_audio_lab PRIVATE iae_core iae_imgui SDL3::SDL3 OpenGL::GL)
endif()

# =============================================================================
# Offline Procedural Sound Asset Factory (Directive Sec. 22, 25, 31)
# =============================================================================
if(IAE_BUILD_TOOLS)
  add_executable(iae_asset_factory
    tools/synthesis/asset_factory_main.cpp
    tools/processing/audio_analyzer.cpp
  )
  target_include_directories(iae_asset_factory PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
  target_compile_options(iae_asset_factory PRIVATE ${IAE_STRICT_FP_FLAGS} ${IAE_WARN_FLAGS})
  target_link_libraries(iae_asset_factory PRIVATE iae_core)
  if(IAE_HAS_FFTW3F)
    target_compile_definitions(iae_asset_factory PRIVATE IAE_HAS_FFTW3F=1)
    target_include_directories(iae_asset_factory PRIVATE ${FFTW3F_INCLUDE_DIRS})
    target_link_libraries(iae_asset_factory PRIVATE ${FFTW3F_LIBRARIES})
  endif()
endif()

# =============================================================================
# Reproducible Virtualization & Stress Benchmarks (Directive Sec. 29)
# =============================================================================
if(IAE_BUILD_BENCHMARKS)
  add_executable(iae_bench benchmarks/bench_main.cpp)
  target_compile_options(iae_bench PRIVATE ${IAE_STRICT_FP_FLAGS} ${IAE_WARN_FLAGS})
  target_link_libraries(iae_bench PRIVATE iae_core)
endif()

# =============================================================================
# Catch2 v3 Regression & Deterministic Waveform Test Suite (Directive Sec. 30)
# =============================================================================
if(IAE_BUILD_TESTS)
  enable_testing()
  add_executable(iae_tests tests/test_iae_suite.cpp)
  target_compile_options(iae_tests PRIVATE ${IAE_STRICT_FP_FLAGS} ${IAE_WARN_FLAGS})
  target_link_libraries(iae_tests PRIVATE iae_core Catch2::Catch2WithMain)
  include(CTest)
  add_test(NAME iae_regression_suite COMMAND iae_tests)
endif()
