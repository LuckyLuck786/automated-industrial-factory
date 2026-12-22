cmake_minimum_required(VERSION 3.20)

# An x86_64 CMake running under Rosetta would otherwise build Intel binaries
# on Apple silicon. Default to the machine's native architecture.
if(CMAKE_HOST_APPLE AND NOT CMAKE_OSX_ARCHITECTURES)
  execute_process(COMMAND sysctl -n hw.optional.arm64
                  OUTPUT_VARIABLE FACTORY_HOST_ARM64 OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
  if(FACTORY_HOST_ARM64 STREQUAL "1")
    set(CMAKE_OSX_ARCHITECTURES arm64 CACHE STRING "Target architecture")
  endif()
endif()

project(AutomatedIndustrialFactory VERSION 1.0.0 LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(FACTORY_BUILD_APP "Build the OpenGL application (needs GLFW)" ON)

if(MSVC)
  set(FACTORY_WARNINGS /W4)
  # Sources are UTF-8; fopen/sscanf are standard C, not deprecated.
  add_compile_options(/utf-8)
  add_compile_definitions(_CRT_SECURE_NO_WARNINGS)
else()
  set(FACTORY_WARNINGS -Wall -Wextra -Wpedantic -Wshadow)
endif()

# ---------------------------------------------------------------------------
# Core library: every FCG algorithm and the simulation engine. It has no
# OpenGL dependency, so the unit tests link it without a window or GPU.
# ---------------------------------------------------------------------------
add_library(factory_core STATIC
  src/matrix.c
  src/transformations.c
  src/bezier.c
  src/kinematics.c
  src/collision.c
  src/clipping.c
  src/gripper.c
  src/robot.c
  src/conveyor.c
  src/production.c
  src/simulation.c
  src/orders.c
  src/videowall_layout.c
  src/energy.c
  src/heatmap.c
  src/agv.c
  src/oee.c
  src/maintenance.c
  src/ssao_kernel.c
  src/workers.c
  src/tangents.c # feature 10: tangent frames for normal mapping
  src/asrs.c
  src/loader.c
  src/welding.c
  src/particles.c
  src/overhead.c
  src/daylight.c # feature 11: day/night model and cascade fitting
  src/culling.c # feature 14: view-frustum planes and the frustum/AABB test
  src/draw_list.c # feature 14: instanced draw lists (GL-free grouping)
)
target_include_directories(factory_core PUBLIC include)
target_compile_options(factory_core PRIVATE ${FACTORY_WARNINGS})
if(NOT MSVC)
  target_link_libraries(factory_core PUBLIC m)
endif()

# ---------------------------------------------------------------------------
# Unit tests (CTest)
# ---------------------------------------------------------------------------
enable_testing()
foreach(test_name matrix bezier collision kinematics production ssao workers tangents asrs energy welding agv oee overhead videowall orders daylight culling loader)
  add_executable(test_${test_name} tests/test_${test_name}.c)
  target_link_libraries(test_${test_name} PRIVATE factory_core)
  target_compile_options(test_${test_name} PRIVATE ${FACTORY_WARNINGS})
  add_test(NAME ${test_name} COMMAND test_${test_name})
endforeach()

# ---------------------------------------------------------------------------
# OpenGL application
# ---------------------------------------------------------------------------
if(FACTORY_BUILD_APP)
  # GLFW 3.4: use an installed package, otherwise fetch the pinned release.
  find_package(glfw3 3.4 QUIET)
  if(NOT glfw3_FOUND)
    include(FetchContent)
    set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_WAYLAND OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(glfw
      GIT_REPOSITORY https://github.com/glfw/glfw.git
      GIT_TAG 7b6aead9fb88b3623e3b3725ebb42670cbe4c579) # tag 3.4
    FetchContent_MakeAvailable(glfw)
  endif()

  add_library(glad STATIC third_party/glad/src/gl.c)
  target_include_directories(glad SYSTEM PUBLIC third_party/glad/include)

  # Header-only libraries compiled once, without the project's warning flags.
  add_library(factory_third_party STATIC src/third_party.c)
  target_include_directories(factory_third_party SYSTEM PUBLIC third_party/cgltf third_party/stb)

  add_executable(factory
    src/main.c
    src/application.c
    src/screens.c
    src/dashboard.c
    src/ui_oee.c
    src/ui_energy.c
    src/heatmap_render.c # feature 7: heat map floor overlay
    src/ui_orders.c
    src/renderer.c
    src/ssao.c
    src/post.c # feature 10: HDR target, bloom, floor reflections, tone mapping
    src/shafts.c # feature 11: day/night lights, light shafts
    src/lighting.c
    src/camera.c
    src/input.c
    src/ui.c
    src/video_wall.c
    src/model_loader.c
    src/factory_scene.c
    src/agv_scene.c
    src/ui_agv.c
    src/workers_scene.c
    src/ui_workers.c
    src/ui_asrs.c
    src/ui_welding.c
    src/ui_overhead.c
  )
  target_link_libraries(factory PRIVATE factory_core factory_third_party glad glfw)
  target_compile_options(factory PRIVATE ${FACTORY_WARNINGS})
  target_compile_definitions(factory PRIVATE FACTORY_SOURCE_DIR="${CMAKE_SOURCE_DIR}")

  # `cmake --install build --prefix dist` produces a self-contained folder:
  # the executable next to its shaders, fonts and exported models.
  install(TARGETS factory RUNTIME DESTINATION .)
  install(DIRECTORY shaders DESTINATION .)
  install(DIRECTORY assets/fonts DESTINATION assets)
  install(FILES blender/exports/factory.glb blender/exports/machines.glb blender/exports/robot.glb
                blender/exports/products.glb DESTINATION blender/exports)
endif()
