cmake_minimum_required(VERSION 3.16)
project(AutonomousDrone
    VERSION 1.0.0
    DESCRIPTION "Autonomous Drone Control System"
    LANGUAGES CXX
)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# Make Homebrew packages discoverable on macOS (Apple Silicon: /opt/homebrew)
if(APPLE)
    list(APPEND CMAKE_PREFIX_PATH /opt/homebrew)
endif()

# ─── Dependencies ─────────────────────────────────────────────────────────────
include(FetchContent)

# Dear ImGui — immediate-mode GUI (fetched automatically at configure time)
# To update: change the GIT_TAG to a newer release tag from github.com/ocornut/imgui
FetchContent_Declare(
    imgui
    GIT_REPOSITORY https://github.com/ocornut/imgui.git
    GIT_TAG        v1.91.5
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(imgui)

find_package(OpenGL REQUIRED)
find_package(glfw3  REQUIRED)

# ─── ImGui library (third-party – warnings suppressed) ────────────────────────
add_library(imgui_lib STATIC
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp
)
target_include_directories(imgui_lib PUBLIC
    ${imgui_SOURCE_DIR}
    ${imgui_SOURCE_DIR}/backends
)
target_link_libraries(imgui_lib PUBLIC glfw OpenGL::GL)
target_compile_options(imgui_lib PRIVATE -w)  # suppress third-party warnings

# ─── Strict warnings applied to our own targets ───────────────────────────────
set(DRONE_WARNINGS
    -Wall -Wextra -Wpedantic
    -Wshadow -Wnon-virtual-dtor -Wold-style-cast -Wcast-align
    -Woverloaded-virtual -Wconversion -Wsign-conversion
    -Wnull-dereference -Wformat=2
)

# ─── Drone core library ───────────────────────────────────────────────────────
set(LIB_SOURCES
    src/drone.cpp
    src/sensor.cpp
    src/flight_controller.cpp
    src/navigation.cpp
)

add_library(drone_core STATIC ${LIB_SOURCES})
target_include_directories(drone_core PUBLIC
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/config
)
target_compile_options(drone_core PRIVATE ${DRONE_WARNINGS})

# ─── Main executable ──────────────────────────────────────────────────────────
add_executable(autonomous_drone
    src/main.cpp
    src/visualizer.cpp
    src/fpv_renderer.cpp
)
target_link_libraries(autonomous_drone PRIVATE drone_core imgui_lib)
target_compile_definitions(autonomous_drone PRIVATE GL_SILENCE_DEPRECATION)

if(APPLE)
    target_link_libraries(autonomous_drone PRIVATE
        "-framework Cocoa"
        "-framework IOKit"
        "-framework CoreVideo"
    )
endif()

# ─── Tests ────────────────────────────────────────────────────────────────────
enable_testing()

add_executable(test_drone tests/test_drone.cpp)
target_link_libraries(test_drone PRIVATE drone_core)
target_compile_options(test_drone PRIVATE ${DRONE_WARNINGS})
add_test(NAME DroneTests COMMAND test_drone)

add_executable(test_pid tests/test_pid.cpp)
target_link_libraries(test_pid PRIVATE drone_core)
target_compile_options(test_pid PRIVATE ${DRONE_WARNINGS})
add_test(NAME PIDTests COMMAND test_pid)

add_executable(test_navigation_bug tests/test_navigation_bug.cpp)
target_link_libraries(test_navigation_bug PRIVATE drone_core)
target_compile_options(test_navigation_bug PRIVATE ${DRONE_WARNINGS})
add_test(NAME NavigationBug COMMAND test_navigation_bug)

add_executable(test_pid_windup tests/test_pid_windup.cpp)
target_link_libraries(test_pid_windup PRIVATE drone_core)
target_compile_options(test_pid_windup PRIVATE ${DRONE_WARNINGS})
add_test(NAME PIDWindup COMMAND test_pid_windup)

add_executable(test_solo_flight tests/test_solo_flight.cpp)
target_link_libraries(test_solo_flight PRIVATE drone_core)
target_compile_options(test_solo_flight PRIVATE ${DRONE_WARNINGS})
add_test(NAME SoloFlight COMMAND test_solo_flight)

add_executable(test_physics tests/test_physics.cpp)
target_link_libraries(test_physics PRIVATE drone_core)
target_compile_options(test_physics PRIVATE ${DRONE_WARNINGS})
add_test(NAME PhysicsModel COMMAND test_physics)

add_executable(test_vehicle_config tests/test_vehicle_config.cpp)
target_link_libraries(test_vehicle_config PRIVATE drone_core)
target_compile_options(test_vehicle_config PRIVATE ${DRONE_WARNINGS})
add_test(NAME VehicleConfig COMMAND test_vehicle_config)

add_executable(test_sensors tests/test_sensors.cpp)
target_link_libraries(test_sensors PRIVATE drone_core)
target_compile_options(test_sensors PRIVATE ${DRONE_WARNINGS})
add_test(NAME EnhancedSensors COMMAND test_sensors)

add_executable(test_terrain tests/test_terrain.cpp)
target_link_libraries(test_terrain PRIVATE drone_core)
target_compile_options(test_terrain PRIVATE ${DRONE_WARNINGS})
add_test(NAME Terrain COMMAND test_terrain)

add_executable(test_ros2_bridge tests/test_ros2_bridge.cpp)
target_link_libraries(test_ros2_bridge PRIVATE drone_core)
target_compile_options(test_ros2_bridge PRIVATE ${DRONE_WARNINGS})
add_test(NAME Ros2Bridge COMMAND test_ros2_bridge)

add_test(NAME HeadlessBasicMission
    COMMAND autonomous_drone --headless
            ${CMAKE_SOURCE_DIR}/scenarios/basic_mission.json)
add_test(NAME HeadlessGpsFailure
    COMMAND autonomous_drone --headless
            ${CMAKE_SOURCE_DIR}/scenarios/gps_failure.json)

add_test(NAME ScriptGpsRecovery
    COMMAND autonomous_drone --script
            ${CMAKE_SOURCE_DIR}/scenarios/gps_recovery.json)
add_test(NAME ScriptWindStress
    COMMAND autonomous_drone --script
            ${CMAKE_SOURCE_DIR}/scenarios/wind_stress.json)

# ─── Install rules ────────────────────────────────────────────────────────────
install(TARGETS autonomous_drone DESTINATION bin)
install(TARGETS drone_core       DESTINATION lib)
install(DIRECTORY include/       DESTINATION include)
