cmake_minimum_required(VERSION 3.20)
project(TrussFrame VERSION 2.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# =============================================================================
# Options
# =============================================================================
option(TRUSSFRAME_BUILD_GUI   "Build the Dear ImGui GUI application"  ON)
option(TRUSSFRAME_BUILD_TESTS "Build GoogleTest unit tests"           ON)

# =============================================================================
# Dependencies via FetchContent
# =============================================================================
include(FetchContent)

# --- nlohmann/json (header-only) ---
FetchContent_Declare(json
    GIT_REPOSITORY https://github.com/nlohmann/json.git
    GIT_TAG        v3.11.3
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(json)

# --- GLFW (windowing, only if building GUI) ---
if(TRUSSFRAME_BUILD_GUI)
    set(GLFW_BUILD_DOCS     OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_TESTS    OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(glfw
        GIT_REPOSITORY https://github.com/glfw/glfw.git
        GIT_TAG        3.4
        GIT_SHALLOW    TRUE
    )
    FetchContent_MakeAvailable(glfw)

    # --- Dear ImGui ---
    FetchContent_Declare(imgui
        GIT_REPOSITORY https://github.com/ocornut/imgui.git
        GIT_TAG        v1.91.8
        GIT_SHALLOW    TRUE
    )
    FetchContent_MakeAvailable(imgui)

    # Build Dear ImGui as a static library (core + GLFW + OpenGL3 backends)
    add_library(imgui STATIC
        ${imgui_SOURCE_DIR}/imgui.cpp
        ${imgui_SOURCE_DIR}/imgui_demo.cpp
        ${imgui_SOURCE_DIR}/imgui_draw.cpp
        ${imgui_SOURCE_DIR}/imgui_tables.cpp
        ${imgui_SOURCE_DIR}/imgui_widgets.cpp
        ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
        ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp
    )
    target_include_directories(imgui PUBLIC
        ${imgui_SOURCE_DIR}
        ${imgui_SOURCE_DIR}/backends
    )
    target_link_libraries(imgui PUBLIC glfw)

    # Find OpenGL
    find_package(OpenGL REQUIRED)
endif()

# --- GoogleTest (only if building tests) ---
if(TRUSSFRAME_BUILD_TESTS)
    FetchContent_Declare(googletest
        GIT_REPOSITORY https://github.com/google/googletest.git
        GIT_TAG        v1.14.0
        GIT_SHALLOW    TRUE
    )
    # Prevent gtest from overriding compiler/linker options on Windows
    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(googletest)
endif()

# =============================================================================
# Core library (solver + types — zero GUI dependency)
# =============================================================================
add_library(truss_core STATIC
    src/core/FrameSolver.cpp
)
target_include_directories(truss_core PUBLIC src)

# =============================================================================
# I/O library (JSON serialization)
# =============================================================================
add_library(truss_io STATIC
    src/io/JsonIO.cpp
)
target_include_directories(truss_io PUBLIC src)
target_link_libraries(truss_io PUBLIC truss_core nlohmann_json::nlohmann_json)

# =============================================================================
# GUI application (Dear ImGui + GLFW + OpenGL3)
# =============================================================================
if(TRUSSFRAME_BUILD_GUI)
    add_executable(TrussFrame
        src/app/main.cpp
    )
    target_link_libraries(TrussFrame PRIVATE
        truss_core
        truss_io
        imgui
        OpenGL::GL
    )
    target_include_directories(TrussFrame PRIVATE
        ${imgui_SOURCE_DIR}
        ${imgui_SOURCE_DIR}/backends
    )

    # Copy example files next to the binary for convenience
    add_custom_command(TARGET TrussFrame POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_directory
            ${CMAKE_SOURCE_DIR}/examples
            $<TARGET_FILE_DIR:TrussFrame>/examples
    )
endif()

# =============================================================================
# Tests
# =============================================================================
if(TRUSSFRAME_BUILD_TESTS)
    enable_testing()
    add_executable(truss_tests
        tests/test_solver.cpp
    )
    target_link_libraries(truss_tests PRIVATE
        truss_core
        truss_io
        GTest::gtest_main
    )
    include(GoogleTest)
    gtest_discover_tests(truss_tests)
endif()
