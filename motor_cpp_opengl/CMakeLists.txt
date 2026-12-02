cmake_minimum_required(VERSION 3.20)
project(GemeloDigitalUNT VERSION 1.0.0 LANGUAGES CXX C)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(MINGW OR CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    add_compile_options(-Wall -Wextra -Wno-unused-parameter -O2)
endif()

add_compile_definitions(
    NOMINMAX
    WIN32_LEAN_AND_MEAN
    _USE_MATH_DEFINES
    GLM_ENABLE_EXPERIMENTAL
    IMGUI_IMPL_OPENGL_LOADER_GLEW
)

# MSYS2 UCRT64 prefix discovery
list(PREPEND CMAKE_PREFIX_PATH "C:/msys64/ucrt64")

find_package(OpenGL REQUIRED)
find_package(GLEW REQUIRED)
find_package(glfw3 REQUIRED)
find_package(glm REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(CURL QUIET)

find_library(OPENAL_LIB NAMES OpenAL openal OpenAL32 PATHS "C:/msys64/ucrt64/lib" REQUIRED)
find_library(ESPEAK_NG_LIB NAMES espeak-ng PATHS "C:/msys64/ucrt64/lib" REQUIRED)
find_library(WHISPER_LIB NAMES whisper PATHS "C:/msys64/ucrt64/lib")
find_library(GGML_LIB NAMES ggml PATHS "C:/msys64/ucrt64/lib")
find_library(ASSIMP_LIB NAMES assimp PATHS "C:/msys64/ucrt64/lib")

set(IMGUI_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/imgui")
set(IMGUI_SOURCES
    "${IMGUI_DIR}/imgui.cpp"
    "${IMGUI_DIR}/imgui_draw.cpp"
    "${IMGUI_DIR}/imgui_tables.cpp"
    "${IMGUI_DIR}/imgui_widgets.cpp"
    "${IMGUI_DIR}/imgui_impl_glfw.cpp"
    "${IMGUI_DIR}/imgui_impl_opengl3.cpp"
)

set(CORE_SOURCES
    src/core/third_party_impl.cpp
    src/core/config_env.cpp
    src/scene/gltf_asset.cpp
    src/scene/bvh.cpp
    src/graphics/shader.cpp
    src/graphics/camera_system.cpp
    src/graphics/renderer.cpp
    src/animation/animator.cpp
    src/nav/nav_graph.cpp
    src/sim/simulation.cpp
    src/multimodal/audio_stt.cpp
    src/multimodal/ai_validator.cpp
    src/multimodal/tts_visemes.cpp
    src/metrics/metrics_logger.cpp
    src/ui/debug_ui.cpp
    src/demo/demo_recorder.cpp
    ${IMGUI_SOURCES}
)

add_library(unt_twin_core STATIC ${CORE_SOURCES})

target_include_directories(unt_twin_core PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/third_party/cgltf"
    "${IMGUI_DIR}"
    "C:/msys64/ucrt64/include"
)

target_link_libraries(unt_twin_core PUBLIC
    OpenGL::GL
    GLEW::GLEW
    glfw
    glm::glm
    nlohmann_json::nlohmann_json
    ${OPENAL_LIB}
    ${ESPEAK_NG_LIB}
    gdi32
    winmm
)

if(WHISPER_LIB)
    target_compile_definitions(unt_twin_core PUBLIC UNT_HAS_WHISPER_CPP=1)
    target_link_libraries(unt_twin_core PUBLIC ${WHISPER_LIB})
    if(GGML_LIB)
        target_link_libraries(unt_twin_core PUBLIC ${GGML_LIB})
    endif()
endif()

if(CURL_FOUND)
    target_compile_definitions(unt_twin_core PUBLIC UNT_HAS_LIBCURL=1)
    target_link_libraries(unt_twin_core PUBLIC CURL::libcurl)
endif()

if(ASSIMP_LIB)
    target_compile_definitions(unt_twin_core PUBLIC UNT_HAS_ASSIMP=1)
    target_link_libraries(unt_twin_core PUBLIC ${ASSIMP_LIB})
endif()

add_executable(gemelo_unt src/main.cpp)
target_link_libraries(gemelo_unt PRIVATE unt_twin_core)

enable_testing()
add_executable(gemelo_unt_tests tests/test_engine.cpp)
target_link_libraries(gemelo_unt_tests PRIVATE unt_twin_core)
add_test(NAME EngineFullSuite COMMAND gemelo_unt_tests)

if(WIN32)
    add_custom_target(deploy_standalone_runtime ALL
        COMMAND "${CMAKE_COMMAND}"
            "-DEXE_MAIN=$<TARGET_FILE:gemelo_unt>"
            "-DEXE_TESTS=$<TARGET_FILE:gemelo_unt_tests>"
            "-DMSYS_PREFIX=C:/msys64/ucrt64"
            -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/deploy_runtime.cmake"
        DEPENDS gemelo_unt gemelo_unt_tests
        COMMENT "Empaquetando DLLs standalone (Win64 + GGML CPU SIMD) y espeak-ng-data junto al ejecutable..."
    )
endif()
