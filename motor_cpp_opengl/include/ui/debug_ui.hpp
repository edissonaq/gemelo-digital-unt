#pragma once

#include "core/config_env.hpp"
#include "core/types.hpp"
#include "graphics/camera_system.hpp"
#include "graphics/renderer.hpp"
#include "metrics/metrics_logger.hpp"
#include "multimodal/ai_validator.hpp"
#include "multimodal/audio_stt.hpp"
#include "multimodal/tts_visemes.hpp"
#include "scene/gltf_asset.hpp"
#include "sim/simulation.hpp"

#include <algorithm>
#include <atomic>
#include <cstring>
#include <future>
#include <string>

struct GLFWwindow;
struct ImGuiIO;
struct ImFont;

namespace unt {

class TechnicalDebugUI {
public:
    static constexpr float kDefaultPanelWidth  = 628.0f;
    static constexpr float kDefaultPanelHeight = 848.0f;
    static constexpr float kTopBarHeight       = 46.0f;
    static constexpr float kDrawerWidth        = 465.0f;

    TechnicalDebugUI() = default;
    ~TechnicalDebugUI();

    TechnicalDebugUI(const TechnicalDebugUI&) = delete;
    TechnicalDebugUI& operator=(const TechnicalDebugUI&) = delete;

    bool initialize(GLFWwindow* window, const std::string& engineRoot = "");
    void shutdown();

    // Configura Segoe UI UTF-8 con glifos en español/Latin-1 (y fallback seguro a fuente por defecto)
    static bool configureSpanishFontAtlas(ImGuiIO& io, float fontSizePx = 15.5f);

    // Evalúa una carpeta de grabaciones reales .wav (con manifest.json opcional o convención de nombres) usando Whisper.cpp
    static STTBenchmarkSummary evaluateRealWavDirectory(
        const std::string& folderPath,
        const CampusWorldAssets& refAssets,
        AudioAndSTTEngine& stt,
        EngineEnvConfig cfgCopy,
        std::atomic<int>* progressDone = nullptr,
        std::atomic<int>* progressTotal = nullptr,
        std::atomic<bool>* cancelFlag = nullptr);

    void requestSelectTab(int tabIndex) { requested_tab_index_ = tabIndex; }
    // Texto visible en el cuadro "Orden en Español" (usado por el modo --grabar-demo al "escribir" comandos)
    void setCommandInputText(const std::string& text) {
        const size_t n = std::min(text.size(), sizeof(command_input_buf_) - 1);
        std::memcpy(command_input_buf_, text.data(), n);
        command_input_buf_[n] = '\0';
    }
    void toggleDrawer() { drawer_open_ = !drawer_open_; }
    void setDrawerOpen(bool open) { drawer_open_ = open; }
    bool isDrawerOpen() const { return drawer_open_; }
    void setFullscreenState(bool fs) { is_fullscreen_ = fs; }
    bool consumeFullscreenToggleRequest() {
        bool r = toggle_fullscreen_requested_;
        toggle_fullscreen_requested_ = false;
        return r;
    }

    void beginFrame();
    void renderDashboard(
        EngineEnvConfig& envCfg,
        CampusWorldAssets& assets,
        CameraSystem& camera,
        RendererGL& renderer,
        SimulationWorld& sim,
        AudioAndSTTEngine& stt,
        AIOrchestratorAndValidator& ai,
        TTSAndVisemeEngine& tts,
        MetricsLogger& logger,
        DebugVisFlags& debugFlags,
        VertexPipelineReport& vertexReport,
        RayPickHit& lastPick,
        int& selectedObstacleIdx,
        GizmoMode& gizmoMode,
        float currentFps);
    void endFrame();

    bool wantsCaptureMouse() const;
    bool wantsCaptureKeyboard() const;

private:
    bool                initialized_          = false;
    std::string         ini_file_path_;
    std::string         engine_root_;
    int                 requested_tab_index_  = -1;
    char                command_input_buf_[512] = "";
    char                import_mesh_buf_[256]   = "assets_demo/barrera_contencion_unt.obj";
    char                wav_folder_buf_[256]    = "assets_demo/muestras_wav_prueba";
    std::string         import_status_msg_;
    std::string         privacy_purge_msg_;

    // Modo Pizarra Docente (Sección 6 - Cálculos manuales en vivo)
    bool                board_manual_mode_    = false;
    glm::vec3           board_eye_            = glm::vec3(-16.5f, 29.0f, 46.0f);
    glm::vec3           board_target_         = glm::vec3(-18.0f, 4.2f, -2.0f);
    glm::vec3           board_up_             = glm::vec3(0.0f, 1.0f, 0.0f);
    glm::vec3           board_p_local_        = glm::vec3(1.25f, 1.40f, 2.10f);
    glm::vec3           board_model_trans_    = glm::vec3(2.875f, 3.50f, 0.0f);
    glm::vec3           board_model_rot_deg_  = glm::vec3(0.0f, 0.0f, 0.0f);
    glm::vec3           board_model_scale_    = glm::vec3(1.0f, 1.0f, 1.0f);

    int                 selected_speaker_idx_ = 0;
    int                 selected_noise_idx_   = 0;
    uint64_t            synced_tts_serial_    = 0;
    bool                initial_bench_seeded_ = false;
    bool                has_bench_summary_    = false;
    STTBenchmarkSummary last_bench_summary_;
    std::future<STTBenchmarkSummary> async_bench_future_;
    std::atomic<bool>   bench_running_{false};
    std::atomic<bool>   bench_cancel_requested_{false};
    std::atomic<int>    bench_cases_done_{0};
    std::atomic<int>    bench_cases_total_{33};
    RouteComparisonReport last_route_cmp_;
    bool                has_route_cmp_        = false;

    bool                drawer_open_          = true;
    int                 active_tab_           = 0;
    bool                is_fullscreen_        = false;
    bool                toggle_fullscreen_requested_ = false;
    ImFont*             font_bold_            = nullptr;
    ImFont*             font_small_           = nullptr;

    static void applyModernUntTheme();
};

} // namespace unt
