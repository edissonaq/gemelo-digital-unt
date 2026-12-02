#pragma once
// Modo --grabar-demo: recorrido guionado del gemelo digital renderizado cuadro a cuadro a un .mp4
// (30 FPS deterministas + pista de audio con la voz TTS sincronizada con los visemas).

#include "core/config_env.hpp"
#include "core/types.hpp"
#include "graphics/camera_system.hpp"
#include "graphics/renderer.hpp"
#include "metrics/metrics_logger.hpp"
#include "multimodal/ai_validator.hpp"
#include "multimodal/audio_stt.hpp"
#include "multimodal/tts_visemes.hpp"
#include "scene/bvh.hpp"
#include "scene/gltf_asset.hpp"
#include "sim/simulation.hpp"
#include "ui/debug_ui.hpp"

#include <string>

struct GLFWwindow;

namespace unt {

struct DemoRecorderContext {
    GLFWwindow*                 window;
    EngineEnvConfig&            envCfg;
    CampusWorldAssets&          assets;
    SceneBVH&                   campusBvh;
    RendererGL&                 renderer;
    SimulationWorld&            sim;
    AudioAndSTTEngine&          stt;
    AIOrchestratorAndValidator& ai;
    TTSAndVisemeEngine&         tts;
    MetricsLogger&              logger;
    TechnicalDebugUI&           ui;
    CameraSystem&               camera;
    DebugVisFlags&              debugFlags;
    VertexPipelineReport&       vertexReport;
    RayPickHit&                 lastPick;
    int&                        selectedObstacleIdx;
    GizmoMode&                  gizmoMode;
};

// Ejecuta el guion completo y escribe el video final en outputMp4Path (requiere ffmpeg).
// narrationDir (opcional): carpeta con 01.wav ... 32.wav (PCM 16-bit) que se narran al inicio de cada escena;
// cada escena dura lo que dura su narración. Devuelve 0 si el video quedó escrito.
int runDemoRecording(DemoRecorderContext& ctx, const std::string& outputMp4Path, const std::string& narrationDir = "");

} // namespace unt
