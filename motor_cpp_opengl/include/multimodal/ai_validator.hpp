#pragma once

#include "core/config_env.hpp"
#include "core/types.hpp"
#include "graphics/renderer.hpp"
#include "multimodal/audio_stt.hpp"
#include "sim/simulation.hpp"

#include <atomic>
#include <chrono>
#include <future>
#include <string>
#include <vector>

namespace unt {

class AIOrchestratorAndValidator {
public:
    AIOrchestratorAndValidator() = default;
    ~AIOrchestratorAndValidator();

    AIOrchestratorAndValidator(const AIOrchestratorAndValidator&) = delete;
    AIOrchestratorAndValidator& operator=(const AIOrchestratorAndValidator&) = delete;

    // Serializa el estado relevante completo de la escena 3D en JSON para anclaje contextual del LLM (Sección 9.1 Paso 7)
    static std::string buildSceneStateJson(const SimulationWorld& sim, const RendererGL* optionalRenderer = nullptr);

    // Procesa turno completo síncrono: (Transcripción -> Interpretación IA/Offline -> Validador -> Ejecución real en Motor -> Respuesta anclada)
    MultimodalTurnRecord processUserTurn(
        const std::string& transcribedText,
        float sttConfidence,
        double sttLatencyMs,
        const std::string& sttBackend,
        const std::string& speakerId,
        const std::string& noiseCondition,
        int targetAvatarIdx,
        EngineEnvConfig& envCfg,
        SimulationWorld& sim,
        RendererGL* optionalRenderer);

    // Procesamiento asíncrono no bloqueante para llamadas HTTPS remotas (Gemini/Claude/OpenAI) sin congelar OpenGL a 60 FPS
    bool submitAsyncTurn(
        const std::string& transcribedText,
        float sttConfidence,
        double sttLatencyMs,
        const std::string& sttBackend,
        const std::string& speakerId,
        const std::string& noiseCondition,
        int targetAvatarIdx,
        const EngineEnvConfig& envCfg,
        const SimulationWorld& sim,
        const RendererGL* optionalRenderer);

    bool isProcessingAsync() const { return async_busy_.load(std::memory_order_acquire); }
    void cancelAsyncTurn();
    bool pollAndFinalizeAsyncTurn(EngineEnvConfig& envCfg,
                                  SimulationWorld& sim,
                                  RendererGL* optionalRenderer,
                                  MultimodalTurnRecord& outRecord);

    // Validador estricto independiente de la IA (Sección 9.1 Paso 8): verifica esquema, coordenadas, zonas prohibidas y precondiciones de agente/ruta
    static bool validateCommandPlan(
        const std::string& rawText,
        float sttConfidence,
        IntentType primaryIntent,
        const std::vector<ParsedSubAction>& actions,
        const SimulationWorld& sim,
        std::string& outRejectionReason,
        int respondingAvatarIdx = 0);

private:
    struct PendingAsyncNluResult {
        bool                         parsed_remotely = false;
        double                       remote_cost_usd = 0.0;
        double                       nlu_elapsed_ms  = 0.0;
        std::string                  llm_backend     = "Offline_NLU";
        std::string                  transcribed_text;
        float                        stt_confidence  = 1.0f;
        double                       stt_latency_ms  = 0.0;
        std::string                  stt_backend;
        std::string                  speaker_id;
        std::string                  noise_condition;
        int                          target_avatar_idx = 0;
        IntentType                   primary_intent    = IntentType::ConsultarEstado;
        std::vector<ParsedSubAction> actions;
        std::string                  param_summary;
    };

    uint64_t next_turn_id_ = 1;
    std::future<PendingAsyncNluResult>              async_nlu_future_;
    std::vector<std::future<PendingAsyncNluResult>> retired_nlu_futures_;
    std::atomic<bool>                               async_busy_{false};
    std::atomic<bool>                               async_cancelled_{false};
    std::chrono::steady_clock::time_point           remote_circuit_open_until_{};

    void reapRetiredNluFutures(bool waitAll);

    bool tryRemoteLLMWithSceneJson(
        const std::string& text,
        const std::string& sceneStateJson,
        const EngineEnvConfig& envCfgSnap,
        IntentType& outIntent,
        std::vector<ParsedSubAction>& outActions,
        std::string& outParamSummary,
        std::string& outBackendLabel,
        double& outEstimatedCostUsd);

    MultimodalTurnRecord executeValidatedTurnOnMainThread(
        const std::string& transcribedText,
        float sttConfidence,
        double sttLatencyMs,
        const std::string& sttBackend,
        const std::string& llmBackend,
        const std::string& speakerId,
        const std::string& noiseCondition,
        int targetAvatarIdx,
        IntentType parsedIntent,
        const std::vector<ParsedSubAction>& parsedActions,
        const std::string& paramSummary,
        double preExecElapsedMs,
        SimulationWorld& sim,
        RendererGL* optionalRenderer);
};

} // namespace unt
