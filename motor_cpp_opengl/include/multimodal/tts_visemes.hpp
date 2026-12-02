#pragma once

#include "core/config_env.hpp"
#include "core/types.hpp"
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <future>
#include <mutex>
#include <string>
#include <vector>

namespace unt {

struct PreparedSpeechData {
    bool                        ok              = false;
    bool                        used_remote_api = false;
    int                         avatar_idx      = 0;
    int                         sample_rate_hz  = 22050;
    double                      est_cost_usd    = 0.0;
    std::string                 backend_label   = "espeak-ng_Local";
    std::string                 voice_used;
    std::string                 spoken_text;
    glm::vec3                   head_world_pos  = glm::vec3(0.0f);
    std::vector<int16_t>        pcm_samples;
    std::vector<VisemeKeyframe> timeline;
};

class TTSAndVisemeEngine {
public:
    TTSAndVisemeEngine() = default;
    ~TTSAndVisemeEngine();

    TTSAndVisemeEngine(const TTSAndVisemeEngine&) = delete;
    TTSAndVisemeEngine& operator=(const TTSAndVisemeEngine&) = delete;

    // Mutex global de proceso para serializar libespeak-ng entre síntesis TTS en vivo y benchmarks acústicos en segundo plano
    static std::mutex& globalSynthMutex();

    bool initialize(const EngineEnvConfig& cfg);
    void shutdown();

    // Síntesis síncrona (ElevenLabs 5 voces masculinas con timestamps si Híbrido activo, o caída instantánea a libespeak-ng local)
    bool speakSpanish(const std::string& text,
                      int avatarIndex,
                      const glm::vec3& avatarHeadWorldPos,
                      EngineEnvConfig* optLiveCfg = nullptr);

    // Síntesis asíncrona no bloqueante en hilo trabajador (mantiene OpenGL a 60 FPS durante llamadas de red ElevenLabs)
    bool speakSpanishAsync(const std::string& text,
                           int avatarIndex,
                           const glm::vec3& avatarHeadWorldPos,
                           EngineEnvConfig* optLiveCfg = nullptr);

    bool repeatLastResponse(const glm::vec3& avatarHeadWorldPos, EngineEnvConfig* optLiveCfg = nullptr);
    void cancelPlayback();
    void clearSensitiveSpeechBuffers();

    // Actualiza posición/orientación 3D del oyente OpenAL (cámara activa), recoge síntesis asíncrona lista y evalúa los 9 morph targets
    void updateListener(const glm::vec3& listenerPos, const glm::vec3& listenerForward, const glm::vec3& listenerUp = glm::vec3(0.0f, 1.0f, 0.0f));
    void update(float dt, std::vector<AgentRuntime>& agents, EngineEnvConfig* optLiveCfg = nullptr);

    // Exporta la tabla exacta de alineación temporal fonema/grafema -> visema -> peso RMS del último turno (Sección 9.3)
    bool exportLastVisemeAlignmentCSV(const std::string& csvPath) const;

    bool  isSpeaking() const { return is_speaking_; }
    bool  isSynthesizingAsync() const { return async_tts_busy_.load(std::memory_order_acquire); }
    int   speakingAvatarIndex() const { return speaking_avatar_idx_; }
    bool& lipSyncEnabled() { return lipsync_enabled_; }
    bool  lipSyncEnabled() const { return lipsync_enabled_; }
    float& simulatedDesfaseOffsetMs() { return manual_offset_ms_; }
    float& voiceGain() { return voice_gain_; } // ganancia del oyente OpenAL (1.0 = 100 %)

    // Modo grabación de video (--grabar-demo): no reproduce por OpenAL y el reloj de visemas avanza con
    // el dt de cada cuadro renderizado; el grabador toma el PCM de cada frase para la pista de audio.
    void setOfflineRenderMode(bool on) { offline_render_ = on; }
    // Caché en disco de frases ElevenLabs durante la grabación: volver a grabar no gasta créditos
    void setRenderCacheDir(const std::string& dir) { render_cache_dir_ = dir; }
    const std::vector<int16_t>& lastPcmSamples() const { return last_pcm_samples_; }
    int sampleRateHz() const { return sample_rate_hz_; }
    float measuredAudioVisemeDesfaseMs() const { return measured_desfase_ms_; }
    float audioDeviceLatencyMs() const { return device_latency_ms_; }

    const std::string& lastSpokenText() const { return last_text_; }
    const std::string& lastBackendUsed() const { return last_backend_used_; }
    const std::string& lastVoiceUsed() const { return last_voice_used_; }
    uint64_t speechCommitSerial() const { return speech_commit_serial_; }
    const std::vector<VisemeKeyframe>& currentTimeline() const { return timeline_; }
    VisemeId activeViseme() const { return current_viseme_; }
    float playbackCursorSec() const { return playback_cursor_sec_; }
    float totalDurationSec() const { return total_duration_sec_; }

    // Mapeo fonético IPA/eSpeak y grafemas españoles -> 8 categorías reales de visemas de los .glb
    static VisemeId mapPhonemeToViseme(const std::string& ipaToken);
    static VisemeId mapSpanishGraphemeToViseme(const std::string& utf8Char);
    static std::vector<uint8_t> decodeBase64(const std::string& b64);

private:
    PreparedSpeechData synthesizeSpeechPayload(const std::string& text,
                                               int avatarIndex,
                                               const glm::vec3& headPos,
                                               const EngineEnvConfig& cfgSnap);
    bool trySynthesizeElevenLabsWithTimestamps(const std::string& text,
                                               int avatarIndex,
                                               const EngineEnvConfig& cfgSnap,
                                               PreparedSpeechData& outData);
    bool synthesizeLocalEspeakFallback(const std::string& text,
                                       int avatarIndex,
                                       PreparedSpeechData& outData);
    void commitPreparedSpeechToOpenAL(PreparedSpeechData&& data, EngineEnvConfig* optLiveCfg);
    void reapRetiredTtsFutures(bool waitAll);

    EngineEnvConfig             cached_cfg_;
    void*                       al_device_          = nullptr;
    void*                       al_context_         = nullptr;
    uint32_t                    al_source_          = 0;
    uint32_t                    al_buffer_          = 0;
    bool                        espeak_ready_       = false;
    bool                        audio_hw_ready_     = false;

    std::future<PreparedSpeechData>              async_tts_future_;
    std::vector<std::future<PreparedSpeechData>> retired_tts_futures_;
    std::atomic<bool>                            async_tts_busy_{false};
    std::atomic<bool>                            async_tts_cancelled_{false};
    std::chrono::steady_clock::time_point        remote_circuit_open_until_{};

    bool                        is_speaking_        = false;
    bool                        ever_saw_al_playing_= false;
    bool                        lipsync_enabled_    = true;
    int                         speaking_avatar_idx_= 0;
    int                         sample_rate_hz_     = 22050;
    float                       playback_cursor_sec_= 0.0f;
    float                       software_cursor_sec_= 0.0f;
    float                       total_duration_sec_ = 0.0f;
    float                       manual_offset_ms_   = 0.0f; // Para experimentar desfase en sustentación
    float                       voice_gain_         = 1.5f; // 150 % por defecto (con limitador de salida activo)
    bool                        offline_render_     = false;
    std::string                 render_cache_dir_;
    float                       measured_desfase_ms_= 0.0f;
    float                       prev_al_cursor_sec_ = 0.0f;
    // L6: latencia real del dispositivo (AL_SOFT_source_latency) y registro cuadro a cuadro
    // de los pesos aplicados, para MEDIR el desfase por correlación cruzada contra la línea de tiempo
    void*                       al_get_sourcedv_soft_ = nullptr;
    float                       device_latency_ms_  = 0.0f;
    std::vector<float>          lag_rec_t_;
    std::vector<float>          lag_rec_w_;          // 8 pesos de visema por cuadro
    int                         lag_frames_since_eval_ = 0;
    void                        evaluateMeasuredLag();
    std::chrono::steady_clock::time_point last_update_tp_{};
    float                       blink_timer_sec_    = 0.0f;

    std::string                 voice_name_         = "es-419";
    int                         base_rate_wpm_      = 168;
    std::string                 last_text_;
    int                         last_avatar_idx_    = 0;
    std::string                 last_backend_used_  = "espeak-ng_Local";
    std::string                 last_voice_used_    = "es-419";
    uint64_t                    speech_commit_serial_ = 0;
    std::vector<int16_t>        last_pcm_samples_;
    std::vector<VisemeKeyframe> timeline_;
    VisemeId                    current_viseme_     = VisemeId::Sil;
};

} // namespace unt
