#pragma once

#include "core/config_env.hpp"
#include "core/types.hpp"
#include <atomic>
#include <cstdint>
#include <future>
#include <mutex>
#include <string>
#include <vector>

namespace unt {

struct STTRecognitionResult {
    bool        success          = false;
    std::string text;
    float       confidence       = 1.0f;
    double      latency_ms       = 0.0;
    std::string backend_used     = "Offline_Local";
    bool        low_confidence   = false;
    bool        silence_or_noise = false;
};

struct STTBenchmarkCase {
    std::string speaker_id;       // Hablante_1_Varon, Hablante_2_Mujer, Hablante_3_Rapido
    std::string noise_condition;  // Limpio_SNR35dB, Pasillo_SNR15dB, Alarma_SNR5dB
    IntentType  expected_intent;
    std::string spoken_utterance;
};

struct STTBenchmarkSummary {
    int   total_cases                 = 0;
    int   correct_intents             = 0;
    int   expected_rejections         = 0;
    int   true_rejections             = 0;
    float intent_success_rate         = 0.0f;
    float safe_rejection_rate         = 0.0f;
    double avg_end_to_action_ms       = 0.0;
    // Matriz de confusión 11x11 (filas = esperado 0..10, columnas = predicho 0..10)
    std::array<std::array<int, 11>, 11> confusion_matrix = {};
};

class AudioAndSTTEngine {
public:
    AudioAndSTTEngine() = default;
    ~AudioAndSTTEngine();

    AudioAndSTTEngine(const AudioAndSTTEngine&) = delete;
    AudioAndSTTEngine& operator=(const AudioAndSTTEngine&) = delete;

    bool initialize(const EngineEnvConfig& cfg);
    void shutdown();

    // Captura de micrófono real (OpenAL Soft Capture) con detección automática de inicio/fin de turno (VAD)
    bool startMicListening();
    void stopOrCancelMic(bool cancelledByUser = false);
    bool finishMicTurnManual(std::vector<int16_t>& outFinishedPCM16kHz);
    bool pollMicAndDetectTurnEnd(std::vector<int16_t>& outFinishedPCM16kHz);
    void clearSensitiveCaptureBuffers();

    bool  isMicListening() const { return mic_capturing_; }
    bool  hasVoiceActivity() const { return vad_speech_active_; }
    float currentMicRms() const { return current_rms_; }
    bool  micHardwareAvailable() const { return capture_device_ != nullptr; }
    bool  whisperModelLoaded() const { return whisper_ctx_ != nullptr; }

    // Transcripción de PCM 16kHz mono (Whisper.cpp local si hay modelo .bin, o fallback acústico/consola)
    STTRecognitionResult transcribePCM16kHz(const std::vector<int16_t>& pcm16k, const EngineEnvConfig& cfg);

    // Transcripción asíncrona en hilo trabajador con cancelación segura (no bloquea el bucle OpenGL 3.3 a 60 FPS)
    bool submitAsyncTranscription(std::vector<int16_t> pcm16k, const EngineEnvConfig& cfg);
    bool pollAsyncTranscriptionResult(STTRecognitionResult& outResult);
    void cancelAsyncTranscription();
    bool isTranscribingAsync() const { return async_transcribing_.load(std::memory_order_acquire); }

    const std::string& lastMicStatus() const { return last_mic_status_; }
    void setLastMicStatus(const std::string& msg) { last_mic_status_ = msg; }

    // Carga nativa RIFF/WAVE (PCM 16/24-bit o IEEE Float 32-bit, mono/estéreo, 8..96 kHz -> 16 kHz mono)
    static bool loadWavFileTo16kHzMono(const std::string& wavPath, std::vector<int16_t>& outPcm16k, std::string* errOut = nullptr);
    static bool savePCM16kHzToWav(const std::string& wavPath, const std::vector<int16_t>& pcm16k);

    // Sintetiza un enunciado de prueba en PCM 16 kHz con perfil de hablante (1..3) y ruido acústico real calibrado (SNR 35/15/10 dB)
    static std::vector<int16_t> synthesizeBenchmarkUtterance16kHz(
        const std::string& text,
        const std::string& speakerId,
        const std::string& noiseCondition,
        uint32_t seed = 20261129u);

    // Intérprete NLU contextual en español (>=10 intenciones + órdenes compuestas + los 5 comandos oficiales)
    static void parseSpanishUtterance(const std::string& rawText,
                                      IntentType& outPrimaryIntent,
                                      std::vector<ParsedSubAction>& outActions,
                                      std::string& outParamSummary);

    // Banco reproducible con >=3 hablantes y 3 niveles de ruido para matriz de confusión (Sección 9.2)
    static std::vector<STTBenchmarkCase> buildStandardEvaluationSuite();

private:
    void reapRetiredFutures(bool waitAll);

    void*                                          capture_device_       = nullptr; // ALCdevice*
    void*                                          whisper_ctx_          = nullptr; // whisper_context* opcional
    mutable std::mutex                             whisper_mutex_;
    std::future<STTRecognitionResult>              async_stt_future_;
    std::vector<std::future<STTRecognitionResult>> retired_futures_;
    std::atomic<bool>                              async_transcribing_{false};
    std::atomic<bool>                              async_cancelled_{false};
    bool                                           mic_capturing_        = false;
    bool                                           vad_speech_active_    = false;
    float                                          current_rms_          = 0.0f;
    float                                          noise_floor_rms_      = 0.012f;
    float                                          listen_elapsed_sec_   = 0.0f;
    float                                          silence_accum_sec_    = 0.0f;
    float                                          speech_accum_sec_     = 0.0f;
    std::vector<int16_t>                           captured_pcm_16k_;
    std::string                                    last_mic_status_;
};

} // namespace unt
