#pragma once

#include <array>
#include <string>
#include <unordered_map>

namespace unt {

struct EngineEnvConfig {
    std::string workspace_root;  // Carpeta raíz que contiene escenarios_finales/, avatares_finales/, props_finales/
    std::string engine_root;     // Carpeta motor_cpp_opengl/
    bool        offline_mode               = true;

    // --- Orquestación Contextual LLM (Gemini / Anthropic Claude / OpenAI / Local) ---
    std::string llm_provider               = "gemini";
    std::string llm_api_key;               // Leído exclusivamente de .env o variable de entorno (jamás hardcodeado)
    std::string gemini_api_key;
    std::string anthropic_api_key;
    std::string openai_api_key;
    std::string llm_endpoint               = "https://generativelanguage.googleapis.com/v1beta/models";
    std::string llm_model                  = "gemini-3.5-flash-lite";
    int         llm_timeout_ms             = 2800;
    int         llm_connect_timeout_ms     = 900;
    int         llm_max_requests_session   = 60;
    double      llm_max_cost_usd           = 0.50;
    int         llm_requests_used          = 0;
    double      llm_estimated_cost_usd     = 0.0;

    // --- Síntesis de Voz Híbrida ElevenLabs (5 voces masculinas distintas + timestamps) ---
    std::string tts_provider               = "elevenlabs";
    std::string elevenlabs_api_key;
    std::string elevenlabs_model           = "eleven_flash_v2_5";
    std::string elevenlabs_endpoint        = "https://api.elevenlabs.io/v1/text-to-speech";
    int         elevenlabs_timeout_ms      = 3200;
    // 5 voces masculinas distintas en español: [0]=Omar, [1]=Abdías, [2]=Daniel, [3]=Eduardo, [4]=Jhordan
    std::array<std::string, 5> elevenlabs_voice_ids = {
        "qRUgOhnxGASxirG4fKjv", // Omar:    1_David_mexicano (ES masculino profesional)
        "15bJsujCI3tcDWeoZsQP", // Abdías:  2_Santiago (ES masculino conversacional)
        "rpqlUOplj0Q0PIilat8h", // Daniel:  3_Jaider (ES LatAm masculino joven)
        "dlGxemPxFMTY7iXagmOj", // Eduardo: Fernando Martinez (ES LatAm masculino asertivo)
        "61Yorma5H9xnZos9rERQ"  // Jhordan: 4_Faraon_joven (ES LatAm masculino natural)
    };
    int         tts_requests_used          = 0;
    double      tts_estimated_cost_usd     = 0.0;

    // --- Respaldo Local 100% Offline ---
    std::string whisper_model_path         = "models/ggml-base.bin";
    std::string tts_voice                  = "es-419";
    int         tts_rate_wpm               = 168;

    int totalRequestsUsed() const {
        return llm_requests_used + tts_requests_used;
    }

    double totalEstimatedCostUsd() const {
        return llm_estimated_cost_usd + tts_estimated_cost_usd;
    }

    std::string activeLlmApiKey() const {
        if (llm_provider == "gemini" && !gemini_api_key.empty()) return gemini_api_key;
        if ((llm_provider == "anthropic" || llm_provider == "claude") && !anthropic_api_key.empty()) return anthropic_api_key;
        if (llm_provider == "openai" && !openai_api_key.empty()) return openai_api_key;
        if (!llm_api_key.empty()) return llm_api_key;
        if (!gemini_api_key.empty()) return gemini_api_key;
        if (!anthropic_api_key.empty()) return anthropic_api_key;
        if (!openai_api_key.empty()) return openai_api_key;
        return {};
    }

    bool canUseRemoteAI() const {
        return !offline_mode &&
               llm_provider != "offline_grounded" &&
               !activeLlmApiKey().empty() &&
               totalRequestsUsed() < llm_max_requests_session &&
               totalEstimatedCostUsd() < llm_max_cost_usd;
    }

    bool canUseRemoteTTS() const {
        return !offline_mode &&
               tts_provider == "elevenlabs" &&
               !elevenlabs_api_key.empty() &&
               totalRequestsUsed() < llm_max_requests_session &&
               totalEstimatedCostUsd() < llm_max_cost_usd;
    }
};

class ConfigLoader {
public:
    static void ensureUtf8Locale();
    static std::string pathToUtf8(const std::string& rawPath);
    static EngineEnvConfig load(const std::string& envFilePath = ".env");
    static std::string executableDirectory();
    static std::string resolveWorkspaceRoot();
    static std::string resolveEspeakDataParentDir(const std::string& engineRootHint = "");
    static std::string resolveCaBundlePath(const std::string& engineRootHint = "");
    static bool isSecureHttpsUrl(const std::string& url);
};

} // namespace unt
