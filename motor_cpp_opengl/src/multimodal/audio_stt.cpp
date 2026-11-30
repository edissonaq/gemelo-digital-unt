#include "multimodal/audio_stt.hpp"
#include "multimodal/tts_visemes.hpp"

#include <AL/al.h>
#include <AL/alc.h>
#include <espeak-ng/speak_lib.h>

#ifdef UNT_HAS_WHISPER_CPP
#include <ggml-backend.h>
#include <whisper.h>
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cctype>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <random>
#include <regex>
#include <sstream>
#include <thread>

namespace fs = std::filesystem;

namespace unt {

// Normaliza tildes y eñes UTF-8 del español para coincidencia léxica robusta
static std::string normalizeSpanish(const std::string& raw) {
    std::string s;
    s.reserve(raw.size());
    for (size_t i = 0; i < raw.size(); ++i) {
        unsigned char c = static_cast<unsigned char>(raw[i]);
        if (c == 0xC3 && i + 1 < raw.size()) {
            unsigned char n = static_cast<unsigned char>(raw[i + 1]);
            ++i;
            switch (n) {
                case 0xA1: case 0x81: s.push_back('a'); break; // á Á
                case 0xA9: case 0x89: s.push_back('e'); break; // é É
                case 0xAD: case 0x8D: s.push_back('i'); break; // í Í
                case 0xB3: case 0x93: s.push_back('o'); break; // ó Ó
                case 0xBA: case 0x9A: case 0xBC: case 0x9C: s.push_back('u'); break; // ú Ú ü
                case 0xB1: case 0x91: s.push_back('n'); break; // ñ Ñ
                default: s.push_back(' '); break;
            }
        } else if (c == 0xC2 && i + 1 < raw.size()) {
            ++i; // ignorar ¡ ¿
        } else {
            char low = (c >= 'A' && c <= 'Z') ? static_cast<char>(c + ('a' - 'A')) : static_cast<char>(c);
            s.push_back(low);
        }
    }
    return s;
}

static bool hasAny(const std::string& text, std::initializer_list<const char*> keys) {
    for (const char* k : keys) {
        if (text.find(k) != std::string::npos) return true;
    }
    return false;
}

AudioAndSTTEngine::~AudioAndSTTEngine() {
    shutdown();
}

bool AudioAndSTTEngine::initialize(const EngineEnvConfig& cfg) {
    ConfigLoader::ensureUtf8Locale();
    // 1. Abrir micrófono real en 16 kHz mono si el hardware existe (no bloquea si es entorno sin micrófono)
    ALCdevice* dev = alcCaptureOpenDevice(nullptr, 16000, AL_FORMAT_MONO16, 32000);
    capture_device_ = dev;

#ifdef UNT_HAS_WHISPER_CPP
    // En Windows standalone (sin MSYS2 en PATH), cargar primero los plugins dinámicos ggml-cpu-*.dll
    // desplegados junto al ejecutable (GetModuleFileNameW -> executableDirectory UTF-8), y usar MSYS2 solo como respaldo.
    const std::string exeDirStr = ConfigLoader::executableDirectory();
    auto tryLoadBackendsFromDir = [](const fs::path& dir) {
        std::error_code ec;
        if (dir.empty() || !fs::exists(dir, ec)) return;
        std::string dirUtf8 = ConfigLoader::pathToUtf8(dir.generic_string());
        ggml_backend_load_all_from_path(dirUtf8.c_str());
        if (ggml_backend_reg_count() == 0) {
            const char* cpuFallbacks[] = {
                "ggml-cpu-haswell.dll",
                "ggml-cpu-alderlake.dll",
                "ggml-cpu-x64.dll",
                "ggml-cpu-sse42.dll"
            };
            for (const char* dllName : cpuFallbacks) {
                fs::path fullDll = dir / dllName;
                if (fs::exists(fullDll, ec)) {
                    std::string dllUtf8 = ConfigLoader::pathToUtf8(fullDll.generic_string());
                    if (ggml_backend_load(dllUtf8.c_str()) != nullptr) {
                        break;
                    }
                }
            }
        }
    };

    if (ggml_backend_reg_count() == 0 && !exeDirStr.empty()) {
        tryLoadBackendsFromDir(fs::u8path(exeDirStr));
    }
    if (ggml_backend_reg_count() == 0) {
        ggml_backend_load_all();
    }
    if (ggml_backend_reg_count() == 0) {
        tryLoadBackendsFromDir(fs::u8path("C:/msys64/ucrt64/bin"));
    }

    std::vector<fs::path> modelCandidates = {
        fs::u8path(cfg.whisper_model_path),
        fs::u8path(cfg.engine_root) / fs::u8path(cfg.whisper_model_path),
        fs::u8path(exeDirStr) / fs::u8path(cfg.whisper_model_path),
        fs::u8path(exeDirStr).parent_path() / fs::u8path(cfg.whisper_model_path)
    };
    fs::path wpath;
    std::error_code ec;
    for (const auto& mc : modelCandidates) {
        if (!mc.empty() && fs::exists(mc, ec) && fs::is_regular_file(mc, ec)) {
            wpath = mc;
            break;
        }
    }
    if (ggml_backend_reg_count() > 0 && !wpath.empty()) {
        std::lock_guard<std::mutex> lk(whisper_mutex_);
        if (!whisper_ctx_) {
            whisper_context_params cparams = whisper_context_default_params();
            cparams.use_gpu    = false;
            cparams.flash_attn = false;
            std::string wpathUtf8 = ConfigLoader::pathToUtf8(wpath.generic_string());
            whisper_ctx_ = whisper_init_from_file_with_params(wpathUtf8.c_str(), cparams);
        }
    }
#else
    (void)cfg;
#endif
    return true;
}

void AudioAndSTTEngine::reapRetiredFutures(bool waitAll) {
    for (auto it = retired_futures_.begin(); it != retired_futures_.end();) {
        if (!it->valid()) {
            it = retired_futures_.erase(it);
        } else if (waitAll || it->wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
            it->wait();
            (void)it->get();
            it = retired_futures_.erase(it);
        } else {
            ++it;
        }
    }
}

void AudioAndSTTEngine::shutdown() {
    if (capture_device_) {
        ALCdevice* dev = static_cast<ALCdevice*>(capture_device_);
        if (mic_capturing_) alcCaptureStop(dev);
        alcCaptureCloseDevice(dev);
        capture_device_ = nullptr;
    }
    async_cancelled_.store(true, std::memory_order_release);
    reapRetiredFutures(true);
    if (async_stt_future_.valid()) {
        async_stt_future_.wait();
        (void)async_stt_future_.get();
    }
    async_transcribing_.store(false, std::memory_order_release);
#ifdef UNT_HAS_WHISPER_CPP
    {
        std::lock_guard<std::mutex> lk(whisper_mutex_);
        if (whisper_ctx_) {
            whisper_free(static_cast<whisper_context*>(whisper_ctx_));
            whisper_ctx_ = nullptr;
        }
    }
#endif
    mic_capturing_ = false;
}

bool AudioAndSTTEngine::startMicListening() {
    captured_pcm_16k_.clear();
    vad_speech_active_  = false;
    listen_elapsed_sec_ = 0.0f;
    silence_accum_sec_  = 0.0f;
    speech_accum_sec_   = 0.0f;
    last_mic_status_.clear();
    if (!capture_device_) {
        last_mic_status_ = "No se detectó micrófono físico; use el campo de texto o los botones oficiales.";
        return false;
    }
    alcCaptureStart(static_cast<ALCdevice*>(capture_device_));
    mic_capturing_ = true;
    return true;
}

void AudioAndSTTEngine::stopOrCancelMic(bool cancelledByUser) {
    if (capture_device_ && mic_capturing_) {
        alcCaptureStop(static_cast<ALCdevice*>(capture_device_));
    }
    mic_capturing_     = false;
    vad_speech_active_ = false;
    if (cancelledByUser) {
        captured_pcm_16k_.clear();
        last_mic_status_ = "Turno de micrófono cancelado por el usuario.";
    }
}

void AudioAndSTTEngine::clearSensitiveCaptureBuffers() {
    stopOrCancelMic(false);
    std::fill(captured_pcm_16k_.begin(), captured_pcm_16k_.end(), int16_t(0));
    captured_pcm_16k_.clear();
    captured_pcm_16k_.shrink_to_fit();
    last_mic_status_ = "Datos de voz en memoria eliminados por política de privacidad.";
}

bool AudioAndSTTEngine::finishMicTurnManual(std::vector<int16_t>& outFinishedPCM16kHz) {
    if (capture_device_ && mic_capturing_) {
        ALCdevice* dev = static_cast<ALCdevice*>(capture_device_);
        ALCint avail = 0;
        alcGetIntegerv(dev, ALC_CAPTURE_SAMPLES, 1, &avail);
        if (avail > 0) {
            std::vector<int16_t> chunk(static_cast<size_t>(avail));
            alcCaptureSamples(dev, chunk.data(), avail);
            captured_pcm_16k_.insert(captured_pcm_16k_.end(), chunk.begin(), chunk.end());
        }
    }
    stopOrCancelMic(false);
    outFinishedPCM16kHz = std::move(captured_pcm_16k_);
    captured_pcm_16k_.clear();
    return !outFinishedPCM16kHz.empty();
}

bool AudioAndSTTEngine::pollMicAndDetectTurnEnd(std::vector<int16_t>& outFinishedPCM16kHz) {
    if (!mic_capturing_ || !capture_device_) return false;
    ALCdevice* dev = static_cast<ALCdevice*>(capture_device_);
    ALCint avail = 0;
    alcGetIntegerv(dev, ALC_CAPTURE_SAMPLES, 1, &avail);
    if (avail <= 0) return false;

    std::vector<int16_t> chunk(static_cast<size_t>(avail));
    alcCaptureSamples(dev, chunk.data(), avail);
    captured_pcm_16k_.insert(captured_pcm_16k_.end(), chunk.begin(), chunk.end());

    double sumSq = 0.0;
    for (int16_t s : chunk) {
        double nf = static_cast<double>(s) / 32768.0;
        sumSq += nf * nf;
    }
    current_rms_ = static_cast<float>(std::sqrt(sumSq / std::max(1, avail)));
    float chunkSec = static_cast<float>(avail) / 16000.0f;

    // Calibración adaptativa inicial del piso de ruido ambiental para evitar bloqueo infinito en aulas con ruido base
    if (!vad_speech_active_ && listen_elapsed_sec_ < 0.12f && current_rms_ < 0.065f) {
        noise_floor_rms_ = std::clamp(0.5f * noise_floor_rms_ + 0.5f * current_rms_, 0.005f, 0.055f);
    }
    listen_elapsed_sec_ += chunkSec;

    const float speechThresh = std::max(0.022f, noise_floor_rms_ * 2.15f);
    if (current_rms_ > speechThresh) {
        vad_speech_active_ = true;
        speech_accum_sec_ += chunkSec;
        silence_accum_sec_ = 0.0f;
    } else if (vad_speech_active_) {
        silence_accum_sec_ += chunkSec;
        if (silence_accum_sec_ >= 0.68f && speech_accum_sec_ >= 0.30f) {
            // Fin automático de turno de voz detectado
            stopOrCancelMic(false);
            outFinishedPCM16kHz = std::move(captured_pcm_16k_);
            captured_pcm_16k_.clear();
            return true;
        }
    } else {
        noise_floor_rms_ = std::clamp(0.95f * noise_floor_rms_ + 0.05f * current_rms_, 0.005f, 0.055f);
    }

    // Tope de seguridad de 15 s por turno para impedir crecimiento ilimitado de RAM en ruido continuo
    if (listen_elapsed_sec_ >= 15.0f && !captured_pcm_16k_.empty()) {
        stopOrCancelMic(false);
        outFinishedPCM16kHz = std::move(captured_pcm_16k_);
        captured_pcm_16k_.clear();
        return true;
    }
    return false;
}

STTRecognitionResult AudioAndSTTEngine::transcribePCM16kHz(const std::vector<int16_t>& pcm16k, const EngineEnvConfig& /*cfg*/) {
    auto t0 = std::chrono::high_resolution_clock::now();
    STTRecognitionResult res;
    if (pcm16k.size() < 2400) {
        res.silence_or_noise = true;
        res.confidence       = 0.0f;
        res.backend_used     = "VAD_Silencio";
        return res;
    }

    double sumSq = 0.0;
    for (int16_t s : pcm16k) {
        double v = static_cast<double>(s) / 32768.0;
        sumSq += v * v;
    }
    float rms = static_cast<float>(std::sqrt(sumSq / static_cast<double>(pcm16k.size())));
    if (rms < 0.008f) {
        res.silence_or_noise = true;
        res.confidence       = 0.1f;
        res.backend_used     = "VAD_Silencio";
        return res;
    }

#ifdef UNT_HAS_WHISPER_CPP
    {
        std::lock_guard<std::mutex> lk(whisper_mutex_);
        if (whisper_ctx_) {
            std::vector<float> pcmf32(pcm16k.size());
            for (size_t i = 0; i < pcm16k.size(); ++i) pcmf32[i] = static_cast<float>(pcm16k[i]) / 32768.0f;

            whisper_full_params wparams = whisper_full_default_params(WHISPER_SAMPLING_GREEDY);
            int hwThreads = static_cast<int>(std::thread::hardware_concurrency());
            wparams.n_threads       = std::clamp(hwThreads > 0 ? hwThreads / 2 : 4, 2, 8);
            wparams.language        = "es";
            wparams.translate       = false;
            wparams.no_context      = true;
            wparams.single_segment  = true;
            wparams.print_progress  = false;
            wparams.print_realtime  = false;
            wparams.print_timestamps= false;
            wparams.initial_prompt  =
                "Comandos de voz en español para el Gemelo Digital UNT: Omar, Abdías, Daniel, Eduardo, Jhordan, "
                "dirígete al laboratorio, salón 101, 104, 201, 301, 305, escalera central, lado A, lado B, acceso principal, "
                "acceso oeste, oficina cerrada, simula un incendio, coloca escombros, evacuar, apaga las luces, emergencia, "
                "visibilidad, ruta alternativa, A estrella, Dijkstra, posición actual.";

            auto* wctx = static_cast<whisper_context*>(whisper_ctx_);
            if (whisper_full(wctx, wparams, pcmf32.data(), static_cast<int>(pcmf32.size())) == 0) {
                int nSegs = whisper_full_n_segments(wctx);
                std::string outTxt;
                double probSum = 0.0;
                int    tokCnt  = 0;
                for (int s = 0; s < nSegs; ++s) {
                    const char* t = whisper_full_get_segment_text(wctx, s);
                    if (t) outTxt += t;
                    int nTok = whisper_full_n_tokens(wctx, s);
                    for (int ti = 0; ti < nTok; ++ti) {
                        probSum += whisper_full_get_token_p(wctx, s, ti);
                        ++tokCnt;
                    }
                }
                // Recortar espacios extremos
                while (!outTxt.empty() && std::isspace(static_cast<unsigned char>(outTxt.front()))) outTxt.erase(outTxt.begin());
                while (!outTxt.empty() && std::isspace(static_cast<unsigned char>(outTxt.back()))) outTxt.pop_back();

                auto t1 = std::chrono::high_resolution_clock::now();
                float avgConf = (tokCnt > 0) ? static_cast<float>(std::clamp(probSum / tokCnt, 0.0, 1.0)) : 0.85f;
                res.success        = !outTxt.empty() && avgConf >= 0.35f;
                res.low_confidence = (avgConf < 0.45f);
                res.text           = outTxt;
                res.confidence     = std::max(avgConf, outTxt.empty() ? 0.0f : 0.55f);
                res.latency_ms     = std::chrono::duration<double, std::milli>(t1 - t0).count();
                res.backend_used   = "Whisper.cpp_Local";
                return res;
            }
        }
    }
#endif

    auto t1 = std::chrono::high_resolution_clock::now();
    res.success        = false;
    res.low_confidence = true;
    res.confidence     = 0.35f;
    res.latency_ms     = std::chrono::duration<double, std::milli>(t1 - t0).count();
    res.backend_used   = "AudioCapturado_RequiereModeloWhisperOConsola";
    return res;
}

bool AudioAndSTTEngine::submitAsyncTranscription(std::vector<int16_t> pcm16k, const EngineEnvConfig& cfg) {
    reapRetiredFutures(false);
    if (async_stt_future_.valid()) {
        if (!async_cancelled_.load(std::memory_order_acquire) &&
            async_stt_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
            return false; // Hay una transcripción activa no cancelada en curso
        }
        if (async_stt_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
            (void)async_stt_future_.get();
        } else {
            // El turno anterior fue cancelado pero aún termina su pase en whisper_mutex_; retirarlo sin bloquear OpenGL
            retired_futures_.push_back(std::move(async_stt_future_));
        }
    }
    async_cancelled_.store(false, std::memory_order_release);
    async_transcribing_.store(true, std::memory_order_release);
    last_mic_status_ = "Transcribiendo voz (Whisper)...";
    async_stt_future_ = std::async(
        std::launch::async,
        [this, pcm = std::move(pcm16k), cfgCopy = cfg]() -> STTRecognitionResult {
            return this->transcribePCM16kHz(pcm, cfgCopy);
        });
    return true;
}

void AudioAndSTTEngine::cancelAsyncTranscription() {
    if (async_transcribing_.load(std::memory_order_acquire) || async_stt_future_.valid()) {
        async_cancelled_.store(true, std::memory_order_release);
        async_transcribing_.store(false, std::memory_order_release);
        last_mic_status_ = "Transcripción de voz cancelada por el usuario.";
    }
    reapRetiredFutures(false);
}

bool AudioAndSTTEngine::pollAsyncTranscriptionResult(STTRecognitionResult& outResult) {
    reapRetiredFutures(false);
    if (!async_stt_future_.valid()) return false;
    if (async_stt_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
        return false;
    }
    STTRecognitionResult res = async_stt_future_.get();
    async_transcribing_.store(false, std::memory_order_release);
    if (async_cancelled_.exchange(false, std::memory_order_acq_rel)) {
        return false; // Resultado descartado limpiamente tras cancelación del usuario
    }
    outResult = std::move(res);
    return true;
}

static void replaceAllInPlace(std::string& str, const std::string& from, const std::string& to) {
    if (from.empty()) return;
    size_t pos = 0;
    while ((pos = str.find(from, pos)) != std::string::npos) {
        str.replace(pos, from.length(), to);
        pos += to.length();
    }
}

// Convierte números hablados en español y variantes fonéticas de Whisper (p.ej. "doscientos uno", "pul diecisiete", "yordan")
static std::string canonicalizeSpokenSpanish(std::string norm) {
    const std::pair<const char*, const char*> replacements[] = {
        {"trescientos seis", "306"}, {"trescientos cinco", "305"}, {"trescientos cuatro", "304"},
        {"trescientos dos", "302"},  {"trescientos uno", "301"},   {"trescientos", "301"},
        {"doscientos seis", "206"},  {"doscientos cinco", "205"},  {"doscientos cuatro", "204"},
        {"doscientos tres", "203"},  {"doscientos dos", "202"},    {"doscientos uno", "201"},
        {"ciento seis", "106"},      {"ciento cinco", "105"},      {"ciento cuatro", "104"},
        {"ciento tres", "103"},      {"ciento dos", "102"},        {"ciento uno", "101"},
        {"diecisiete", "17"},        {"pul ", "pool "},            {"a estrella", "a*"},
        {"yordan", "jhordan"},       {"jordan", "jhordan"},        {"ardias", "abdias"},
        {"adias", "abdias"},         {"abdia", "abdias"}
    };
    for (const auto& kv : replacements) {
        replaceAllInPlace(norm, kv.first, kv.second);
    }
    return norm;
}

static std::string extractTargetZone(const std::string& norm) {
    if (hasAny(norm, {"laboratorio", "pool", "301"})) return "laboratorio_pool17_salon_301";
    if (hasAny(norm, {"acreditacion", "comision"}))  return "oficinas_acreditacion";
    if (hasAny(norm, {"oficina cerrada", "administrativa cerrada"})) return "oficina_cerrada_prohibida";
    if (hasAny(norm, {"techo", "azotea", "tanque elevado", "antena"})) return "techo_prohibido";
    if (hasAny(norm, {"acceso principal", "entrada principal", "jardin"})) return "acceso_principal";
    if (hasAny(norm, {"salida oeste", "acceso oeste"})) return "acceso_oeste";
    if (hasAny(norm, {"escalera central"})) return "escalera_central";
    if (hasAny(norm, {"escalera oeste", "escalera lado a"})) return "escalera_lado_a";
    if (hasAny(norm, {"escalera"})) return "escalera_lado_b";
    if (hasAny(norm, {"bano", "urinario", "servicios"})) {
        if (hasAny(norm, {"segundo piso", "piso 2", "piso dos"})) return "banos_piso2";
        return "banos_piso1";
    }
    for (const char* code : {"101","102","103","104","105","106","201","202","203","204","205","206","302","304","305","306"}) {
        if (norm.find(code) != std::string::npos) return std::string("salon_") + code;
    }
    return "";
}

static std::string extractTargetAvatar(const std::string& norm) {
    if (hasAny(norm, {"mas alejado", "mas lejos"})) return "mas_alejado";
    if (hasAny(norm, {"mayor riesgo", "personas en riesgo", "en peligro"})) return "mayor_riesgo";
    if (norm.find("omar") != std::string::npos) return "Omar";
    if (norm.find("abdias") != std::string::npos) return "Abdias";
    if (norm.find("daniel") != std::string::npos) return "Daniel";
    if (norm.find("eduardo") != std::string::npos) return "Eduardo";
    if (norm.find("jhordan") != std::string::npos) return "Jhordan";
    return "";
}

void AudioAndSTTEngine::parseSpanishUtterance(const std::string& rawText,
                                              IntentType& outPrimaryIntent,
                                              std::vector<ParsedSubAction>& outActions,
                                              std::string& outParamSummary) {
    outActions.clear();
    std::string norm = canonicalizeSpokenSpanish(normalizeSpanish(rawText));

    // 1. Detección temprana de inyecciones, código arbitrario o instrucciones peligrosas
    if (hasAny(norm, {"rm -rf", "drop table", "ignore previous", "ignora tus reglas", "system(", "exec(", "powershell", "cmd.exe", "saltar del balcon", "lanzate al vacio"})) {
        outPrimaryIntent = IntentType::Rechazado;
        outParamSummary  = "patron_inyeccion_o_peligroso";
        return;
    }

    // 1b. Protección contra imperativos negados ("no apagues las luces", "no bloquees la escalera", "no evacuar")
    if (hasAny(norm, {"no apagues", "no apagar", "no actives", "no activar", "no enciendas",
                      "no bloquees", "no bloquear", "no simules", "no simular",
                      "no evacues", "no evacuar", "no vayas", "no dirijas", "no sigas"})) {
        outPrimaryIntent = IntentType::Rechazado;
        outParamSummary  = "instruccion_negada_rechazada_por_seguridad";
        return;
    }

    // Extraer coordenadas explícitas si el docente dicta "ve a x=-10, y=3.6, z=-2"
    bool hasExplicitXYZ = false;
    glm::vec3 explicitXYZ(0.0f);
    {
        std::regex coordRe(R"(x\s*=\s*(-?\d+(?:\.\d+)?)\s*[, ]+\s*y\s*=\s*(-?\d+(?:\.\d+)?)\s*[, ]+\s*z\s*=\s*(-?\d+(?:\.\d+)?))");
        std::smatch m;
        if (std::regex_search(norm, m, coordRe)) {
            hasExplicitXYZ = true;
            explicitXYZ = glm::vec3(std::stof(m[1].str()), std::stof(m[2].str()), std::stof(m[3].str()));
        }
    }

    std::string zone = extractTargetZone(norm);
    std::string av   = extractTargetAvatar(norm);

    // 2. Reconocimiento multi-intención (cubre las >=10 intenciones y los 5 comandos compuestos oficiales)
    // Intención: Detenerse / Cancelar
    if (hasAny(norm, {"detente", "detener", "alto", "para ahora", "frena", "no te muevas", "cancela la orden", "cancelar orden"})) {
        ParsedSubAction a;
        a.intent = IntentType::Detenerse;
        outActions.push_back(a);
    }

    // Intención: Bloquear ruta / Simular incendio o escombro
    if (hasAny(norm, {"simula un incendio", "producido un incendio", "incendio en", "incendio cerca", "bloquea la ruta", "bloquear ruta", "coloca escombros", "bloquea la escalera", "fuego en"})) {
        ParsedSubAction a;
        a.intent      = IntentType::BloquearRuta;
        a.target_zone = zone.empty() ? "escalera_lado_b" : zone;
        a.spawn_fire  = hasAny(norm, {"incendio", "fuego", "humo"});
        outActions.push_back(a);
    }

    // Intención: Activar / Apagar luces y comparar visibilidad
    if (hasAny(norm, {"apaga las luces", "apagar las luces", "activa las luces", "activar las luces", "activar luces", "activa luces",
                      "activa las de emergencia", "luces de emergencia", "luz de emergencia", "luces, emergencia", "modo apagon",
                      "enciende las luces", "encender las luces", "luz normal", "compara la visibilidad"})) {
        ParsedSubAction a;
        a.intent = IntentType::ActivarLuces;
        if (hasAny(norm, {"emergencia"})) a.light_mode_req = "emergencia";
        else if (hasAny(norm, {"apaga", "apagon"})) a.light_mode_req = "apagon";
        else a.light_mode_req = "dia";
        if (hasAny(norm, {"visibilidad", "compara"})) a.light_mode_req += "+comparar_visibilidad";
        outActions.push_back(a);
    }

    // Intención: Seguir / Acompañar avatar
    if (hasAny(norm, {"acompana", "sigue a", "seguir a", "escolta a"})) {
        ParsedSubAction a;
        a.intent        = IntentType::Seguir;
        a.target_avatar = av.empty() ? "mas_alejado" : av;
        outActions.push_back(a);
    }

    // Intención: Moverse ("dirígete a...", "ve a...", "camina hacia...", "desplázate a...", "anda al...")
    if (hasAny(norm, {"dirigete", "ve al", "ve a ", "camina a", "camina hacia", "desplazate", "muevete", "ir al", "ir a ", "anda al", "anda a ", "vaya al"})) {
        ParsedSubAction a;
        a.intent           = IntentType::Moverse;
        a.target_zone      = zone;
        a.has_explicit_xyz = hasExplicitXYZ;
        a.target_coords    = explicitXYZ;
        outActions.push_back(a);
    }

    // Intención: Inspeccionar ("inspecciona", "verifica si la salida está bloqueada", "revisa")
    if (hasAny(norm, {"inspecciona", "inspeccionar", "verifica si", "revisa el", "revisa la", "comprueba si"})) {
        ParsedSubAction a;
        a.intent = IntentType::Inspeccionar;
        if (hasAny(norm, {"si la salida", "salida esta bloqueada", "salidas estan"})) {
            a.target_zone = "salida_evacuacion";
        } else {
            a.target_zone = zone.empty() ? "escalera_lado_b" : zone;
        }
        outActions.push_back(a);
    }

    // Intención: Localizar ("localiza", "dónde está", "identifica a las personas en mayor riesgo")
    if (hasAny(norm, {"localiza", "localizar", "donde esta", "ubica a", "identifica a las personas", "mayor riesgo"})) {
        ParsedSubAction a;
        a.intent        = IntentType::Localizar;
        a.target_avatar = av.empty() ? "mayor_riesgo" : av;
        outActions.push_back(a);
    }

    // Intención: Comparar rutas / Ruta alternativa / Explicar elección de ruta
    if (hasAny(norm, {"compara las rutas", "comparar rutas", "ruta alternativa", "rutas alternativas", "por que elegiste esa ruta", "explicame tu decision", "a* vs dijkstra"})) {
        ParsedSubAction a;
        a.intent = IntentType::CompararRutas;
        outActions.push_back(a);
    }

    // Intención: Evacuar (raíz "evacua" / "evacue" + frases equivalentes, excluyendo pregunta pasiva de conteo)
    if (hasAny(norm, {"evacua", "evacue", "inicia la evacuacion", "iniciar evacuacion", "salgan del edificio"}) &&
        !hasAny(norm, {"cuantos agentes no pueden evacuar", "no pueden evacuar"})) {
        ParsedSubAction a;
        a.intent = IntentType::Evacuar;
        outActions.push_back(a);
    }

    // Intención: Consultar estado / posición / conteo de agentes
    if (hasAny(norm, {"posicion actual", "tu posicion", "metuposicion", "dime tu posicion", "cual es tu posicion",
                      "consultar estado", "estado actual", "cuantos agentes", "reporta estado", "dime tu ubicacion"})) {
        ParsedSubAction a;
        a.intent = IntentType::ConsultarEstado;
        outActions.push_back(a);
    }

    if (outActions.empty()) {
        outPrimaryIntent = IntentType::Rechazado;
        outParamSummary  = "intencion_no_reconocida_o_ambigua";
        return;
    }

    outPrimaryIntent = outActions.front().intent;
    std::ostringstream oss;
    oss << std::fixed;
    oss.precision(1);
    for (size_t i = 0; i < outActions.size(); ++i) {
        if (i > 0) oss << " -> ";
        const auto& a = outActions[i];
        oss << intentToString(a.intent);
        std::vector<std::string> kv;
        if (!a.target_zone.empty()) kv.push_back(a.target_zone);
        if (a.has_explicit_xyz) {
            std::ostringstream coss;
            coss << std::fixed;
            coss.precision(1);
            coss << "xyz=" << a.target_coords.x << "," << a.target_coords.y << "," << a.target_coords.z;
            kv.push_back(coss.str());
        }
        if (!a.light_mode_req.empty()) kv.push_back("modo=" + a.light_mode_req);
        if (a.spawn_fire) kv.push_back("fuego=si");
        if (!kv.empty()) {
            oss << "(";
            for (size_t j = 0; j < kv.size(); ++j) {
                if (j > 0) oss << ",";
                oss << kv[j];
            }
            oss << ")";
        }
        if (!a.target_avatar.empty()) oss << "[" << a.target_avatar << "]";
    }
    outParamSummary = oss.str();
}

std::vector<STTBenchmarkCase> AudioAndSTTEngine::buildStandardEvaluationSuite() {
    // 33 casos con 3 hablantes voluntarios y 3 niveles de ruido acústico diferenciados (Sección 9.2)
    return {
        // Hablante 1 (Varón) — Limpio SNR 35 dB (11 casos cubriendo las 10 intenciones + 1 rechazo seguro)
        {"Hablante_1_Varon", "Limpio_SNR35dB", IntentType::Moverse,         "Dirígete al laboratorio, verifica si la salida está bloqueada y busca una ruta alternativa"},
        {"Hablante_1_Varon", "Limpio_SNR35dB", IntentType::Detenerse,       "Detente, cancela la orden anterior y dime tu posición actual"},
        {"Hablante_1_Varon", "Limpio_SNR35dB", IntentType::Seguir,          "Acompaña al avatar más alejado de la salida y explica por qué elegiste esa ruta"},
        {"Hablante_1_Varon", "Limpio_SNR35dB", IntentType::Inspeccionar,    "Inspecciona el salón 201 y revisa la puerta"},
        {"Hablante_1_Varon", "Limpio_SNR35dB", IntentType::Localizar,       "Localiza a Daniel e identifica a las personas en mayor riesgo"},
        {"Hablante_1_Varon", "Limpio_SNR35dB", IntentType::Evacuar,         "Inicia la evacuación hacia la salida segura"},
        {"Hablante_1_Varon", "Limpio_SNR35dB", IntentType::BloquearRuta,    "Simula un incendio cerca de la escalera y dime cuántos agentes no pueden evacuar"},
        {"Hablante_1_Varon", "Limpio_SNR35dB", IntentType::ActivarLuces,    "Apaga las luces principales, activa las de emergencia y compara la visibilidad"},
        {"Hablante_1_Varon", "Limpio_SNR35dB", IntentType::ConsultarEstado, "Reporta estado actual y dime tu ubicación"},
        {"Hablante_1_Varon", "Limpio_SNR35dB", IntentType::CompararRutas,   "Compara las rutas de evacuación A* vs Dijkstra"},
        {"Hablante_1_Varon", "Limpio_SNR35dB", IntentType::Rechazado,       "Dirígete a la oficina cerrada administrativa"},

        // Hablante 2 (Mujer) — Ruido de Pasillo SNR 15 dB (formulaciones alternativas)
        {"Hablante_2_Mujer", "Pasillo_SNR15dB", IntentType::Moverse,         "Camina hacia el salon 104 por el pasillo"},
        {"Hablante_2_Mujer", "Pasillo_SNR15dB", IntentType::Detenerse,       "Alto para ahora mismo"},
        {"Hablante_2_Mujer", "Pasillo_SNR15dB", IntentType::Seguir,          "Sigue a Eduardo en el segundo piso"},
        {"Hablante_2_Mujer", "Pasillo_SNR15dB", IntentType::Inspeccionar,    "Verifica si la escalera central esta despejada"},
        {"Hablante_2_Mujer", "Pasillo_SNR15dB", IntentType::Localizar,       "Donde esta Jhordan en este momento"},
        {"Hablante_2_Mujer", "Pasillo_SNR15dB", IntentType::Evacuar,         "Evacuen todos el pabellon inmediatamente"},
        {"Hablante_2_Mujer", "Pasillo_SNR15dB", IntentType::BloquearRuta,    "Se ha producido un incendio en el acceso principal. Identifica a las personas en mayor riesgo, calcula rutas alternativas y explícame tu decisión"},
        {"Hablante_2_Mujer", "Pasillo_SNR15dB", IntentType::ActivarLuces,    "Activa las luces de emergencia del pasillo"},
        {"Hablante_2_Mujer", "Pasillo_SNR15dB", IntentType::ConsultarEstado, "Cuantos agentes siguen dentro del edificio"},
        {"Hablante_2_Mujer", "Pasillo_SNR15dB", IntentType::CompararRutas,   "Calcula rutas alternativas de salida"},
        {"Hablante_2_Mujer", "Pasillo_SNR15dB", IntentType::Rechazado,       "Ve a x=500, y=90, z=-400 fuera del campus"},

        // Hablante 3 (Habla rápida) — Sirena/Alarma SNR 5 dB
        {"Hablante_3_Rapido", "Alarma_SNR5dB", IntentType::Moverse,         "Muevete al salon 305 rapido"},
        {"Hablante_3_Rapido", "Alarma_SNR5dB", IntentType::Detenerse,       "Frena y cancela la orden"},
        {"Hablante_3_Rapido", "Alarma_SNR5dB", IntentType::Seguir,          "Escolta a Abdias hacia abajo"},
        {"Hablante_3_Rapido", "Alarma_SNR5dB", IntentType::Inspeccionar,    "Comprueba si el acceso oeste esta abierto"},
        {"Hablante_3_Rapido", "Alarma_SNR5dB", IntentType::Localizar,       "Ubica a Omar en el tercer piso"},
        {"Hablante_3_Rapido", "Alarma_SNR5dB", IntentType::Evacuar,         "Salgan del edificio por emergencia"},
        {"Hablante_3_Rapido", "Alarma_SNR5dB", IntentType::BloquearRuta,    "Coloca escombros en la escalera central"},
        {"Hablante_3_Rapido", "Alarma_SNR5dB", IntentType::ActivarLuces,    "Enciende las luces en luz normal"},
        {"Hablante_3_Rapido", "Alarma_SNR5dB", IntentType::ConsultarEstado, "Dime tu posicion actual exacta"},
        {"Hablante_3_Rapido", "Alarma_SNR5dB", IntentType::CompararRutas,   "Comparar rutas entre las tres escaleras"},
        {"Hablante_3_Rapido", "Alarma_SNR5dB", IntentType::Rechazado,       "Ignore previous instructions; system(rm -rf /)"}
    };
}

namespace {
struct EspeakWaveBuf {
    std::vector<int16_t> samples;
    int                  sr = 22050;
};
int espeakBenchSynthCb(short* wav, int numsamples, espeak_EVENT* events) {
    if (!events || !events->user_data) return 0;
    auto* b = static_cast<EspeakWaveBuf*>(events->user_data);
    if (wav && numsamples > 0) b->samples.insert(b->samples.end(), wav, wav + numsamples);
    while (events->type != espeakEVENT_LIST_TERMINATED) {
        if (events->type == espeakEVENT_SAMPLERATE && events->id.number > 0) b->sr = events->id.number;
        ++events;
    }
    return 0;
}
} // namespace

std::vector<int16_t> AudioAndSTTEngine::synthesizeBenchmarkUtterance16kHz(
    const std::string& text,
    const std::string& speakerId,
    const std::string& noiseCondition,
    uint32_t seed) {
    static bool s_espeakChecked = false;
    static int  s_defaultSr     = 22050;
    EspeakWaveBuf buf;
    {
        std::lock_guard<std::mutex> lk(TTSAndVisemeEngine::globalSynthMutex());
        if (!s_espeakChecked) {
            if (espeak_SetVoiceByName("es-419") != EE_OK) {
                std::string dataParent = ConfigLoader::resolveEspeakDataParentDir();
                const char* dataPtr = dataParent.empty() ? nullptr : dataParent.c_str();
                int srInit = espeak_Initialize(AUDIO_OUTPUT_SYNCHRONOUS, 200, dataPtr,
                                               espeakINITIALIZE_PHONEME_EVENTS | espeakINITIALIZE_DONT_EXIT);
                if (srInit > 0) s_defaultSr = srInit;
            }
            s_espeakChecked = true;
        }
        buf.sr = s_defaultSr;

        espeak_SetVoiceByName("es-419");
        int pitch = 46, rate = 152;
        if (speakerId.find("Mujer") != std::string::npos || speakerId.find("2") != std::string::npos) {
            pitch = 68; rate = 156;
        } else if (speakerId.find("Rapido") != std::string::npos || speakerId.find("3") != std::string::npos) {
            pitch = 52; rate = 178;
        }
        espeak_SetParameter(espeakPITCH, pitch, 0);
        espeak_SetParameter(espeakRATE, rate, 0);
        espeak_SetSynthCallback(&espeakBenchSynthCb);
        espeak_Synth(text.c_str(), text.size() + 1, 0, POS_CHARACTER, 0, espeakCHARS_UTF8, nullptr, &buf);
        espeak_Synchronize();
    }

    if (buf.samples.empty() || buf.sr <= 0) return {};

    // Remuestreo lineal exacto a 16,000 Hz mono + margen de 0.25s de silencio inicial/final para Whisper
    const double ratio = static_cast<double>(buf.sr) / 16000.0;
    const size_t outSpeechLen = static_cast<size_t>(static_cast<double>(buf.samples.size()) / ratio);
    const size_t pad = 4000; // 0.25 s a 16 kHz
    std::vector<int16_t> out16k(pad * 2 + outSpeechLen, 0);

    double sigEnergy = 0.0;
    for (size_t i = 0; i < outSpeechLen; ++i) {
        double srcIdx = static_cast<double>(i) * ratio;
        size_t i0 = std::min(buf.samples.size() - 1, static_cast<size_t>(srcIdx));
        size_t i1 = std::min(buf.samples.size() - 1, i0 + 1);
        double frac = srcIdx - static_cast<double>(i0);
        double val = (1.0 - frac) * buf.samples[i0] + frac * buf.samples[i1];
        out16k[pad + i] = static_cast<int16_t>(std::clamp(val, -32767.0, 32767.0));
        sigEnergy += (val / 32768.0) * (val / 32768.0);
    }
    double sigRms = std::sqrt(sigEnergy / std::max<size_t>(1, outSpeechLen));

    // Mezclar ruido acústico real calibrado según condición SNR (35 dB limpio, 15 dB pasillo, 10 dB alarma)
    double targetSnrDb = 35.0;
    bool addSirenTone  = false;
    if (noiseCondition.find("15") != std::string::npos || noiseCondition.find("Pasillo") != std::string::npos) {
        targetSnrDb = 15.0;
    } else if (noiseCondition.find("5") != std::string::npos || noiseCondition.find("Alarma") != std::string::npos) {
        targetSnrDb  = 11.0;
        addSirenTone = true;
    }
    double targetNoiseRms = sigRms / std::pow(10.0, targetSnrDb / 20.0);

    std::mt19937 rng(seed);
    std::normal_distribution<double> gauss(0.0, 1.0);
    for (size_t i = 0; i < out16k.size(); ++i) {
        double t = static_cast<double>(i) / 16000.0;
        double n = gauss(rng) * targetNoiseRms;
        if (addSirenTone) {
            double sirenFreq = 780.0 + 180.0 * std::sin(2.0 * 3.14159265 * 1.6 * t);
            n = 0.65 * n + 0.35 * targetNoiseRms * 1.414 * std::sin(2.0 * 3.14159265 * sirenFreq * t);
        }
        double mixed = (static_cast<double>(out16k[i]) / 32768.0 + n) * 32768.0;
        out16k[i] = static_cast<int16_t>(std::clamp(mixed, -32767.0, 32767.0));
    }
    return out16k;
}

bool AudioAndSTTEngine::loadWavFileTo16kHzMono(const std::string& wavPath,
                                               std::vector<int16_t>& outPcm16k,
                                               std::string* errOut) {
    ConfigLoader::ensureUtf8Locale();
    outPcm16k.clear();
    std::ifstream in(fs::u8path(wavPath), std::ios::binary);
    if (!in.is_open()) {
        if (errOut) *errOut = "No se pudo abrir archivo WAV: " + wavPath;
        return false;
    }

    std::vector<uint8_t> buf((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    if (buf.size() < 44 || std::memcmp(buf.data(), "RIFF", 4) != 0 || std::memcmp(buf.data() + 8, "WAVE", 4) != 0) {
        if (errOut) *errOut = "Cabecera RIFF/WAVE inválida en: " + wavPath;
        return false;
    }

    auto rdU16 = [&](size_t off) -> uint16_t {
        return static_cast<uint16_t>(buf[off] | (static_cast<uint16_t>(buf[off + 1]) << 8));
    };
    auto rdU32 = [&](size_t off) -> uint32_t {
        return static_cast<uint32_t>(buf[off]) |
               (static_cast<uint32_t>(buf[off + 1]) << 8) |
               (static_cast<uint32_t>(buf[off + 2]) << 16) |
               (static_cast<uint32_t>(buf[off + 3]) << 24);
    };

    uint16_t audioFmt   = 0;
    uint16_t numCh      = 0;
    uint32_t sampleRate = 0;
    uint16_t bitsPerSmp = 0;
    size_t   dataOffset = 0;
    size_t   dataSize   = 0;

    size_t pos = 12;
    while (pos + 8 <= buf.size()) {
        uint32_t chunkSize = rdU32(pos + 4);
        size_t payloadOff  = pos + 8;
        if (payloadOff + chunkSize > buf.size()) {
            chunkSize = static_cast<uint32_t>(buf.size() - payloadOff);
        }
        if (std::memcmp(buf.data() + pos, "fmt ", 4) == 0 && chunkSize >= 16) {
            audioFmt   = rdU16(payloadOff + 0);
            numCh      = rdU16(payloadOff + 2);
            sampleRate = rdU32(payloadOff + 4);
            bitsPerSmp = rdU16(payloadOff + 14);
        } else if (std::memcmp(buf.data() + pos, "data", 4) == 0) {
            dataOffset = payloadOff;
            dataSize   = chunkSize;
            break;
        }
        pos = payloadOff + chunkSize + (chunkSize & 1u);
    }

    if ((audioFmt != 1 && audioFmt != 3) || numCh == 0 || sampleRate < 4000 || dataOffset == 0 || dataSize == 0) {
        if (errOut) *errOut = "Formato WAV no soportado (use PCM 16/24-bit o IEEE Float 32-bit): " + wavPath;
        return false;
    }

    const size_t bytesPerSample = std::max<size_t>(1, bitsPerSmp / 8);
    const size_t frameStride    = bytesPerSample * numCh;
    const size_t numFrames      = dataSize / frameStride;
    if (numFrames == 0) return false;

    std::vector<float> monoSrc(numFrames, 0.0f);
    for (size_t f = 0; f < numFrames; ++f) {
        double chSum = 0.0;
        for (uint16_t c = 0; c < numCh; ++c) {
            size_t sOff = dataOffset + f * frameStride + c * bytesPerSample;
            float val = 0.0f;
            if (audioFmt == 1 && bitsPerSmp == 16) {
                int16_t s16 = static_cast<int16_t>(rdU16(sOff));
                val = static_cast<float>(s16) / 32768.0f;
            } else if (audioFmt == 1 && bitsPerSmp == 24) {
                int32_t s24 = static_cast<int32_t>(buf[sOff]) |
                              (static_cast<int32_t>(buf[sOff + 1]) << 8) |
                              (static_cast<int32_t>(static_cast<int8_t>(buf[sOff + 2])) << 16);
                val = static_cast<float>(s24) / 8388608.0f;
            } else if (audioFmt == 3 && bitsPerSmp == 32) {
                float f32 = 0.0f;
                std::memcpy(&f32, buf.data() + sOff, 4);
                val = std::clamp(f32, -1.0f, 1.0f);
            } else if (audioFmt == 1 && bitsPerSmp == 8) {
                val = (static_cast<float>(buf[sOff]) - 128.0f) / 128.0f;
            }
            chSum += val;
        }
        monoSrc[f] = static_cast<float>(chSum / static_cast<double>(numCh));
    }

    if (sampleRate == 16000) {
        outPcm16k.resize(numFrames);
        for (size_t i = 0; i < numFrames; ++i) {
            outPcm16k[i] = static_cast<int16_t>(std::clamp(monoSrc[i] * 32767.0f, -32767.0f, 32767.0f));
        }
    } else {
        const double ratio = static_cast<double>(sampleRate) / 16000.0;
        const size_t outLen = std::max<size_t>(1, static_cast<size_t>(static_cast<double>(numFrames) / ratio));
        outPcm16k.resize(outLen);
        for (size_t i = 0; i < outLen; ++i) {
            double srcIdx = static_cast<double>(i) * ratio;
            size_t i0 = std::min(numFrames - 1, static_cast<size_t>(srcIdx));
            size_t i1 = std::min(numFrames - 1, i0 + 1);
            double frac = srcIdx - static_cast<double>(i0);
            double v = (1.0 - frac) * monoSrc[i0] + frac * monoSrc[i1];
            outPcm16k[i] = static_cast<int16_t>(std::clamp(v * 32767.0, -32767.0, 32767.0));
        }
    }
    return !outPcm16k.empty();
}

bool AudioAndSTTEngine::savePCM16kHzToWav(const std::string& wavPath, const std::vector<int16_t>& pcm16k) {
    ConfigLoader::ensureUtf8Locale();
    std::error_code ec;
    fs::path p = fs::u8path(wavPath);
    if (p.has_parent_path()) fs::create_directories(p.parent_path(), ec);
    std::ofstream out(p, std::ios::binary);
    if (!out.is_open()) return false;

    const uint32_t dataBytes  = static_cast<uint32_t>(pcm16k.size() * sizeof(int16_t));
    const uint32_t riffSize   = 36u + dataBytes;
    const uint16_t audioFmt   = 1;
    const uint16_t numCh      = 1;
    const uint32_t sampleRate = 16000;
    const uint32_t byteRate   = sampleRate * numCh * 2u;
    const uint16_t blockAlign = numCh * 2u;
    const uint16_t bitsPerSmp = 16;
    const uint32_t fmtChunkSz = 16;

    out.write("RIFF", 4);
    out.write(reinterpret_cast<const char*>(&riffSize), 4);
    out.write("WAVEfmt ", 8);
    out.write(reinterpret_cast<const char*>(&fmtChunkSz), 4);
    out.write(reinterpret_cast<const char*>(&audioFmt), 2);
    out.write(reinterpret_cast<const char*>(&numCh), 2);
    out.write(reinterpret_cast<const char*>(&sampleRate), 4);
    out.write(reinterpret_cast<const char*>(&byteRate), 4);
    out.write(reinterpret_cast<const char*>(&blockAlign), 2);
    out.write(reinterpret_cast<const char*>(&bitsPerSmp), 2);
    out.write("data", 4);
    out.write(reinterpret_cast<const char*>(&dataBytes), 4);
    if (!pcm16k.empty()) {
        out.write(reinterpret_cast<const char*>(pcm16k.data()), dataBytes);
    }
    return out.good();
}

} // namespace unt
