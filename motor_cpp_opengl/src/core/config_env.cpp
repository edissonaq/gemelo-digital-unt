#include "core/config_env.hpp"

#ifdef _WIN32
#include <windows.h>
#endif

#include <algorithm>
#include <cctype>
#include <clocale>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <sstream>
#include <vector>

namespace fs = std::filesystem;

namespace unt {

static std::string trimStr(const std::string& s) {
    const auto b = s.find_first_not_of(" \t\r\n\"'");
    if (b == std::string::npos) return "";
    const auto e = s.find_last_not_of(" \t\r\n\"'");
    return s.substr(b, e - b + 1);
}

#ifdef _WIN32
static std::string widePathToGenericUtf8(const fs::path& p) {
    std::wstring w = p.wstring();
    if (w.empty()) return {};
    int sz = WideCharToMultiByte(CP_UTF8, 0, w.data(), static_cast<int>(w.size()), nullptr, 0, nullptr, nullptr);
    if (sz <= 0) return {};
    std::string out(static_cast<size_t>(sz), '\0');
    WideCharToMultiByte(CP_UTF8, 0, w.data(), static_cast<int>(w.size()), out.data(), sz, nullptr, nullptr);
    std::replace(out.begin(), out.end(), '\\', '/');
    return out;
}
#endif

void ConfigLoader::ensureUtf8Locale() {
    static std::once_flag s_once;
    std::call_once(s_once, []() {
#ifdef _WIN32
        // Configura UCRT (fopen, mbstowcs, wcstombs, std::filesystem narrow) en UTF-8 sin alterar LC_NUMERIC ("C", punto decimal)
        std::setlocale(LC_CTYPE, ".UTF8");
#endif
    });
}

std::string ConfigLoader::pathToUtf8(const std::string& rawPath) {
    ensureUtf8Locale();
    std::error_code ec;
    fs::path p = fs::u8path(rawPath);
#ifdef _WIN32
    return widePathToGenericUtf8(p);
#else
    return p.generic_string();
#endif
}

bool ConfigLoader::isSecureHttpsUrl(const std::string& url) {
    std::string t = trimStr(url);
    if (t.size() < 9) return false;
    std::string pfx = t.substr(0, 8);
    for (char& c : pfx) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    if (pfx != "https://") return false;
    // Verificar host no vacío tras https://
    return t[8] != '/' && t[8] != ' ' && t[8] != '\t';
}

std::string ConfigLoader::executableDirectory() {
    ensureUtf8Locale();
#ifdef _WIN32
    wchar_t modulePath[4096] = {0};
    DWORD len = GetModuleFileNameW(nullptr, modulePath, static_cast<DWORD>(sizeof(modulePath) / sizeof(wchar_t)));
    if (len > 0 && len < (sizeof(modulePath) / sizeof(wchar_t))) {
        std::error_code ec;
        fs::path p = fs::weakly_canonical(fs::path(modulePath), ec);
        if (ec || p.empty()) p = fs::path(modulePath);
        return widePathToGenericUtf8(p.parent_path());
    }
#endif
    std::error_code ec;
    fs::path cp = fs::current_path(ec);
#ifdef _WIN32
    return ec ? std::string(".") : widePathToGenericUtf8(cp);
#else
    return ec ? std::string(".") : cp.generic_string();
#endif
}

std::string ConfigLoader::resolveWorkspaceRoot() {
    ensureUtf8Locale();
    std::error_code ec;
    fs::path exeDir = fs::u8path(executableDirectory());
    fs::path cwd = fs::current_path(ec);

    std::vector<fs::path> candidates = {
        exeDir,
        exeDir.parent_path(),
        exeDir.parent_path().parent_path(),
        exeDir.parent_path().parent_path().parent_path(),
        cwd,
        cwd.parent_path(),
        cwd.parent_path().parent_path(),
        fs::u8path("c:/Users/USUARIO/Downloads/Grafica Modelos")
    };
    for (const auto& c : candidates) {
        if (!c.empty() && fs::exists(c / "escenarios_finales" / "campus_conectado" / "campus_3_pisos.glb", ec)) {
#ifdef _WIN32
            return widePathToGenericUtf8(c);
#else
            return c.generic_string();
#endif
        }
    }
#ifdef _WIN32
    return cwd.empty() ? widePathToGenericUtf8(exeDir) : widePathToGenericUtf8(cwd);
#else
    return cwd.empty() ? exeDir.generic_string() : cwd.generic_string();
#endif
}

std::string ConfigLoader::resolveCaBundlePath(const std::string& engineRootHint) {
    ensureUtf8Locale();
    std::error_code ec;
    fs::path exeDir = fs::u8path(executableDirectory());
    fs::path engDir = fs::u8path(engineRootHint);
    std::vector<fs::path> candidates;
    if (!exeDir.empty()) {
        candidates.push_back(exeDir / "ca-bundle.crt");
        candidates.push_back(exeDir.parent_path() / "ca-bundle.crt");
    }
    if (!engDir.empty()) {
        candidates.push_back(engDir / "build" / "ca-bundle.crt");
        candidates.push_back(engDir / "ca-bundle.crt");
    }
    candidates.push_back(fs::u8path("C:/msys64/ucrt64/etc/ssl/certs/ca-bundle.crt"));

    for (const auto& c : candidates) {
        if (!c.empty() && fs::exists(c, ec) && fs::is_regular_file(c, ec)) {
            return pathToUtf8(c.generic_string());
        }
    }
    return "";
}

std::string ConfigLoader::resolveEspeakDataParentDir(const std::string& engineRootHint) {
    ensureUtf8Locale();
    std::error_code ec;
    fs::path exeDir = fs::u8path(executableDirectory());
    fs::path engDir = fs::u8path(engineRootHint);
    fs::path cwd = fs::current_path(ec);

    std::vector<fs::path> candidates;
    if (!exeDir.empty()) {
        candidates.push_back(exeDir);
        candidates.push_back(exeDir.parent_path());
    }
    if (!engDir.empty()) {
        candidates.push_back(engDir / "build");
        candidates.push_back(engDir);
    }
    if (!cwd.empty()) {
        candidates.push_back(cwd);
        candidates.push_back(cwd / "build");
    }
    candidates.push_back(fs::u8path("C:/msys64/ucrt64/share"));

    for (const auto& dir : candidates) {
        if (!dir.empty() && fs::exists(dir / "espeak-ng-data" / "phontab", ec)) {
#ifdef _WIN32
            std::string u8 = widePathToGenericUtf8(dir);
            bool allAscii = std::all_of(u8.begin(), u8.end(), [](unsigned char c) { return c < 0x80; });
            if (allAscii) return u8;

            // libespeak-ng mezcla fopen (UTF-8 UCRT) y FindFirstFileA (ANSI CP_ACP) al enumerar voces;
            // convertir a ruta 8.3 ASCII (GetShortPathNameW) garantiza compatibilidad simultánea con ambas APIs.
            std::wstring wdir = dir.wstring();
            wchar_t shortBuf[4096] = {0};
            DWORD slen = GetShortPathNameW(wdir.c_str(), shortBuf, static_cast<DWORD>(sizeof(shortBuf) / sizeof(wchar_t)));
            if (slen > 0 && slen < (sizeof(shortBuf) / sizeof(wchar_t))) {
                std::string shortU8 = widePathToGenericUtf8(fs::path(shortBuf));
                if (std::all_of(shortU8.begin(), shortU8.end(), [](unsigned char c) { return c < 0x80; })) {
                    return shortU8;
                }
            }

            // Respaldo para unidades USB exFAT sin nombres cortos 8.3: caché en C:/Users/Public (100% ASCII escribible)
            const char* pubEnv = std::getenv("PUBLIC");
            fs::path asciiCache = fs::u8path((pubEnv && pubEnv[0] != '\0') ? pubEnv : "C:/Users/Public") / "GemeloUNT_Runtime";
            if (!fs::exists(asciiCache / "espeak-ng-data" / "phontab", ec)) {
                fs::create_directories(asciiCache, ec);
                fs::copy(dir / "espeak-ng-data", asciiCache / "espeak-ng-data",
                         fs::copy_options::recursive | fs::copy_options::overwrite_existing, ec);
            }
            if (fs::exists(asciiCache / "espeak-ng-data" / "phontab", ec)) {
                return widePathToGenericUtf8(asciiCache);
            }
            return u8;
#else
            return dir.generic_string();
#endif
        }
    }
    return "";
}

EngineEnvConfig ConfigLoader::load(const std::string& envFilePath) {
    ensureUtf8Locale();
    EngineEnvConfig cfg;
    cfg.workspace_root = resolveWorkspaceRoot();
    fs::path ws = fs::u8path(cfg.workspace_root);
    fs::path exeDir = fs::u8path(executableDirectory());
    std::error_code ec;

    auto toStr = [](const fs::path& p) -> std::string {
#ifdef _WIN32
        return widePathToGenericUtf8(p);
#else
        return p.generic_string();
#endif
    };

    if (!exeDir.empty() && fs::exists(exeDir / "shaders" / "world_pbr.vert", ec)) {
        cfg.engine_root = toStr(exeDir);
    } else if (!exeDir.empty() && fs::exists(exeDir.parent_path() / "shaders" / "world_pbr.vert", ec)) {
        cfg.engine_root = toStr(exeDir.parent_path());
    } else if (fs::exists(ws / "motor_cpp_opengl", ec)) {
        cfg.engine_root = toStr(ws / "motor_cpp_opengl");
    } else {
        fs::path cwd = fs::current_path(ec);
        cfg.engine_root = cwd.empty() ? toStr(exeDir) : toStr(cwd);
    }

    const bool explicitCustomFile = (envFilePath != ".env" && !envFilePath.empty());
    std::vector<fs::path> envCandidates;
    envCandidates.push_back(fs::u8path(envFilePath));
    if (!explicitCustomFile) {
        envCandidates.push_back(exeDir / ".env");
        envCandidates.push_back(fs::u8path(cfg.engine_root) / ".env");
        envCandidates.push_back(ws / ".env");
    }

    std::unordered_map<std::string, std::string> kv;
    for (const auto& p : envCandidates) {
        if (!p.empty() && fs::exists(p, ec) && fs::is_regular_file(p, ec)) {
            std::ifstream in(p);
            std::string line;
            while (std::getline(in, line)) {
                auto hashPos = line.find('#');
                if (hashPos != std::string::npos) line = line.substr(0, hashPos);
                auto eq = line.find('=');
                if (eq == std::string::npos) continue;
                std::string k = trimStr(line.substr(0, eq));
                std::string v = trimStr(line.substr(eq + 1));
                if (!k.empty()) kv[k] = v;
            }
            break;
        }
    }

    auto getVal = [&](const char* key) -> std::string {
        auto it = kv.find(key);
        if (it != kv.end() && !it->second.empty()) return it->second;
        if (explicitCustomFile) return {};
        const char* envV = std::getenv(key);
        return envV ? trimStr(envV) : std::string();
    };

    if (std::string v = getVal("OFFLINE_MODE"); !v.empty()) {
        cfg.offline_mode = (v == "1" || v == "true" || v == "TRUE" || v == "yes");
    }
    if (std::string v = getVal("LLM_PROVIDER"); !v.empty()) {
        for (char& c : v) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        cfg.llm_provider = v;
    }

    if (std::string v = getVal("GEMINI_API_KEY"); !v.empty())    cfg.gemini_api_key    = v;
    if (cfg.gemini_api_key.empty()) {
        if (std::string v = getVal("GOOGLE_API_KEY"); !v.empty()) cfg.gemini_api_key = v;
    }
    if (std::string v = getVal("ANTHROPIC_API_KEY"); !v.empty()) cfg.anthropic_api_key = v;
    if (std::string v = getVal("OPENAI_API_KEY"); !v.empty())    cfg.openai_api_key    = v;
    if (std::string v = getVal("LLM_API_KEY"); !v.empty())       cfg.llm_api_key       = v;
    if (cfg.llm_api_key.empty()) cfg.llm_api_key = cfg.activeLlmApiKey();

    auto safeStoi = [](const std::string& s, int fallback) -> int {
        try { return std::stoi(s); } catch (...) { return fallback; }
    };
    auto safeStod = [](const std::string& s, double fallback) -> double {
        try { return std::stod(s); } catch (...) { return fallback; }
    };

    if (std::string v = getVal("LLM_ENDPOINT"); !v.empty()) cfg.llm_endpoint = v;
    if (std::string v = getVal("LLM_MODEL"); !v.empty())    cfg.llm_model    = v;
    if (std::string v = getVal("LLM_TIMEOUT_MS"); !v.empty())         cfg.llm_timeout_ms         = std::max(100, safeStoi(v, cfg.llm_timeout_ms));
    if (std::string v = getVal("LLM_CONNECT_TIMEOUT_MS"); !v.empty()) cfg.llm_connect_timeout_ms = std::max(100, safeStoi(v, cfg.llm_connect_timeout_ms));
    if (std::string v = getVal("LLM_MAX_REQUESTS_PER_SESSION"); !v.empty()) cfg.llm_max_requests_session = std::max(0, safeStoi(v, cfg.llm_max_requests_session));
    if (std::string v = getVal("LLM_MAX_COST_USD"); !v.empty()) cfg.llm_max_cost_usd = std::max(0.0, safeStod(v, cfg.llm_max_cost_usd));

    // ElevenLabs TTS
    if (std::string v = getVal("TTS_PROVIDER"); !v.empty()) {
        for (char& c : v) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        cfg.tts_provider = v;
    }
    if (std::string v = getVal("ELEVENLABS_API_KEY"); !v.empty()) cfg.elevenlabs_api_key = v;
    if (cfg.elevenlabs_api_key.empty()) {
        if (std::string v = getVal("XI_API_KEY"); !v.empty()) cfg.elevenlabs_api_key = v;
    }
    if (std::string v = getVal("ELEVENLABS_MODEL"); !v.empty())      cfg.elevenlabs_model      = v;
    if (std::string v = getVal("ELEVENLABS_ENDPOINT"); !v.empty())   cfg.elevenlabs_endpoint   = v;
    if (std::string v = getVal("ELEVENLABS_TIMEOUT_MS"); !v.empty()) cfg.elevenlabs_timeout_ms = std::max(120, safeStoi(v, cfg.elevenlabs_timeout_ms));

    const char* voiceKeys[5] = {
        "ELEVENLABS_VOICE_OMAR",
        "ELEVENLABS_VOICE_ABDIAS",
        "ELEVENLABS_VOICE_DANIEL",
        "ELEVENLABS_VOICE_EDUARDO",
        "ELEVENLABS_VOICE_JHORDAN"
    };
    for (int i = 0; i < 5; ++i) {
        if (std::string v = getVal(voiceKeys[i]); !v.empty()) {
            cfg.elevenlabs_voice_ids[i] = v;
        }
    }

    if (std::string v = getVal("WHISPER_MODEL_PATH"); !v.empty()) cfg.whisper_model_path = v;
    if (std::string v = getVal("TTS_VOICE"); !v.empty())          cfg.tts_voice          = v;
    if (std::string v = getVal("TTS_RATE_WPM"); !v.empty())       cfg.tts_rate_wpm       = std::clamp(safeStoi(v, cfg.tts_rate_wpm), 90, 320);

    return cfg;
}

} // namespace unt
