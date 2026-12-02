#include "multimodal/tts_visemes.hpp"

#include <AL/al.h>
#include <AL/alc.h>
#include <AL/alext.h>
#include <espeak-ng/speak_lib.h>

#ifdef UNT_HAS_LIBCURL
#include <curl/curl.h>
#endif
#include <nlohmann/json.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <string>
#include <vector>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <sstream>

namespace fs = std::filesystem;

namespace unt {

namespace {
struct SynthCaptureContext {
    std::vector<int16_t>        pcm;
    std::vector<VisemeKeyframe> raw_events;
    int                         sample_rate = 22050;
};

// ---------------------------------------------------------------------------
// Escala articulatoria (L2): las consonantes coronales y velares abren la boca
// mucho menos que las vocales; las bilabiales y labiodentales conservan peso pleno.
// ---------------------------------------------------------------------------
bool charIn(char c, const char* set) { return c != '\0' && std::strchr(set, c) != nullptr; }

float graphemeArticulationScale(const std::string& g) {
    if (g.empty()) return 1.0f;
    const unsigned char b0 = static_cast<unsigned char>(g[0]);
    if (b0 == 0xC3 && g.size() >= 2) {
        const unsigned char b1 = static_cast<unsigned char>(g[1]);
        return (b1 == 0xB1 || b1 == 0x91) ? 0.5f : 1.0f; // ñ Ñ
    }
    if (std::isdigit(b0)) return 0.6f;
    const char c = static_cast<char>(std::tolower(b0));
    if (charIn(c, "sztdnlc")) return 0.5f;   // coronales
    if (charIn(c, "rkqgjx"))  return 0.45f;  // vibrantes y velares
    return 1.0f;
}

float phonemeArticulationScale(const std::string& ph) {
    size_t idx = 0;
    while (idx < ph.size() && charIn(ph[idx], "',_%: ")) ++idx;
    if (idx >= ph.size()) return 1.0f;
    const char c0 = ph[idx];
    if (charIn(c0, "sztdDTnJlLSZ"))  return 0.5f;
    if (charIn(c0, "rR*kgGQxXN"))    return 0.45f;
    return 1.0f;
}

// ---------------------------------------------------------------------------
// L1: ElevenLabs alinea los tiempos sobre el texto original; con dígitos ("85.6")
// la boca quedaba en reposo mientras la voz decía "ochenta y cinco punto seis".
// Se escriben los números en palabras ANTES de sintetizar, para que cada letra
// pronunciada tenga su visema.
// ---------------------------------------------------------------------------
// genero: 0 = neutro ("uno"), 1 = masculino apocopado ("un"), 2 = femenino ("una")
std::string spellIntEs(long long n, int genero) {
    static const char* u[] = {"cero","uno","dos","tres","cuatro","cinco","seis","siete","ocho","nueve",
        "diez","once","doce","trece","catorce","quince","dieciséis","diecisiete","dieciocho","diecinueve",
        "veinte","veintiuno","veintidós","veintitrés","veinticuatro","veinticinco","veintiséis",
        "veintisiete","veintiocho","veintinueve"};
    static const char* tens[] = {"","","","treinta","cuarenta","cincuenta","sesenta","setenta","ochenta","noventa"};
    static const char* hund[] = {"","ciento","doscientos","trescientos","cuatrocientos","quinientos",
        "seiscientos","setecientos","ochocientos","novecientos"};
    if (n < 0) return "menos " + spellIntEs(-n, genero);
    if (n < 30) {
        if (n == 1)  return genero == 1 ? "un" : (genero == 2 ? "una" : "uno");
        if (n == 21) return genero == 1 ? "veintiún" : (genero == 2 ? "veintiuna" : "veintiuno");
        return u[n];
    }
    if (n < 100) {
        std::string s = tens[n / 10];
        if (n % 10) s += " y " + spellIntEs(n % 10, genero);
        return s;
    }
    if (n < 1000) {
        if (n == 100) return "cien";
        std::string s = hund[n / 100];
        if (n % 100) s += " " + spellIntEs(n % 100, genero);
        return s;
    }
    if (n < 1000000) {
        const long long th = n / 1000, r = n % 1000;
        std::string s = (th == 1) ? "mil" : spellIntEs(th, 1) + " mil";
        if (r) s += " " + spellIntEs(r, genero);
        return s;
    }
    std::string digits = std::to_string(n), s;
    for (char d : digits) { if (!s.empty()) s += ' '; s += u[d - '0']; }
    return s;
}

std::string spellDigitsEs(const std::string& digits) {
    std::string s;
    for (char d : digits) { if (!s.empty()) s += ' '; s += spellIntEs(d - '0', 0); }
    return s;
}

std::string spellOutNumbersEs(const std::string& text) {
    const size_t n = text.size();
    auto isD = [&](size_t k) { return k < n && std::isdigit(static_cast<unsigned char>(text[k])); };
    std::string out;
    out.reserve(n * 2);
    size_t i = 0;
    while (i < n) {
        const bool prevIsLetter = (i > 0) && std::isalpha(static_cast<unsigned char>(text[i - 1]));
        bool negative = false;
        size_t k = i;
        if (text[k] == '-' && isD(k + 1) &&
            (k == 0 || text[k - 1] == ' ' || text[k - 1] == '(' || text[k - 1] == '=')) {
            negative = true;
            ++k;
        }
        if (!isD(k) || (!negative && prevIsLetter)) {  // "P3", "x2", "P31": se dejan tal cual
            if (isD(i)) { while (isD(i)) out += text[i++]; }
            else        { out += text[i++]; }
            continue;
        }
        // Parte entera (admite separador de miles "51,134")
        std::string intDigits;
        size_t j = k;
        while (isD(j)) intDigits += text[j++];
        while (j < n && text[j] == ',' && isD(j + 1) && isD(j + 2) && isD(j + 3) && !isD(j + 4)) {
            intDigits += text.substr(j + 1, 3);
            j += 4;
        }
        std::string frac;
        char sep = 0;
        if (j < n && (text[j] == '.' || text[j] == ',') && isD(j + 1)) {
            sep = text[j++];
            while (isD(j)) frac += text[j++];
        }
        // Concordancia con el sustantivo siguiente: "un agente", "una persona"
        int genero = 0;
        if (frac.empty() && j + 1 < n && text[j] == ' ' && std::isalpha(static_cast<unsigned char>(text[j + 1]))) {
            size_t e = j + 1;
            while (e < n && (std::isalpha(static_cast<unsigned char>(text[e])) || static_cast<unsigned char>(text[e]) >= 0x80)) ++e;
            const std::string w = text.substr(j + 1, e - j - 1);
            const bool fem = (!w.empty() && (w.back() == 'a' || (w.size() >= 2 && w.compare(w.size() - 2, 2, "as") == 0)));
            genero = fem ? 2 : 1;
        }
        std::string words = (intDigits.size() > 9) ? spellDigitsEs(intDigits)
                                                   : spellIntEs(std::stoll(intDigits), genero);
        if (!frac.empty()) {
            words += (sep == '.') ? " punto " : " coma ";
            words += (frac[0] == '0' || frac.size() > 2) ? spellDigitsEs(frac) : spellIntEs(std::stoll(frac), 0);
        }
        if (negative) words = "menos " + words;
        out += words;
        i = j;
        if (i < n && text[i] == '%') { out += " por ciento"; ++i; }
        else if (i + 1 < n && text[i] == ' ' && text[i + 1] == '%') { out += " por ciento"; i += 2; }
    }
    return out;
}

int espeakSynthCallback(short* wav, int numsamples, espeak_EVENT* events) {
    if (!events) return 0;
    auto* ctx = static_cast<SynthCaptureContext*>(events->user_data);
    if (!ctx) return 0;

    if (wav && numsamples > 0) {
        ctx->pcm.insert(ctx->pcm.end(), wav, wav + numsamples);
    }

    while (events->type != espeakEVENT_LIST_TERMINATED) {
        if (events->type == espeakEVENT_SAMPLERATE && events->id.number > 0) {
            ctx->sample_rate = events->id.number;
        } else if (events->type == espeakEVENT_PHONEME) {
            char phBuf[9] = {0};
            std::memcpy(phBuf, events->id.string, 8);
            std::string phStr(phBuf);
            float tSec = static_cast<float>(events->audio_position) * 0.001f;
            VisemeId vid = TTSAndVisemeEngine::mapPhonemeToViseme(phStr);
            // L5: marcadores sin articulación propia (';' de palatalización, etc.) sostienen el
            // visema anterior en vez de cerrar la boca; solo las pausas reales ('_', '_:') van a reposo.
            const bool isPause = phStr.empty() || phStr[0] == '_' || phStr == " ";
            if (vid != VisemeId::Sil || isPause) {
                ctx->raw_events.push_back({tSec, tSec + 0.085f, vid, phonemeArticulationScale(phStr), phStr});
            }
        }
        ++events;
    }
    return 0;
}

#ifdef UNT_HAS_LIBCURL
size_t curlWriteTtsStr(void* contents, size_t size, size_t nmemb, void* userp) {
    size_t total = size * nmemb;
    static_cast<std::string*>(userp)->append(static_cast<const char*>(contents), total);
    return total;
}
#endif

void modulateTimelineWeightsByPcmRms(std::vector<VisemeKeyframe>& tl,
                                     const std::vector<int16_t>& pcm,
                                     int sampleRateHz,
                                     float totalDurSec) {
    // Pasada 1: cerrar intervalos y medir el RMS de cada segmento
    std::vector<float> segRms(tl.size(), -1.0f);
    std::vector<float> voicedRms;
    for (size_t i = 0; i < tl.size(); ++i) {
        if (i + 1 < tl.size()) {
            tl[i].end_sec = std::max(tl[i].start_sec + 0.022f, tl[i + 1].start_sec);
        } else {
            tl[i].end_sec = std::max(tl[i].start_sec + 0.022f, totalDurSec);
        }
        size_t s0 = std::min(pcm.size(), static_cast<size_t>(std::max(0.0f, tl[i].start_sec) * sampleRateHz));
        size_t s1 = std::min(pcm.size(), static_cast<size_t>(std::max(0.0f, tl[i].end_sec)   * sampleRateHz));
        if (s1 > s0) {
            double sq = 0.0;
            for (size_t k = s0; k < s1; ++k) {
                double v = static_cast<double>(pcm[k]) / 32768.0;
                sq += v * v;
            }
            segRms[i] = static_cast<float>(std::sqrt(sq / static_cast<double>(s1 - s0)));
            if (tl[i].viseme != VisemeId::Sil) voicedRms.push_back(segRms[i]);
        }
    }
    // L4: normalizar por el percentil 90 de la propia frase. La constante fija anterior
    // (0.42 + 2.85·RMS) estaba calibrada para espeak y saturaba en 1.0 con ElevenLabs.
    float refRms = 0.0f;
    if (!voicedRms.empty()) {
        std::vector<float> sorted = voicedRms;
        const size_t p90 = std::min(sorted.size() - 1, static_cast<size_t>(0.9f * static_cast<float>(sorted.size())));
        std::nth_element(sorted.begin(), sorted.begin() + static_cast<long>(p90), sorted.end());
        refRms = sorted[p90];
    }
    // Pasada 2: peso = envolvente RMS normalizada × escala articulatoria (guardada en weight al crear el keyframe)
    for (size_t i = 0; i < tl.size(); ++i) {
        if (segRms[i] < 0.0f) continue;
        if (tl[i].viseme == VisemeId::Sil) { tl[i].weight = 0.12f; continue; }
        const float norm = (refRms > 1e-6f) ? std::clamp(segRms[i] / refRms, 0.0f, 1.0f) : 0.7f;
        tl[i].weight = std::clamp((0.38f + 0.62f * norm) * tl[i].weight, 0.2f, 1.0f);
    }
    tl.push_back({totalDurSec, totalDurSec + 0.12f, VisemeId::Sil, 0.0f, "_"});
}

// Normalización de sonoridad de la voz: lleva el RMS de los tramos con voz a ~-15 dBFS
// (solo sube, nunca baja; máximo x6) y aplica un limitador suave para que los picos no saturen.
// ElevenLabs y espeak entregan niveles bajos que, sumados a la atenuación 3D, se oían muy débiles.
void normalizeSpeechLoudness(std::vector<int16_t>& pcm, int sampleRateHz) {
    if (pcm.empty() || sampleRateHz <= 0) return;
    const size_t win = std::max<size_t>(1, static_cast<size_t>(sampleRateHz) / 50); // ventanas de 20 ms
    double voicedSq = 0.0;
    size_t voicedN  = 0;
    for (size_t s0 = 0; s0 < pcm.size(); s0 += win) {
        const size_t s1 = std::min(pcm.size(), s0 + win);
        double sq = 0.0;
        for (size_t k = s0; k < s1; ++k) {
            const double v = static_cast<double>(pcm[k]) / 32768.0;
            sq += v * v;
        }
        const double rms = std::sqrt(sq / static_cast<double>(s1 - s0));
        if (rms > 0.0056) { // > -45 dBFS: tramo con voz (ignora silencios para no sobreamplificar)
            voicedSq += sq;
            voicedN  += s1 - s0;
        }
    }
    if (voicedN == 0) return;
    const double voicedRms = std::sqrt(voicedSq / static_cast<double>(voicedN));
    const double targetRms = 0.178; // ≈ -15 dBFS
    const float  gain      = static_cast<float>(std::clamp(targetRms / voicedRms, 1.0, 6.0));

    constexpr float kKnee    = 0.70f; // a partir de aquí se comprime suavemente
    constexpr float kCeiling = 0.97f; // pico máximo de salida
    for (int16_t& smp : pcm) {
        float y = (static_cast<float>(smp) / 32768.0f) * gain;
        const float a = std::fabs(y);
        if (a > kKnee) {
            const float over = (a - kKnee) / (1.0f - kKnee);
            y = std::copysign(kKnee + (1.0f - kKnee) * std::tanh(over), y);
        }
        smp = static_cast<int16_t>(std::lround(std::clamp(y * kCeiling, -1.0f, 1.0f) * 32767.0f));
    }
}

// Caché de frases para el modo grabación: <base>.json (metadatos + visemas) y <base>.pcm (PCM int16)
bool loadCachedSpeech(const fs::path& base, PreparedSpeechData& out) {
    std::error_code ec;
    fs::path jp = base; jp += ".json";
    fs::path pp = base; pp += ".pcm";
    if (!fs::exists(jp, ec) || !fs::exists(pp, ec)) return false;
    try {
        std::ifstream jf(jp);
        nlohmann::json j = nlohmann::json::parse(jf);
        std::ifstream pf(pp, std::ios::binary);
        const auto bytes = static_cast<size_t>(fs::file_size(pp, ec));
        if (ec || bytes < 4) return false;
        out.pcm_samples.resize(bytes / sizeof(int16_t));
        pf.read(reinterpret_cast<char*>(out.pcm_samples.data()), static_cast<std::streamsize>(out.pcm_samples.size() * sizeof(int16_t)));
        out.sample_rate_hz = j.value("sample_rate", 22050);
        out.backend_label  = j.value("backend", std::string("ElevenLabs"));
        out.voice_used     = j.value("voice", std::string());
        out.timeline.clear();
        for (const auto& k : j["timeline"]) {
            out.timeline.push_back({k[0].get<float>(), k[1].get<float>(), static_cast<VisemeId>(k[2].get<int>()),
                                    k[3].get<float>(), k[4].get<std::string>()});
        }
        out.ok              = !out.pcm_samples.empty() && !out.timeline.empty();
        out.used_remote_api = false; // no consume cuota ni presupuesto
        return out.ok;
    } catch (...) {
        return false;
    }
}

void saveCachedSpeech(const fs::path& base, const PreparedSpeechData& d) {
    std::error_code ec;
    fs::create_directories(base.parent_path(), ec);
    nlohmann::json j;
    j["sample_rate"] = d.sample_rate_hz;
    j["backend"]     = d.backend_label;
    j["voice"]       = d.voice_used;
    j["timeline"]    = nlohmann::json::array();
    for (const auto& k : d.timeline) {
        j["timeline"].push_back({k.start_sec, k.end_sec, static_cast<int>(k.viseme), k.weight, k.phoneme_label});
    }
    fs::path jp = base; jp += ".json";
    fs::path pp = base; pp += ".pcm";
    std::ofstream(jp) << j.dump();
    std::ofstream pf(pp, std::ios::binary);
    pf.write(reinterpret_cast<const char*>(d.pcm_samples.data()), static_cast<std::streamsize>(d.pcm_samples.size() * sizeof(int16_t)));
}
} // namespace

TTSAndVisemeEngine::~TTSAndVisemeEngine() {
    shutdown();
}

std::mutex& TTSAndVisemeEngine::globalSynthMutex() {
    static std::mutex s_mtx;
    return s_mtx;
}

std::vector<uint8_t> TTSAndVisemeEngine::decodeBase64(const std::string& b64) {
    static const int8_t kDec[256] = {
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1, -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,62,-1,-1,-1,63, 52,53,54,55,56,57,58,59,60,61,-1,-1,-1,-2,-1,-1,
        -1, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9,10,11,12,13,14, 15,16,17,18,19,20,21,22,23,24,25,-1,-1,-1,-1,-1,
        -1,26,27,28,29,30,31,32,33,34,35,36,37,38,39,40, 41,42,43,44,45,46,47,48,49,50,51,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1, -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1, -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1, -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1, -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1
    };
    std::vector<uint8_t> out;
    out.reserve((b64.size() * 3) / 4);
    uint32_t val = 0;
    int valb = -8;
    for (unsigned char c : b64) {
        int8_t d = kDec[c];
        if (d == -1) continue;
        if (d == -2) break;
        val = (val << 6) | static_cast<uint32_t>(d);
        valb += 6;
        if (valb >= 0) {
            out.push_back(static_cast<uint8_t>((val >> valb) & 0xFFu));
            valb -= 8;
        }
    }
    return out;
}

VisemeId TTSAndVisemeEngine::mapPhonemeToViseme(const std::string& ipaToken) {
    if (ipaToken.empty() || ipaToken == "_" || ipaToken == " ") return VisemeId::Sil;
    // Saltar prefijos prosódicos de acento primario/secundario o frontera de palabra de libespeak-ng ('a, ,e, _i)
    size_t idx = 0;
    while (idx < ipaToken.size() &&
           (ipaToken[idx] == '\'' || ipaToken[idx] == ',' || ipaToken[idx] == '_' ||
            ipaToken[idx] == '%'  || ipaToken[idx] == ':' || ipaToken[idx] == ' ')) {
        ++idx;
    }
    if (idx >= ipaToken.size()) return VisemeId::Sil;
    const char c0 = ipaToken[idx];
    // Vocales españolas y semivocales -> 5 categorías vocálicas diferenciables
    if (c0 == 'a' || c0 == 'A') return VisemeId::AA;
    if (c0 == 'e' || c0 == 'E') return VisemeId::E;
    if (c0 == 'i' || c0 == 'I' || c0 == 'j' || c0 == 'y') return VisemeId::I;
    if (c0 == 'o' || c0 == 'O') return VisemeId::O;
    if (c0 == 'u' || c0 == 'U' || c0 == 'w') return VisemeId::U;
    // Bilabiales oclusivas/nasales (/p/, /b/, /β/, /m/) -> cierre labial PP
    if (c0 == 'p' || c0 == 'b' || c0 == 'B' || c0 == 'm') return VisemeId::PP;
    // Labiodental (/f/) -> FF (labio inferior contra dientes superiores); solo para f/v
    if (c0 == 'f' || c0 == 'v') return VisemeId::FF;
    // L2: coronales (/s/, /θ/, /t/, /d/, /ð/, /n/, /ɲ/, /l/, /ʎ/, /ʃ/) -> labios entreabiertos y estirados (I con peso reducido)
    if (charIn(c0, "sztdDTnJlLSZ")) return VisemeId::I;
    // L2/L5: vibrantes (/ɾ/ '*' '**', /r/) y velares (/k/, /g/, /ɣ/ 'Q', /x/, /ŋ/) -> apertura media (E con peso reducido)
    if (charIn(c0, "rR*kgGQxXN")) return VisemeId::E;
    return VisemeId::Sil;
}

VisemeId TTSAndVisemeEngine::mapSpanishGraphemeToViseme(const std::string& utf8Char) {
    if (utf8Char.empty()) return VisemeId::Sil;
    unsigned char b0 = static_cast<unsigned char>(utf8Char[0]);
    if (b0 == 0xC3 && utf8Char.size() >= 2) {
        unsigned char b1 = static_cast<unsigned char>(utf8Char[1]);
        switch (b1) {
            case 0xA1: case 0x81: return VisemeId::AA; // á Á
            case 0xA9: case 0x89: return VisemeId::E;  // é É
            case 0xAD: case 0x8D: return VisemeId::I;  // í Í
            case 0xB3: case 0x93: return VisemeId::O;  // ó Ó
            case 0xBA: case 0x9A: case 0xBC: case 0x9C: return VisemeId::U; // ú Ú ü Ü
            case 0xB1: case 0x91: return VisemeId::I;  // ñ Ñ (nasal palatal, coronal)
            default: return VisemeId::Sil;
        }
    }
    if (std::isdigit(b0)) return VisemeId::E;  // red de seguridad: un dígito suelto también se pronuncia
    char c = static_cast<char>(std::tolower(b0));
    if (c == 'a') return VisemeId::AA;
    if (c == 'e') return VisemeId::E;
    if (c == 'i' || c == 'y') return VisemeId::I;
    if (c == 'o') return VisemeId::O;
    if (c == 'u' || c == 'w') return VisemeId::U;
    if (c == 'p' || c == 'b' || c == 'v' || c == 'm') return VisemeId::PP;  // en español la v es bilabial
    if (c == 'f') return VisemeId::FF;
    // L2: coronales -> labios entreabiertos (I con peso reducido); vibrantes y velares -> apertura media (E reducido)
    if (charIn(c, "sztdnlc")) return VisemeId::I;
    if (charIn(c, "rkqgjx"))  return VisemeId::E;
    return VisemeId::Sil;  // 'h' muda y signos: el bucle de alineación decide si sostener o cerrar
}

void TTSAndVisemeEngine::reapRetiredTtsFutures(bool waitAll) {
    for (auto it = retired_tts_futures_.begin(); it != retired_tts_futures_.end();) {
        if (!it->valid()) {
            it = retired_tts_futures_.erase(it);
        } else if (waitAll || it->wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
            it->wait();
            (void)it->get();
            it = retired_tts_futures_.erase(it);
        } else {
            ++it;
        }
    }
}

bool TTSAndVisemeEngine::initialize(const EngineEnvConfig& cfg) {
    cached_cfg_    = cfg;
    voice_name_    = cfg.tts_voice.empty() ? "es-419" : cfg.tts_voice;
    base_rate_wpm_ = std::clamp(cfg.tts_rate_wpm, 110, 260);

    // 1. Inicializar síntesis síncrona en memoria de libespeak-ng (100% local, cero red; idempotente por proceso)
    {
        std::lock_guard<std::mutex> lk(globalSynthMutex());
        static int s_espeakSampleRate = 0;
        if (s_espeakSampleRate <= 0) {
            std::string dataParent = ConfigLoader::resolveEspeakDataParentDir(cfg.engine_root);
            const char* dataPtr = dataParent.empty() ? nullptr : dataParent.c_str();
            s_espeakSampleRate = espeak_Initialize(AUDIO_OUTPUT_SYNCHRONOUS, 200, dataPtr,
                                                   espeakINITIALIZE_PHONEME_EVENTS | espeakINITIALIZE_DONT_EXIT);
        }
        if (s_espeakSampleRate > 0) {
            sample_rate_hz_ = s_espeakSampleRate;
            espeak_SetVoiceByName(voice_name_.c_str());
            espeak_SetParameter(espeakRATE, base_rate_wpm_, 0);
            espeak_SetSynthCallback(&espeakSynthCallback);
            espeak_ready_ = true;
        }
    }

    // 2. Inicializar reproducción espacial OpenAL (tolera entornos sin dispositivo de salida)
    ALCdevice* dev = alcOpenDevice(nullptr);
    if (dev) {
        // Limitador de salida de OpenAL Soft: permite ganancia de voz > 100 % sin recortes ásperos
        ALCint ctxAttrs[3] = {0, 0, 0};
#ifdef ALC_OUTPUT_LIMITER_SOFT
        if (alcIsExtensionPresent(dev, "ALC_SOFT_output_limiter")) {
            ctxAttrs[0] = ALC_OUTPUT_LIMITER_SOFT;
            ctxAttrs[1] = ALC_TRUE;
        }
#endif
        ALCcontext* ctx = alcCreateContext(dev, ctxAttrs);
        if (ctx && alcMakeContextCurrent(ctx)) {
            al_device_  = dev;
            al_context_ = ctx;
            alGenSources(1, &al_source_);
            alGenBuffers(1, &al_buffer_);
            alSourcef(al_source_, AL_GAIN, 1.0f);
            alSourcef(al_source_, AL_REFERENCE_DISTANCE, 8.0f);
            // Atenuación 3D más suave (antes 0.55): con la cámara aérea a ~50 m la voz caía a ~26 %
            alSourcef(al_source_, AL_ROLLOFF_FACTOR, 0.20f);
            alSourcef(al_source_, AL_MAX_DISTANCE, 95.0f);
            alListenerf(AL_GAIN, voice_gain_);
            audio_hw_ready_ = true;
            // L6: OpenAL Soft informa la latencia real del dispositivo; con ella se sincroniza la boca
            // con lo que efectivamente SUENA en los parlantes y no con la posición interna del mezclador.
            if (alIsExtensionPresent("AL_SOFT_source_latency")) {
                al_get_sourcedv_soft_ = reinterpret_cast<void*>(alGetProcAddress("alGetSourcedvSOFT"));
            }
        } else {
            alcCloseDevice(dev);
        }
    }
    return espeak_ready_;
}

void TTSAndVisemeEngine::shutdown() {
    cancelPlayback();
    reapRetiredTtsFutures(true);
    if (async_tts_future_.valid()) {
        async_tts_future_.wait();
        (void)async_tts_future_.get();
    }
    async_tts_busy_.store(false, std::memory_order_release);

    if (audio_hw_ready_) {
        if (al_source_) { alDeleteSources(1, &al_source_); al_source_ = 0; }
        if (al_buffer_) { alDeleteBuffers(1, &al_buffer_); al_buffer_ = 0; }
        alcMakeContextCurrent(nullptr);
        if (al_context_) { alcDestroyContext(static_cast<ALCcontext*>(al_context_)); al_context_ = nullptr; }
        if (al_device_)  { alcCloseDevice(static_cast<ALCdevice*>(al_device_)); al_device_ = nullptr; }
        audio_hw_ready_ = false;
    }
    if (espeak_ready_) {
        // libespeak-ng mantiene tablas fonéticas globales por proceso; no invocar espeak_Terminate() en caliente
        espeak_ready_ = false;
    }
}

bool TTSAndVisemeEngine::trySynthesizeElevenLabsWithTimestamps(const std::string& text,
                                                               int avatarIndex,
                                                               const EngineEnvConfig& cfgSnap,
                                                               PreparedSpeechData& outData) {
#ifdef UNT_HAS_LIBCURL
    if (!cfgSnap.canUseRemoteTTS() || text.empty()) return false;
    auto now = std::chrono::steady_clock::now();
    if (now < remote_circuit_open_until_) {
        return false; // Failover instantáneo (< 1 ms) mientras la red sigue caída
    }

    const int slot = std::clamp(avatarIndex, 0, 4);
    const std::string voiceId = cfgSnap.elevenlabs_voice_ids[slot];
    if (voiceId.empty()) return false;

    std::string baseEp = cfgSnap.elevenlabs_endpoint.empty()
                         ? "https://api.elevenlabs.io/v1/text-to-speech"
                         : cfgSnap.elevenlabs_endpoint;
    while (!baseEp.empty() && baseEp.back() == '/') baseEp.pop_back();
    const std::string url = baseEp + "/" + voiceId + "/with-timestamps?output_format=pcm_22050";
    if (!ConfigLoader::isSecureHttpsUrl(url)) return false;

    CURL* curl = curl_easy_init();
    if (!curl) return false;

    const std::string modelId = cfgSnap.elevenlabs_model.empty() ? "eleven_flash_v2_5" : cfgSnap.elevenlabs_model;
    // L1: números escritos en palabras para que la alineación por carácter tenga visemas reales
    const std::string spokenText = spellOutNumbersEs(text);
    nlohmann::json reqBody = {
        {"text", spokenText},
        {"model_id", modelId},
        {"voice_settings", {
            {"stability", 0.48},
            {"similarity_boost", 0.80},
            {"style", 0.18}
        }}
    };
    if (modelId.find("flash") != std::string::npos || modelId.find("turbo") != std::string::npos) {
        reqBody["language_code"] = "es";
    }

    std::string payload = reqBody.dump();
    std::string respStr;
    struct curl_slist* headers = nullptr;
    headers = curl_slist_append(headers, "Content-Type: application/json");
    std::string xiHdr = "xi-api-key: " + cfgSnap.elevenlabs_api_key;
    headers = curl_slist_append(headers, xiHdr.c_str());

    curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
    curl_easy_setopt(curl, CURLOPT_HTTPHEADER, headers);
    curl_easy_setopt(curl, CURLOPT_POSTFIELDS, payload.c_str());
    curl_easy_setopt(curl, CURLOPT_PROTOCOLS_STR, "https");
    curl_easy_setopt(curl, CURLOPT_REDIR_PROTOCOLS_STR, "https");
    curl_easy_setopt(curl, CURLOPT_SSL_VERIFYPEER, 1L);
    curl_easy_setopt(curl, CURLOPT_SSL_VERIFYHOST, 2L);
#ifdef CURLSSLOPT_NATIVE_CA
    curl_easy_setopt(curl, CURLOPT_SSL_OPTIONS, static_cast<long>(CURLSSLOPT_NATIVE_CA));
#endif
    std::string caBundle = ConfigLoader::resolveCaBundlePath(cfgSnap.engine_root);
    if (!caBundle.empty()) {
        curl_easy_setopt(curl, CURLOPT_CAINFO, caBundle.c_str());
    }
    // 850 ms no alcanzaba para DNS + TCP + TLS hacia api.elevenlabs.io desde Perú y caía siempre a espeak
    const long connTimeoutMs = static_cast<long>(std::min(2500, cfgSnap.elevenlabs_timeout_ms));
    curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT_MS, connTimeoutMs);
    curl_easy_setopt(curl, CURLOPT_TIMEOUT_MS, static_cast<long>(cfgSnap.elevenlabs_timeout_ms));
    curl_easy_setopt(curl, CURLOPT_NOSIGNAL, 1L);
    curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, curlWriteTtsStr);
    curl_easy_setopt(curl, CURLOPT_WRITEDATA, &respStr);

    CURLcode res = curl_easy_perform(curl);
    long httpCode = 0;
    curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &httpCode);
    curl_slist_free_all(headers);
    curl_easy_cleanup(curl);

    if (res != CURLE_OK || httpCode == 401 || httpCode == 402 || httpCode == 429 || httpCode >= 500) {
        // Si falló DNS / conexión / timeout (corte de Wi-Fi) o cuota/servidor, abrir circuito breve para caer a local en < 1 ms
        remote_circuit_open_until_ = std::chrono::steady_clock::now() + std::chrono::seconds(8);
        return false;
    }
    if (httpCode < 200 || httpCode >= 300 || respStr.empty()) {
        return false;
    }

    try {
        auto j = nlohmann::json::parse(respStr);
        if (!j.contains("audio_base64") || !j["audio_base64"].is_string()) return false;
        std::vector<uint8_t> pcmBytes = decodeBase64(j["audio_base64"].get<std::string>());
        if (pcmBytes.size() < 4) return false;

        const size_t numSamples = pcmBytes.size() / sizeof(int16_t);
        outData.pcm_samples.resize(numSamples);
        std::memcpy(outData.pcm_samples.data(), pcmBytes.data(), numSamples * sizeof(int16_t));
        outData.sample_rate_hz = 22050;

        const float totalDur = static_cast<float>(numSamples) / 22050.0f;
        outData.timeline.clear();

        const nlohmann::json* alignObj = nullptr;
        // L1: preferir la alineación normalizada (lo que realmente se pronuncia)
        if (j.contains("normalized_alignment") && j["normalized_alignment"].is_object()) alignObj = &j["normalized_alignment"];
        else if (j.contains("alignment") && j["alignment"].is_object()) alignObj = &j["alignment"];

        if (alignObj && alignObj->contains("characters") &&
            alignObj->contains("character_start_times_seconds") &&
            alignObj->contains("character_end_times_seconds")) {
            const auto& chars = (*alignObj)["characters"];
            const auto& t0s   = (*alignObj)["character_start_times_seconds"];
            const auto& t1s   = (*alignObj)["character_end_times_seconds"];
            const size_t n = std::min({chars.size(), t0s.size(), t1s.size()});

            for (size_t i = 0; i < n; ++i) {
                std::string ch = chars[i].is_string() ? chars[i].get<std::string>() : "";
                float s0 = t0s[i].get<float>();
                float s1 = std::max(s0 + 0.018f, t1s[i].get<float>());
                // L3: los espacios cortos entre palabras y la 'h' muda NO cierran la boca:
                // se sostiene el visema anterior (en el habla continua los labios no vuelven a reposo).
                const bool isSpace = (ch == " ");
                const bool isMuteH = (ch == "h" || ch == "H");
                if ((isMuteH || (isSpace && (s1 - s0) < 0.12f)) && !outData.timeline.empty()) {
                    continue;
                }
                // Dígrafos fonéticos españoles (qu/gu con u muda; ch y ll quedan como coronales)
                VisemeId vid = mapSpanishGraphemeToViseme(ch);
                const float art = graphemeArticulationScale(ch);
                if ((ch == "u" || ch == "U") && i > 0 && i + 1 < n) {
                    std::string prevC = chars[i - 1].is_string() ? chars[i - 1].get<std::string>() : "";
                    std::string nextC = chars[i + 1].is_string() ? chars[i + 1].get<std::string>() : "";
                    if ((prevC == "q" || prevC == "Q" || prevC == "g" || prevC == "G") &&
                        (nextC == "e" || nextC == "i" || nextC == "é" || nextC == "í")) {
                        continue; // 'u' muda en que/qui/gue/gui
                    }
                }
                if (!outData.timeline.empty() && outData.timeline.back().viseme == vid &&
                    (s0 - outData.timeline.back().start_sec) < 0.045f) {
                    outData.timeline.back().end_sec = s1;
                    outData.timeline.back().weight  = std::max(outData.timeline.back().weight, art);
                    if (ch != " ") outData.timeline.back().phoneme_label += ch;
                } else {
                    outData.timeline.push_back({s0, s1, vid, art, ch == " " ? "_" : ch});
                }
            }
        }

        if (outData.timeline.empty()) {
            outData.timeline.push_back({0.0f, totalDur, VisemeId::AA, 0.7f, "voz"});
        }
        modulateTimelineWeightsByPcmRms(outData.timeline, outData.pcm_samples, outData.sample_rate_hz, totalDur);

        outData.ok              = true;
        outData.used_remote_api = true;
        outData.est_cost_usd    = static_cast<double>(text.size()) * 0.00010;
        outData.backend_label   = "ElevenLabs_" + modelId;
        outData.voice_used      = voiceId;
        return true;
    } catch (...) {
        return false;
    }
#else
    (void)text; (void)avatarIndex; (void)cfgSnap; (void)outData;
    return false;
#endif
}

bool TTSAndVisemeEngine::synthesizeLocalEspeakFallback(const std::string& text,
                                                       int avatarIndex,
                                                       PreparedSpeechData& outData) {
    if (text.empty() || !espeak_ready_) return false;
    const int pitches[5] = { 48, 42, 54, 45, 58 };
    const int rates[5]   = { base_rate_wpm_, base_rate_wpm_ - 8, base_rate_wpm_ + 6, base_rate_wpm_ - 4, base_rate_wpm_ + 10 };
    const int slot       = std::max(0, avatarIndex) % 5;

    SynthCaptureContext cap;
    cap.sample_rate = sample_rate_hz_;
    {
        std::lock_guard<std::mutex> lk(globalSynthMutex());
        espeak_SetVoiceByName(voice_name_.c_str());
        espeak_SetParameter(espeakPITCH, pitches[slot], 0);
        espeak_SetParameter(espeakRATE,  rates[slot], 0);
        espeak_SetSynthCallback(&espeakSynthCallback);
        espeak_Synth(text.c_str(), text.size() + 1, 0, POS_CHARACTER, 0, espeakCHARS_UTF8, nullptr, &cap);
        espeak_Synchronize();
    }
    if (cap.pcm.empty()) return false;

    outData.sample_rate_hz  = cap.sample_rate;
    outData.pcm_samples     = std::move(cap.pcm);
    const float totalDur    = static_cast<float>(outData.pcm_samples.size()) / static_cast<float>(outData.sample_rate_hz);
    outData.timeline        = std::move(cap.raw_events);
    modulateTimelineWeightsByPcmRms(outData.timeline, outData.pcm_samples, outData.sample_rate_hz, totalDur);

    outData.ok              = true;
    outData.used_remote_api = false;
    outData.est_cost_usd    = 0.0;
    outData.backend_label   = "espeak-ng_Local";
    outData.voice_used      = voice_name_ + "_perfil" + std::to_string(slot + 1);
    return true;
}

PreparedSpeechData TTSAndVisemeEngine::synthesizeSpeechPayload(const std::string& text,
                                                               int avatarIndex,
                                                               const glm::vec3& headPos,
                                                               const EngineEnvConfig& cfgSnap) {
    PreparedSpeechData data;
    data.avatar_idx     = std::max(0, avatarIndex);
    data.spoken_text    = text;
    data.head_world_pos = headPos;

    // Solo en modo grabación de video: reutilizar frases ElevenLabs ya sintetizadas (mismo texto, voz y modelo)
    fs::path cacheBase;
    if (offline_render_ && !render_cache_dir_.empty() && cfgSnap.canUseRemoteTTS()) {
        const int slot = std::clamp(data.avatar_idx, 0, 4);
        const std::string key = cfgSnap.elevenlabs_voice_ids[slot] + "|" + cfgSnap.elevenlabs_model + "|" + text;
        std::ostringstream nm;
        nm << std::hex << std::hash<std::string>{}(key);
        cacheBase = fs::u8path(render_cache_dir_) / nm.str();
        if (loadCachedSpeech(cacheBase, data)) return data;
    }

    if (trySynthesizeElevenLabsWithTimestamps(text, data.avatar_idx, cfgSnap, data)) {
        if (!cacheBase.empty()) saveCachedSpeech(cacheBase, data);
        return data;
    }
    synthesizeLocalEspeakFallback(text, data.avatar_idx, data);
    return data;
}

void TTSAndVisemeEngine::commitPreparedSpeechToOpenAL(PreparedSpeechData&& data, EngineEnvConfig* optLiveCfg) {
    if (!data.ok || data.pcm_samples.empty()) return;

    if (audio_hw_ready_ && al_source_) {
        alSourceStop(al_source_);
        alSourcei(al_source_, AL_BUFFER, 0);
    }

    last_text_           = std::move(data.spoken_text);
    last_avatar_idx_     = data.avatar_idx;
    speaking_avatar_idx_ = data.avatar_idx;
    sample_rate_hz_      = data.sample_rate_hz;
    last_backend_used_   = data.backend_label;
    last_voice_used_     = data.voice_used;
    last_pcm_samples_    = std::move(data.pcm_samples);
    timeline_            = std::move(data.timeline);
    total_duration_sec_  = static_cast<float>(last_pcm_samples_.size()) / static_cast<float>(sample_rate_hz_);

    if (data.used_remote_api) {
        cached_cfg_.tts_requests_used++;
        cached_cfg_.tts_estimated_cost_usd += data.est_cost_usd;
        if (optLiveCfg) {
            optLiveCfg->tts_requests_used++;
            optLiveCfg->tts_estimated_cost_usd += data.est_cost_usd;
        }
    }

    playback_cursor_sec_ = 0.0f;
    software_cursor_sec_ = 0.0f;
    prev_al_cursor_sec_  = 0.0f;
    last_update_tp_      = std::chrono::steady_clock::now();
    ever_saw_al_playing_ = false;
    // L6: el desfase se MIDE durante la frase (correlación cruzada); hasta tener datos se conserva el último medido
    lag_rec_t_.clear();
    lag_rec_w_.clear();
    lag_frames_since_eval_ = 0;
    if (!lipsync_enabled_) measured_desfase_ms_ = -999.0f;
    else if (measured_desfase_ms_ < -900.0f) measured_desfase_ms_ = 0.0f;
    is_speaking_         = true;
    ++speech_commit_serial_;

    normalizeSpeechLoudness(last_pcm_samples_, sample_rate_hz_);

    if (audio_hw_ready_ && !offline_render_) {
        alBufferData(al_buffer_,
                     AL_FORMAT_MONO16,
                     last_pcm_samples_.data(),
                     static_cast<ALsizei>(last_pcm_samples_.size() * sizeof(int16_t)),
                     sample_rate_hz_);
        alSourcei(al_source_, AL_BUFFER, static_cast<ALint>(al_buffer_));
        alSource3f(al_source_, AL_POSITION, data.head_world_pos.x, data.head_world_pos.y, data.head_world_pos.z);
        alSourcePlay(al_source_);
    }

    // Exportar automáticamente logs/alineacion_visemas_ultimo_turno.csv (Sección 9.3)
    const std::string engRoot = (optLiveCfg && !optLiveCfg->engine_root.empty()) ? optLiveCfg->engine_root : cached_cfg_.engine_root;
    if (!engRoot.empty()) {
        fs::path csvP = fs::u8path(engRoot) / "logs" / "alineacion_visemas_ultimo_turno.csv";
        exportLastVisemeAlignmentCSV(ConfigLoader::pathToUtf8(csvP.generic_string()));
    }
}

bool TTSAndVisemeEngine::speakSpanish(const std::string& text,
                                      int avatarIndex,
                                      const glm::vec3& avatarHeadWorldPos,
                                      EngineEnvConfig* optLiveCfg) {
    if (text.empty() || !espeak_ready_) return false;
    cancelPlayback();
    const EngineEnvConfig& cfgRef = optLiveCfg ? *optLiveCfg : cached_cfg_;
    PreparedSpeechData data = synthesizeSpeechPayload(text, avatarIndex, avatarHeadWorldPos, cfgRef);
    if (!data.ok) return false;
    commitPreparedSpeechToOpenAL(std::move(data), optLiveCfg);
    return true;
}

bool TTSAndVisemeEngine::speakSpanishAsync(const std::string& text,
                                           int avatarIndex,
                                           const glm::vec3& avatarHeadWorldPos,
                                           EngineEnvConfig* optLiveCfg) {
    if (text.empty() || !espeak_ready_) return false;
    cancelPlayback();
    reapRetiredTtsFutures(false);

    const EngineEnvConfig cfgSnap = optLiveCfg ? *optLiveCfg : cached_cfg_;
    // Si está en Modo Offline puro, libespeak-ng en memoria tarda ~4 ms: sintetizar al instante sin latencia extra
    if (!cfgSnap.canUseRemoteTTS()) {
        PreparedSpeechData localData = synthesizeSpeechPayload(text, avatarIndex, avatarHeadWorldPos, cfgSnap);
        if (!localData.ok) return false;
        commitPreparedSpeechToOpenAL(std::move(localData), optLiveCfg);
        return true;
    }

    if (async_tts_future_.valid()) {
        if (async_tts_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
            (void)async_tts_future_.get();
        } else {
            retired_tts_futures_.push_back(std::move(async_tts_future_));
        }
    }

    async_tts_cancelled_.store(false, std::memory_order_release);
    async_tts_busy_.store(true, std::memory_order_release);
    async_tts_future_ = std::async(
        std::launch::async,
        [this, txt = text, av = avatarIndex, hp = avatarHeadWorldPos, cfgSnap]() -> PreparedSpeechData {
            return this->synthesizeSpeechPayload(txt, av, hp, cfgSnap);
        });
    return true;
}

bool TTSAndVisemeEngine::repeatLastResponse(const glm::vec3& avatarHeadWorldPos, EngineEnvConfig* optLiveCfg) {
    if (last_text_.empty()) return false;
    return speakSpanishAsync(last_text_, last_avatar_idx_, avatarHeadWorldPos, optLiveCfg);
}

void TTSAndVisemeEngine::cancelPlayback() {
    async_tts_cancelled_.store(true, std::memory_order_release);
    async_tts_busy_.store(false, std::memory_order_release);
    reapRetiredTtsFutures(false);

    if (audio_hw_ready_ && al_source_) {
        alSourceStop(al_source_);
        alSourcei(al_source_, AL_BUFFER, 0);
    }
    if (is_speaking_ && lipsync_enabled_) evaluateMeasuredLag();  // L6: medir con lo que alcanzó a sonar
    lag_rec_t_.clear();
    lag_rec_w_.clear();
    lag_frames_since_eval_ = 0;
    is_speaking_         = false;
    ever_saw_al_playing_ = false;
    playback_cursor_sec_ = 0.0f;
    software_cursor_sec_ = 0.0f;
    current_viseme_      = VisemeId::Sil;
}

void TTSAndVisemeEngine::clearSensitiveSpeechBuffers() {
    cancelPlayback();
    last_text_.clear();
    std::fill(last_pcm_samples_.begin(), last_pcm_samples_.end(), int16_t(0));
    last_pcm_samples_.clear();
    last_pcm_samples_.shrink_to_fit();
    timeline_.clear();
}

bool TTSAndVisemeEngine::exportLastVisemeAlignmentCSV(const std::string& csvPath) const {
    ConfigLoader::ensureUtf8Locale();
    std::error_code ec;
    fs::path p = fs::u8path(csvPath);
    if (p.has_parent_path()) fs::create_directories(p.parent_path(), ec);
    std::ofstream out(p);
    if (!out.is_open()) return false;

    out << "index,inicio_ms,fin_ms,duracion_ms,fonema_o_grafema,visema_id,visema_nombre,peso_rms,tts_backend,avatar_idx\n";
    out << std::fixed << std::setprecision(2);
    for (size_t i = 0; i < timeline_.size(); ++i) {
        const auto& kf = timeline_[i];
        float s0Ms = kf.start_sec * 1000.0f;
        float s1Ms = kf.end_sec * 1000.0f;
        std::string safePh = kf.phoneme_label;
        for (char& c : safePh) {
            if (c == '"' || c == ',' || c == '\r' || c == '\n') c = '_';
        }
        out << i << ","
            << s0Ms << ","
            << s1Ms << ","
            << std::max(0.0f, s1Ms - s0Ms) << ","
            << "\"" << safePh << "\","
            << static_cast<int>(kf.viseme) << ","
            << "\"" << visemeToString(kf.viseme) << "\","
            << kf.weight << ","
            << "\"" << last_backend_used_ << "\","
            << last_avatar_idx_ << "\n";
    }
    return true;
}

void TTSAndVisemeEngine::updateListener(const glm::vec3& listenerPos, const glm::vec3& listenerForward, const glm::vec3& listenerUp) {
    if (!audio_hw_ready_) return;
    alListenerf(AL_GAIN, std::clamp(voice_gain_, 0.0f, 3.0f)); // control "Volumen de Voz" de la UI
    alListener3f(AL_POSITION, listenerPos.x, listenerPos.y, listenerPos.z);
    glm::vec3 fwd = (glm::length(listenerForward) > 1e-5f) ? glm::normalize(listenerForward) : glm::vec3(0.0f, 0.0f, -1.0f);
    glm::vec3 up  = (glm::length(listenerUp) > 1e-5f) ? glm::normalize(listenerUp) : glm::vec3(0.0f, 1.0f, 0.0f);
    const float ori[6] = { fwd.x, fwd.y, fwd.z, up.x, up.y, up.z };
    alListenerfv(AL_ORIENTATION, ori);
}

void TTSAndVisemeEngine::update(float dt, std::vector<AgentRuntime>& agents, EngineEnvConfig* optLiveCfg) {
    blink_timer_sec_ += dt;
    reapRetiredTtsFutures(false);

    // 0. Si terminó una síntesis asíncrona ElevenLabs en segundo plano, subir PCM a OpenAL en el hilo principal (< 0.1 ms)
    if (async_tts_future_.valid() &&
        async_tts_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        PreparedSpeechData readyData = async_tts_future_.get();
        async_tts_busy_.store(false, std::memory_order_release);
        if (!async_tts_cancelled_.exchange(false, std::memory_order_acq_rel) && readyData.ok) {
            if (readyData.avatar_idx >= 0 && readyData.avatar_idx < static_cast<int>(agents.size())) {
                readyData.head_world_pos = agents[readyData.avatar_idx].position + glm::vec3(0.0f, 1.58f, 0.0f);
            }
            commitPreparedSpeechToOpenAL(std::move(readyData), optLiveCfg);
        }
    }

    last_update_tp_ = std::chrono::steady_clock::now();
    const bool wasSpeaking = is_speaking_;
    // L6: los pesos calculados ahora se ven en pantalla en el próximo cuadro -> se adelanta un cuadro
    const float displayLeadSec = std::clamp(dt, 0.0f, 0.05f);

    // 1. Avanzar reloj software + sincronizar con reloj exacto de hardware OpenAL (sin cortar prematuramente en PCs sin parlantes)
    if (is_speaking_) {
        software_cursor_sec_ += dt;
        float hwCursorSec = software_cursor_sec_;
        if (audio_hw_ready_ && al_source_ && !offline_render_) {
            ALint state = AL_STOPPED;
            alGetSourcei(al_source_, AL_SOURCE_STATE, &state);
            if (state == AL_PLAYING) {
                ever_saw_al_playing_ = true;
                float alSec = 0.0f;
                alGetSourcef(al_source_, AL_SEC_OFFSET, &alSec);
                prev_al_cursor_sec_ = alSec;
                // L6: posición AUDIBLE = posición del mezclador − latencia del dispositivo (AL_SOFT_source_latency)
                float heardSec = alSec;
                if (al_get_sourcedv_soft_) {
                    ALdouble offLat[2] = {0.0, 0.0};
                    reinterpret_cast<LPALGETSOURCEDVSOFT>(al_get_sourcedv_soft_)(al_source_, AL_SEC_OFFSET_LATENCY_SOFT, offLat);
                    device_latency_ms_ = static_cast<float>(offLat[1] * 1000.0);
                    heardSec = std::max(0.0f, static_cast<float>(offLat[0] - offLat[1]));
                }
                hwCursorSec = (alSec <= 0.001f && software_cursor_sec_ > 0.08f) ? software_cursor_sec_ : heardSec;
                if (speaking_avatar_idx_ >= 0 && speaking_avatar_idx_ < static_cast<int>(agents.size())) {
                    glm::vec3 hp = agents[speaking_avatar_idx_].position + glm::vec3(0.0f, 1.58f, 0.0f);
                    alSource3f(al_source_, AL_POSITION, hp.x, hp.y, hp.z);
                }
            } else if (ever_saw_al_playing_ && software_cursor_sec_ >= total_duration_sec_ * 0.90f) {
                is_speaking_ = false;
            }
        }
        if (software_cursor_sec_ >= total_duration_sec_) {
            is_speaking_ = false;
        }
        playback_cursor_sec_ = std::min(total_duration_sec_, hwCursorSec);
    }

    // 2. Evaluar pesos objetivo de visemas + parpadeo natural para cada avatar
    float alpha = std::clamp(dt * 22.0f, 0.02f, 1.0f);
    for (size_t i = 0; i < agents.size(); ++i) {
        std::array<float, kNumMorphTargets> targetW = {0.0f};

        // Parpadeo fisiológico desfasado por integrante cada ~3.7 s
        float blinkPhase = std::fmod(blink_timer_sec_ + static_cast<float>(i) * 0.83f, 3.7f);
        if (blinkPhase < 0.14f) {
            float x = blinkPhase / 0.14f;
            targetW[static_cast<int>(VisemeId::EyeBlink)] = std::sin(x * 3.14159265f);
        }

        if (is_speaking_ && static_cast<int>(i) == speaking_avatar_idx_ && !timeline_.empty()) {
            if (lipsync_enabled_) {
                float visemeClockSec = playback_cursor_sec_ + displayLeadSec + manual_offset_ms_ * 0.001f;

                // Buscar keyframe activo y coarticular suavemente con el siguiente visema
                size_t activeIdx = 0;
                for (size_t k = 0; k < timeline_.size(); ++k) {
                    if (visemeClockSec >= timeline_[k].start_sec && visemeClockSec <= timeline_[k].end_sec) {
                        activeIdx = k;
                        break;
                    }
                    if (visemeClockSec > timeline_[k].end_sec) activeIdx = k;
                }

                const VisemeKeyframe& curKF = timeline_[activeIdx];
                current_viseme_ = curKF.viseme;
                float dur = std::max(0.015f, curKF.end_sec - curKF.start_sec);
                float u   = std::clamp((visemeClockSec - curKF.start_sec) / dur, 0.0f, 1.0f);

                if (activeIdx + 1 < timeline_.size() && u > 0.65f) {
                    float blendNext = (u - 0.65f) / 0.35f;
                    blendNext = blendNext * blendNext * (3.0f - 2.0f * blendNext);
                    targetW[static_cast<int>(curKF.viseme)]                    += curKF.weight * (1.0f - blendNext);
                    targetW[static_cast<int>(timeline_[activeIdx + 1].viseme)] += timeline_[activeIdx + 1].weight * blendNext;
                } else {
                    targetW[static_cast<int>(curKF.viseme)] = curKF.weight;
                }
            } else {
                current_viseme_      = VisemeId::Sil;
                measured_desfase_ms_ = -999.0f; // Indica Lip-Sync desactivado para comparación experimental
            }
        } else if (static_cast<int>(i) == speaking_avatar_idx_ && !is_speaking_) {
            current_viseme_ = VisemeId::Sil;
        }

        // Filtro exponencial crítico (~22 Hz) para movimientos labiales orgánicos libres de saltos
        for (int m = 0; m < kNumMorphTargets; ++m) {
            agents[i].morph_weights[m] = glm::mix(agents[i].morph_weights[m], targetW[m], alpha);
        }

        // L6: registrar los pesos REALMENTE aplicados a la malla junto con lo que se ESTARÁ OYENDO
        // cuando ese cuadro llegue a pantalla (cursor audible + 1 cuadro) -> el valor medido es el desfase en pantalla
        if (lipsync_enabled_ && is_speaking_ && static_cast<int>(i) == speaking_avatar_idx_ && !timeline_.empty()) {
            lag_rec_t_.push_back(playback_cursor_sec_ + displayLeadSec);
            for (int v = 0; v < 8; ++v) lag_rec_w_.push_back(agents[i].morph_weights[v]);
            if (++lag_frames_since_eval_ >= 30) {
                evaluateMeasuredLag();
                lag_frames_since_eval_ = 0;
            }
        }
    }
    if (wasSpeaking && !is_speaking_ && lipsync_enabled_) evaluateMeasuredLag();
}

// L6: desfase boca-audio MEDIDO por correlación cruzada de Pearson entre la secuencia de visemas
// alineada al audio (línea de tiempo de ElevenLabs/espeak) y los 8 pesos aplicados cuadro a cuadro.
// Positivo = la boca va detrás del audio; negativo = la boca se adelanta (lo natural en el habla).
void TTSAndVisemeEngine::evaluateMeasuredLag() {
    const size_t n = lag_rec_t_.size();
    if (n < 30 || timeline_.empty()) return;
    double bestC = -2.0;
    int bestLag = 0;
    for (int lagMs = -150; lagMs <= 150; lagMs += 2) {
        const float shift = static_cast<float>(lagMs) * 0.001f;
        double sa = 0.0, sr = 0.0, saa = 0.0, srr = 0.0, sar = 0.0;
        size_t k = 0;
        for (size_t f = 0; f < n; ++f) {
            const float t = lag_rec_t_[f] - shift;
            while (k + 1 < timeline_.size() && t >= timeline_[k].end_sec) ++k;
            const bool inside = (t >= timeline_[k].start_sec && t < timeline_[k].end_sec);
            const int vk = inside ? static_cast<int>(timeline_[k].viseme) : -1;
            for (int v = 0; v < 8; ++v) {
                const double a = lag_rec_w_[f * 8 + static_cast<size_t>(v)];
                const double r = (v == vk) ? static_cast<double>(timeline_[k].weight) : 0.0;
                sa += a; sr += r; saa += a * a; srr += r * r; sar += a * r;
            }
        }
        const double N   = static_cast<double>(n * 8);
        const double cov = sar - sa * sr / N;
        const double va  = saa - sa * sa / N;
        const double vr  = srr - sr * sr / N;
        const double c   = cov / std::sqrt(std::max(va * vr, 1e-12));
        if (c > bestC) { bestC = c; bestLag = lagMs; }
    }
    measured_desfase_ms_ = static_cast<float>(bestLag);
}

} // namespace unt
