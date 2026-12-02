// Modo --grabar-demo: recorrido guionado del gemelo digital renderizado cuadro a cuadro.
// - Video: cada cuadro se dibuja con el renderer + la UI real y se lee con glReadPixels -> ffmpeg (H.264, 30 FPS).
//   El tiempo del video avanza exactamente 1/30 s por cuadro aunque el PC renderice más lento.
// - Audio: el PCM de cada frase TTS (ElevenLabs o espeak-ng) se coloca en la pista en el mismo instante en que
//   el reloj de visemas arranca, así labios y voz quedan sincronizados en el archivo final.
// - Narración opcional (--narracion <carpeta> con 01.wav ... 32.wav): cada escena dura lo que dura su narración.
// - Solo se graba lo que dibuja OpenGL: no aparece el escritorio, el puntero ni otras ventanas.

#include "demo/demo_recorder.hpp"

#include <GL/glew.h>
#include <GLFW/glfw3.h>
#include "imgui.h"
#include "imgui_impl_opengl3.h"

#include <algorithm>
#include <cfloat>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace fs = std::filesystem;

namespace unt {
namespace {

constexpr int   kFps       = 30;
constexpr float kDt        = 1.0f / static_cast<float>(kFps);
constexpr int   kAudioRate = 44100;
constexpr float kPi        = 3.14159265f;
const glm::vec3 kCampusCenter(-18.0f, 4.2f, -2.0f);

using PerFrame = std::function<void(float t, float u)>;

std::string quoted(const std::string& s) { return "\"" + s + "\""; }

// cmd.exe quita la primera y la última comilla cuando la línea empieza con una: se envuelve el comando completo
std::string forShell(const std::string& cmd) {
#ifdef _WIN32
    return "\"" + cmd + "\"";
#else
    return cmd;
#endif
}

FILE* openWritePipe(const std::string& cmd) {
#ifdef _WIN32
    return _popen(forShell(cmd).c_str(), "wb");
#else
    return popen(cmd.c_str(), "w");
#endif
}

int closePipe(FILE* p) {
#ifdef _WIN32
    return _pclose(p);
#else
    return pclose(p);
#endif
}

std::string findFfmpeg(const EngineEnvConfig& cfg) {
    std::error_code ec;
    if (const char* env = std::getenv("FFMPEG_PATH")) {
        if (fs::exists(fs::u8path(env), ec)) return env;
    }
    const fs::path candidates[] = {
        fs::u8path(cfg.engine_root) / "build" / "ffmpeg.exe",
        fs::u8path(cfg.engine_root) / "ffmpeg.exe",
        fs::path("C:/msys64/ucrt64/bin/ffmpeg.exe"),
    };
    for (const auto& c : candidates) {
        if (fs::exists(c, ec)) return ConfigLoader::pathToUtf8(c.generic_string());
    }
    return "ffmpeg"; // en el PATH
}

float wrapAngle(float a) {
    while (a >  kPi) a -= 2.0f * kPi;
    while (a < -kPi) a += 2.0f * kPi;
    return a;
}
float lerpAngle(float a, float b, float t) { return a + wrapAngle(b - a) * t; }
float smooth01(float u) { u = std::clamp(u, 0.0f, 1.0f); return u * u * (3.0f - 2.0f * u); }

// Prefijo de k caracteres UTF-8 (para "escribir" comandos con tildes sin cortar bytes)
std::string utf8Prefix(const std::string& s, size_t chars) {
    size_t i = 0, n = 0;
    while (i < s.size() && n < chars) {
        const unsigned char c = static_cast<unsigned char>(s[i]);
        i += (c < 0x80) ? 1 : (c < 0xE0) ? 2 : (c < 0xF0) ? 3 : 4;
        ++n;
    }
    return s.substr(0, std::min(i, s.size()));
}
size_t utf8Length(const std::string& s) {
    size_t n = 0;
    for (unsigned char c : s) if ((c & 0xC0) != 0x80) ++n;
    return n;
}

bool writeWavMono16(const fs::path& path, const std::vector<float>& s, int rate) {
    std::ofstream f(path, std::ios::binary);
    if (!f) return false;
    const uint32_t dataBytes = static_cast<uint32_t>(s.size() * 2u);
    auto w32 = [&](uint32_t v) { f.write(reinterpret_cast<const char*>(&v), 4); };
    auto w16 = [&](uint16_t v) { f.write(reinterpret_cast<const char*>(&v), 2); };
    f.write("RIFF", 4); w32(36u + dataBytes); f.write("WAVE", 4);
    f.write("fmt ", 4); w32(16); w16(1); w16(1); w32(static_cast<uint32_t>(rate)); w32(static_cast<uint32_t>(rate) * 2u); w16(2); w16(16);
    f.write("data", 4); w32(dataBytes);
    for (float v : s) {
        const int16_t q = static_cast<int16_t>(std::lround(std::clamp(v, -1.0f, 1.0f) * 32767.0f));
        w16(static_cast<uint16_t>(q));
    }
    return static_cast<bool>(f);
}

// Lector WAV PCM 16-bit (mono o estéreo -> mono) para los clips de narración
bool readWavPcm16(const fs::path& path, std::vector<int16_t>& out, int& rate) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    char riff[12];
    if (!f.read(riff, 12) || std::memcmp(riff, "RIFF", 4) != 0 || std::memcmp(riff + 8, "WAVE", 4) != 0) return false;
    uint16_t channels = 1, bits = 16, fmtTag = 1;
    uint32_t sr = 44100;
    bool haveFmt = false;
    while (f) {
        char id[4];
        uint32_t size = 0;
        if (!f.read(id, 4) || !f.read(reinterpret_cast<char*>(&size), 4)) break;
        if (std::memcmp(id, "fmt ", 4) == 0) {
            std::vector<char> b(size);
            f.read(b.data(), size);
            std::memcpy(&fmtTag, b.data(), 2);
            std::memcpy(&channels, b.data() + 2, 2);
            std::memcpy(&sr, b.data() + 4, 4);
            std::memcpy(&bits, b.data() + 14, 2);
            haveFmt = true;
        } else if (std::memcmp(id, "data", 4) == 0) {
            if (!haveFmt || fmtTag != 1 || bits != 16 || channels == 0) return false;
            std::vector<int16_t> raw(size / 2);
            f.read(reinterpret_cast<char*>(raw.data()), static_cast<std::streamsize>(raw.size() * 2));
            out.resize(raw.size() / channels);
            for (size_t i = 0; i < out.size(); ++i) {
                int acc = 0;
                for (uint16_t ch = 0; ch < channels; ++ch) acc += raw[i * channels + ch];
                out[i] = static_cast<int16_t>(acc / static_cast<int>(channels));
            }
            rate = static_cast<int>(sr);
            return !out.empty();
        } else {
            f.seekg(size + (size & 1u), std::ios::cur);
        }
    }
    return false;
}

// Iguala la sonoridad de TODOS los clips de voz (narración, ElevenLabs, espeak-ng, grabación de Whisper):
// RMS de los tramos con voz -> mismo nivel objetivo (sube o baja), con limitador suave para los picos.
std::vector<int16_t> levelSpeech(const std::vector<int16_t>& in, int rate, double targetRms = 0.12) {
    if (in.empty() || rate <= 0) return in;
    const size_t win = std::max<size_t>(1, static_cast<size_t>(rate) / 50);
    double sq = 0.0;
    size_t n = 0;
    for (size_t s0 = 0; s0 < in.size(); s0 += win) {
        const size_t s1 = std::min(in.size(), s0 + win);
        double w = 0.0;
        for (size_t k = s0; k < s1; ++k) { const double v = in[k] / 32768.0; w += v * v; }
        if (std::sqrt(w / static_cast<double>(s1 - s0)) > 0.0056) { sq += w; n += s1 - s0; }
    }
    if (n == 0) return in;
    const double rms = std::sqrt(sq / static_cast<double>(n));
    const float gain = static_cast<float>(std::clamp(targetRms / rms, 0.2, 8.0));
    std::vector<int16_t> out(in.size());
    for (size_t k = 0; k < in.size(); ++k) {
        float y = (in[k] / 32768.0f) * gain;
        const float a = std::fabs(y);
        if (a > 0.7f) y = std::copysign(0.7f + 0.3f * std::tanh((a - 0.7f) / 0.3f), y);
        out[k] = static_cast<int16_t>(std::lround(std::clamp(y * 0.97f, -1.0f, 1.0f) * 32767.0f));
    }
    return out;
}

std::string fmt1(double v) {
    std::ostringstream o;
    o << std::fixed << std::setprecision(1) << v;
    return o.str();
}

} // namespace

class DemoRecorder {
public:
    explicit DemoRecorder(DemoRecorderContext& c) : c_(c) {}
    int run(const std::string& outPathArg, const std::string& narrationDir);

private:
    DemoRecorderContext& c_;
    FILE*    pipe_      = nullptr;
    int      fbw_ = 0, fbh_ = 0, W_ = 0, H_ = 0;
    int64_t  frame_     = 0;
    bool     aborted_   = false;
    std::vector<uint8_t> pixels_;

    // Pista de audio (44.1 kHz mono) construida en tiempo de video
    std::vector<float> audio_;
    uint64_t lastSerial_      = 0;
    bool     clipActive_      = false;
    size_t   clipEnd_         = 0;
    int      synthWaitFrames_ = 0;

    // Narración del equipo
    fs::path narrDir_;
    float    narrEnd_   = 0.0f;
    int      narrFound_ = 0;

    // Subtítulos, tarjetas y clic simulado
    std::string capTitle_, capSub_;
    float    capStart_   = 0.0f;
    bool     cardActive_ = false;
    std::vector<std::string> cardLines_;
    float    cardStart_  = 0.0f;
    float    clickX_ = -1.0f, clickY_ = -1.0f, clickT_ = -100.0f;
    int      curTab_     = 0;
    ImFont*  fontCard_   = nullptr;
    ImFont*  fontTitle_  = nullptr;
    ImFont*  fontBody_   = nullptr;

    float now() const { return static_cast<float>(frame_) * kDt; }
    size_t sampleAt(double t) const { return static_cast<size_t>(std::llround(std::max(0.0, t) * kAudioRate)); }

    // ---------------------------------------------------------------- infraestructura
    void loadOverlayFonts();
    void renderFrame();
    void drawOverlays();
    void advance(float simSpeed);
    void waitSynthesisIfNeeded();
    void captureSpeechAudio();
    size_t mixPcm(const std::vector<int16_t>& pcm, int rate, double startSec, float gain);
    void cutClipAt(double t);

    // ---------------------------------------------------------------- utilidades del guion
    void hold(float sec, const PerFrame& fn = nullptr, float simSpeed = 1.0f);
    void waitSpeech(const PerFrame& fn, float maxSec = 45.0f, float tailSec = 0.8f);
    float narrate(int id);                                         // inicia el clip NN; devuelve su duración
    float narrationLeft() const { return std::max(0.0f, narrEnd_ - now()); }
    void holdNarr(float minSec, const PerFrame& fn = nullptr, float simSpeed = 1.0f);
    void caption(const std::string& title, const std::string& sub = "") { capTitle_ = title; capSub_ = sub; capStart_ = now(); }
    void clearCaption() { capTitle_.clear(); capSub_.clear(); }
    void card(const std::vector<std::string>& lines) { cardLines_ = lines; cardActive_ = true; cardStart_ = now(); }
    void tab(int i) { curTab_ = i; c_.ui.requestSelectTab(i); }
    void typeCommand(const std::string& text, float sec, const PerFrame& camFn);
    MultimodalTurnRecord dispatch(const std::string& text, int av, const std::string& sttBackend = "Texto_Docente",
                                  float conf = 0.98f, double sttLatMs = 4.2);
    glm::vec3 headOf(int av) const { return c_.sim.agents()[static_cast<size_t>(av)].position + glm::vec3(0.0f, 1.56f, 0.0f); }
    void faceCam(int av, float dist, float yawOffset, float pitch, bool snap);
    void aerial(float yaw, float pitch = -0.46f, float radius = 54.0f, const glm::vec3& target = kCampusCenter);
    void simulatedClick(float sx, float sy);
    void resetWorld(ScenarioPreset sc);                    // con la iluminación recomendada por el escenario
    void resetWorld(ScenarioPreset sc, LightingPreset lp);
    void corridorCam(float yaw);                           // pasillo interior del piso 2 (luces de emergencia)
    void runScript();
};

// ============================================================================
// Infraestructura de captura
// ============================================================================
void DemoRecorder::loadOverlayFonts() {
    ImGuiIO& io = ImGui::GetIO();
    const char* winDirEnv = std::getenv("WINDIR");
    const fs::path fontsDir = fs::u8path(winDirEnv ? winDirEnv : "C:/Windows") / "Fonts";
    auto tryFont = [&](const char* file, float px) -> ImFont* {
        std::error_code ec;
        const fs::path p = fontsDir / file;
        if (!fs::exists(p, ec)) return nullptr;
        return io.Fonts->AddFontFromFileTTF(p.string().c_str(), px, nullptr, io.Fonts->GetGlyphRangesDefault());
    };
    fontCard_  = tryFont("segoeuib.ttf", 52.0f);
    fontTitle_ = tryFont("segoeuib.ttf", 30.0f);
    fontBody_  = tryFont("segoeui.ttf", 22.0f);
    if (fontCard_ || fontTitle_ || fontBody_) {
        io.Fonts->Build();
        ImGui_ImplOpenGL3_DestroyFontsTexture();
        ImGui_ImplOpenGL3_CreateFontsTexture();
    }
}

void DemoRecorder::renderFrame() {
    glfwPollEvents();
    if (glfwWindowShouldClose(c_.window)) { aborted_ = true; return; }

    const glm::ivec4 vp(0, 0, fbw_, fbh_);
    c_.renderer.renderFrame(vp, c_.camera, c_.assets, c_.campusBvh, c_.sim.navGraph(),
                            c_.sim.agents(), c_.sim.animators(), c_.sim.obstacles(),
                            c_.debugFlags, c_.lastPick, c_.selectedObstacleIdx, c_.gizmoMode, now());
    c_.ui.beginFrame();
    c_.ui.renderDashboard(c_.envCfg, c_.assets, c_.camera, c_.renderer, c_.sim, c_.stt, c_.ai, c_.tts, c_.logger,
                          c_.debugFlags, c_.vertexReport, c_.lastPick, c_.selectedObstacleIdx, c_.gizmoMode, 60.0f);
    drawOverlays();
    c_.ui.endFrame();

    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadBuffer(GL_BACK);
    glReadPixels(0, 0, W_, H_, GL_RGBA, GL_UNSIGNED_BYTE, pixels_.data());
    if (std::fwrite(pixels_.data(), 1, pixels_.size(), pipe_) != pixels_.size()) {
        std::cerr << "[DEMO ERROR] ffmpeg dejó de aceptar cuadros (¿se cerró?).\n";
        aborted_ = true;
    }
    glfwSwapBuffers(c_.window);
    ++frame_;
    if (frame_ % 150 == 0) {
        std::cout << "[DEMO] " << fmt1(now()) << " s grabados | " << capTitle_ << "\n";
    }
}

void DemoRecorder::drawOverlays() {
    ImDrawList* dl = ImGui::GetForegroundDrawList();
    const ImVec2 ds = ImGui::GetIO().DisplaySize;
    const float t = now();
    ImFont* fallback = ImGui::GetFont();
    ImFont* fCard  = fontCard_  ? fontCard_  : fallback;
    ImFont* fTitle = fontTitle_ ? fontTitle_ : fallback;
    ImFont* fBody  = fontBody_  ? fontBody_  : fallback;

    // Clic simulado: onda en el punto donde se lanza el rayo de selección
    if (clickX_ >= 0.0f && t - clickT_ < 1.2f) {
        const float k = (t - clickT_) / 1.2f;
        const int a = static_cast<int>(255.0f * (1.0f - k));
        dl->AddCircle(ImVec2(clickX_, clickY_), 8.0f + 34.0f * k, IM_COL32(255, 214, 70, a), 40, 3.0f);
        dl->AddCircleFilled(ImVec2(clickX_, clickY_), 6.0f, IM_COL32(255, 214, 70, a));
    }

    // Tarjeta de portada / cierre a pantalla completa
    if (cardActive_) {
        const float a = std::clamp((t - cardStart_) / 0.6f, 0.0f, 1.0f);
        dl->AddRectFilled(ImVec2(0, 0), ds, IM_COL32(7, 13, 26, static_cast<int>(238.0f * a)));
        float y = ds.y * 0.28f;
        for (size_t i = 0; i < cardLines_.size(); ++i) {
            const std::string& line = cardLines_[i];
            ImFont* f  = (i == 0) ? fCard : (i == 1 ? fTitle : fBody);
            const float px = (i == 0) ? 52.0f : (i == 1 ? 30.0f : 22.0f);
            const ImVec2 sz = f->CalcTextSizeA(px, FLT_MAX, 0.0f, line.c_str());
            const ImU32 col = (i == 0) ? IM_COL32(255, 255, 255, static_cast<int>(255 * a))
                            : (i == 1) ? IM_COL32(245, 190, 60, static_cast<int>(255 * a))
                                       : IM_COL32(205, 218, 236, static_cast<int>(255 * a));
            dl->AddText(f, px, ImVec2((ds.x - sz.x) * 0.5f, y), col, line.c_str());
            y += sz.y + ((i == 0) ? 22.0f : (i == 1) ? 34.0f : 10.0f);
            if (i == 1) {
                dl->AddRectFilled(ImVec2(ds.x * 0.5f - 90.0f, y - 22.0f), ImVec2(ds.x * 0.5f + 90.0f, y - 18.0f),
                                  IM_COL32(245, 190, 60, static_cast<int>(255 * a)));
            }
        }
        return;
    }

    // Subtítulo de la escena (abajo, a la derecha del panel lateral)
    if (capTitle_.empty()) return;
    const float a = std::clamp((t - capStart_) / 0.35f, 0.0f, 1.0f);
    const float drawerW = (curTab_ == 5) ? std::min(560.0f, ds.x * 0.42f) : std::min(465.0f, ds.x * 0.34f);
    const float left = c_.ui.isDrawerOpen() ? 12.0f + drawerW + 24.0f : 32.0f;
    const float maxTextW = std::max(320.0f, std::min(ds.x - left - 40.0f, 1040.0f) - 48.0f);
    const ImVec2 tsz = fTitle->CalcTextSizeA(30.0f, FLT_MAX, maxTextW, capTitle_.c_str());
    const ImVec2 bsz = capSub_.empty() ? ImVec2(0, 0) : fBody->CalcTextSizeA(22.0f, FLT_MAX, maxTextW, capSub_.c_str());
    const float boxW = std::max(tsz.x, bsz.x) + 48.0f;
    const float boxH = tsz.y + (capSub_.empty() ? 0.0f : bsz.y + 8.0f) + 30.0f;
    const float x0 = left, y0 = ds.y - 92.0f - boxH;
    dl->AddRectFilled(ImVec2(x0, y0), ImVec2(x0 + boxW, y0 + boxH), IM_COL32(8, 14, 28, static_cast<int>(210 * a)), 10.0f);
    dl->AddRectFilled(ImVec2(x0, y0), ImVec2(x0 + 7.0f, y0 + boxH), IM_COL32(245, 190, 60, static_cast<int>(255 * a)),
                      10.0f, ImDrawFlags_RoundCornersLeft);
    dl->AddText(fTitle, 30.0f, ImVec2(x0 + 26.0f, y0 + 14.0f), IM_COL32(255, 255, 255, static_cast<int>(255 * a)),
                capTitle_.c_str(), nullptr, maxTextW);
    if (!capSub_.empty()) {
        dl->AddText(fBody, 22.0f, ImVec2(x0 + 26.0f, y0 + 14.0f + tsz.y + 8.0f),
                    IM_COL32(200, 214, 234, static_cast<int>(255 * a)), capSub_.c_str(), nullptr, maxTextW);
    }
}

void DemoRecorder::advance(float simSpeed) {
    if (aborted_) return;
    c_.sim.updateRealTime(kDt * simSpeed, glm::vec2(0.0f), false, &c_.renderer);
    if (c_.camera.mode() == CameraMode::FollowAvatar) {
        const int ci = c_.sim.controlledAvatarIndex();
        if (ci >= 0 && ci < static_cast<int>(c_.sim.agents().size())) {
            // con la simulación acelerada la cámara también debe seguir más rápido
            c_.camera.updateFollowAvatar(c_.sim.agents()[static_cast<size_t>(ci)], kDt * std::max(1.0f, simSpeed));
        }
    }
    c_.tts.updateListener(c_.camera.position(), c_.camera.forwardVector());
    c_.tts.update(kDt, c_.sim.agents(), &c_.envCfg);
    waitSynthesisIfNeeded();
    captureSpeechAudio();
    renderFrame();
}

// La síntesis de ElevenLabs tarda 1-3 s reales: se muestran ~0.3 s de "Sintetizando..." y luego el tiempo
// del video se congela hasta que llega el audio (así el video no queda con silencios largos).
void DemoRecorder::waitSynthesisIfNeeded() {
    if (!c_.tts.isSynthesizingAsync()) { synthWaitFrames_ = 0; return; }
    if (++synthWaitFrames_ <= 9) return;
    const auto t0 = std::chrono::steady_clock::now();
    while (c_.tts.isSynthesizingAsync() &&
           std::chrono::steady_clock::now() - t0 < std::chrono::seconds(25)) {
        glfwPollEvents();
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
        c_.tts.update(0.0f, c_.sim.agents(), &c_.envCfg);
    }
    synthWaitFrames_ = 0;
}

void DemoRecorder::captureSpeechAudio() {
    const double frameT = static_cast<double>(frame_) * kDt; // instante del cuadro que se va a dibujar
    const uint64_t serial = c_.tts.speechCommitSerial();
    if (serial != lastSerial_) {
        lastSerial_ = serial;
        // El cursor de visemas ya avanzó playbackCursorSec() desde el inicio de la frase
        const double start = frameT - static_cast<double>(c_.tts.playbackCursorSec());
        if (clipActive_) cutClipAt(start);
        clipEnd_    = mixPcm(levelSpeech(c_.tts.lastPcmSamples(), c_.tts.sampleRateHz()), c_.tts.sampleRateHz(), start, 1.0f);
        clipActive_ = true;
    } else if (clipActive_ && !c_.tts.isSpeaking()) {
        cutClipAt(frameT); // cancelada o terminada: no seguir sonando después
        clipActive_ = false;
    }
}

size_t DemoRecorder::mixPcm(const std::vector<int16_t>& pcm, int rate, double startSec, float gain) {
    if (pcm.empty() || rate <= 0) return sampleAt(startSec);
    const size_t s0 = sampleAt(startSec);
    const double ratio = static_cast<double>(rate) / kAudioRate;
    const size_t outN = static_cast<size_t>(static_cast<double>(pcm.size()) / ratio);
    if (audio_.size() < s0 + outN) audio_.resize(s0 + outN, 0.0f);
    for (size_t i = 0; i < outN; ++i) {
        const double src = static_cast<double>(i) * ratio;
        const size_t k = static_cast<size_t>(src);
        const double fr = src - static_cast<double>(k);
        const float a = pcm[std::min(k, pcm.size() - 1)] / 32768.0f;
        const float b = pcm[std::min(k + 1, pcm.size() - 1)] / 32768.0f;
        audio_[s0 + i] += gain * static_cast<float>(a + (b - a) * fr);
    }
    return s0 + outN;
}

void DemoRecorder::cutClipAt(double t) {
    const size_t from = sampleAt(t);
    const size_t to   = std::min(clipEnd_, audio_.size());
    for (size_t i = from; i < to; ++i) audio_[i] = 0.0f;
}

// ============================================================================
// Utilidades del guion
// ============================================================================
void DemoRecorder::hold(float sec, const PerFrame& fn, float simSpeed) {
    const int n = std::max(1, static_cast<int>(std::lround(sec * kFps)));
    for (int i = 0; i < n && !aborted_; ++i) {
        const float u = (n > 1) ? static_cast<float>(i) / static_cast<float>(n - 1) : 1.0f;
        if (fn) fn(static_cast<float>(i) * kDt, u);
        advance(simSpeed);
    }
}

void DemoRecorder::waitSpeech(const PerFrame& fn, float maxSec, float tailSec) {
    float t = 0.0f;
    while (!aborted_ && t < maxSec) {
        const bool busy = c_.tts.isSpeaking() || c_.tts.isSynthesizingAsync();
        if (!busy && t > 0.25f) break;
        if (fn) fn(t, 0.0f);
        advance(1.0f);
        t += kDt;
    }
    if (c_.tts.isSpeaking()) c_.tts.cancelPlayback(); // se alcanzó el máximo: cortar la frase aquí
    const float base = t;
    hold(tailSec, fn ? PerFrame([&](float tt, float u) { fn(base + tt, u); }) : PerFrame{});
}

float DemoRecorder::narrate(int id) {
    if (narrDir_.empty()) return 0.0f;
    std::ostringstream nm;
    nm << std::setw(2) << std::setfill('0') << id << ".wav";
    const fs::path p = narrDir_ / nm.str();
    std::vector<int16_t> pcm;
    int rate = 0;
    if (!readWavPcm16(p, pcm, rate)) {
        std::cerr << "[DEMO WARN] Falta la narración " << nm.str() << "\n";
        return 0.0f;
    }
    const double start = static_cast<double>(now()) + 0.12;
    mixPcm(levelSpeech(pcm, rate), rate, start, 1.0f);
    const float dur = static_cast<float>(pcm.size()) / static_cast<float>(rate);
    narrEnd_ = static_cast<float>(start) + dur;
    ++narrFound_;
    return dur;
}

// Mantiene la escena al menos minSec y hasta que termina la narración en curso (+ una pausa corta)
void DemoRecorder::holdNarr(float minSec, const PerFrame& fn, float simSpeed) {
    const float left = narrationLeft();
    hold(std::max(minSec, left > 0.0f ? left + 0.45f : 0.0f), fn, simSpeed);
}

void DemoRecorder::typeCommand(const std::string& text, float sec, const PerFrame& camFn) {
    const size_t total = utf8Length(text);
    hold(sec, [&](float t, float u) {
        c_.ui.setCommandInputText(utf8Prefix(text, static_cast<size_t>(std::ceil(smooth01(u * 1.08f) * static_cast<float>(total)))));
        if (camFn) camFn(t, u);
    });
    c_.ui.setCommandInputText(text);
}

MultimodalTurnRecord DemoRecorder::dispatch(const std::string& text, int av, const std::string& sttBackend,
                                            float conf, double sttLatMs) {
    c_.tts.cancelPlayback();
    c_.sim.setControlledAvatar(av, false); // el combo "Avatar Interlocutor" de la UI muestra a quién se habla
    MultimodalTurnRecord rec = c_.ai.processUserTurn(text, conf, sttLatMs, sttBackend, "Docente", "Limpio",
                                                     av, c_.envCfg, c_.sim, &c_.renderer);
    c_.tts.speakSpanishAsync(rec.grounded_response_text, av, headOf(av) + glm::vec3(0.0f, 0.02f, 0.0f), &c_.envCfg);
    rec.tts_backend = c_.tts.lastBackendUsed();
    c_.logger.recordMultimodalTurn(rec);
    std::cout << "[DEMO] " << c_.sim.agents()[static_cast<size_t>(av)].name << " <- \"" << text << "\"\n"
              << "       -> " << rec.grounded_response_text << "\n";
    return rec;
}

// Cámara de inspección frente a la cara del avatar (la malla mira hacia +Z local = (sin yaw, 0, cos yaw)).
// Si el avatar camina, la cámara se aleja y sube un poco para que otros agentes no lo tapen.
void DemoRecorder::faceCam(int av, float dist, float yawOffset, float pitch, bool snap) {
    const AgentRuntime& ag = c_.sim.agents()[static_cast<size_t>(av)];
    const glm::vec3 head = headOf(av);
    const float walk = std::clamp(ag.speed_mps / 1.5f, 0.0f, 1.0f);
    const float d = dist + 1.3f * walk;
    const float p = pitch - 0.18f * walk;
    if (snap || c_.camera.mode() != CameraMode::Inspection) {
        c_.camera.focusInspectionOn(head, d);
        c_.camera.yawRad() = ag.yaw_rad + yawOffset;
        c_.camera.orbitRadius() = d;
    } else {
        c_.camera.orbitTarget() = glm::mix(c_.camera.orbitTarget(), head, 0.20f);
        c_.camera.yawRad()      = lerpAngle(c_.camera.yawRad(), ag.yaw_rad + yawOffset, 0.07f);
        c_.camera.orbitRadius() = glm::mix(c_.camera.orbitRadius(), d, 0.06f);
    }
    c_.camera.pitchRad() = p;
}

void DemoRecorder::aerial(float yaw, float pitch, float radius, const glm::vec3& target) {
    if (c_.camera.mode() != CameraMode::Orbital) c_.camera.setMode(CameraMode::Orbital);
    c_.camera.setProjectionMode(ProjectionMode::Perspective);
    c_.camera.orbitTarget() = target;
    c_.camera.orbitRadius() = radius;
    c_.camera.yawRad()      = yaw;
    c_.camera.pitchRad()    = pitch;
}

// Clic en ventana -> rayo en mundo con inv(P*V) -> ray casting BVH -> inspector de vértice (igual que el clic real)
void DemoRecorder::simulatedClick(float sx, float sy) {
    const glm::ivec4 vp(0, 0, fbw_, fbh_);
    const float aspect = static_cast<float>(fbw_) / static_cast<float>(std::max(1, fbh_));
    const glm::mat4 V = c_.camera.viewMatrix();
    const glm::mat4 P = c_.camera.projectionMatrix(aspect);
    glm::vec3 ro, rd;
    glm::mat4 invPV;
    CameraSystem::screenPointToWorldRay(sx, sy, vp, V, P, ro, rd, invPV);
    c_.lastPick = SceneBVH::pickScene(ro, rd, invPV, c_.assets, c_.campusBvh, c_.sim.agents(), c_.sim.obstacles());
    if (c_.lastPick.hit) {
        c_.vertexReport = CameraSystem::evaluateVertexPipeline(
            c_.lastPick.p_local_vertex, c_.lastPick.model_matrix, V, P, vp,
            c_.renderer.userClipPlane(), c_.debugFlags.enable_user_clip_plane);
        c_.vertexReport.source_label   = c_.lastPick.object_name;
        c_.vertexReport.vertex_index   = c_.lastPick.nearest_vert_idx;
        c_.vertexReport.triangle_index = c_.lastPick.triangle_index;
        c_.vertexReport.barycentric    = c_.lastPick.barycentric;
    }
    // La onda se dibuja en coordenadas de ImGui (puntos de pantalla)
    const ImVec2 ds = ImGui::GetIO().DisplaySize;
    clickX_ = sx * ds.x / static_cast<float>(std::max(1, fbw_));
    clickY_ = sy * ds.y / static_cast<float>(std::max(1, fbh_));
    clickT_ = now();
}

void DemoRecorder::resetWorld(ScenarioPreset sc, LightingPreset lp) {
    c_.tts.cancelPlayback();
    c_.sim.applyScenarioPreset(sc);
    c_.renderer.setLightingPreset(lp, c_.sim.obstacles());
    c_.lastPick = RayPickHit{};
}

void DemoRecorder::resetWorld(ScenarioPreset sc) {
    c_.tts.cancelPlayback();
    c_.sim.applyScenarioPreset(sc);
    c_.renderer.setLightingPreset(c_.sim.recommendedLighting(), c_.sim.obstacles());
    c_.lastPick = RayPickHit{};
}

void DemoRecorder::corridorCam(float yaw) {
    c_.camera.setMode(CameraMode::Free);
    c_.camera.setProjectionMode(ProjectionMode::Perspective);
    c_.camera.position() = glm::vec3(4.5f, 5.25f, -2.1f);
    c_.camera.yawRad()   = yaw;
    c_.camera.pitchRad() = -0.05f;
}

// ============================================================================
// Guion de la demostración. Los números narrate(NN) corresponden a los clips 01..32 del guion de narración.
// ============================================================================
void DemoRecorder::runScript() {
    auto& sim   = c_.sim;
    auto& cam   = c_.camera;
    auto& flags = c_.debugFlags;

    // --------------------------------------------------------------- 0. Portada (01)
    resetWorld(ScenarioPreset::NormalExploration, LightingPreset::DayNormal);
    flags = DebugVisFlags{};
    flags.show_nav_graph = false;
    flags.show_active_paths = false;
    flags.show_colliders_hazards = false;
    c_.ui.setDrawerOpen(false);
    curTab_ = 0; // no se llama a tab(): requestSelectTab() vuelve a abrir el panel lateral
    aerial(0.25f);
    card({"Gemelo Digital Inteligente UNT",
          "Facultad de Ciencias Económicas I · Simulación y atención de emergencias",
          "C++17 · OpenGL 3.3 Core · GLSL 330 · Whisper.cpp · ElevenLabs · A* / Dijkstra",
          "Computación Gráfica 2026 · Escuela de Informática · Universidad Nacional de Trujillo"});
    narrate(1);
    hold(6.0f, [&](float t, float) { aerial(0.25f - 0.02f * t); });
    cardActive_ = false;
    holdNarr(1.5f, [&](float t, float) { aerial(0.13f - 0.025f * t); });

    // --------------------------------------------------------------- 1. Entorno reconstruido (02)
    {
        std::ostringstream sub;
        sub << "Pabellón real de 3 pisos reconstruido con mediciones propias · "
            << c_.assets.campus_model.total_triangles << " triángulos · BVH de "
            << c_.campusBvh.nodes().size() << " nodos para colisiones y ray casting";
        caption("1. Entorno real reconstruido (glTF 2.0)", sub.str());
        narrate(2);
        const float y0 = cam.yawRad();
        holdNarr(9.0f, [&](float, float u) { aerial(y0 - 1.15f * smooth01(u), -0.46f + 0.10f * u, 54.0f - 10.0f * u); });
    }

    // --------------------------------------------------------------- 2. Recorrido interior (03)
    cam.teleportPreset(4);
    caption("2. Recorrido interior · cámara libre en primera persona",
            "Salón 201: 204 pupitres dibujados por instancing en GPU · Blinn-Phong + normal mapping TBN + sombras PCF");
    narrate(3);
    holdNarr(8.0f, [&](float, float u) { cam.yawRad() = -1.85f + 0.75f * smooth01(u); cam.pitchRad() = -0.08f - 0.06f * u; });

    // --------------------------------------------------------------- 3. Avatares digitalizados (04)
    caption("3. Avatares digitalizados de los integrantes",
            "27 articulaciones · skinning LBS en GPU · clips reposo / caminar / girar / reacción · 9 morph targets faciales");
    {
        const int av = 2;
        const glm::vec3 body = sim.agents()[av].position + glm::vec3(0.0f, 0.95f, 0.0f);
        cam.focusInspectionOn(body, 3.4f);
        narrate(4);
        holdNarr(7.0f, [&](float, float u) {
            cam.orbitTarget() = body;
            cam.orbitRadius() = 3.4f - 0.8f * u;
            cam.yawRad()      = sim.agents()[av].yaw_rad + 0.9f - 1.5f * smooth01(u);
            cam.pitchRad()    = -0.12f;
            flags.show_skeleton_bones = (u > 0.45f);
        });
        flags.show_skeleton_bones = false;
    }

    // --------------------------------------------------------------- 4. Pipeline e interacción inversa (05, 06)
    c_.ui.setDrawerOpen(true);
    tab(0);
    cam.teleportPreset(8);
    caption("4. Pipeline gráfico completo + selección por rayo",
            "Clic en ventana -> rayo en mundo con inv(P·V) -> ray casting en el BVH -> triángulo y punto exacto. "
            "El inspector muestra el vértice en coordenadas local, mundo, vista, clip, NDC y ventana.");
    narrate(5);
    hold(3.8f);                                                   // "... al hacer clic"
    simulatedClick(static_cast<float>(fbw_) * 0.66f, static_cast<float>(fbh_) * 0.52f);
    holdNarr(3.0f);
    caption("Proyección perspectiva vs. ortográfica", "Mismas matrices de vista; cambia solo la matriz de proyección P");
    cam.setProjectionMode(ProjectionMode::Orthographic);
    cam.orthoHalfHeight() = 22.0f;
    narrate(6);
    holdNarr(3.0f);
    cam.setProjectionMode(ProjectionMode::Perspective);
    hold(0.8f);

    // --------------------------------------------------------------- 5. Frustum y cenital (07, 08)
    caption("5. Frustum congelado y cámara cenital",
            "El frustum de la cámara del aula se congela y se observa desde fuera para verificar planos near/far");
    cam.teleportPreset(4);
    cam.farPlane() = 14.0f; // frustum corto para que la pirámide se vea completa desde fuera
    hold(0.4f);
    cam.captureFrustumSnapshot(static_cast<float>(fbw_) / static_cast<float>(std::max(1, fbh_)));
    flags.show_frustum = true;
    flags.freeze_frustum_snapshot = true;
    {
        const glm::vec3 frustumMid = cam.position() + cam.forwardVector() * 6.0f;
        cam.farPlane() = 220.0f;
        narrate(7);
        holdNarr(5.0f, [&](float, float u) { aerial(-2.3f + 0.9f * u, -0.62f, 19.0f, frustumMid); });
    }
    flags.show_frustum = false;
    flags.freeze_frustum_snapshot = false;
    caption("Cámara cenital (planta)", "Vista superior del edificio completo, útil para analizar rutas por piso");
    cam.setMode(CameraMode::Cenital);
    narrate(8);
    holdNarr(3.0f);

    // --------------------------------------------------------------- 6. Estructuras espaciales (09)
    caption("6. Estructuras espaciales y navegación",
            "BVH binario (Möller-Trumbore) + grafo de navegación multicapa: 3 pisos, escaleras en U y puertas reales");
    flags.show_bvh = true;
    flags.bvh_max_depth = 5;
    flags.show_nav_graph = true;
    narrate(9);
    holdNarr(7.0f, [&](float, float u) { aerial(-0.9f + 0.9f * u, -0.62f, 50.0f); });
    flags.show_bvh = false;

    // --------------------------------------------------------------- 7. Iluminación dinámica (10, 11, 12)
    tab(2);
    flags.show_nav_graph = false;
    caption("7. Iluminación dinámica · día normal", "Luz direccional solar con sombras + luces puntuales y focales con atenuación");
    c_.renderer.setLightingPreset(LightingPreset::DayNormal, sim.obstacles());
    narrate(10);
    holdNarr(3.5f, [&](float, float u) { corridorCam(-1.57f + 0.20f * u); });
    caption("Apagón total", "Corte del suministro principal");
    c_.renderer.setLightingPreset(LightingPreset::Blackout, sim.obstacles());
    narrate(11);
    holdNarr(2.5f, [&](float, float u) { corridorCam(-1.37f + 0.10f * u); });
    caption("Luces de emergencia", "Luces puntuales y focales en pasillos y escaleras (Blinn-Phong con atenuación)");
    c_.renderer.setLightingPreset(LightingPreset::EmergencyLights, sim.obstacles());
    narrate(12);
    holdNarr(4.0f, [&](float, float u) { corridorCam(-1.27f - 0.30f * u); });
    c_.renderer.setLightingPreset(LightingPreset::DayNormal, sim.obstacles());

    // --------------------------------------------------------------- 8. Los 5 comandos de prueba (13-19)
    tab(4);
    flags.show_active_paths = true;
    struct Cmd { const char* text; int av; int narrBefore; int narrAfter; float afterSec; };
    const Cmd cmds[5] = {
        {"Dirígete al laboratorio, verifica si la salida está bloqueada y busca una ruta alternativa", 0, 13, 0, 0.0f},
        {"Simula un incendio cerca de la escalera y dime cuántos agentes no pueden evacuar", 1, 14, 15, 4.5f},
        {"Acompaña al avatar más alejado de la salida y explica por qué elegiste esa ruta", 2, 16, 0, 0.0f},
        {"Apaga las luces principales, activa las de emergencia y compara la visibilidad", 3, 17, 18, 3.5f},
        {"Detente, cancela la orden anterior y dime tu posición actual", 4, 19, 0, 0.0f},
    };
    for (int i = 0; i < 5 && !aborted_; ++i) {
        const Cmd& cmd = cmds[i];
        const std::string who = sim.agents()[static_cast<size_t>(cmd.av)].name;
        caption("8." + std::to_string(i + 1) + " Comando de prueba " + std::to_string(i + 1) + "/5 · a " + who,
                std::string("«") + cmd.text + "»");
        sim.setControlledAvatar(cmd.av, false);
        faceCam(cmd.av, 1.05f, 0.0f, -0.10f, true);
        narrate(cmd.narrBefore);
        // La orden se escribe mientras se narra; el avatar responde cuando termina la narración
        typeCommand(cmd.text, std::max(2.2f, narrationLeft() + 0.3f), [&](float, float) { faceCam(cmd.av, 1.05f, 0.0f, -0.10f, false); });
        dispatch(cmd.text, cmd.av);
        caption("8." + std::to_string(i + 1) + " " + who + " responde con voz neural y sincronización labial",
                "La respuesta se construye con datos calculados por el motor (rutas, agentes, visibilidad), no inventados");
        waitSpeech([&](float t, float) { faceCam(cmd.av, 0.95f, 0.22f * std::sin(t * 0.35f), -0.08f, false); });
        // Comando 3: mostrar que de verdad va a buscar al compañero y que salen juntos (simulación acelerada)
        if (cmd.av == 2 && sim.agents()[2].companion_target_id >= 0) {
            const int mate = sim.agents()[2].companion_target_id;
            const std::string mateName = sim.agents()[static_cast<size_t>(mate)].name;
            caption("Resultado: " + who + " va por " + mateName,
                    mateName + " espera en su piso; " + who + " cruza el edificio por la ruta A* · simulación ×4");
            sim.setControlledAvatar(2, false);
            cam.setMode(CameraMode::FollowAvatar);
            {
                const AgentRuntime& ag = sim.agents()[2];
                const glm::vec3 fwd(std::sin(ag.yaw_rad), 0.0f, std::cos(ag.yaw_rad));
                cam.position()    = headOf(2) - fwd * 3.15f + glm::vec3(0.0f, 0.85f, 0.0f);
                cam.orbitTarget() = headOf(2) + fwd * 1.2f;
            }
            float tf = 0.0f;
            while (!aborted_ && sim.agents()[2].companion_target_id >= 0 && tf < 22.0f) { advance(4.0f); tf += kDt; }
            caption("Resultado: " + who + " alcanzó a " + mateName, "Ambos evacúan juntos hacia la salida segura");
            hold(4.0f, nullptr, 1.5f);
        }
        if (cmd.narrAfter > 0) {
            caption("Resultado en la simulación", (i == 1) ? "Fuego + humo GLSL junto a la escalera y rutas A* recalculadas"
                                                           : "Luces de emergencia activas y visibilidad efectiva recalculada");
            narrate(cmd.narrAfter);
            if (i == 1) holdNarr(cmd.afterSec, [&](float, float u) { aerial(-0.3f + 0.5f * u, -0.50f, 46.0f); }, 2.0f);
            else        holdNarr(cmd.afterSec, [&](float, float u) { corridorCam(-1.57f + 0.3f * u); });
        }
    }

    // --------------------------------------------------------------- 9. Comparación sin sincronización labial (20)
    // La respuesta anterior ya se vio CON sincronización: se repite su primera frase completa UNA vez, SIN ella.
    {
        const int av = c_.tts.speakingAvatarIndex();
        const std::string who = sim.agents()[static_cast<size_t>(av)].name;
        std::string phrase = c_.tts.lastSpokenText();
        const size_t dot = phrase.find('.');
        if (dot != std::string::npos && dot > 8) phrase = phrase.substr(0, dot + 1);
        caption("9. Comparación: la misma frase SIN sincronización labial",
                "Antes " + who + " respondió con visemas alineados al audio; ahora la boca no los sigue");
        faceCam(av, 0.9f, 0.0f, -0.08f, true);
        narrate(20);
        holdNarr(0.3f, [&](float, float) { faceCam(av, 0.9f, 0.0f, -0.08f, false); });
        c_.tts.lipSyncEnabled() = false;
        c_.tts.speakSpanishAsync(phrase, av, headOf(av), &c_.envCfg);
        waitSpeech([&](float, float) { faceCam(av, 0.9f, 0.0f, -0.08f, false); }, 12.0f, 0.6f);
        c_.tts.lipSyncEnabled() = true;
    }

    // --------------------------------------------------------------- 10. Voz -> texto con Whisper.cpp (22, 23)
    {
        const int av = 3;
        const fs::path wav = fs::u8path(c_.envCfg.engine_root) / "assets_demo" / "muestras_wav_prueba" / "hablante2_pasillo_luces.wav";
        std::vector<int16_t> pcm16k;
        std::string err;
        resetWorld(ScenarioPreset::NormalExploration, LightingPreset::DayNormal);
        if (c_.stt.whisperModelLoaded() &&
            AudioAndSTTEngine::loadWavFileTo16kHzMono(ConfigLoader::pathToUtf8(wav.generic_string()), pcm16k, &err)) {
            caption("10. Voz -> texto con Whisper.cpp (local, sin internet)",
                    "Grabación de hablante voluntario en pasillo con ruido (SNR 15 dB)");
            c_.ui.setCommandInputText("");
            sim.setControlledAvatar(av, false);
            faceCam(av, 1.6f, 0.4f, -0.12f, true);
            narrate(22);
            holdNarr(0.5f, [&](float, float) { faceCam(av, 1.6f, 0.4f, -0.12f, false); });
            c_.stt.setLastMicStatus("Escuchando... voz detectada (VAD)");
            mixPcm(levelSpeech(pcm16k, 16000), 16000, now(), 1.0f);
            hold(static_cast<float>(pcm16k.size()) / 16000.0f + 0.4f, [&](float, float) { faceCam(av, 1.6f, 0.4f, -0.12f, false); });
            const STTRecognitionResult r = c_.stt.transcribePCM16kHz(pcm16k, c_.envCfg); // el tiempo del video no avanza
            const std::string heard = r.text.empty() ? std::string("(sin texto)") : r.text;
            c_.stt.setLastMicStatus("Voz transcrita en " + std::to_string(static_cast<int>(r.latency_ms)) + " ms");
            caption("Transcripción: «" + heard + "»",
                    "Confianza " + fmt1(r.confidence * 100.0) + " % · " + std::to_string(static_cast<int>(r.latency_ms)) +
                    " ms · luego NLU + validador de seguridad antes de ejecutar");
            c_.ui.setCommandInputText(heard);
            narrate(23);
            holdNarr(2.2f, [&](float, float) { faceCam(av, 1.4f, 0.2f, -0.10f, false); });
            if (!r.text.empty()) {
                dispatch(r.text, av, r.backend_used, r.confidence, r.latency_ms);
                waitSpeech([&](float, float) { faceCam(av, 0.95f, 0.0f, -0.08f, false); });
            }
        } else {
            std::cerr << "[DEMO WARN] Se omite la escena de Whisper: " << (err.empty() ? "modelo no cargado" : err) << "\n";
        }
    }

    // --------------------------------------------------------------- 11. Tres escenarios de emergencia (24, 25, 26)
    tab(3);
    flags.show_nav_graph = false;
    flags.show_active_paths = true;
    flags.show_colliders_hazards = true;
    resetWorld(ScenarioPreset::FireWithVisibilityLoss);
    caption("11. Escenario A: incendio con pérdida de visibilidad",
            "Fuego y humo procedurales en GLSL · extinción Beer-Lambert · los agentes evacúan por la escalera central");
    cam.setMode(CameraMode::Free);
    cam.position() = glm::vec3(1.65f, 9.05f, -3.55f);
    cam.yawRad() = -1.30f;
    cam.pitchRad() = -0.14f;
    narrate(24);
    hold(5.0f, [&](float, float u) { cam.yawRad() = -1.30f + 0.20f * u; }, 1.5f);
    holdNarr(4.0f, [&](float, float u) { aerial(0.6f - 0.4f * u, -0.55f, 44.0f); }, 2.5f);

    resetWorld(ScenarioPreset::EarthquakeBlockedStairs);
    caption("11. Escenario B: sismo con escaleras bloqueadas",
            "Escombros dinámicos cierran escaleras y A* recalcula rutas alternativas en el grafo multicapa");
    narrate(25);
    holdNarr(8.0f, [&](float, float u) { aerial(-0.7f + 0.9f * u, -0.58f, 48.0f); }, 2.5f);

    sim.params().extra_evacuees_count = 20;
    resetWorld(ScenarioPreset::MassEvacuationCongestion);
    caption("11. Escenario C: evacuación masiva con congestión",
            std::to_string(sim.agents().size()) + " agentes · Social Force + obstáculo móvil · cámara de seguimiento");
    narrate(26);
    hold(3.5f, [&](float, float u) { aerial(0.2f - 0.3f * u, -0.52f, 46.0f); }, 2.0f);
    sim.setControlledAvatar(2, false);
    cam.setMode(CameraMode::FollowAvatar);
    {
        const AgentRuntime& ag = sim.agents()[2];
        const glm::vec3 fwd(std::sin(ag.yaw_rad), 0.0f, std::cos(ag.yaw_rad));
        cam.position()    = headOf(2) - fwd * 3.15f + glm::vec3(0.0f, 0.85f, 0.0f);
        cam.orbitTarget() = headOf(2) + fwd * 1.2f;
    }
    holdNarr(5.0f, nullptr, 1.5f);
    sim.params().extra_evacuees_count = 15;

    // --------------------------------------------------------------- 12. Prueba final integradora (27, 28, 29)
    resetWorld(ScenarioPreset::NormalExploration, LightingPreset::DayNormal);
    tab(1);
    flags.show_active_paths = true;
    flags.show_colliders_hazards = true;
    caption("12. Prueba integradora · el docente modifica un obstáculo",
            "Gizmo de traslación sobre una barrera en el pasillo del piso 2: el grafo bloquea esas aristas y recalcula rutas");
    {
        const int obIdx = sim.addDynamicObstacle("Barrera_Docente_P2", glm::vec3(-9.6f, kFloor2Y, -2.10f), 2, false, 1.15f);
        c_.selectedObstacleIdx = obIdx;
        c_.gizmoMode = GizmoMode::Translate;
        const glm::vec3 p0 = sim.obstacles()[static_cast<size_t>(obIdx)].position;
        // Cámara dentro del pasillo, mirando a lo largo de él (-X) hacia la barrera: una órbita quedaba dentro de los muros
        cam.setMode(CameraMode::Free);
        cam.setProjectionMode(ProjectionMode::Perspective);
        cam.position() = glm::vec3(p0.x + 7.5f, kFloor2Y + 1.75f, p0.z);
        cam.yawRad()   = 1.5708f;
        cam.pitchRad() = -0.16f;
        narrate(27);
        holdNarr(5.0f, [&](float, float u) {
            const float k = smooth01((u - 0.15f) / 0.7f);
            sim.obstacles()[static_cast<size_t>(obIdx)].position = p0 + glm::vec3(2.4f * k, 0.0f, 0.0f);
            if (static_cast<int>(u * 100.0f) % 10 == 0) sim.notifyObstaclesChanged();
            cam.position().x = p0.x + 7.5f - 1.2f * u; // ligero avance de cámara
        });
        sim.notifyObstaclesChanged();
    }
    {
        const int av = 2;
        const std::string order = "Se ha producido un incendio en el acceso principal. Identifica a las personas en mayor riesgo, "
                                  "calcula rutas alternativas y explícame tu decisión";
        tab(4);
        caption("12. Orden del docente a " + sim.agents()[av].name, "«" + order + "»");
        faceCam(av, 1.05f, 0.0f, -0.10f, true);
        narrate(28);
        typeCommand(order, std::max(3.0f, narrationLeft() + 0.3f), [&](float, float) { faceCam(av, 1.05f, 0.0f, -0.10f, false); });
        dispatch(order, av);
        caption("12. Respuesta basada en datos calculados por el motor",
                "Personas en mayor riesgo, rutas alternativas A* y distancias reales del gemelo digital");
        waitSpeech([&](float t, float) { faceCam(av, 0.95f, 0.18f * std::sin(t * 0.3f), -0.08f, false); }, 60.0f, 0.6f);
        tab(3);
        caption("12. Rutas recalculadas y métricas reales", "Agentes en riesgo, rutas activas y estado de evacuación");
        narrate(29);
        holdNarr(6.0f, [&](float, float u) { aerial(-0.2f + 0.6f * u, -0.56f, 46.0f); }, 2.0f);
    }

    // --------------------------------------------------------------- 13. Continuidad sin servicios externos (30)
    {
        const int av = 0;
        const bool prevOffline = c_.envCfg.offline_mode;
        c_.envCfg.offline_mode = true;
        tab(4);
        caption("13. El docente desconecta la IA y la red",
                "Continuidad 100 % local: NLU + validador en C++ y voz espeak-ng; el render y la simulación siguen");
        faceCam(av, 1.05f, 0.0f, -0.10f, true);
        const std::string order = "Detente y dime tu posición actual";
        narrate(30);
        typeCommand(order, std::max(1.6f, narrationLeft() + 0.3f), [&](float, float) { faceCam(av, 1.05f, 0.0f, -0.10f, false); });
        dispatch(order, av);
        waitSpeech([&](float, float) { faceCam(av, 0.95f, 0.0f, -0.08f, false); });
        c_.envCfg.offline_mode = prevOffline;
    }

    // --------------------------------------------------------------- 14. Experimentación (31)
    tab(5);
    caption("14. Experimentación reproducible",
            "Matriz de confusión 11×11 de intenciones, tasa de rechazo seguro, latencias y exportación CSV/JSON");
    narrate(31);
    holdNarr(6.0f, [&](float, float u) { aerial(0.4f - 0.5f * u, -0.46f, 56.0f); });

    // --------------------------------------------------------------- 15. Cierre (32)
    clearCaption();
    c_.ui.setDrawerOpen(false);
    card({"Gemelo Digital Inteligente UNT",
          "Anticona Q. Edinson Daniel · Cipiran M. Omar Eduardo · García J. Jhordan David",
          "Horna F. Abdías Isaí · Llanos A. Eduardo",
          "Docente: Ing. José Luis Peralta Luján · Computación Gráfica 2026 · UNT"});
    narrate(32);
    holdNarr(5.0f, [&](float, float u) { aerial(-0.1f - 0.2f * u, -0.40f, 60.0f); });
}

// ============================================================================
// Ejecución: abrir ffmpeg, correr el guion, escribir audio y unir audio + video
// ============================================================================
int DemoRecorder::run(const std::string& outPathArg, const std::string& narrationDir) {
    std::error_code ec;
    fs::path outP = fs::u8path(outPathArg);
    if (outP.is_relative()) outP = fs::current_path(ec) / outP;
    if (outP.has_parent_path()) fs::create_directories(outP.parent_path(), ec);
    fs::path videoTmp = outP; videoTmp.replace_extension(".video_tmp.mp4");
    fs::path audioTmp = outP; audioTmp.replace_extension(".audio_tmp.wav");

    if (!narrationDir.empty()) {
        narrDir_ = fs::u8path(narrationDir);
        if (!fs::is_directory(narrDir_, ec)) {
            std::cerr << "[DEMO ERROR] No existe la carpeta de narración: " << narrationDir << "\n";
            return 2;
        }
    }

    glfwSwapInterval(0);
    glfwGetFramebufferSize(c_.window, &fbw_, &fbh_);
    W_ = fbw_ & ~1;
    H_ = fbh_ & ~1;
    pixels_.assign(static_cast<size_t>(W_) * static_cast<size_t>(H_) * 4u, 0);

    const std::string ffmpeg = findFfmpeg(c_.envCfg);
    std::ostringstream vcmd;
    vcmd << quoted(ffmpeg) << " -y -loglevel error -f rawvideo -pix_fmt rgba -s " << W_ << "x" << H_
         << " -r " << kFps << " -i - -vf vflip -c:v libx264 -preset veryfast -crf 20 -pix_fmt yuv420p "
         << quoted(ConfigLoader::pathToUtf8(videoTmp.generic_string()));
    pipe_ = openWritePipe(vcmd.str());
    if (!pipe_) {
        std::cerr << "[DEMO ERROR] No se pudo iniciar ffmpeg: " << ffmpeg << "\n";
        return 3;
    }
    std::cout << "[DEMO] Grabando " << W_ << "x" << H_ << " a " << kFps << " FPS con " << ffmpeg << "\n"
              << "[DEMO] Narración: " << (narrDir_.empty() ? std::string("(sin narración)") : ConfigLoader::pathToUtf8(narrDir_.generic_string())) << "\n"
              << "[DEMO] No cierres ni muevas la ventana hasta que termine.\n";

    loadOverlayFonts();
    c_.tts.setOfflineRenderMode(true);
    c_.tts.setRenderCacheDir(ConfigLoader::pathToUtf8((fs::u8path(c_.envCfg.engine_root) / "logs" / "cache_voces_demo").generic_string()));
    lastSerial_ = c_.tts.speechCommitSerial();

    runScript();

    c_.tts.cancelPlayback();
    if (clipActive_) cutClipAt(static_cast<double>(frame_) * kDt);
    c_.tts.setOfflineRenderMode(false);
    c_.tts.setRenderCacheDir("");
    closePipe(pipe_);
    pipe_ = nullptr;

    // Pista de audio exactamente del largo del video
    audio_.resize(static_cast<size_t>(frame_) * (kAudioRate / kFps), 0.0f);
    if (!writeWavMono16(audioTmp, audio_, kAudioRate)) {
        std::cerr << "[DEMO ERROR] No se pudo escribir la pista de audio.\n";
        return 4;
    }
    std::ostringstream mcmd;
    mcmd << quoted(ffmpeg) << " -y -loglevel error -i " << quoted(ConfigLoader::pathToUtf8(videoTmp.generic_string()))
         << " -i " << quoted(ConfigLoader::pathToUtf8(audioTmp.generic_string()))
         << " -c:v copy -c:a aac -b:a 192k -movflags +faststart " << quoted(ConfigLoader::pathToUtf8(outP.generic_string()));
    const int muxRc = std::system(forShell(mcmd.str()).c_str());
    if (muxRc != 0 || !fs::exists(outP, ec)) {
        std::cerr << "[DEMO ERROR] ffmpeg no pudo unir audio y video (código " << muxRc << ").\n";
        return 5;
    }
    fs::remove(videoTmp, ec);
    fs::remove(audioTmp, ec);
    std::cout << "[DEMO OK] Video: " << ConfigLoader::pathToUtf8(outP.generic_string()) << " ("
              << fmt1(now()) << " s, " << frame_ << " cuadros, " << narrFound_ << " clips de narración"
              << (aborted_ ? ", INTERRUMPIDO" : "") << ")\n";
    return aborted_ ? 6 : 0;
}

int runDemoRecording(DemoRecorderContext& ctx, const std::string& outputMp4Path, const std::string& narrationDir) {
    DemoRecorder rec(ctx);
    return rec.run(outputMp4Path, narrationDir);
}

} // namespace unt
