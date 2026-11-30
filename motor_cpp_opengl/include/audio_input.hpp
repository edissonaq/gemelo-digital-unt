#pragma once
// Módulo 8/13 (Sección 3 Arquitectura UNT): Entrada de Audio 16 kHz (OpenAL Capture), VAD Adaptativo, Barge-In y Lector WAV
#include "multimodal/audio_stt.hpp"

namespace unt {
class AudioInputCapture {
public:
    explicit AudioInputCapture(AudioAndSTTEngine& engine) : engine_(engine) {}
    bool startListening() { return engine_.startMicListening(); }
    void cancelListening() { engine_.stopOrCancelMic(true); }
    bool pollTurnEnd(std::vector<int16_t>& outPcm16k) { return engine_.pollMicAndDetectTurnEnd(outPcm16k); }
    bool isListening() const { return engine_.isMicListening(); }
    float currentRms() const { return engine_.currentMicRms(); }
private:
    AudioAndSTTEngine& engine_;
};
} // namespace unt
