#pragma once
// Módulo 12/13 (Sección 3 Arquitectura UNT): Sincronización Labial Fonética-Acústica (>=6 Visemas Reales + Energía RMS en GPU)
#include "multimodal/tts_visemes.hpp"

namespace unt {
struct VisemeLipSyncInspector {
    static VisemeId fromPhoneme(const std::string& ipa) { return TTSAndVisemeEngine::mapPhonemeToViseme(ipa); }
    static VisemeId fromSpanishGrapheme(const std::string& g) { return TTSAndVisemeEngine::mapSpanishGraphemeToViseme(g); }
};
} // namespace unt
