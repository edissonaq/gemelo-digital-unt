#pragma once

#include "core/types.hpp"
#include "multimodal/audio_stt.hpp"
#include "multimodal/tts_visemes.hpp"
#include <string>
#include <vector>

namespace unt {

class MetricsLogger {
public:
    void setOutputDirectory(const std::string& logsDir);

    void recordSimulationSnapshot(const SimulationMetricsSnapshot& snap);
    void recordMultimodalTurn(const MultimodalTurnRecord& turn);
    void updateLatestTurnTtsMetrics(const std::string& actualTtsBackend, float measuredOffsetMs);

    bool exportSimulationCSV(const std::string& filename = "metricas_simulacion.csv") const;
    bool exportAgentRoutesCSV(const std::vector<AgentRuntime>& agents,
                              const std::string& filename = "metricas_rutas_agentes.csv") const;
    bool exportMultimodalTurnsCSV(const std::string& filename = "metricas_turnos_voz_ia.csv") const;
    bool exportFullExperimentJSON(const STTBenchmarkSummary& sttBench,
                                  const VertexPipelineReport& lastVertexReport,
                                  const std::string& filename = "reporte_experimental_completo.json") const;

    // Mecanismo verificable de eliminación de datos de voz, rostro/alineación temporal y transcripciones (Sección 9.5)
    int purgeVoiceRecordingsAndTranscriptions(AudioAndSTTEngine* optStt = nullptr,
                                              TTSAndVisemeEngine* optTts = nullptr);

    const std::string& outputDirectory() const { return logs_dir_; }
    const std::vector<SimulationMetricsSnapshot>& simHistory() const { return sim_snapshots_; }
    const std::vector<MultimodalTurnRecord>&      turnHistory() const { return turns_; }

private:
    std::string                            logs_dir_ = "logs";
    std::vector<SimulationMetricsSnapshot> sim_snapshots_;
    std::vector<MultimodalTurnRecord>      turns_;
};

} // namespace unt
