#include "metrics/metrics_logger.hpp"
#include "core/config_env.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace fs = std::filesystem;

namespace unt {

void MetricsLogger::setOutputDirectory(const std::string& logsDir) {
    ConfigLoader::ensureUtf8Locale();
    logs_dir_ = logsDir;
    std::error_code ec;
    fs::create_directories(fs::u8path(logs_dir_), ec);
}

void MetricsLogger::recordSimulationSnapshot(const SimulationMetricsSnapshot& snap) {
    sim_snapshots_.push_back(snap);
}

void MetricsLogger::recordMultimodalTurn(const MultimodalTurnRecord& turn) {
    turns_.push_back(turn);
}

void MetricsLogger::updateLatestTurnTtsMetrics(const std::string& actualTtsBackend, float measuredOffsetMs) {
    if (turns_.empty()) return;
    if (!actualTtsBackend.empty()) {
        turns_.back().tts_backend = actualTtsBackend;
    }
    turns_.back().measured_lipsync_offset_ms = measuredOffsetMs;
}

static std::string csvEscape(const std::string& s) {
    std::string out = "\"";
    for (char c : s) {
        if (c == '"') out += "\"\"";
        else if (c != '\r' && c != '\n') out.push_back(c);
        else out.push_back(' ');
    }
    out += "\"";
    return out;
}

bool MetricsLogger::exportSimulationCSV(const std::string& filename) const {
    std::error_code ec;
    fs::path dirP = fs::u8path(logs_dir_);
    fs::create_directories(dirP, ec);
    std::ofstream out(dirP / fs::u8path(filename));
    if (!out.is_open()) return false;

    out << "sim_time_sec,fixed_steps,scenario,lighting,fps,total_agents,evacuated_count,trapped_count,"
           "total_wall_hits,total_avoidances,avg_distance_m,max_congestion,day_visibility_m,current_visibility_m\n";
    out << std::fixed << std::setprecision(3);
    for (const auto& s : sim_snapshots_) {
        out << s.sim_time_sec << ","
            << s.fixed_steps << ","
            << static_cast<int>(s.scenario) << ","
            << static_cast<int>(s.lighting) << ","
            << s.fps << ","
            << s.total_agents << ","
            << s.evacuated_count << ","
            << s.trapped_count << ","
            << s.total_wall_hits << ","
            << s.total_avoidances << ","
            << s.avg_distance_m << ","
            << s.max_congestion << ","
            << s.day_visibility_m << ","
            << s.current_visibility_m << "\n";
    }
    return true;
}

bool MetricsLogger::exportAgentRoutesCSV(const std::vector<AgentRuntime>& agents,
                                         const std::string& filename) const {
    std::error_code ec;
    fs::path dirP = fs::u8path(logs_dir_);
    fs::create_directories(dirP, ec);
    std::ofstream out(dirP / fs::u8path(filename));
    if (!out.is_open()) return false;

    out << "agent_id,name,is_main_team,floor,zone,state,evacuated,trapped,evacuation_time_sec,"
           "distance_traveled_m,speed_mps,accel_mps2,wall_collisions,agent_avoidances,"
           "visibility_m,risk_score,chosen_stair,chosen_exit,route_distance_m,route_cost,waypoints_chain\n";
    out << std::fixed << std::setprecision(3);

    for (const auto& ag : agents) {
        std::ostringstream wpOss;
        wpOss << std::fixed << std::setprecision(1);
        for (size_t k = 0; k < ag.current_path.waypoints.size(); ++k) {
            if (k > 0) wpOss << " -> ";
            const auto& wp = ag.current_path.waypoints[k];
            wpOss << "(" << wp.x << "," << wp.y << "," << wp.z << ")";
        }

        out << ag.id << ","
            << csvEscape(ag.name) << ","
            << (ag.is_main_team_avatar ? 1 : 0) << ","
            << ag.floor << ","
            << csvEscape(ag.current_zone) << ","
            << csvEscape(agentStateToString(ag.state)) << ","
            << (ag.evacuated ? 1 : 0) << ","
            << (ag.trapped_no_route ? 1 : 0) << ","
            << ag.evacuation_time_sec << ","
            << ag.distance_traveled_m << ","
            << ag.speed_mps << ","
            << ag.accel_mps2 << ","
            << ag.wall_collisions << ","
            << ag.agent_avoidances << ","
            << ag.local_visibility_m << ","
            << ag.risk_score << ","
            << csvEscape(ag.current_path.chosen_stair_name) << ","
            << csvEscape(ag.current_path.chosen_exit_name) << ","
            << ag.current_path.total_distance_m << ","
            << ag.current_path.total_cost << ","
            << csvEscape(wpOss.str()) << "\n";
    }
    return true;
}

bool MetricsLogger::exportMultimodalTurnsCSV(const std::string& filename) const {
    std::error_code ec;
    fs::path dirP = fs::u8path(logs_dir_);
    fs::create_directories(dirP, ec);
    std::ofstream out(dirP / fs::u8path(filename));
    if (!out.is_open()) return false;

    out << "turn_id,timestamp,speaker_id,noise_condition,stt_backend,llm_backend,tts_backend,stt_confidence,stt_latency_ms,"
           "primary_intent,parameters,validation_passed,validation_reason,responder,end_to_action_ms,"
           "lipsync_offset_ms,transcription,grounded_response\n";
    out << std::fixed << std::setprecision(3);
    for (const auto& t : turns_) {
        out << t.turn_id << ","
            << csvEscape(t.timestamp_iso) << ","
            << csvEscape(t.speaker_id) << ","
            << csvEscape(t.noise_condition) << ","
            << csvEscape(t.stt_backend) << ","
            << csvEscape(t.llm_backend) << ","
            << csvEscape(t.tts_backend) << ","
            << t.stt_confidence << ","
            << t.stt_latency_ms << ","
            << csvEscape(intentToString(t.primary_intent)) << ","
            << csvEscape(t.parameters_summary) << ","
            << (t.validation_passed ? 1 : 0) << ","
            << csvEscape(t.validation_reason) << ","
            << csvEscape(t.responder_name) << ","
            << t.end_to_action_latency_ms << ","
            << t.measured_lipsync_offset_ms << ","
            << csvEscape(t.raw_transcription) << ","
            << csvEscape(t.grounded_response_text) << "\n";
    }
    return true;
}

bool MetricsLogger::exportFullExperimentJSON(const STTBenchmarkSummary& sttBench,
                                             const VertexPipelineReport& lastVertexReport,
                                             const std::string& filename) const {
    std::error_code ec;
    fs::path dirP = fs::u8path(logs_dir_);
    fs::create_directories(dirP, ec);
    nlohmann::json root;
    root["project"]             = "Gemelo Digital Inteligente UNT — Facultad de Ciencias Económicas I (3 Pisos)";
    root["academic_disclaimer"] = kAcademicDisclaimer;
    root["architecture"]        = "C++17 + OpenGL 3.3 Core Profile + GLSL 330 Propio";
    root["original_technical_contributions"] = nlohmann::json::array({
        "1. Acoplamiento fisico-optico Beer-Lambert -> cinematica peatonal con aceleracion acotada y penalizacion en A*/Dijkstra",
        "2. Morphing labial fonetico-acustico en GPU mediante GL_TEXTURE_BUFFER (RGBA32F) + LBS de 27 huesos con slerp",
        "3. Orquestacion conversacional hibrida anclada (Gemini + ElevenLabs 5 voces) con failover determinista < 100 ms ante corte de red"
    });

    // 1. Resumen del Banco STT / NLU / Validador con Matriz de Confusión 11x11
    nlohmann::json jb;
    jb["total_cases"]           = sttBench.total_cases;
    jb["correct_intents"]       = sttBench.correct_intents;
    jb["intent_success_rate"]   = sttBench.intent_success_rate;
    jb["expected_rejections"]   = sttBench.expected_rejections;
    jb["true_rejections"]       = sttBench.true_rejections;
    jb["safe_rejection_rate"]   = sttBench.safe_rejection_rate;
    jb["avg_end_to_action_ms"]  = sttBench.avg_end_to_action_ms;

    nlohmann::json labels = nlohmann::json::array();
    for (int i = 0; i <= 10; ++i) labels.push_back(intentToString(static_cast<IntentType>(i)));
    jb["confusion_matrix_labels"] = labels;

    nlohmann::json cm = nlohmann::json::array();
    for (int r = 0; r <= 10; ++r) {
        nlohmann::json row = nlohmann::json::array();
        for (int c = 0; c <= 10; ++c) row.push_back(sttBench.confusion_matrix[r][c]);
        cm.push_back(row);
    }
    jb["confusion_matrix"] = cm;
    root["stt_nlu_benchmark"] = jb;

    // 2. Inspector matemático de vértice seleccionado
    if (lastVertexReport.valid) {
        root["vertex_pipeline_inspector"] = {
            {"source_label", lastVertexReport.source_label},
            {"p_local",  {lastVertexReport.p_local.x, lastVertexReport.p_local.y, lastVertexReport.p_local.z, lastVertexReport.p_local.w}},
            {"p_world",  {lastVertexReport.p_world.x, lastVertexReport.p_world.y, lastVertexReport.p_world.z, lastVertexReport.p_world.w}},
            {"p_view",   {lastVertexReport.p_view.x,  lastVertexReport.p_view.y,  lastVertexReport.p_view.z,  lastVertexReport.p_view.w}},
            {"p_clip",   {lastVertexReport.p_clip.x,  lastVertexReport.p_clip.y,  lastVertexReport.p_clip.z,  lastVertexReport.p_clip.w}},
            {"p_ndc",    {lastVertexReport.p_ndc.x,   lastVertexReport.p_ndc.y,   lastVertexReport.p_ndc.z}},
            {"p_window", {lastVertexReport.p_window.x,lastVertexReport.p_window.y,lastVertexReport.p_window.z}},
            {"inside_frustum", lastVertexReport.inside_frustum},
            {"verify_max_error", lastVertexReport.verify_max_error}
        };
    }

    // 3. Historial de turnos conversacionales
    nlohmann::json jt = nlohmann::json::array();
    for (const auto& t : turns_) {
        jt.push_back({
            {"turn_id", t.turn_id},
            {"speaker", t.speaker_id},
            {"noise", t.noise_condition},
            {"stt_backend", t.stt_backend},
            {"llm_backend", t.llm_backend},
            {"tts_backend", t.tts_backend},
            {"transcription", t.raw_transcription},
            {"intent", intentToString(t.primary_intent)},
            {"parameters", t.parameters_summary},
            {"validated", t.validation_passed},
            {"responder", t.responder_name},
            {"response", t.grounded_response_text},
            {"end_to_action_ms", t.end_to_action_latency_ms},
            {"lipsync_offset_ms", t.measured_lipsync_offset_ms}
        });
    }
    root["multimodal_turns"] = jt;

    if (!sim_snapshots_.empty()) {
        const auto& lastS = sim_snapshots_.back();
        root["latest_simulation_snapshot"] = {
            {"sim_time_sec", lastS.sim_time_sec},
            {"total_agents", lastS.total_agents},
            {"evacuated_count", lastS.evacuated_count},
            {"trapped_count", lastS.trapped_count},
            {"avg_distance_m", lastS.avg_distance_m},
            {"max_congestion", lastS.max_congestion},
            {"current_visibility_m", lastS.current_visibility_m}
        };
    }

    std::ofstream out(dirP / fs::u8path(filename));
    if (!out.is_open()) return false;
    out << root.dump(2);
    return true;
}

int MetricsLogger::purgeVoiceRecordingsAndTranscriptions(AudioAndSTTEngine* optStt,
                                                         TTSAndVisemeEngine* optTts) {
    ConfigLoader::ensureUtf8Locale();
    int purgedCount = static_cast<int>(turns_.size());
    turns_.clear();

    if (optStt) optStt->clearSensitiveCaptureBuffers();
    if (optTts) optTts->clearSensitiveSpeechBuffers();

    std::error_code ec;
    fs::path dirP = fs::u8path(logs_dir_);
    if (fs::exists(dirP, ec) && fs::is_directory(dirP, ec)) {
        const char* explicitLogs[] = {
            "metricas_turnos_voz_ia.csv",
            "alineacion_visemas_ultimo_turno.csv"
        };
        for (const char* fn : explicitLogs) {
            fs::path fp = dirP / fn;
            if (fs::exists(fp, ec) && fs::remove(fp, ec)) {
                ++purgedCount;
            }
        }
        // Eliminar cualquier captura de voz .wav temporal o grabada dentro de logs/ (sin tocar assets_demo/)
        for (auto it = fs::recursive_directory_iterator(dirP, ec);
             !ec && it != fs::recursive_directory_iterator(); ++it) {
            if (!it->is_regular_file(ec)) continue;
            std::string ext = it->path().extension().generic_string();
            for (char& c : ext) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
            if (ext == ".wav") {
                if (fs::remove(it->path(), ec)) ++purgedCount;
            }
        }

        // Si existe reporte_experimental_completo.json, limpiar su arreglo multimodal_turns
        fs::path repP = dirP / "reporte_experimental_completo.json";
        if (fs::exists(repP, ec) && fs::is_regular_file(repP, ec)) {
            try {
                nlohmann::json j;
                {
                    std::ifstream in(repP);
                    in >> j;
                }
                if (j.contains("multimodal_turns") && !j["multimodal_turns"].empty()) {
                    j["multimodal_turns"] = nlohmann::json::array();
                    std::ofstream out(repP);
                    out << j.dump(2);
                    ++purgedCount;
                }
            } catch (...) {}
        }
    }
    return purgedCount;
}

} // namespace unt
