#include "animation/animator.hpp"
#include "core/config_env.hpp"
#include "core/types.hpp"
#include "demo/demo_recorder.hpp"
#include "graphics/camera_system.hpp"
#include "graphics/renderer.hpp"
#include "metrics/metrics_logger.hpp"
#include "multimodal/ai_validator.hpp"
#include "multimodal/audio_stt.hpp"
#include "multimodal/tts_visemes.hpp"
#include "scene/bvh.hpp"
#include "scene/gltf_asset.hpp"
#include "sim/simulation.hpp"
#include "ui/debug_ui.hpp"

#include <GL/glew.h>
#include <GLFW/glfw3.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <numeric>
#include <string>
#include <vector>
#include <nlohmann/json.hpp>

namespace fs = std::filesystem;

namespace {
float g_ScrollDelta = 0.0f;
void glfwScrollCallback(GLFWwindow* /*win*/, double /*xoff*/, double yoff) {
    g_ScrollDelta += static_cast<float>(yoff);
}
} // namespace

int main(int argc, char** argv) {
    using namespace unt;
    ConfigLoader::ensureUtf8Locale();

    bool captureShowcase = false;
    std::string showcaseDir;
    bool runExperiments = false;
    std::string expOutDir;
    bool runBenchmark = false;   // --benchmark-render <dir>: FPS, 1% low y ms/frame reales con 5/20/30 agentes
    std::string benchOutDir;
    bool recordDemo = false;     // --grabar-demo <video.mp4>: recorrido guionado renderizado cuadro a cuadro con audio
    std::string demoOutPath;
    std::string demoNarrationDir; // --narracion <carpeta>: clips 01.wav..32.wav narrados al inicio de cada escena
    bool portraitMode = false;    // --retrato <avatar> <carpeta>: primer plano de la cara con cada visema (PNG)
    int  portraitAvatar = 0;
    std::string portraitDir;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--grabar-demo" && i + 1 < argc) {
            recordDemo = true;
            demoOutPath = argv[++i];
        } else if (arg == "--narracion" && i + 1 < argc) {
            demoNarrationDir = argv[++i];
        } else if (arg == "--retrato" && i + 2 < argc) {
            portraitMode   = true;
            portraitAvatar = std::atoi(argv[++i]);
            portraitDir    = argv[++i];
        } else if (arg == "--capture-showcase" && i + 1 < argc) {
            captureShowcase = true;
            showcaseDir = argv[++i];
        } else if (arg == "--run-experiments" && i + 1 < argc) {
            runExperiments = true;
            expOutDir = argv[++i];
        } else if (arg == "--benchmark-render" && i + 1 < argc) {
            runBenchmark = true;
            benchOutDir = argv[++i];
        }
    }

    EngineEnvConfig envCfg = ConfigLoader::load();
    std::cout << "[GemeloUNT] Workspace: " << envCfg.workspace_root << "\n";
    std::cout << "[GemeloUNT] Engine:    " << envCfg.engine_root << "\n";

    if (runExperiments) {
        CampusWorldAssets expAssets;
        std::string expErr;
        if (!expAssets.loadAll(envCfg.workspace_root, false, &expErr)) {
            std::cerr << "[EXP ERROR] " << expErr << "\n";
            return 1;
        }
        SceneBVH expBvh;
        expBvh.buildFromModel(expAssets.campus_model);

        fs::path outP = fs::u8path(expOutDir);
        if (outP.is_relative()) outP = fs::u8path(envCfg.engine_root) / outP;
        std::error_code ec;
        fs::create_directories(outP, ec);

        nlohmann::json report;
        report["academic_disclaimer"] = kAcademicDisclaimer;
        report["campus_triangles"]    = expAssets.campus_model.total_triangles;
        report["bvh_nodes"]           = expBvh.nodes().size();
        report["desk_instances"]      = expAssets.desk_instances.size();
        report["scenarios"]           = nlohmann::json::array();
        report["astar_vs_dijkstra"]   = nlohmann::json::array();

        struct ScRun { ScenarioPreset p; const char* key; const char* title; int extra; bool moving; bool fireAllP3Stairs; };
        const ScRun runs[5] = {
            {ScenarioPreset::FireWithVisibilityLoss,   "incendio_humo",    "Incendio con Humo Volumétrico (5 Integrantes)",       0,  false, false},
            {ScenarioPreset::EarthquakeBlockedStairs,  "sismo_escaleras",  "Sismo con Escaleras Bloqueadas (5 Integrantes)",      0,  false, false},
            {ScenarioPreset::MassEvacuationCongestion, "masiva_20",        "Evacuación Masiva con Obstáculo Móvil (20 Agentes)", 15, true,  false},
            {ScenarioPreset::MassEvacuationCongestion, "masiva_30",        "Evacuación Masiva Alta Congestión (30 Agentes)",     25, true,  false},
            // Comando 9.4 #2: el fuego alcanza las 3 escaleras del Piso 3 -> quienes están en ese piso no tienen ruta
            {ScenarioPreset::FireWithVisibilityLoss,   "incendio_escaleras_p3", "Incendio en las 3 Escaleras del Piso 3 (5 Integrantes)", 0, false, true},
        };

        std::ofstream csvSc(outP / "experimento_escenarios_completos.csv");
        csvSc << "scenario_key,scenario_title,total_agents,evacuated_count,trapped_count,t_first_evac_s,t_avg_evac_s,t_total_evac_s,avg_distance_m,max_congestion,wall_passthroughs,bvh_border_hits,agent_avoidances,min_vis_m\n";

        std::ofstream csvAg(outP / "experimento_agentes_evacuacion.csv");
        csvAg << "scenario_key,agent_id,name,is_main_team,start_floor,evacuated,evacuation_time_s,distance_m,chosen_stair,chosen_exit,min_vis_m,max_risk\n";

        for (const auto& sr : runs) {
            SimulationWorld sim;
            sim.initialize(expAssets, &expBvh);
            sim.params().extra_evacuees_count = sr.extra;
            sim.params().enable_moving_hazard_in_evac = sr.moving;
            sim.applyScenarioPreset(sr.p, 2026u);
            if (sr.fireAllP3Stairs) {
                sim.addDynamicObstacle("Fuego_Escalera_Central_P3",     glm::vec3(-31.90f, kFloor3Y, 0.80f), 3, true, 2.5f);
                sim.addDynamicObstacle("Fuego_Escalera_LadoA_Oeste_P3", glm::vec3(-64.00f, kFloor3Y, -3.70f), 3, true, 2.5f);
            }

            std::vector<int> startFloor(sim.agents().size(), 1);
            std::vector<float> minVis(sim.agents().size(), 90.0f);
            std::vector<float> maxRisk(sim.agents().size(), 0.0f);
            std::vector<std::string> initStair(sim.agents().size()), initExit(sim.agents().size());
            for (size_t i = 0; i < sim.agents().size(); ++i) {
                startFloor[i] = sim.agents()[i].floor;
                initStair[i]  = sim.agents()[i].current_path.chosen_stair_name;
                initExit[i]   = sim.agents()[i].current_path.chosen_exit_name;
            }

            int passThroughs = 0;
            float scenMinVis = 90.0f;
            float maxCongPeak = 0.0f;
            nlohmann::json timeSeries = nlohmann::json::array();

            for (int step = 0; step < 120 * 60; ++step) {
                std::vector<glm::vec3> prev(sim.agents().size());
                for (size_t i = 0; i < sim.agents().size(); ++i) prev[i] = sim.agents()[i].position;
                sim.stepFixed(kFixedTimestepSec, glm::vec2(0.0f), false, nullptr);

                int evCnt = 0;
                for (size_t i = 0; i < sim.agents().size(); ++i) {
                    const auto& ag = sim.agents()[i];
                    if (ag.evacuated) ++evCnt;
                    if (!ag.evacuated) {
                        minVis[i]  = std::min(minVis[i], ag.local_visibility_m);
                        scenMinVis = std::min(scenMinVis, ag.local_visibility_m);
                        maxRisk[i] = std::max(maxRisk[i], ag.risk_score);
                        maxCongPeak = std::max(maxCongPeak, ag.local_congestion);
                    }
                    if (glm::length(ag.position - prev[i]) > 1e-4f && expBvh.segmentHitsWall(prev[i], ag.position, 0.0f)) {
                        ++passThroughs;
                    }
                }
                if (step % 120 == 0 || evCnt == static_cast<int>(sim.agents().size())) {
                    timeSeries.push_back({{"t_s", sim.simTimeSec()}, {"evacuated", evCnt}});
                }
                if (evCnt == static_cast<int>(sim.agents().size())) break;
                if (sr.fireAllP3Stairs && step > 120) {
                    // con atrapados: terminar cuando todos los que tienen ruta ya salieron
                    int trappedNow = 0;
                    for (const auto& ag : sim.agents()) if (!ag.evacuated && ag.trapped_no_route) ++trappedNow;
                    if (evCnt + trappedNow == static_cast<int>(sim.agents().size())) {
                        timeSeries.push_back({{"t_s", sim.simTimeSec()}, {"evacuated", evCnt}});
                        break;
                    }
                }
            }

            auto snap = sim.buildMetricsSnapshot(60.0f, scenMinVis, 85.6f);
            float tFirst = 9999.0f, tSum = 0.0f;
            int evN = 0;
            nlohmann::json agArr = nlohmann::json::array();
            for (size_t i = 0; i < sim.agents().size(); ++i) {
                const auto& ag = sim.agents()[i];
                if (ag.evacuated) {
                    tFirst = std::min(tFirst, ag.evacuation_time_sec);
                    tSum  += ag.evacuation_time_sec;
                    ++evN;
                }
                csvAg << sr.key << "," << ag.id << ",\"" << ag.name << "\"," << (ag.is_main_team_avatar ? 1 : 0) << ","
                      << startFloor[i] << "," << (ag.evacuated ? 1 : 0) << "," << ag.evacuation_time_sec << ","
                      << ag.distance_traveled_m << ",\"" << initStair[i] << "\",\"" << initExit[i] << "\","
                      << minVis[i] << "," << maxRisk[i] << "\n";
                if (ag.is_main_team_avatar) {
                    agArr.push_back({
                        {"name", ag.name}, {"start_floor", startFloor[i]}, {"evacuated", ag.evacuated},
                        {"evac_time_s", ag.evacuation_time_sec}, {"distance_m", ag.distance_traveled_m},
                        {"stair", initStair[i]}, {"exit", initExit[i]}, {"min_vis_m", minVis[i]}, {"max_risk", maxRisk[i]}
                    });
                }
            }
            float tAvg = (evN > 0) ? (tSum / static_cast<float>(evN)) : 0.0f;
            if (evN == 0) tFirst = 0.0f;

            csvSc << sr.key << ",\"" << sr.title << "\"," << snap.total_agents << "," << snap.evacuated_count << ","
                  << snap.trapped_count << "," << tFirst << "," << tAvg << "," << snap.sim_time_sec << ","
                  << snap.avg_distance_m << "," << maxCongPeak << "," << passThroughs << ","
                  << snap.total_wall_hits << "," << snap.total_avoidances << "," << scenMinVis << "\n";

            report["scenarios"].push_back({
                {"key", sr.key}, {"title", sr.title}, {"total_agents", snap.total_agents},
                {"evacuated_count", snap.evacuated_count}, {"trapped_count", snap.trapped_count},
                {"t_first_evac_s", tFirst}, {"t_avg_evac_s", tAvg}, {"t_total_evac_s", snap.sim_time_sec},
                {"avg_distance_m", snap.avg_distance_m}, {"max_congestion", maxCongPeak},
                {"wall_passthroughs", passThroughs}, {"bvh_border_hits", snap.total_wall_hits},
                {"agent_avoidances", snap.total_avoidances}, {"min_visibility_m", scenMinVis},
                {"team_agents", agArr}, {"evacuation_curve", timeSeries},
                {"final_snapshot", {{"avg_distance_m", snap.avg_distance_m}, {"current_visibility_m", scenMinVis},
                                    {"evacuated_count", snap.evacuated_count}, {"max_congestion", maxCongPeak},
                                    {"sim_time_sec", snap.sim_time_sec}, {"total_agents", snap.total_agents},
                                    {"trapped_count", snap.trapped_count}}}
            });
            std::cout << "[EXP] " << sr.key << ": evac=" << snap.evacuated_count << "/" << snap.total_agents
                      << " t_total=" << snap.sim_time_sec << "s t_avg=" << tAvg
                      << "s passthroughs=" << passThroughs << "\n";
        }

        // Comparativa reproducible A* vs Dijkstra desde múltiples orígenes del edificio
        SimulationWorld navSim;
        navSim.initialize(expAssets, &expBvh);
        struct OriginSpec { const char* label; glm::vec3 pos; };
        const OriginSpec origins[5] = {
            {"P3 Lab POOL-17 (Salón 301)", {4.20f, kFloor3Y, 2.15f}},
            {"P3 Salón 305 (Ala Oeste)",   {-43.30f, kFloor3Y, -6.35f}},
            {"P2 Salón 201 (Ala Este)",    {4.20f, kFloor2Y, 2.15f}},
            {"P2 Unión Central",           {-25.50f, kFloor2Y, -2.10f}},
            {"P1 Salón 104 (Ala Oeste)",   {-31.00f, kFloor1Y, -6.35f}},
        };
        std::ofstream csvNav(outP / "experimento_astar_vs_dijkstra.csv");
        csvNav << "origin,astar_nodes,dijkstra_nodes,savings_pct,distance_m,astar_us,dijkstra_us,stair,exit\n";
        for (const auto& o : origins) {
            auto cmp = navSim.navGraph().compareEvacuationRoutes(o.pos);
            float sav = (cmp.dijkstra_result.expanded_nodes > 0)
                        ? 100.0f * (1.0f - static_cast<float>(cmp.astar_result.expanded_nodes) / static_cast<float>(cmp.dijkstra_result.expanded_nodes))
                        : 0.0f;
            csvNav << "\"" << o.label << "\"," << cmp.astar_result.expanded_nodes << "," << cmp.dijkstra_result.expanded_nodes << ","
                   << sav << "," << cmp.astar_result.total_distance_m << "," << cmp.astar_result.compute_time_us << ","
                   << cmp.dijkstra_result.compute_time_us << ",\"" << cmp.astar_result.chosen_stair_name << "\",\""
                   << cmp.astar_result.chosen_exit_name << "\"\n";
            report["astar_vs_dijkstra"].push_back({
                {"origin", o.label}, {"astar_nodes", cmp.astar_result.expanded_nodes},
                {"dijkstra_nodes", cmp.dijkstra_result.expanded_nodes}, {"savings_pct", sav},
                {"distance_m", cmp.astar_result.total_distance_m},
                {"astar_us", cmp.astar_result.compute_time_us}, {"dijkstra_us", cmp.dijkstra_result.compute_time_us},
                {"stair", cmp.astar_result.chosen_stair_name}, {"exit", cmp.astar_result.chosen_exit_name}
            });
        }

        std::ofstream jOut(outP / "experimento_completo_5_escenarios.json");
        jOut << report.dump(2);
        std::cout << "[EXP OK] Datos exportados en: " << ConfigLoader::pathToUtf8(outP.generic_string()) << "\n";
        return 0;
    }

    if (!glfwInit()) {
        std::cerr << "[ERROR] glfwInit fallo.\n";
        return 1;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_SAMPLES, 4);
    if (captureShowcase) {
        glfwWindowHint(GLFW_VISIBLE, GLFW_TRUE);
    } else if (recordDemo) {
        // Ventana sin bordes del tamaño exacto del video (1080p si la pantalla lo permite)
        glfwWindowHint(GLFW_DECORATED, GLFW_FALSE);
        glfwWindowHint(GLFW_RESIZABLE, GLFW_FALSE);
        glfwWindowHint(GLFW_FLOATING, GLFW_TRUE);
    } else {
        glfwWindowHint(GLFW_MAXIMIZED, GLFW_TRUE);
    }

    int initW = 1440;
    int initH = 860;
    if (recordDemo) {
        initW = 1920;
        initH = 1080;
        if (const GLFWvidmode* vm = glfwGetVideoMode(glfwGetPrimaryMonitor())) {
            if (vm->width < initW || vm->height < initH) { initW = 1280; initH = 720; }
        }
    }
    GLFWwindow* window = glfwCreateWindow(
        initW, initH,
        "Gemelo Digital Inteligente UNT — Ciencias Económicas I (C++17 + OpenGL 3.3 Core + GLSL)",
        nullptr, nullptr);
    if (!window) {
        std::cerr << "[ERROR] No se pudo crear ventana OpenGL 3.3 Core.\n";
        glfwTerminate();
        return 1;
    }

    bool isFullscreen = false;
    int windowedX = 80, windowedY = 60, windowedW = initW, windowedH = initH;
    auto toggleFullscreen = [&]() {
        if (!isFullscreen) {
            glfwGetWindowPos(window, &windowedX, &windowedY);
            glfwGetWindowSize(window, &windowedW, &windowedH);
            GLFWmonitor* mon = glfwGetPrimaryMonitor();
            const GLFWvidmode* vm = mon ? glfwGetVideoMode(mon) : nullptr;
            if (mon && vm) {
                glfwSetWindowMonitor(window, mon, 0, 0, vm->width, vm->height, vm->refreshRate);
                isFullscreen = true;
            }
        } else {
            glfwSetWindowMonitor(window, nullptr, windowedX, windowedY, windowedW, windowedH, 0);
            glfwMaximizeWindow(window);
            isFullscreen = false;
        }
    };

    if (recordDemo) glfwSetWindowPos(window, 0, 0);
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);
    glfwSetScrollCallback(window, glfwScrollCallback);

    glewExperimental = GL_TRUE;
    if (glewInit() != GLEW_OK) {
        std::cerr << "[ERROR] glewInit fallo.\n";
        glfwDestroyWindow(window);
        glfwTerminate();
        return 1;
    }
    glEnable(GL_MULTISAMPLE);

    std::cout << "[OpenGL] Renderer: " << glGetString(GL_RENDERER) << "\n";
    std::cout << "[OpenGL] Version:  " << glGetString(GL_VERSION) << "\n";

    // 1. Cargar todos los activos reales verificados de Fase 1 (Campus 3 pisos + 204 pupitres + 5 avatares)
    CampusWorldAssets assets;
    std::string errMsg;
    if (!assets.loadAll(envCfg.workspace_root, true, &errMsg)) {
        std::cerr << "[ERROR] Carga glTF fallo: " << errMsg << "\n";
        glfwDestroyWindow(window);
        glfwTerminate();
        return 1;
    }
    std::cout << "[Activos] Campus tris=" << assets.campus_model.total_triangles
              << ", Pupitres=" << assets.desk_instances.size()
              << ", Avatares=" << assets.avatar_models.size() << "\n";

    // 2. Construir BVH jerárquico exacto sobre el pabellón de 3 pisos
    SceneBVH campusBvh;
    campusBvh.buildFromModel(assets.campus_model);
    std::cout << "[BVH] Nodos construidos: " << campusBvh.nodes().size() << "\n";

    // 3. Inicializar Renderizador OpenGL 3.3 Core + Shaders GLSL propios
    RendererGL renderer;
    std::string shadersDir = ConfigLoader::pathToUtf8((fs::u8path(envCfg.engine_root) / "shaders").generic_string());
    if (!renderer.initialize(shadersDir, assets, &errMsg)) {
        std::cerr << "[ERROR] Inicializacion RendererGL fallo: " << errMsg << "\n";
        glfwDestroyWindow(window);
        glfwTerminate();
        return 1;
    }

    // 4. Inicializar Simulación, Navegación Multicapa, Audio/STT, Orquestador IA Validado, TTS/Visemas, Logger y UI
    SimulationWorld sim;
    sim.initialize(assets, &campusBvh);

    AudioAndSTTEngine stt;
    stt.initialize(envCfg);
    std::cout << "[STT] Whisper.cpp local cargado: " << (stt.whisperModelLoaded() ? "SI (ggml-base.bin)" : "NO (Modo Consola)") << "\n";

    AIOrchestratorAndValidator ai;

    TTSAndVisemeEngine tts;
    tts.initialize(envCfg);

    MetricsLogger logger;
    logger.setOutputDirectory(ConfigLoader::pathToUtf8((fs::u8path(envCfg.engine_root) / "logs").generic_string()));

    TechnicalDebugUI ui;
    ui.initialize(window, envCfg.engine_root);

    CameraSystem         camera;
    DebugVisFlags        debugFlags;
    RayPickHit           lastPick;
    VertexPipelineReport vertexReport;
    int                  selectedObstacleIdx = 0;
    GizmoMode            gizmoMode           = GizmoMode::Translate;
    int                  draggingGizmoAxis   = -1;

    // Inicializar reporte matemático de vértice por defecto sobre el Salón 301 (POOL-17)
    if (!assets.campus_model.nodes.empty()) {
        const auto& sn = assets.campus_model.nodes[0];
        const auto& pr = assets.campus_model.meshes[sn.mesh_index].primitives[0];
        if (!pr.vertices.empty()) {
            vertexReport = CameraSystem::evaluateVertexPipeline(
                pr.vertices[0].position, sn.world_matrix,
                camera.viewMatrix(), camera.projectionMatrix(static_cast<float>(initW) / initH),
                glm::ivec4(0, 0, initW, initH));
            vertexReport.source_label = sn.name;
            vertexReport.vertex_index = 0;
            vertexReport.triangle_index = 0;
        }
    }

    // ========================================================================
    // MODO AUTOMÁTICO DE VERIFICACIÓN VISUAL Y CAPTURA REAL DE FRAMEBUFFER GL
    // ========================================================================
    if (captureShowcase) {
        std::error_code scEc;
        fs::path outDirPath = fs::u8path(showcaseDir);
        fs::create_directories(outDirPath, scEc);
        if (scEc && outDirPath.is_relative()) {
            outDirPath = fs::u8path(envCfg.engine_root) / outDirPath;
            scEc.clear();
            fs::create_directories(outDirPath, scEc);
        }
        int fbw = initW, fbh = initH;
        glfwGetFramebufferSize(window, &fbw, &fbh);
        glm::ivec4 vp(0, 0, fbw, fbh);

        while (glGetError() != GL_NO_ERROR) {} // Limpiar cualquier flag previo del loader GLEW
        int totalGlErrors = 0;

        auto renderAndSave = [&](const std::string& filename, bool withUI) {
            for (int pass = 0; pass < (withUI ? 2 : 1); ++pass) {
                glfwPollEvents();
                renderer.renderFrame(vp, camera, assets, campusBvh, sim.navGraph(),
                                     sim.agents(), sim.animators(), sim.obstacles(),
                                     debugFlags, lastPick, selectedObstacleIdx, gizmoMode, 1.5f);
                if (withUI) {
                    ui.beginFrame();
                    ui.renderDashboard(envCfg, assets, camera, renderer, sim, stt, ai, tts, logger,
                                       debugFlags, vertexReport, lastPick, selectedObstacleIdx, gizmoMode, 60.0f);
                    ui.endFrame();
                }
            }
            glFinish();
            GLenum err = glGetError();
            if (err != GL_NO_ERROR) {
                std::cerr << "[OpenGL WARN] Error GL 0x" << std::hex << err << std::dec << " en " << filename << "\n";
                ++totalGlErrors;
            }
            std::string fullP = ConfigLoader::pathToUtf8((outDirPath / filename).generic_string());
            RendererGL::saveFramebufferPNG(fbw, fbh, fullP);
            glfwSwapBuffers(window);
            std::cout << "[Showcase] Capturado: " << fullP << " (GL_ERR=" << err << ")\n";
        };

        // Toma 1: Vista aérea panorámica del pabellón conectado de 3 pisos (89.5m) en Día Normal + sombras PCF
        sim.applyScenarioPreset(ScenarioPreset::NormalExploration);
        renderer.setLightingPreset(LightingPreset::DayNormal, sim.obstacles());
        debugFlags = DebugVisFlags{};
        debugFlags.show_nav_graph    = false;
        debugFlags.show_active_paths = false;
        camera.teleportPreset(8);
        for (int s = 0; s < 25; ++s) sim.stepFixed(kFixedTimestepSec, glm::vec2(0.0f), false, &renderer);
        renderAndSave("01_campus_unt_3_pisos_vista_aerea.png", false);

        // Toma 2: Primer plano de Omar y Abdías en Piso 3 con Skinning de 27 huesos + Visema vocal AA activo
        EngineEnvConfig showcaseLocalCfg = envCfg;
        showcaseLocalCfg.offline_mode = true; // No consumir saldo de ElevenLabs/Gemini durante captura sintética automatizada
        camera.setMode(CameraMode::Free);
        camera.position() = glm::vec3(5.65f, 8.48f, -0.85f);
        camera.yawRad()   = 0.88f;
        camera.pitchRad() = -0.06f;
        tts.speakSpanish("Alerta en el tercer piso, iniciando evacuacion ordenada hacia la escalera central.", 0,
                         sim.agents()[0].position + glm::vec3(0.0f, 1.58f, 0.0f), &showcaseLocalCfg);
        sim.agents()[0].morph_weights[static_cast<int>(VisemeId::AA)] = 0.88f;
        renderAndSave("02_avatares_skinning_y_lipsync_visemas.png", false);
        tts.cancelPlayback();

        // Toma 3: Interior Salón KIRI 201 con pupitres instanciados por GPU (`glDrawElementsInstanced`) + Normal Mapping TBN
        camera.teleportPreset(4);
        camera.position() = glm::vec3(-2.35f, 5.38f, 1.85f);
        camera.yawRad()   = -2.05f;
        camera.pitchRad() = -0.14f;
        renderAndSave("03_aula_kiri_204_pupitres_instancing_pbr.png", false);

        // Toma 4: Pipeline matemático completo + BVH + Grafo Multicapa + Normales/Tangentes + Ray Picking + UI Técnica
        camera.teleportPreset(2);
        debugFlags.show_nav_graph    = true;
        debugFlags.show_active_paths = true;
        debugFlags.show_bvh          = true;
        debugFlags.bvh_max_depth     = 5;
        debugFlags.show_normals      = true;
        debugFlags.show_tangents     = true;
        debugFlags.show_skeleton_bones = true;
        ui.requestSelectTab(0);
        {
            glm::vec3 ro, rd; glm::mat4 invPV;
            CameraSystem::screenPointToWorldRay(fbw * 0.62f, fbh * 0.48f, vp,
                                                camera.viewMatrix(), camera.projectionMatrix(static_cast<float>(fbw)/fbh),
                                                ro, rd, invPV);
            lastPick = SceneBVH::pickScene(ro, rd, invPV, assets, campusBvh, sim.agents(), sim.obstacles());
            if (lastPick.hit) {
                vertexReport = CameraSystem::evaluateVertexPipeline(
                    lastPick.p_local_vertex, lastPick.model_matrix,
                    camera.viewMatrix(), camera.projectionMatrix(static_cast<float>(fbw)/fbh), vp);
                vertexReport.source_label   = lastPick.object_name;
                vertexReport.vertex_index   = lastPick.nearest_vert_idx;
                vertexReport.triangle_index = lastPick.triangle_index;
            }
        }
        renderAndSave("04_inspector_pipeline_bvh_grafo_y_ui.png", true);

        // Toma 5: Modo Luces de Emergencia (puntuales + spotlights con atenuación física) tras comando oficial #4
        lastPick = RayPickHit{};
        debugFlags = DebugVisFlags{};
        debugFlags.show_nav_graph         = false;
        debugFlags.show_active_paths      = false;
        debugFlags.show_colliders_hazards = false;
        sim.setControlledAvatar(2, false);
        auto turnLights = ai.processUserTurn(
            "Apaga las luces principales, activa las de emergencia y compara la visibilidad",
            0.99f, 3.8, "Showcase_Local", "Docente", "Limpio", 2, showcaseLocalCfg, sim, &renderer);
        tts.speakSpanish(turnLights.grounded_response_text, 2,
                         sim.agents()[2].position + glm::vec3(0.0f, 1.58f, 0.0f), &showcaseLocalCfg);
        for (int u = 0; u < 18; ++u) tts.update(kFixedTimestepSec, sim.agents(), &showcaseLocalCfg);
        turnLights.tts_backend                = tts.lastBackendUsed();
        turnLights.measured_lipsync_offset_ms = tts.measuredAudioVisemeDesfaseMs();
        logger.recordMultimodalTurn(turnLights);
        camera.position() = glm::vec3(4.5f, 5.25f, -2.1f);
        camera.yawRad()   = -1.57f;
        camera.pitchRad() = -0.05f;
        ui.requestSelectTab(4); // Mostrar pestaña 5 (Voz/LipSync + Whisper + Visemas + Español UTF-8)
        renderAndSave("05_modo_luces_emergencia_spotlights.png", true);
        tts.cancelPlayback();
        sim.setControlledAvatar(0, false);

        // Toma 6: Escenario Incendio Activo + Humo Volumétrico GLSL sin bordes + Gizmo 3D + Recálculo A* por Escalera Central
        sim.applyScenarioPreset(ScenarioPreset::FireWithVisibilityLoss);
        renderer.setLightingPreset(LightingPreset::FireAndSmoke, sim.obstacles());
        for (int s = 0; s < 55; ++s) sim.stepFixed(kFixedTimestepSec, glm::vec2(0.0f), false, &renderer);
        camera.position() = glm::vec3(1.65f, 9.05f, -3.55f);
        camera.yawRad()   = -1.30f;
        camera.pitchRad() = -0.14f;
        selectedObstacleIdx = 0;
        gizmoMode = GizmoMode::Translate;
        debugFlags.show_nav_graph        = true;
        debugFlags.show_active_paths     = true;
        debugFlags.show_colliders_hazards= true;
        ui.requestSelectTab(3); // Mostrar pestaña 4 (Sim/Rutas + Tabla FSM + Costos Escaleras)
        renderAndSave("06_incendio_humo_glsl_y_recalculo_astar.png", true);

        // Toma 7 QA adicional: Pestaña 6 abierta mostrando Matriz de Confusión 11x11 + Evaluador .WAV + 3 Aportes Originales
        ui.requestSelectTab(5);
        renderAndSave("07_pestana6_matriz_confusion_11x11.png", true);

        // Exportar CSV/JSON completos de evidencia cuantitativa (instancia limpia por caso para reproducibilidad exacta)
        STTBenchmarkSummary benchSum;
        auto suite = AudioAndSTTEngine::buildStandardEvaluationSuite();
        benchSum.total_cases = static_cast<int>(suite.size());
        AIOrchestratorAndValidator bAI;
        double latSum = 0.0;
        for (const auto& tc : suite) {
            SimulationWorld bSim;
            bSim.initialize(assets, nullptr);
            auto r = bAI.processUserTurn(tc.spoken_utterance, 0.96f, 4.5, "Offline_Local",
                                         tc.speaker_id, tc.noise_condition, 0, showcaseLocalCfg, bSim, nullptr);
            benchSum.confusion_matrix[static_cast<int>(tc.expected_intent)][static_cast<int>(r.primary_intent)]++;
            if (r.primary_intent == tc.expected_intent) benchSum.correct_intents++;
            if (tc.expected_intent == IntentType::Rechazado) {
                benchSum.expected_rejections++;
                if (!r.validation_passed) benchSum.true_rejections++;
            }
            latSum += r.end_to_action_latency_ms;
        }
        benchSum.intent_success_rate  = static_cast<float>(benchSum.correct_intents) / std::max(1, benchSum.total_cases);
        benchSum.safe_rejection_rate  = static_cast<float>(benchSum.true_rejections) / std::max(1, benchSum.expected_rejections);
        benchSum.avg_end_to_action_ms = latSum / std::max(1, benchSum.total_cases);

        logger.recordSimulationSnapshot(sim.buildMetricsSnapshot(60.0f, renderer.computeEffectiveVisibilityMeters(camera.position(), sim.obstacles()), 85.6f));
        logger.exportSimulationCSV();
        logger.exportAgentRoutesCSV(sim.agents());
        logger.exportMultimodalTurnsCSV();
        logger.exportFullExperimentJSON(benchSum, vertexReport);

        ui.shutdown();
        tts.shutdown();
        stt.shutdown();
        renderer.shutdown();
        glfwDestroyWindow(window);
        glfwTerminate();
        return (totalGlErrors == 0) ? 0 : 2;
    }

    // ========================================================================
    // MODO RETRATO: primer plano de la boca de un avatar con cada visema al 100 % (revisar blend shapes)
    // ========================================================================
    if (portraitMode) {
        std::error_code pEc;
        fs::path pDir = fs::u8path(portraitDir);
        fs::create_directories(pDir, pEc);
        int fbw = initW, fbh = initH;
        glfwGetFramebufferSize(window, &fbw, &fbh);
        const glm::ivec4 vp(0, 0, fbw, fbh);
        sim.applyScenarioPreset(ScenarioPreset::NormalExploration);
        renderer.setLightingPreset(LightingPreset::DayNormal, sim.obstacles());
        debugFlags = DebugVisFlags{};
        debugFlags.show_nav_graph = debugFlags.show_active_paths = debugFlags.show_colliders_hazards = false;
        for (int s = 0; s < 40; ++s) sim.stepFixed(kFixedTimestepSec, glm::vec2(0.0f), false, &renderer);
        const int av = std::clamp(portraitAvatar, 0, static_cast<int>(sim.agents().size()) - 1);
        AgentRuntime& ag = sim.agents()[static_cast<size_t>(av)];
        camera.fovDeg() = 28.0f;
        camera.focusInspectionOn(ag.position + glm::vec3(0.0f, 1.53f, 0.0f), 0.42f);
        camera.yawRad()   = ag.yaw_rad;
        camera.pitchRad() = -0.04f;
        const char* names[8] = {"0_reposo", "1_AA", "2_E", "3_I", "4_O", "5_U", "6_FF", "7_PP"};
        for (int v = 0; v < 8; ++v) {
            for (int pass = 0; pass < 2; ++pass) {
                ag.morph_weights.fill(0.0f);
                if (v > 0) ag.morph_weights[static_cast<size_t>(v)] = 1.0f;
                renderer.renderFrame(vp, camera, assets, campusBvh, sim.navGraph(), sim.agents(), sim.animators(),
                                     sim.obstacles(), debugFlags, lastPick, selectedObstacleIdx, gizmoMode, 1.0f);
                glFinish();
                if (pass == 1) {
                    RendererGL::saveFramebufferPNG(fbw, fbh, ConfigLoader::pathToUtf8((pDir / (std::string(names[v]) + ".png")).generic_string()));
                }
                glfwSwapBuffers(window);
            }
        }
        std::cout << "[RETRATO] " << ag.name << " -> " << ConfigLoader::pathToUtf8(pDir.generic_string()) << "\n";
        ui.shutdown(); tts.shutdown(); stt.shutdown(); renderer.shutdown();
        glfwDestroyWindow(window);
        glfwTerminate();
        return 0;
    }

    // ========================================================================
    // MODO GRABACIÓN DE DEMO: recorrido guionado -> .mp4 (30 FPS + voz TTS sincronizada con los labios)
    // ========================================================================
    if (recordDemo) {
        DemoRecorderContext demoCtx{window, envCfg, assets, campusBvh, renderer, sim, stt, ai, tts, logger, ui,
                                    camera, debugFlags, vertexReport, lastPick, selectedObstacleIdx, gizmoMode};
        const int demoRc = runDemoRecording(demoCtx, demoOutPath, demoNarrationDir);
        ui.shutdown();
        tts.shutdown();
        stt.shutdown();
        renderer.shutdown();
        glfwDestroyWindow(window);
        glfwTerminate();
        return demoRc;
    }

    // ========================================================================
    // MODO BENCHMARK: el mismo bucle de la aplicación (simulación + render + HUD) con 5, 20 y 30 agentes.
    // Mide el tiempo real entre cuadros: FPS promedio, 1 % low (promedio del 1 % de cuadros más lentos),
    // ms/frame promedio y p99, y el costo de CPU del paso de simulación.
    // ========================================================================
    if (runBenchmark) {
        fs::path bOut = fs::u8path(benchOutDir);
        if (bOut.is_relative()) bOut = fs::u8path(envCfg.engine_root) / bOut;
        std::error_code bEc;
        fs::create_directories(bOut, bEc);
        const std::string gpuName = reinterpret_cast<const char*>(glGetString(GL_RENDERER));
        std::ofstream bCsv(bOut / "rendimiento_fps_agentes.csv");
        bCsv << "prueba,agentes,vsync,cuadros,resolucion,gpu,fps_promedio,fps_1pct_low,ms_promedio,ms_p99,ms_max,ms_simulacion_cpu\n";

        struct BenchPhase { const char* label; int extra; bool vsync; };
        const BenchPhase phases[4] = {
            {"5 agentes con VSync", 0,  true},
            {"5 agentes",           0,  false},
            {"20 agentes",          15, false},
            {"30 agentes",          25, false},
        };
        constexpr int kWarmFrames = 120, kMeasureFrames = 1500;
        for (const auto& ph : phases) {
            if (glfwWindowShouldClose(window)) break;
            sim.params().extra_evacuees_count         = ph.extra;
            sim.params().enable_moving_hazard_in_evac = ph.extra > 0;
            sim.applyScenarioPreset(ScenarioPreset::MassEvacuationCongestion, 2026u);
            renderer.setLightingPreset(LightingPreset::DayNormal, sim.obstacles());
            debugFlags = DebugVisFlags{};
            camera.teleportPreset(8);
            glfwSwapInterval(ph.vsync ? 1 : 0);

            std::vector<double> frameMs, simMs;
            frameMs.reserve(kMeasureFrames);
            simMs.reserve(kMeasureFrames);
            double prevT = glfwGetTime();
            int fbw = 1, fbh = 1;
            for (int f = 0; f < kWarmFrames + kMeasureFrames && !glfwWindowShouldClose(window); ++f) {
                glfwPollEvents();
                const double now = glfwGetTime();
                const float  dtF = static_cast<float>(now - prevT);
                if (f >= kWarmFrames) frameMs.push_back((now - prevT) * 1000.0);
                prevT = now;
                glfwGetFramebufferSize(window, &fbw, &fbh);
                const glm::ivec4 vp(0, 0, fbw, fbh);

                const double s0 = glfwGetTime();
                sim.updateRealTime(dtF, glm::vec2(0.0f), false, &renderer);
                if (f >= kWarmFrames) simMs.push_back((glfwGetTime() - s0) * 1000.0);

                renderer.renderFrame(vp, camera, assets, campusBvh, sim.navGraph(),
                                     sim.agents(), sim.animators(), sim.obstacles(),
                                     debugFlags, lastPick, selectedObstacleIdx, gizmoMode, static_cast<float>(now));
                ui.beginFrame();
                ui.renderDashboard(envCfg, assets, camera, renderer, sim, stt, ai, tts, logger,
                                   debugFlags, vertexReport, lastPick, selectedObstacleIdx, gizmoMode,
                                   (dtF > 1e-5f) ? 1.0f / dtF : 60.0f);
                ui.endFrame();
                glfwSwapBuffers(window);
            }
            if (frameMs.empty()) continue;
            std::vector<double> sorted = frameMs;
            std::sort(sorted.begin(), sorted.end());
            const double mean = std::accumulate(sorted.begin(), sorted.end(), 0.0) / sorted.size();
            const size_t n1 = std::max<size_t>(1, sorted.size() / 100);
            const double worst1 = std::accumulate(sorted.end() - n1, sorted.end(), 0.0) / n1;
            const double p99 = sorted[std::min(sorted.size() - 1, static_cast<size_t>(0.99 * sorted.size()))];
            const double simMean = std::accumulate(simMs.begin(), simMs.end(), 0.0) / std::max<size_t>(1, simMs.size());
            bCsv << "\"" << ph.label << "\"," << sim.agents().size() << "," << (ph.vsync ? 1 : 0) << "," << sorted.size() << ","
                 << fbw << "x" << fbh << ",\"" << gpuName << "\"," << 1000.0 / mean << "," << 1000.0 / worst1 << ","
                 << mean << "," << p99 << "," << sorted.back() << "," << simMean << "\n";
            std::cout << "[BENCH] " << ph.label << ": " << 1000.0 / mean << " FPS, 1% low " << 1000.0 / worst1
                      << " FPS, " << mean << " ms/frame (p99 " << p99 << " ms), sim " << simMean << " ms\n";
        }
        bCsv.close();
        std::cout << "[BENCH OK] " << ConfigLoader::pathToUtf8((bOut / "rendimiento_fps_agentes.csv").generic_string()) << "\n";
        ui.shutdown();
        tts.shutdown();
        stt.shutdown();
        renderer.shutdown();
        glfwDestroyWindow(window);
        glfwTerminate();
        return 0;
    }

    // ========================================================================
    // BUCLE INTERACTIVO EN TIEMPO REAL (TIMESTEP FIJO DESACOPLADO DE FPS)
    // ========================================================================
    double prevTime = glfwGetTime();
    double prevMouseX = 0.0, prevMouseY = 0.0;
    glfwGetCursorPos(window, &prevMouseX, &prevMouseY);
    bool prevLeftBtn = false;
    glm::vec3 freeCamVel(0.0f); // velocidad suavizada de la cámara Libre (m/s)
    HotkeyEdgeDetector hotkeyEdges;
    double metricSampleTimer = 0.0;

    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();
        double now = glfwGetTime();
        float dt = static_cast<float>(now - prevTime);
        prevTime = now;
        float fps = (dt > 1e-5f) ? (1.0f / dt) : 60.0f;

        int fbw = 1, fbh = 1;
        glfwGetFramebufferSize(window, &fbw, &fbh);
        glm::ivec4 viewport(0, 0, fbw, fbh);
        float aspect = static_cast<float>(fbw) / static_cast<float>(std::max(1, fbh));

        double mx = 0.0, my = 0.0;
        glfwGetCursorPos(window, &mx, &my);
        float dx = static_cast<float>(mx - prevMouseX);
        float dy = static_cast<float>(my - prevMouseY);
        prevMouseX = mx;
        prevMouseY = my;

        // 1a. Verificar si terminó un turno de voz por micrófono (VAD) -> lanzar Whisper asíncrono sin bloquear OpenGL
        std::vector<int16_t> finishedVoicePCM;
        if (!stt.isTranscribingAsync() && stt.pollMicAndDetectTurnEnd(finishedVoicePCM)) {
            stt.submitAsyncTranscription(std::move(finishedVoicePCM), envCfg);
        }

        // 1b. Recoger transcripción asíncrona de Whisper cuando el hilo trabajador haya finalizado (sin bloquear 60 FPS)
        STTRecognitionResult asyncSttRes;
        if (stt.pollAsyncTranscriptionResult(asyncSttRes)) {
            if (asyncSttRes.silence_or_noise) {
                stt.setLastMicStatus("Turno finalizado: silencio o ruido sin voz clara.");
            } else if (!asyncSttRes.text.empty()) {
                int avIdx = sim.controlledAvatarIndex();
                if (envCfg.canUseRemoteAI()) {
                    ai.submitAsyncTurn(asyncSttRes.text, asyncSttRes.confidence, asyncSttRes.latency_ms,
                                       asyncSttRes.backend_used, "Mic_Usuario", "Ambiente_Real",
                                       avIdx, envCfg, sim, &renderer);
                } else {
                    auto rec = ai.processUserTurn(asyncSttRes.text, asyncSttRes.confidence, asyncSttRes.latency_ms,
                                                  asyncSttRes.backend_used, "Mic_Usuario", "Ambiente_Real",
                                                  avIdx, envCfg, sim, &renderer);
                    tts.speakSpanishAsync(rec.grounded_response_text, avIdx,
                                          sim.agents()[avIdx].position + glm::vec3(0.0f, 1.58f, 0.0f), &envCfg);
                    rec.tts_backend = tts.lastBackendUsed();
                    rec.measured_lipsync_offset_ms = tts.measuredAudioVisemeDesfaseMs();
                    logger.recordMultimodalTurn(rec);
                }
                stt.setLastMicStatus("Voz transcrita en " + std::to_string(static_cast<int>(asyncSttRes.latency_ms)) + " ms.");
            } else {
                stt.setLastMicStatus("No se reconoció comando audible; intente nuevamente o use el cuadro de texto.");
            }
        }

        // 2. Entrada de ratón y teclado (con debounce por flanco ascendente en 1-9, 0, F12, Tab y F11)
        glm::vec2 manualAvatarMoveXZ(0.0f);
        bool manualSprint = (glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS);
        bool requestF12Capture = hotkeyEdges.consumeRisingEdge(10, glfwGetKey(window, GLFW_KEY_F12) == GLFW_PRESS);
        bool requestF11 = hotkeyEdges.consumeRisingEdge(12, glfwGetKey(window, GLFW_KEY_F11) == GLFW_PRESS);
        if (requestF11 || ui.consumeFullscreenToggleRequest()) {
            toggleFullscreen();
        }
        ui.setFullscreenState(isFullscreen);

        if (!ui.wantsCaptureKeyboard()) {
            if (hotkeyEdges.consumeRisingEdge(11, glfwGetKey(window, GLFW_KEY_TAB) == GLFW_PRESS)) {
                ui.toggleDrawer();
            }
            for (int k = 0; k < 9; ++k) {
                bool down = (glfwGetKey(window, GLFW_KEY_1 + k) == GLFW_PRESS);
                if (hotkeyEdges.consumeRisingEdge(static_cast<size_t>(k), down)) {
                    camera.teleportPreset(k);
                    freeCamVel = glm::vec3(0.0f);
                }
            }
            if (hotkeyEdges.consumeRisingEdge(9, glfwGetKey(window, GLFW_KEY_0) == GLFW_PRESS)) {
                camera.teleportPreset(9);
                freeCamVel = glm::vec3(0.0f);
            }
            if (camera.mode() != CameraMode::Free) freeCamVel = glm::vec3(0.0f);

            float fwd = 0.0f, str = 0.0f, up = 0.0f;
            if (glfwGetKey(window, GLFW_KEY_W) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_UP) == GLFW_PRESS)    fwd += 1.0f;
            if (glfwGetKey(window, GLFW_KEY_S) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_DOWN) == GLFW_PRESS)  fwd -= 1.0f;
            if (glfwGetKey(window, GLFW_KEY_D) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_RIGHT) == GLFW_PRESS) str += 1.0f;
            if (glfwGetKey(window, GLFW_KEY_A) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_LEFT) == GLFW_PRESS)  str -= 1.0f;
            if (glfwGetKey(window, GLFW_KEY_SPACE) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_E) == GLFW_PRESS) up  += 1.0f;
            if (glfwGetKey(window, GLFW_KEY_Q) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_C) == GLFW_PRESS)     up  -= 1.0f;

            int ctrlIdx = sim.controlledAvatarIndex();
            if (ctrlIdx >= 0 && ctrlIdx < static_cast<int>(sim.agents().size()) && sim.agents()[ctrlIdx].manual_control) {
                glm::vec3 cf = camera.forwardVector();
                glm::vec3 cr = camera.rightVector();
                glm::vec2 f2 = glm::normalize(glm::vec2(cf.x, cf.z) + glm::vec2(1e-6f));
                glm::vec2 r2 = glm::normalize(glm::vec2(cr.x, cr.z) + glm::vec2(1e-6f));
                manualAvatarMoveXZ = f2 * fwd + r2 * str;
            } else if (camera.mode() == CameraMode::Free) {
                const float camDt = std::min(dt, 0.05f); // un tirón de FPS no teletransporta la cámara
                float camSpd = manualSprint ? 11.0f : (camera.walkGravityMode() ? 4.3f : 7.5f);
                // Entrada normalizada: en diagonal ya no avanza un 41 % más rápido
                glm::vec2 in(str, fwd);
                if (glm::length(in) > 1.0f) in = glm::normalize(in);

                glm::vec3 targetVel(0.0f);
                if (camera.walkGravityMode()) {
                    float sY = std::sin(camera.yawRad()), cY = std::cos(camera.yawRad());
                    targetVel = glm::vec3((-sY * in.y + cY * in.x) * camSpd, 0.0f, (-cY * in.y - sY * in.x) * camSpd);
                } else {
                    targetVel = (camera.forwardVector() * in.y + camera.rightVector() * in.x) * camSpd +
                                glm::vec3(0.0f, up * camSpd, 0.0f);
                }
                // Aceleración y frenado suaves (antes la velocidad saltaba de 0 a máxima en un cuadro)
                const float response = (glm::length(targetVel) > 1e-3f) ? 10.0f : 14.0f;
                freeCamVel = glm::mix(freeCamVel, targetVel, 1.0f - std::exp(-camDt * response));

                if (camera.walkGravityMode()) {
                    glm::vec3 foot = camera.position() - glm::vec3(0.0f, 1.68f, 0.0f);
                    // Collide-and-slide: desliza a lo largo de muros en vez de trabarse por eje
                    glm::vec2 applied = campusBvh.slideMoveXZ(foot, glm::vec2(freeCamVel.x, freeCamVel.z) * camDt, 0.30f);
                    camera.position().x += applied.x;
                    camera.position().z += applied.y;
                    // Si un muro frenó el avance, la velocidad acumulada se ajusta a lo que realmente se movió
                    if (camDt > 1e-5f) {
                        const glm::vec2 realVel = applied / camDt;
                        if (glm::length(realVel) < glm::length(glm::vec2(freeCamVel.x, freeCamVel.z))) {
                            freeCamVel.x = realVel.x;
                            freeCamVel.z = realVel.y;
                        }
                    }
                    float floorY = foot.y;
                    if (campusBvh.sampleWalkableHeight(camera.position(), foot.y, floorY)) {
                        camera.position().y = glm::mix(camera.position().y, floorY + 1.68f, std::min(1.0f, camDt * 14.0f));
                    }
                } else {
                    camera.position() += freeCamVel * camDt;
                }
            } else if (camera.mode() == CameraMode::Cenital) {
                float panSpd = manualSprint ? 28.0f : 14.0f;
                camera.panCenital(str * panSpd * dt, -fwd * panSpd * dt, 0.0f);
            }
        } else {
            freeCamVel = glm::vec3(0.0f); // escribiendo en la UI: la cámara se detiene
            hotkeyEdges.syncStateWithoutFiring(11, glfwGetKey(window, GLFW_KEY_TAB) == GLFW_PRESS);
            for (int k = 0; k < 9; ++k) {
                hotkeyEdges.syncStateWithoutFiring(static_cast<size_t>(k), glfwGetKey(window, GLFW_KEY_1 + k) == GLFW_PRESS);
            }
            hotkeyEdges.syncStateWithoutFiring(9, glfwGetKey(window, GLFW_KEY_0) == GLFW_PRESS);
        }

        if (!ui.wantsCaptureMouse()) {
            if (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS) {
                if (camera.mode() == CameraMode::Orbital || camera.mode() == CameraMode::Inspection) {
                    camera.orbitDrag(dx, dy, g_ScrollDelta);
                } else if (camera.mode() == CameraMode::Cenital) {
                    camera.panCenital(-dx * 0.06f, -dy * 0.06f, g_ScrollDelta);
                } else {
                    camera.lookDrag(dx, dy);
                }
            } else if (std::fabs(g_ScrollDelta) > 1e-4f) {
                if (camera.mode() == CameraMode::Orbital || camera.mode() == CameraMode::Inspection) {
                    camera.orbitDrag(0.0f, 0.0f, g_ScrollDelta);
                } else if (camera.mode() == CameraMode::Cenital) {
                    camera.panCenital(0.0f, 0.0f, g_ScrollDelta);
                }
            }

            bool leftNow = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS);
            glm::mat4 V = camera.viewMatrix();
            glm::mat4 P = camera.projectionMatrix(aspect);

            if (leftNow && !prevLeftBtn) {
                glm::vec3 ro, rd; glm::mat4 invPV;
                CameraSystem::screenPointToWorldRay(static_cast<float>(mx), static_cast<float>(my), viewport, V, P, ro, rd, invPV);

                // Primero probar si agarró un eje del Gizmo TRS del obstáculo seleccionado
                draggingGizmoAxis = -1;
                if (selectedObstacleIdx >= 0 && selectedObstacleIdx < static_cast<int>(sim.obstacles().size()) &&
                    sim.obstacles()[selectedObstacleIdx].active && gizmoMode != GizmoMode::None) {
                    draggingGizmoAxis = camera.pickGizmoAxis(
                        ro, rd, sim.obstacles()[selectedObstacleIdx].position + glm::vec3(0.0f, 0.6f, 0.0f), gizmoMode);
                }

                if (draggingGizmoAxis < 0) {
                    lastPick = SceneBVH::pickScene(ro, rd, invPV, assets, campusBvh, sim.agents(), sim.obstacles());
                    if (lastPick.hit) {
                        if (lastPick.kind == PickTargetKind::DynamicObstacle) {
                            selectedObstacleIdx = lastPick.object_id;
                        }
                        vertexReport = CameraSystem::evaluateVertexPipeline(
                            lastPick.p_local_vertex, lastPick.model_matrix, V, P, viewport,
                            renderer.userClipPlane(), debugFlags.enable_user_clip_plane);
                        vertexReport.source_label   = lastPick.object_name;
                        vertexReport.vertex_index   = lastPick.nearest_vert_idx;
                        vertexReport.triangle_index = lastPick.triangle_index;
                        vertexReport.barycentric    = lastPick.barycentric;
                    }
                }
            } else if (leftNow && draggingGizmoAxis >= 0 &&
                       selectedObstacleIdx >= 0 && selectedObstacleIdx < static_cast<int>(sim.obstacles().size())) {
                camera.applyGizmoDrag(sim.obstacles()[selectedObstacleIdx], gizmoMode, draggingGizmoAxis, dx, dy, viewport, V, P);
                sim.notifyObstaclesChanged();
            } else if (!leftNow) {
                draggingGizmoAxis = -1;
            }
            prevLeftBtn = leftNow;
        }
        g_ScrollDelta = 0.0f;

        // 3. Actualizar simulación con timestep fijo + cámara de seguimiento + oyente 3D OpenAL + visemas TTS
        sim.updateRealTime(dt, manualAvatarMoveXZ, manualSprint, &renderer);
        int ctrlIdx = sim.controlledAvatarIndex();
        if (ctrlIdx >= 0 && ctrlIdx < static_cast<int>(sim.agents().size())) {
            camera.updateFollowAvatar(sim.agents()[ctrlIdx], dt);
        }
        tts.updateListener(camera.position(), camera.forwardVector());
        tts.update(dt, sim.agents(), &envCfg);
        if (tts.isSpeaking()) {
            logger.updateLatestTurnTtsMetrics(tts.lastBackendUsed(), tts.measuredAudioVisemeDesfaseMs());
        }

        // Re-evaluar inspector matemático en vivo cuando la cámara, un obstáculo (Gizmo TRS) o el avatar seleccionado se mueve
        if (lastPick.hit) {
            if (lastPick.kind == PickTargetKind::DynamicObstacle &&
                lastPick.object_id >= 0 && lastPick.object_id < static_cast<int>(sim.obstacles().size())) {
                const auto& ob = sim.obstacles()[lastPick.object_id];
                glm::mat4 baseM = ob.computeModelMatrix();
                if (ob.custom_mesh_idx >= 0 && ob.custom_mesh_idx < static_cast<int>(assets.imported_props.size())) {
                    const auto& extM = assets.imported_props[ob.custom_mesh_idx];
                    for (const auto& nd : extM.nodes) {
                        if (nd.mesh_index == lastPick.mesh_index) {
                            baseM = baseM * nd.world_matrix;
                            break;
                        }
                    }
                }
                lastPick.model_matrix = baseM;
                lastPick.p_world_hit  = glm::vec3(lastPick.model_matrix * glm::vec4(lastPick.p_local_hit, 1.0f));
            } else if (lastPick.kind == PickTargetKind::Avatar &&
                       lastPick.object_id >= 0 && lastPick.object_id < static_cast<int>(sim.agents().size())) {
                const auto& ag = sim.agents()[lastPick.object_id];
                glm::mat4 baseM = glm::translate(glm::mat4(1.0f), ag.position) *
                                  glm::rotate(glm::mat4(1.0f), ag.yaw_rad, glm::vec3(0.0f, 1.0f, 0.0f));
                if (ag.is_main_team_avatar && ag.avatar_asset_index >= 0 && ag.avatar_asset_index < static_cast<int>(assets.avatar_models.size())) {
                    const auto& avM = assets.avatar_models[ag.avatar_asset_index];
                    for (const auto& nd : avM.nodes) {
                        if (nd.mesh_index == lastPick.mesh_index) {
                            baseM = baseM * nd.world_matrix;
                            break;
                        }
                    }
                }
                lastPick.model_matrix = baseM;
                lastPick.p_world_hit  = glm::vec3(lastPick.model_matrix * glm::vec4(lastPick.p_local_hit, 1.0f));
            }
            vertexReport = CameraSystem::evaluateVertexPipeline(
                lastPick.p_local_vertex, lastPick.model_matrix,
                camera.viewMatrix(), camera.projectionMatrix(aspect), viewport,
                renderer.userClipPlane(), debugFlags.enable_user_clip_plane);
            vertexReport.source_label   = lastPick.object_name;
            vertexReport.vertex_index   = lastPick.nearest_vert_idx;
            vertexReport.triangle_index = lastPick.triangle_index;
            vertexReport.barycentric    = lastPick.barycentric;
        }

        metricSampleTimer += dt;
        if (metricSampleTimer >= 2.0) {
            metricSampleTimer = 0.0;
            float visNow = renderer.computeEffectiveVisibilityMeters(camera.position(), sim.obstacles());
            logger.recordSimulationSnapshot(sim.buildMetricsSnapshot(fps, visNow, 85.6f));
        }

        // 4. Renderizado OpenGL 3.3 Core + Interfaz Técnica Dear ImGui
        renderer.renderFrame(viewport, camera, assets, campusBvh, sim.navGraph(),
                             sim.agents(), sim.animators(), sim.obstacles(),
                             debugFlags, lastPick, selectedObstacleIdx, gizmoMode,
                             static_cast<float>(now));

        ui.beginFrame();
        ui.renderDashboard(envCfg, assets, camera, renderer, sim, stt, ai, tts, logger,
                           debugFlags, vertexReport, lastPick, selectedObstacleIdx, gizmoMode, fps);
        ui.endFrame();

        if (requestF12Capture) {
            glFinish();
            fs::path logsDir = fs::u8path(envCfg.engine_root) / "logs";
            std::error_code ec;
            fs::create_directories(logsDir, ec);
            std::string outPng = ConfigLoader::pathToUtf8((logsDir / "captura_f12.png").generic_string());
            RendererGL::saveFramebufferPNG(fbw, fbh, outPng);
        }

        glfwSwapBuffers(window);
    }

    ui.shutdown();
    tts.shutdown();
    stt.shutdown();
    renderer.shutdown();
    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
