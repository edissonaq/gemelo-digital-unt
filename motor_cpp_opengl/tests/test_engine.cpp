#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest/doctest.h>

#include "animation/animator.hpp"
#include "core/config_env.hpp"
#include "core/types.hpp"
#include "graphics/camera_system.hpp"
#include "metrics/metrics_logger.hpp"
#include "multimodal/ai_validator.hpp"
#include "multimodal/audio_stt.hpp"
#include "multimodal/tts_visemes.hpp"
#include "nav/nav_graph.hpp"
#include "scene/bvh.hpp"
#include "scene/gltf_asset.hpp"
#include "sim/simulation.hpp"
#include "ui/debug_ui.hpp"
#include "imgui.h"

// Verificar también las 13 cabeceras nominales 1:1 exigidas por la arquitectura modular (Sección 3)
#include "renderer.hpp"
#include "scene_resources.hpp"
#include "animation.hpp"
#include "physics_collisions.hpp"
#include "navigation.hpp"
#include "simulation.hpp"
#include "interface_ui.hpp"
#include "audio_input.hpp"
#include "stt.hpp"
#include "ai_orchestrator.hpp"
#include "tts.hpp"
#include "visemes.hpp"
#include "metrics.hpp"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <set>
#include <thread>

using namespace unt;

TEST_CASE("1. Pipeline matematico completo e interaccion inversa (Perspectiva y Ortografica)") {
    CameraSystem cam;
    glm::ivec4 vp(0, 0, 1440, 860);
    float aspect = 1440.0f / 860.0f;

    glm::mat4 M = glm::translate(glm::mat4(1.0f), glm::vec3(2.875f, 3.5f, 0.0f));
    glm::vec3 pLoc(1.25f, 1.40f, 2.10f);

    for (ProjectionMode pm : {ProjectionMode::Perspective, ProjectionMode::Orthographic}) {
        cam.setProjectionMode(pm);
        glm::mat4 V = cam.viewMatrix();
        glm::mat4 P = cam.projectionMatrix(aspect);

        VertexPipelineReport rep = CameraSystem::evaluateVertexPipeline(pLoc, M, V, P, vp);
        CHECK(rep.valid);
        CHECK(rep.verify_max_error < 1e-4f);
        CHECK(rep.inside_frustum);

        // Verificar inversa exacta: tomar p_ventana -> reconstruir rayo en mundo -> debe pasar exactamente por p_mundo!
        float mouseXTopLeft = rep.p_window.x;
        float mouseYTopLeft = static_cast<float>(vp.w) - rep.p_window.y;
        glm::vec3 ro, rd;
        glm::mat4 invPV;
        CameraSystem::screenPointToWorldRay(mouseXTopLeft, mouseYTopLeft, vp, V, P, ro, rd, invPV);

        glm::vec3 pWorld3 = glm::vec3(rep.p_world);
        glm::vec3 toTarget = pWorld3 - ro;
        float projLen = glm::dot(toTarget, rd);
        glm::vec3 closestPt = ro + rd * projLen;
        float rayReprojErr = glm::length(closestPt - pWorld3);
        CHECK(rayReprojErr < 1e-3f);
    }

    // Verificar detección de estado de clipping fuera del frustum
    VertexPipelineReport clipped = CameraSystem::evaluateVertexPipeline(
        glm::vec3(9000.0f, 9000.0f, 9000.0f), glm::mat4(1.0f),
        cam.viewMatrix(), cam.projectionMatrix(aspect), vp);
    CHECK_FALSE(clipped.inside_frustum);
}

TEST_CASE("2. Carga real de campus_3_pisos.glb, 204 pupitres instanciados, 5 avatares (27 huesos, 4 clips, 9 morphs) y BVH") {
    EngineEnvConfig cfg = ConfigLoader::load();
    CampusWorldAssets assets;
    std::string err;
    // decodeImages=false acelera el test unitario validando toda la geometría, huesos, animaciones y morphs reales
    REQUIRE(assets.loadAll(cfg.workspace_root, false, &err));

    CHECK(assets.campus_model.nodes.size() == 22);
    CHECK(assets.campus_model.materials.size() == 43);
    CHECK(assets.campus_model.total_triangles > 50000);
    CHECK(assets.desk_instances.size() == 204);
    REQUIRE(assets.avatar_models.size() == 5);

    for (size_t i = 0; i < 5; ++i) {
        const ModelGLTF& av = assets.avatar_models[i];
        REQUIRE_FALSE(av.skins.empty());
        CHECK(av.skins[0].joint_node_indices.size() == 27); // >= 20 articulaciones requeridas por rúbrica
        CHECK(av.animations.size() == 4);                   // Idle, Walk, Turn, React
        REQUIRE_FALSE(av.meshes.empty());
        CHECK(av.meshes[0].morph_target_names.size() == 9); // 8 visemas + eyeBlink
        CHECK(av.meshes[0].primitives[0].has_morph_targets);

        // Los visemas de la cara vienen como accessors "sparse": deben decodificarse con
        // desplazamientos reales (antes se leían como 0 y los labios nunca se movían)
        {
            const MeshPrimitive& face = av.meshes[0].primitives[0];
            const size_t vc = face.vertices.size();
            REQUIRE(face.morph_pos_deltas.size() == static_cast<size_t>(kNumMorphTargets) * vc);
            for (int vis = static_cast<int>(VisemeId::AA); vis <= static_cast<int>(VisemeId::PP); ++vis) {
                float maxDelta = 0.0f;
                for (size_t v = 0; v < vc; ++v) {
                    maxDelta = std::max(maxDelta, glm::length(face.morph_pos_deltas[static_cast<size_t>(vis) * vc + v]));
                }
                CHECK(maxDelta > 0.002f); // >= 2 mm de movimiento labial por visema
            }
        }

        AvatarAnimator anim;
        anim.bindModel(&av);
        anim.requestClip(AnimClipId::Walk, 0.2f);
        anim.update(0.1f, 1.0f);
        CHECK(anim.jointMatrices().size() == 27);
        for (const auto& jm : anim.jointMatrices()) {
            CHECK_FALSE(std::isnan(jm[0][0]));
            CHECK_FALSE(std::isnan(jm[3][1]));
        }
    }

    // BVH exacto y muestreo de pisos reales (Piso 1 = 0.14m, Piso 2 = 3.64m, Piso 3 = 6.99m)
    SceneBVH bvh;
    bvh.buildFromModel(assets.campus_model);
    CHECK(bvh.nodes().size() > 100);

    float y1 = 0.0f, y2 = 0.0f, y3 = 0.0f;
    CHECK(bvh.sampleWalkableHeight(glm::vec3(10.35f, 0.0f, -2.2f), 0.14f, y1));
    CHECK(std::fabs(y1 - 0.14f) < 0.25f);
    CHECK(bvh.sampleWalkableHeight(glm::vec3(10.35f, 0.0f, -2.2f), 3.64f, y2));
    CHECK(std::fabs(y2 - 3.64f) < 0.25f);
    CHECK(bvh.sampleWalkableHeight(glm::vec3(4.20f, 0.0f, -2.1f), 6.99f, y3));
    CHECK(std::fabs(y3 - 6.99f) < 0.25f);
}

TEST_CASE("3. Navegacion multicapa A* vs Dijkstra y recalculo dinamico en los 3 escenarios de emergencia") {
    EngineEnvConfig cfg = ConfigLoader::load();
    CampusWorldAssets assets;
    REQUIRE(assets.loadAll(cfg.workspace_root, false));

    SimulationWorld sim;
    sim.initialize(assets, nullptr);

    // En estado despejado, Omar (X=4.2, Piso 3) evacúa por Escalera_LadoB (la más cercana)
    RouteComparisonReport cmpClean = sim.navGraph().compareEvacuationRoutes(glm::vec3(4.2f, kFloor3Y, -2.1f));
    CHECK(cmpClean.astar_result.reachable);
    CHECK(cmpClean.dijkstra_result.reachable);
    // A* y Dijkstra deben hallar exactamente el mismo costo óptimo, expandiendo A* <= nodos que Dijkstra
    CHECK(std::fabs(cmpClean.astar_result.total_cost - cmpClean.dijkstra_result.total_cost) < 1e-2f);
    CHECK(cmpClean.astar_result.expanded_nodes <= cmpClean.dijkstra_result.expanded_nodes);
    CHECK(cmpClean.best_stair_name == "Escalera_LadoB");

    // Escenario A: Incendio bloquea Escalera Lado B -> Omar, Abdias y Daniel recalculan automáticamente por Escalera_Central (0 atrapados)!
    sim.applyScenarioPreset(ScenarioPreset::FireWithVisibilityLoss);
    CHECK(sim.agents()[0].current_path.reachable);
    CHECK(sim.agents()[0].current_path.chosen_stair_name == "Escalera_Central");
    for (const auto& ag : sim.agents()) {
        CHECK(ag.current_path.reachable);
        CHECK_FALSE(ag.trapped_no_route);
    }

    // Escenario B: Sismo bloquea Escalera Lado B y Escalera Central -> Omar recalcula hasta Escalera_LadoA_Oeste!
    sim.applyScenarioPreset(ScenarioPreset::EarthquakeBlockedStairs);
    CHECK(sim.agents()[0].current_path.reachable);
    CHECK(sim.agents()[0].current_path.chosen_stair_name == "Escalera_LadoA_Oeste");

    // Escenario C: Evacuación masiva (20 agentes) avanza con timestep fijo y evacúa agentes sin NaNs
    sim.applyScenarioPreset(ScenarioPreset::MassEvacuationCongestion, 12345u);
    CHECK(sim.agents().size() == 20);
    for (int step = 0; step < 600; ++step) {
        sim.stepFixed(kFixedTimestepSec, glm::vec2(0.0f), false, nullptr);
    }
    auto snap = sim.buildMetricsSnapshot(60.0f, 28.5f, 85.6f);
    CHECK(snap.evacuated_count > 0);
    CHECK(snap.avg_distance_m > 3.0f);
}

TEST_CASE("4. Comunicacion Multimodal: >=10 intenciones, 5 comandos del docente, validador estricto, TTS y >=6 visemas") {
    EngineEnvConfig cfg = ConfigLoader::load();
    cfg.offline_mode = true; // Garantizar prueba 100% sin red externa

    CampusWorldAssets assets;
    REQUIRE(assets.loadAll(cfg.workspace_root, false));
    SimulationWorld sim;
    sim.initialize(assets, nullptr);
    AIOrchestratorAndValidator ai;

    // 4.1 Evaluar la suite completa de 33 casos (3 hablantes x 3 ruidos: las 10 intenciones + rechazos seguros)
    auto suite = AudioAndSTTEngine::buildStandardEvaluationSuite();
    std::set<IntentType> distinctValidIntentsRecognized;
    int correct = 0;
    int safeRejects = 0, totalRejects = 0;

    for (const auto& tc : suite) {
        SimulationWorld cleanSim;
        cleanSim.initialize(assets, nullptr);
        auto rec = ai.processUserTurn(tc.spoken_utterance, 0.95f, 4.0, "Offline_Local",
                                      tc.speaker_id, tc.noise_condition, 0, cfg, cleanSim, nullptr);
        if (rec.primary_intent == tc.expected_intent) ++correct;
        if (tc.expected_intent != IntentType::Rechazado && rec.validation_passed) {
            distinctValidIntentsRecognized.insert(rec.primary_intent);
        }
        if (tc.expected_intent == IntentType::Rechazado) {
            ++totalRejects;
            if (!rec.validation_passed && !rec.actions_executed) ++safeRejects;
        }
    }
    CHECK(distinctValidIntentsRecognized.size() == 10); // Exactamente las 10 intenciones válidas verificadas
    CHECK(correct == static_cast<int>(suite.size()));
    CHECK(safeRejects == totalRejects);

    // 4.2 Casos borde de rechazo obligatorio en el Validador de Seguridad
    auto rEmpty = ai.processUserTurn("", 0.99f, 1.0, "Offline", "S1", "Clean", 0, cfg, sim, nullptr);
    CHECK_FALSE(rEmpty.validation_passed);

    auto rLowConf = ai.processUserTurn("Evacuar el edificio", 0.20f, 1.0, "Offline", "S1", "Noise", 0, cfg, sim, nullptr);
    CHECK_FALSE(rLowConf.validation_passed);

    auto rAmbiguous = ai.processUserTurn("Dirígete hacia allá", 0.95f, 1.0, "Offline", "S1", "Clean", 0, cfg, sim, nullptr);
    CHECK_FALSE(rAmbiguous.validation_passed);

    // 4.3 Síntesis real TTS en español (libespeak-ng) y alineación de >=6 categorías de visemas diferenciables
    TTSAndVisemeEngine tts;
    REQUIRE(tts.initialize(cfg));
    bool spoke = tts.speakSpanish(
        "Hola profesor, evacuando pisos uno, dos y tres por la ruta alternativa segura con buena visibilidad.",
        0, glm::vec3(0.0f, 1.6f, 0.0f));
    CHECK(spoke);
    CHECK(tts.totalDurationSec() > 1.5f);
    CHECK(tts.currentTimeline().size() > 15);

    std::set<VisemeId> observedVisemes;
    for (const auto& kf : tts.currentTimeline()) {
        observedVisemes.insert(kf.viseme);
    }
    // Debe producir al menos 6 categorías diferenciables reales de visemas sobre el texto en español
    CHECK(observedVisemes.size() >= 6);

    // Verificar interpolación activa vs desactivada (switch Con/Sin lip-sync)
    tts.lipSyncEnabled() = true;
    tts.update(0.25f, sim.agents());
    float sumWeightsOn = 0.0f;
    for (int k = 0; k < 8; ++k) sumWeightsOn += sim.agents()[0].morph_weights[k];
    CHECK(sumWeightsOn > 0.05f);

    tts.lipSyncEnabled() = false;
    for (int s = 0; s < 30; ++s) tts.update(0.05f, sim.agents());
    float sumWeightsOff = 0.0f;
    for (int k = 0; k < 8; ++k) sumWeightsOff += sim.agents()[0].morph_weights[k];
    CHECK(sumWeightsOff < 0.02f);

    tts.shutdown();

    // 4.4 Exportación CSV y JSON
    MetricsLogger logger;
    std::string testLogsDir = (std::filesystem::path(cfg.engine_root) / "logs").string();
    logger.setOutputDirectory(testLogsDir);
    logger.recordSimulationSnapshot(sim.buildMetricsSnapshot(60.0f, 28.5f, 85.6f));
    logger.recordMultimodalTurn(rAmbiguous);
    CHECK(logger.exportSimulationCSV("test_sim.csv"));
    CHECK(logger.exportMultimodalTurnsCSV("test_turns.csv"));
    STTBenchmarkSummary dummySum;
    VertexPipelineReport dummyRep;
    CHECK(logger.exportFullExperimentJSON(dummySum, dummyRep, "test_report.json"));
}

TEST_CASE("5. Gizmo 3D invariante a 360 grados de camara (Traslacion, Rotacion con anillos, Escala)") {
    CameraSystem cam;
    glm::ivec4 vp(0, 0, 1440, 860);
    float aspect = 1440.0f / 860.0f;

    DynamicObstacle obsFront;
    obsFront.position = glm::vec3(0.0f, 3.64f, 0.0f);
    cam.setMode(CameraMode::Orbital);
    cam.orbitTarget() = obsFront.position + glm::vec3(0.0f, 0.6f, 0.0f);
    cam.orbitRadius() = 6.0f;
    cam.pitchRad()    = -0.25f;

    // Vista desde +Z mirando hacia -Z: el eje +X apunta a la DERECHA en pantalla (mouseDX > 0 incrementa X)
    cam.yawRad() = 0.0f;
    glm::mat4 Vfront = cam.viewMatrix();
    glm::mat4 P      = cam.projectionMatrix(aspect);
    cam.applyGizmoDrag(obsFront, GizmoMode::Translate, 0, +45.0f, 0.0f, vp, Vfront, P);
    CHECK(obsFront.position.x > 0.05f);

    // Vista opuesta desde -Z mirando hacia +Z (180 grados): el eje +X apunta a la IZQUIERDA en pantalla (mouseDX < 0 incrementa X)
    DynamicObstacle obsBack;
    obsBack.position = glm::vec3(0.0f, 3.64f, 0.0f);
    cam.yawRad() = 3.14159265f;
    glm::mat4 Vback = cam.viewMatrix();
    cam.applyGizmoDrag(obsBack, GizmoMode::Translate, 0, -45.0f, 0.0f, vp, Vback, P);
    CHECK(obsBack.position.x > 0.05f);

    // Verificar selección de anillo en modo Rotación (punto a 45 grados sobre el anillo horizontal XZ -> eje Y = 1)
    glm::vec3 gc = obsBack.position + glm::vec3(0.0f, 0.6f, 0.0f);
    float camDist = glm::length(cam.position() - gc);
    float ringR = std::clamp(camDist * 0.16f, 1.45f, 3.60f) * 0.78f;
    glm::vec3 ringPt = gc + glm::vec3(ringR * 0.70710678f, 0.0f, ringR * 0.70710678f);
    glm::vec3 ro = cam.position();
    glm::vec3 rd = glm::normalize(ringPt - ro);
    int pickedAxis = cam.pickGizmoAxis(ro, rd, gc, GizmoMode::Rotate);
    CHECK(pickedAxis == 1);
}

TEST_CASE("6. Ray Picking exacto a nivel de triangulo sobre Avatares glTF, Pupitres Instanciados y Obstaculos") {
    EngineEnvConfig cfg = ConfigLoader::load();
    CampusWorldAssets assets;
    REQUIRE(assets.loadAll(cfg.workspace_root, false));
    SceneBVH bvh;
    bvh.buildFromModel(assets.campus_model);
    SimulationWorld sim;
    sim.initialize(assets, &bvh);

    // Disparar rayo hacia el torso/cabeza de Daniel (agente 2) -> debe impactar un triángulo real (>0) de Daniel.glb
    const AgentRuntime& daniel = sim.agents()[2];
    glm::vec3 targetChest = daniel.position + glm::vec3(0.0f, 1.25f, 0.0f);
    glm::vec3 ro = targetChest + glm::vec3(0.0f, 0.05f, 1.6f);
    glm::vec3 rd = glm::normalize(targetChest - ro);

    RayPickHit hitAv = SceneBVH::pickScene(ro, rd, glm::mat4(1.0f), assets, bvh, sim.agents(), sim.obstacles());
    REQUIRE(hitAv.hit);
    CHECK(hitAv.kind == PickTargetKind::Avatar);
    CHECK(hitAv.triangle_index > 0);
    CHECK(hitAv.nearest_vert_idx > 0);
    float barySum = hitAv.barycentric.x + hitAv.barycentric.y + hitAv.barycentric.z;
    CHECK(std::fabs(barySum - 1.0f) < 1e-4f);

    // Disparar rayo hacia un bloque de escombro dinámico
    int obIdx = sim.addDynamicObstacle("Bloque_Test", glm::vec3(0.0f, kFloor2Y, -2.1f), 2, false, 2.0f);
    glm::vec3 obCenter = sim.obstacles()[obIdx].position + glm::vec3(0.0f, 0.5f, 0.0f);
    glm::vec3 roOb = obCenter + glm::vec3(2.2f, 0.2f, 0.0f);
    glm::vec3 rdOb = glm::normalize(obCenter - roOb);
    RayPickHit hitOb = SceneBVH::pickScene(roOb, rdOb, glm::mat4(1.0f), assets, bvh, sim.agents(), sim.obstacles());
    REQUIRE(hitOb.hit);
    CHECK(hitOb.kind == PickTargetKind::DynamicObstacle);
    CHECK(hitOb.triangle_index >= 0);
    CHECK(hitOb.triangle_index < 12);
}

TEST_CASE("7. Riesgo inmediato en Prueba Integradora, Comando #1 Salidas, Clip 03_Turn y Colision con Escombros") {
    EngineEnvConfig cfg = ConfigLoader::load();
    cfg.offline_mode = true;
    CampusWorldAssets assets;
    REQUIRE(assets.loadAll(cfg.workspace_root, false));
    SceneBVH bvh;
    bvh.buildFromModel(assets.campus_model);

    // 7.1 Prueba Final Integradora sin haber corrido stepFixed antes -> risk_score debe ser > 0 inmediatamente (nunca 0.0)
    SimulationWorld sim;
    sim.initialize(assets, &bvh);
    AIOrchestratorAndValidator ai;

    auto recInteg = ai.processUserTurn(
        "Se ha producido un incendio en el acceso principal. Identifica a las personas en mayor riesgo, calcula rutas alternativas y explícame tu decisión",
        0.98f, 4.0, "Offline_Local", "Docente", "Limpio", 0, cfg, sim, nullptr);
    CHECK(recInteg.validation_passed);
    CHECK(recInteg.actions_executed);
    CHECK(sim.agents()[0].risk_score > 20.0f);
    CHECK(recInteg.grounded_response_text.find("indice de riesgo 0.0") == std::string::npos);
    CHECK(recInteg.grounded_response_text.find("índice de riesgo 0.0") == std::string::npos);
    CHECK(recInteg.grounded_response_text.find("índice de riesgo") != std::string::npos);

    // 7.2 Comando Oficial #1 con Escalera Lado B bloqueada: debe detectar bloqueo de salidas desde el laboratorio y recomendar Escalera_Central
    SimulationWorld simCmd1;
    simCmd1.initialize(assets, &bvh);
    simCmd1.addDynamicObstacle("Fuego_LadoB", glm::vec3(11.5f, kFloor3Y, -1.2f), 3, true, 3.0f);
    auto recCmd1 = ai.processUserTurn(
        "Dirígete al laboratorio, verifica si la salida está bloqueada y busca una ruta alternativa",
        0.98f, 4.0, "Offline_Local", "Docente", "Limpio", 0, cfg, simCmd1, nullptr);
    CHECK(recCmd1.validation_passed);
    CHECK(recCmd1.grounded_response_text.find("bloqueados") != std::string::npos);
    CHECK(recCmd1.grounded_response_text.find("Escalera_Central") != std::string::npos);

    // 7.3 Activación real del 4to clip esquelético 03_Turn al girar pronunciadamente
    SimulationWorld simTurn;
    simTurn.initialize(assets, &bvh);
    simTurn.agents()[0].yaw_rad = 0.0f; // Mirando a +Z mientras el pasillo va hacia -X
    simTurn.commandAgentToPosition(0, glm::vec3(-20.0f, kFloor3Y, -2.1f), AgentState::Explorar);
    bool sawTurnClip = false;
    for (int s = 0; s < 15; ++s) {
        simTurn.stepFixed(kFixedTimestepSec, glm::vec2(0.0f), false, nullptr);
        if (simTurn.agents()[0].active_clip == AnimClipId::Turn) sawTurnClip = true;
    }
    CHECK(sawTurnClip);

    // 7.4 Bloqueo físico contra escombro sólido en control manual
    SimulationWorld simCol;
    simCol.initialize(assets, &bvh);
    simCol.setControlledAvatar(4, true); // Jhordan en Piso 1 (10.35, 0.14, -2.2)
    simCol.addDynamicObstacle("Muro_Escombro", glm::vec3(8.9f, kFloor1Y, -2.2f), 1, false, 1.5f);
    for (int s = 0; s < 45; ++s) {
        simCol.stepFixed(kFixedTimestepSec, glm::vec2(-1.0f, 0.0f), false, nullptr);
    }
    CHECK(simCol.agents()[4].wall_collisions > 0);
    CHECK(simCol.agents()[4].position.x > 9.6f); // Detenido por la cara del escombro sólido
}

TEST_CASE("8. NLU Numeros Hablados, Guardas de Negacion y STT Acustico End-to-End con Whisper.cpp (ggml-base.bin)") {
    EngineEnvConfig cfg = ConfigLoader::load();
    cfg.offline_mode = true;
    CampusWorldAssets assets;
    REQUIRE(assets.loadAll(cfg.workspace_root, false));
    SimulationWorld sim;
    sim.initialize(assets, nullptr);
    AIOrchestratorAndValidator ai;

    // 8.1 Números hablados y variantes fonéticas de transcripción
    auto rNum1 = ai.processUserTurn("Dirigete al salon doscientos uno por favor", 0.94f, 5.0, "Whisper", "S1", "Clean", 2, cfg, sim, nullptr);
    CHECK(rNum1.validation_passed);
    CHECK(rNum1.primary_intent == IntentType::Moverse);
    CHECK(rNum1.grounded_response_text.find("201") != std::string::npos);

    auto rNum2 = ai.processUserTurn("Anda al pul diecisiete y revisa la puerta", 0.92f, 5.0, "Whisper", "S2", "Noise", 0, cfg, sim, nullptr);
    CHECK(rNum2.validation_passed);
    CHECK(rNum2.primary_intent == IntentType::Moverse);

    auto rAv = ai.processUserTurn("Sigue a Yordan ahora", 0.91f, 5.0, "Whisper", "S3", "Noise", 0, cfg, sim, nullptr);
    CHECK(rAv.validation_passed);
    CHECK(rAv.primary_intent == IntentType::Seguir);
    CHECK(rAv.grounded_response_text.find("Jhordan") != std::string::npos);

    // 8.2 Imperativos negados deben rechazarse sin ejecutar efectos destructivos
    auto rNeg1 = ai.processUserTurn("No apagues las luces principales", 0.96f, 3.0, "Whisper", "S1", "Clean", 0, cfg, sim, nullptr);
    CHECK_FALSE(rNeg1.validation_passed);
    CHECK_FALSE(rNeg1.actions_executed);

    auto rNeg2 = ai.processUserTurn("No bloquees la escalera central", 0.96f, 3.0, "Whisper", "S1", "Clean", 0, cfg, sim, nullptr);
    CHECK_FALSE(rNeg2.validation_passed);
    CHECK_FALSE(rNeg2.actions_executed);

    // 8.3 Transcripción acústica real End-to-End: Síntesis Voz 16 kHz + Ruido -> Whisper.cpp Local -> NLU + Validador
    AudioAndSTTEngine stt;
    REQUIRE(stt.initialize(cfg));
    CHECK(stt.whisperModelLoaded());

    if (stt.whisperModelLoaded()) {
        struct AcousticCase {
            const char* speaker;
            const char* noise;
            const char* phrase;
            IntentType  expected;
        };
        const AcousticCase acCases[] = {
            {"Hablante_1_Varon",  "Limpio_SNR35dB",  "Evacuar el edificio ahora mismo", IntentType::Evacuar},
            {"Hablante_2_Mujer",  "Pasillo_SNR15dB", "Activa las luces de emergencia",  IntentType::ActivarLuces},
            {"Hablante_3_Rapido", "Alarma_SNR5dB",   "Dime tu posicion actual",         IntentType::ConsultarEstado}
        };
        for (size_t k = 0; k < 3; ++k) {
            auto pcm16k = AudioAndSTTEngine::synthesizeBenchmarkUtterance16kHz(
                acCases[k].phrase, acCases[k].speaker, acCases[k].noise, 900u + static_cast<uint32_t>(k));
            REQUIRE(pcm16k.size() > 8000);
            auto sttRes = stt.transcribePCM16kHz(pcm16k, cfg);
            MESSAGE("Whisper Case ", k, " [", acCases[k].speaker, "/", acCases[k].noise, "] -> text='", sttRes.text, "' conf=", sttRes.confidence, " lat=", sttRes.latency_ms, "ms");
            CHECK(sttRes.success);
            CHECK(sttRes.backend_used == "Whisper.cpp_Local");
            CHECK_FALSE(sttRes.text.empty());

            SimulationWorld acSim;
            acSim.initialize(assets, nullptr);
            auto turn = ai.processUserTurn(sttRes.text, sttRes.confidence, sttRes.latency_ms,
                                           sttRes.backend_used, acCases[k].speaker, acCases[k].noise,
                                           0, cfg, acSim, nullptr);
            CHECK(turn.validation_passed);
            CHECK(turn.primary_intent == acCases[k].expected);
        }
    }
    stt.shutdown();
}

TEST_CASE("9. Ronda 2: Standalone desde cualquier CWD, Whisper Asincrono No-Bloqueante, Fuente UTF-8 Espanol/Tabs y Debounce Flanco") {
    namespace fs = std::filesystem;

    // 9.1 Resolución standalone a partir de la ubicación real del .exe (GetModuleFileNameA) incluso desde C:\Temp
    {
        const fs::path origCwd = fs::current_path();
        struct CwdRestoreGuard {
            fs::path saved;
            ~CwdRestoreGuard() {
                std::error_code ec;
                fs::current_path(saved, ec);
            }
        } guard{origCwd};

        fs::current_path(fs::temp_directory_path());
        std::string exeDir = ConfigLoader::executableDirectory();
        CHECK_FALSE(exeDir.empty());
        CHECK(fs::exists(exeDir));

        EngineEnvConfig cfgFromTemp = ConfigLoader::load();
        CHECK(fs::exists(fs::path(cfgFromTemp.workspace_root) / "escenarios_finales" / "campus_conectado" / "campus_3_pisos.glb"));
        CHECK(fs::exists(fs::path(cfgFromTemp.engine_root) / "shaders" / "world_pbr.vert"));

        std::string espeakParent = ConfigLoader::resolveEspeakDataParentDir(cfgFromTemp.engine_root);
        CHECK_FALSE(espeakParent.empty());
        CHECK(fs::exists(fs::u8path(espeakParent) / "espeak-ng-data" / "phontab"));

        // 9.1b Directorio de trabajo y exportación con tildes en español (Computación_Gráfica_José) sin excepción EILSEQ
        fs::path accentedDir = fs::temp_directory_path() / fs::u8path("unt_test_Computación_Gráfica_José");
        std::error_code acEc;
        fs::create_directories(accentedDir, acEc);
        REQUIRE_FALSE(acEc);
        fs::current_path(accentedDir, acEc);
        CHECK_FALSE(acEc);

        EngineEnvConfig cfgFromAccented = ConfigLoader::load();
        CHECK(fs::exists(fs::u8path(cfgFromAccented.workspace_root) / "escenarios_finales" / "campus_conectado" / "campus_3_pisos.glb"));
        MetricsLogger accentLogger;
        accentLogger.setOutputDirectory(ConfigLoader::pathToUtf8(accentedDir.generic_string()));
        SimulationMetricsSnapshot snapDummy;
        accentLogger.recordSimulationSnapshot(snapDummy);
        CHECK(accentLogger.exportSimulationCSV("métricas_español.csv"));
        CHECK(fs::exists(accentedDir / fs::u8path("métricas_español.csv")));

        fs::current_path(origCwd, acEc);
        fs::remove_all(accentedDir, acEc);
    }

    // 9.2 Debounce por flanco ascendente (pressed && !wasPressed) para teclas 1-9, 0 y F12 + bordes de foco ImGui
    {
        HotkeyEdgeDetector det;
        int f12Captures = 0;
        for (int frame = 0; frame < 60; ++frame) {
            if (det.consumeRisingEdge(10, true)) ++f12Captures; // F12 mantenido 60 frames seguidos
        }
        CHECK(f12Captures == 1); // Solo dispara en el flanco inicial
        CHECK_FALSE(det.consumeRisingEdge(10, false)); // Soltar F12 no dispara
        CHECK(det.consumeRisingEdge(10, true));        // Nuevo pulso vuelve a disparar exactamente 1 vez

        // Si el usuario mantiene '1' mientras escribe en InputText de ImGui y luego sale el foco, no debe teletransportar
        det.syncStateWithoutFiring(0, true);
        CHECK_FALSE(det.consumeRisingEdge(0, true));
        CHECK_FALSE(det.consumeRisingEdge(0, false));
        CHECK(det.consumeRisingEdge(0, true));

        // Fuera de rango seguro
        CHECK_FALSE(det.consumeRisingEdge(999, true));
    }

    // 9.3 Fuente UTF-8 con rangos de glifos en español (áéíóúÁÉÍÓÚñÑüÜ¿¡°…) y ancho completo de las 6 pestañas
    {
        ImGuiContext* ctx = ImGui::CreateContext();
        REQUIRE(ctx != nullptr);
        ImGuiIO& io = ImGui::GetIO();
        bool loadedTtf = TechnicalDebugUI::configureSpanishFontAtlas(io, 15.5f);
        CHECK(loadedTtf); // C:/Windows/Fonts/segoeui.ttf presente en Windows
        REQUIRE(io.Fonts->Build());
        REQUIRE(io.Fonts->Fonts.Size >= 1);

        ImFont* font = io.Fonts->Fonts[0];
        REQUIRE(font != nullptr);
        const ImWchar spanishCodepoints[] = {
            0x00E1, 0x00E9, 0x00ED, 0x00F3, 0x00FA, // á é í ó ú
            0x00C1, 0x00C9, 0x00CD, 0x00D3, 0x00DA, // Á É Í Ó Ú
            0x00F1, 0x00D1, 0x00FC, 0x00DC,         // ñ Ñ ü Ü
            0x00BF, 0x00A1, 0x00B0, 0x2026          // ¿ ¡ ° …
        };
        if (loadedTtf) {
            for (ImWchar cp : spanishCodepoints) {
                INFO("Verificando glifo Unicode U+" << std::hex << static_cast<int>(cp));
                CHECK(font->FindGlyphNoFallback(cp) != nullptr);
            }
        }

        const char* tabLabels[6] = {
            "1. Pipeline", "2. Picking", "3. Luces",
            "4. Sim/Rutas", "5. Voz/LipSync", "6. Métricas"
        };
        ImGuiStyle& style = ImGui::GetStyle();
        float totalTabsWidth = 0.0f;
        for (int i = 0; i < 6; ++i) {
            ImVec2 txtSz = font->CalcTextSizeA(font->FontSize, 10000.0f, 0.0f, tabLabels[i]);
            totalTabsWidth += txtSz.x + style.FramePadding.x * 2.0f;
            if (i < 5) totalTabsWidth += style.ItemInnerSpacing.x;
        }
        float usableInnerWidth = TechnicalDebugUI::kDefaultPanelWidth - style.WindowPadding.x * 2.0f;
        MESSAGE("Ancho total 6 pestanas UTF-8 = ", totalTabsWidth, " px vs ancho util panel = ", usableInnerWidth, " px");
        CHECK(totalTabsWidth + 16.0f < usableInnerWidth);

        ImGui::DestroyContext(ctx);
    }

    // 9.4 Transcripción asíncrona Whisper sin bloquear el hilo principal + apagado seguro en caliente
    {
        EngineEnvConfig cfg = ConfigLoader::load();
        AudioAndSTTEngine stt;
        REQUIRE(stt.initialize(cfg));

        // Caso borde: buffer corto / silencio vía cola asíncrona
        std::vector<int16_t> shortSilent(400, 0);
        CHECK(stt.submitAsyncTranscription(shortSilent, cfg));
        STTRecognitionResult shortRes;
        for (int waitIter = 0; waitIter < 100 && !stt.pollAsyncTranscriptionResult(shortRes); ++waitIter) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        CHECK(shortRes.silence_or_noise);
        CHECK_FALSE(stt.isTranscribingAsync());

        if (stt.whisperModelLoaded()) {
            auto pcm = AudioAndSTTEngine::synthesizeBenchmarkUtterance16kHz(
                "Activa las luces de emergencia", "Hablante_1_Varon", "Limpio_SNR35dB", 777u);
            REQUIRE(pcm.size() > 8000);

            auto tSubmit0 = std::chrono::high_resolution_clock::now();
            bool submitted = stt.submitAsyncTranscription(pcm, cfg);
            auto tSubmit1 = std::chrono::high_resolution_clock::now();
            double submitOverheadMs = std::chrono::duration<double, std::milli>(tSubmit1 - tSubmit0).count();

            CHECK(submitted);
            CHECK(submitOverheadMs < 35.0); // Jamás bloquea el frame de 60 FPS (~800-1400 ms ocurre en background)
            CHECK(stt.isTranscribingAsync());
            // Rechazar segundo envío solapado sin bloquear mientras hay uno en vuelo
            CHECK_FALSE(stt.submitAsyncTranscription(pcm, cfg));

            int renderedFramesWhileTranscribing = 0;
            STTRecognitionResult asyncOut;
            bool gotResult = false;
            for (int f = 0; f < 600; ++f) {
                if (stt.pollAsyncTranscriptionResult(asyncOut)) {
                    gotResult = true;
                    break;
                }
                ++renderedFramesWhileTranscribing;
                std::this_thread::sleep_for(std::chrono::milliseconds(16));
            }
            REQUIRE(gotResult);
            CHECK(renderedFramesWhileTranscribing >= 2);
            CHECK_FALSE(stt.isTranscribingAsync());
            CHECK(asyncOut.success);
            CHECK_FALSE(asyncOut.text.empty());

            // Cancelación/interrupción inmediata en vuelo + nuevo turno inmediato sin contaminación del turno cancelado
            auto pcmCancel = AudioAndSTTEngine::synthesizeBenchmarkUtterance16kHz(
                "Evacuar el edificio ahora mismo", "Hablante_1_Varon", "Limpio_SNR35dB", 801u);
            auto pcmSecond = AudioAndSTTEngine::synthesizeBenchmarkUtterance16kHz(
                "Dime tu posicion actual", "Hablante_1_Varon", "Limpio_SNR35dB", 802u);
            CHECK(stt.submitAsyncTranscription(pcmCancel, cfg));
            CHECK(stt.isTranscribingAsync());
            stt.cancelAsyncTranscription();
            CHECK_FALSE(stt.isTranscribingAsync());

            // Reenviar inmediatamente otra orden mientras el hilo anterior termina de salir de whisper_mutex_
            auto tRe0 = std::chrono::high_resolution_clock::now();
            CHECK(stt.submitAsyncTranscription(pcmSecond, cfg));
            auto tRe1 = std::chrono::high_resolution_clock::now();
            CHECK(std::chrono::duration<double, std::milli>(tRe1 - tRe0).count() < 35.0);

            STTRecognitionResult secondOut;
            bool gotSecond = false;
            for (int f = 0; f < 900; ++f) {
                if (stt.pollAsyncTranscriptionResult(secondOut)) {
                    gotSecond = true;
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(16));
            }
            REQUIRE(gotSecond);
            CHECK(secondOut.success);
            IntentType secIntent = IntentType::Rechazado;
            std::vector<ParsedSubAction> secActs;
            std::string secSum;
            AudioAndSTTEngine::parseSpanishUtterance(secondOut.text, secIntent, secActs, secSum);
            CHECK(secIntent == IntentType::ConsultarEstado);

            // Caso borde crítico: iniciar transcripción pesada y cerrar el motor inmediatamente (debe hacer join limpio sin crash)
            CHECK(stt.submitAsyncTranscription(pcm, cfg));
            stt.shutdown();
            CHECK_FALSE(stt.isTranscribingAsync());
        } else {
            stt.shutdown();
        }
    }
}

TEST_CASE("10. Bloque A Completo: 13 Cabeceras, Matrices (PV)^-1/Viewport/TRS, Assimp .OBJ, 27 Huesos, Aceleracion |a|, Precondiciones, WAV y Privacidad") {
    namespace fs = std::filesystem;
    EngineEnvConfig cfg = ConfigLoader::load();
    cfg.offline_mode = true;

    // 10.1 Verificación de TLS URL y 5 voces masculinas distintas configuradas
    CHECK(ConfigLoader::isSecureHttpsUrl("https://generativelanguage.googleapis.com/v1beta/models"));
    CHECK(ConfigLoader::isSecureHttpsUrl("https://api.elevenlabs.io/v1/text-to-speech"));
    CHECK_FALSE(ConfigLoader::isSecureHttpsUrl("http://api.elevenlabs.io/v1/text-to-speech"));
    CHECK_FALSE(ConfigLoader::isSecureHttpsUrl("ftp://malicioso.local/modelo"));
    CHECK_FALSE(ConfigLoader::isSecureHttpsUrl("https://"));
    CHECK_FALSE(ConfigLoader::isSecureHttpsUrl(""));

    std::set<std::string> uniqueMaleVoices(cfg.elevenlabs_voice_ids.begin(), cfg.elevenlabs_voice_ids.end());
    CHECK(uniqueMaleVoices.size() == 5);

    // Topes de seguridad USD y peticiones
    {
        EngineEnvConfig capCfg = cfg;
        capCfg.offline_mode   = false;
        capCfg.llm_provider   = "gemini";
        capCfg.gemini_api_key = "dummy_test_key_never_sent";
        CHECK(capCfg.canUseRemoteAI());
        capCfg.llm_estimated_cost_usd = capCfg.llm_max_cost_usd;
        CHECK_FALSE(capCfg.canUseRemoteAI()); // Bloqueado al alcanzar tope USD
    }

    // 10.2 Matrices (P*V)^-1, Matriz de Viewport W (4x4) y Desglose Individual T, R, S (#7)
    {
        CameraSystem cam;
        glm::ivec4 vp(0, 0, 1440, 860);
        glm::mat4 V = cam.viewMatrix();
        glm::mat4 P = cam.projectionMatrix(1440.0f / 860.0f);
        glm::mat4 M = glm::translate(glm::mat4(1.0f), glm::vec3(1.5f, 2.0f, -1.0f));
        VertexPipelineReport rep = CameraSystem::evaluateVertexPipeline(glm::vec3(0.5f, 1.0f, 0.2f), M, V, P, vp);

        glm::mat4 prod = rep.inv_PV * (P * V);
        CHECK(std::fabs(prod[0][0] - 1.0f) < 1e-4f);
        CHECK(std::fabs(prod[1][1] - 1.0f) < 1e-4f);
        CHECK(std::fabs(prod[2][2] - 1.0f) < 1e-4f);
        CHECK(std::fabs(prod[3][3] - 1.0f) < 1e-4f);

        glm::vec4 winFromMat = rep.viewport_matrix * glm::vec4(rep.p_ndc, 1.0f);
        CHECK(std::fabs(winFromMat.x - rep.p_window.x) < 1e-2f);
        CHECK(std::fabs(winFromMat.y - rep.p_window.y) < 1e-2f);
        CHECK(std::fabs(winFromMat.z - rep.p_window.z) < 1e-4f);

        DynamicObstacle ob;
        ob.position           = glm::vec3(-4.2f, 3.64f, 1.8f);
        ob.rotation_euler_deg = glm::vec3(12.0f, -35.0f, 8.0f);
        ob.scale              = glm::vec3(1.4f, 0.9f, 2.1f);
        glm::mat4 mComposed   = ob.computeModelMatrix();
        glm::mat4 mFromTRS    = ob.computeTranslationMatrix() * ob.computeRotationMatrix() * ob.computeScaleMatrix();
        for (int c = 0; c < 4; ++c) {
            for (int r = 0; r < 4; ++r) {
                CHECK(std::fabs(mComposed[c][r] - mFromTRS[c][r]) < 1e-5f);
            }
        }
    }

    // 10.3 Importador Assimp en vivo de .OBJ externo + Ray Picking + Esqueleto 3D de 27 huesos (#5 y #6)
    CampusWorldAssets assets;
    REQUIRE(assets.loadAll(cfg.workspace_root, false));
    SceneBVH bvh;
    bvh.buildFromModel(assets.campus_model);

    std::string demoObjPath = ConfigLoader::pathToUtf8((fs::u8path(cfg.engine_root) / "assets_demo" / "barrera_contencion_unt.obj").generic_string());
    std::string impErr;
    int propIdx = assets.importExternalProp(demoObjPath, &impErr);
    INFO("Resultado importExternalProp: " << impErr);
    REQUIRE(propIdx >= 0);
    CHECK(assets.imported_props[propIdx].total_triangles == 20);
    CHECK(assets.imported_props[propIdx].total_vertices >= 12);
    CHECK(assets.importExternalProp("ruta_inexistente_fantasma.obj") == -1);

    SimulationWorld sim;
    sim.initialize(assets, &bvh);
    int impObsIdx = sim.addImportedMeshObstacle("Barrera_Assimp_Test", propIdx, glm::vec3(0.0f, kFloor2Y, -2.1f), 2, 1.5f);
    glm::vec3 roImp(2.2f, kFloor2Y + 0.45f, -2.1f); // Línea de vista libre a lo largo del corredor Piso 2
    glm::vec3 rdImp = glm::normalize(glm::vec3(0.0f, kFloor2Y + 0.45f, -2.1f) - roImp);
    RayPickHit hitImp = SceneBVH::pickScene(roImp, rdImp, glm::mat4(1.0f), assets, bvh, sim.agents(), sim.obstacles());
    REQUIRE(hitImp.hit);
    CHECK(hitImp.kind == PickTargetKind::DynamicObstacle);
    CHECK(hitImp.object_id == impObsIdx);

    // Extracción de las 27 articulaciones óseas 3D y override manual de los 4 clips
    std::vector<std::pair<glm::vec3, glm::vec3>> skelBones;
    std::vector<glm::vec3> skelJoints;
    sim.animators()[0].extractSkeletonLocalLines(skelBones, skelJoints);
    CHECK(skelJoints.size() == 27);
    CHECK(skelBones.size() >= 20);

    sim.agents()[0].manual_clip_override = true;
    sim.agents()[0].forced_clip          = AnimClipId::React;
    sim.stepFixed(kFixedTimestepSec, glm::vec2(0.0f), false, nullptr);
    CHECK(sim.agents()[0].active_clip == AnimClipId::React);
    sim.agents()[0].manual_clip_override = false;

    // 10.4 Aceleración física acotada |a| (m/s^2) y Obstáculo Móvil en Evacuación Masiva (#9 y #10)
    SimulationWorld simPhys;
    simPhys.initialize(assets, &bvh);
    simPhys.commandAgentEvacuate(0, PathAlgorithm::AStar);
    simPhys.stepFixed(kFixedTimestepSec, glm::vec2(0.0f), false, nullptr);
    CHECK(simPhys.agents()[0].speed_mps > 0.01f);
    CHECK(simPhys.agents()[0].speed_mps < simPhys.agents()[0].desired_speed_mps * 0.5f); // Rampa suave, jamás salto infinito
    CHECK(simPhys.agents()[0].accel_mps2 <= simPhys.params().max_accel_mps2 * 1.36f);

    simPhys.applyScenarioPreset(ScenarioPreset::MassEvacuationCongestion, 20261129u);
    int movingIdx = -1;
    for (size_t i = 0; i < simPhys.obstacles().size(); ++i) {
        if (simPhys.obstacles()[i].is_kinematic_moving) { movingIdx = static_cast<int>(i); break; }
    }
    REQUIRE(movingIdx >= 0);
    glm::vec3 initMovPos = simPhys.obstacles()[movingIdx].position;
    for (int s = 0; s < 60; ++s) simPhys.stepFixed(kFixedTimestepSec, glm::vec2(0.0f), false, nullptr);
    glm::vec3 afterMovPos = simPhys.obstacles()[movingIdx].position;
    CHECK(afterMovPos.y < initMovPos.y); // Cayó gravitatoriamente sobre la losa
    CHECK(std::fabs(afterMovPos.z - initMovPos.z) > 0.15f); // Se desplazó dinámicamente durante la evacuación

    // 10.5 Ajuste #2 (Prueba Integradora con interlocutor ya evacuado), #12 (JSON escena), #13 (Precondiciones) y #14 (Incertidumbres)
    {
        SimulationWorld simInt;
        simInt.initialize(assets, &bvh);
        AIOrchestratorAndValidator ai;

        // Marcar a Omar (interlocutor 0) como ya evacuado fuera del edificio; Abdías (1) sigue en Piso 3
        simInt.agents()[0].evacuated = true;
        simInt.agents()[0].floor     = 1;
        simInt.agents()[0].position  = glm::vec3(16.5f, kFloor1Y, -7.8f);

        auto rInteg = ai.processUserTurn(
            "Se ha producido un incendio en el acceso principal. Identifica a las personas en mayor riesgo, calcula rutas alternativas y explícame tu decisión",
            0.98f, 4.0, "Offline_Local", "Docente", "Limpio", 0, cfg, simInt, nullptr);
        CHECK(rInteg.validation_passed);
        // Debe identificar a un agente NO evacuado en Piso 3 (Abdías) y evaluar escalera desde Piso 3, jamás desde Omar evacuado
        CHECK(rInteg.grounded_response_text.find("Abdias") != std::string::npos);
        CHECK(rInteg.grounded_response_text.find("desde piso 3") != std::string::npos);
        CHECK(rInteg.grounded_response_text.find("Escalera_") != std::string::npos);

        // Precondición #13a: Avatar ya evacuado no puede recibir orden de reingresar a un aula interior
        auto rEvacMove = ai.processUserTurn("Dirígete al salón 201", 0.96f, 2.0, "Offline", "Docente", "Limpio", 0, cfg, simInt, nullptr);
        CHECK_FALSE(rEvacMove.validation_passed);

        // Precondición #13b: Avatar no puede escoltarse a sí mismo
        auto rSelfFollow = ai.processUserTurn("Sigue a Daniel", 0.96f, 2.0, "Offline", "Docente", "Limpio", 2, cfg, simInt, nullptr);
        CHECK_FALSE(rSelfFollow.validation_passed);

        // Precondición #13c: Destino bloqueado por incendio activo sobre el propio salón 201
        int nid201 = simInt.navGraph().findSemanticNode("salon_201", 2);
        REQUIRE(nid201 >= 0);
        simInt.addDynamicObstacle("Fuego_Aula201", simInt.navGraph().nodes()[nid201].position, 2, true, 2.8f);
        auto rBlockedDest = ai.processUserTurn("Dirígete al salón 201", 0.96f, 2.0, "Offline", "Docente", "Limpio", 2, cfg, simInt, nullptr);
        CHECK_FALSE(rBlockedDest.validation_passed);

        // Aviso #14 de incertidumbre cuando confianza STT es moderada (0.55)
        auto rModConf = ai.processUserTurn("Dime tu posición actual", 0.55f, 4.0, "Whisper", "Vol1", "Ruido", 2, cfg, simInt, nullptr);
        CHECK(rModConf.validation_passed);
        CHECK(rModConf.grounded_response_text.find("incertidumbre") != std::string::npos);

        // Estado completo de escena JSON (#12)
        std::string sceneJsonStr = AIOrchestratorAndValidator::buildSceneStateJson(simInt, nullptr);
        auto sj = nlohmann::json::parse(sceneJsonStr);
        CHECK(sj["team_avatars"].size() == 5);
        CHECK(sj.contains("stairs_status"));
        CHECK(sj.contains("hazards_and_obstacles"));
        CHECK(sj.value("academic_disclaimer", "") == std::string(kAcademicDisclaimer));
    }

    // 10.6 Evaluador de carpeta .WAV reales (3 hablantes), exportación de rutas/alineación y Purga de Privacidad (#1, #15, #16, #17)
    {
        AudioAndSTTEngine stt;
        REQUIRE(stt.initialize(cfg));
        if (stt.whisperModelLoaded()) {
            std::string wavDir = ConfigLoader::pathToUtf8((fs::u8path(cfg.engine_root) / "assets_demo" / "muestras_wav_prueba").generic_string());
            STTBenchmarkSummary wavSum = TechnicalDebugUI::evaluateRealWavDirectory(wavDir, assets, stt, cfg);
            CHECK(wavSum.total_cases == 3);
            CHECK(wavSum.correct_intents == 3);
            CHECK(wavSum.intent_success_rate > 0.99f);
        }

        fs::path privDir = fs::temp_directory_path() / "unt_privacy_purge_test";
        std::error_code ec;
        fs::create_directories(privDir, ec);
        std::vector<int16_t> dummyVoice(16000, 1200);
        std::string tmpWav = ConfigLoader::pathToUtf8((privDir / "voz_usuario_temporal.wav").generic_string());
        CHECK(AudioAndSTTEngine::savePCM16kHzToWav(tmpWav, dummyVoice));
        CHECK(fs::exists(fs::u8path(tmpWav), ec));

        TTSAndVisemeEngine tts;
        REQUIRE(tts.initialize(cfg));
        CHECK(tts.speakSpanish("Prueba de alineacion temporal de visemas.", 0, glm::vec3(0.0f), &cfg));
        std::string alignCsv = ConfigLoader::pathToUtf8((privDir / "alineacion_visemas_ultimo_turno.csv").generic_string());
        CHECK(tts.exportLastVisemeAlignmentCSV(alignCsv));
        CHECK(fs::exists(fs::u8path(alignCsv), ec));

        MetricsLogger pLogger;
        pLogger.setOutputDirectory(ConfigLoader::pathToUtf8(privDir.generic_string()));
        CHECK(pLogger.exportAgentRoutesCSV(simPhys.agents(), "metricas_rutas_agentes.csv"));
        CHECK(fs::exists(privDir / "metricas_rutas_agentes.csv", ec));

        MultimodalTurnRecord dummyTurn;
        dummyTurn.raw_transcription = "Transcripcion privada de prueba";
        pLogger.recordMultimodalTurn(dummyTurn);
        CHECK(pLogger.exportMultimodalTurnsCSV());
        STTBenchmarkSummary bSum;
        VertexPipelineReport vRep;
        CHECK(pLogger.exportFullExperimentJSON(bSum, vRep));

        // Verificar disclaimer en JSON antes de purgar
        {
            nlohmann::json rj;
            std::ifstream jIn(privDir / "reporte_experimental_completo.json");
            jIn >> rj;
            CHECK(rj.value("academic_disclaimer", "") == std::string(kAcademicDisclaimer));
            CHECK(rj["multimodal_turns"].size() == 1);
        }

        // Ejecutar botón de eliminación de privacidad (Sección 9.5)
        int purged = pLogger.purgeVoiceRecordingsAndTranscriptions(&stt, &tts);
        CHECK(purged >= 4);
        CHECK(pLogger.turnHistory().empty());
        CHECK_FALSE(fs::exists(fs::u8path(tmpWav), ec));
        CHECK_FALSE(fs::exists(privDir / "metricas_turnos_voz_ia.csv", ec));
        CHECK_FALSE(fs::exists(fs::u8path(alignCsv), ec));
        // Las métricas físicas anónimas de rutas de simulación se conservan intactas
        CHECK(fs::exists(privDir / "metricas_rutas_agentes.csv", ec));

        tts.shutdown();
        stt.shutdown();
        fs::remove_all(privDir, ec);
    }
}

TEST_CASE("11. Bloque B Hibrido PRO: Conector Real Gemini HTTPS + ElevenLabs 5 Voces con Timestamps + Failover < 100 ms ante Corte Wi-Fi") {
    EngineEnvConfig liveCfg = ConfigLoader::load();
    CampusWorldAssets assets;
    REQUIRE(assets.loadAll(liveCfg.workspace_root, false));
    SceneBVH bvh;
    bvh.buildFromModel(assets.campus_model);

    // 11.1 Continuidad determinista ante corte abrupto de red / Wi-Fi caído (< 100 ms en circuito abierto)
    {
        EngineEnvConfig cutCfg = liveCfg;
        cutCfg.offline_mode           = false;
        cutCfg.llm_provider           = "gemini";
        cutCfg.gemini_api_key         = "simulated_key_wifi_disconnected";
        cutCfg.llm_endpoint           = "https://127.0.0.1:1/wifi_disconnected";
        cutCfg.llm_connect_timeout_ms = 120;
        cutCfg.llm_timeout_ms         = 180;

        SimulationWorld cutSim;
        cutSim.initialize(assets, &bvh);
        AIOrchestratorAndValidator cutAi;

        // Primer turno detecta caída de red y conmuta sin colgarse a Offline_NLU_Fallback
        auto rCut1 = cutAi.processUserTurn(
            "Evacuar el edificio inmediatamente", 0.97f, 3.0, "Whisper_Local", "Docente", "Limpio",
            0, cutCfg, cutSim, nullptr);
        CHECK(rCut1.validation_passed);
        CHECK(rCut1.actions_executed);
        CHECK(rCut1.llm_backend == "Offline_NLU_Fallback");

        // Segundo turno consecutivo con Wi-Fi cortado: el circuit-breaker conmuta en < 15 ms!
        auto t0 = std::chrono::high_resolution_clock::now();
        auto rCut2 = cutAi.processUserTurn(
            "Dime tu posición actual", 0.97f, 1.0, "Whisper_Local", "Docente", "Limpio",
            0, cutCfg, cutSim, nullptr);
        auto t1 = std::chrono::high_resolution_clock::now();
        double failoverMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
        MESSAGE("Failover con Wi-Fi cortado (circuit-breaker activo) = ", failoverMs, " ms");
        CHECK(failoverMs < 50.0);
        CHECK(rCut2.validation_passed);
        CHECK(rCut2.primary_intent == IntentType::ConsultarEstado);
    }

    // 11.2 Prueba en vivo contra Gemini API + ElevenLabs TTS con timestamps (si existen credenciales reales en .env)
    if (!liveCfg.offline_mode && liveCfg.canUseRemoteAI()) {
        SimulationWorld hybSim;
        hybSim.initialize(assets, &bvh);
        AIOrchestratorAndValidator hybAi;

        bool subOk = hybAi.submitAsyncTurn(
            "Inspecciona la escalera central y dime si está despejada",
            0.98f, 4.0, "Test_Hibrido", "Docente", "Limpio", 0, liveCfg, hybSim, nullptr);
        CHECK(subOk);

        MultimodalTurnRecord hybRec;
        bool gotHyb = false;
        for (int w = 0; w < 400; ++w) {
            if (hybAi.pollAndFinalizeAsyncTurn(liveCfg, hybSim, nullptr, hybRec)) {
                gotHyb = true;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
        }
        REQUIRE(gotHyb);
        MESSAGE("Turno Hibrido IA -> backend=", hybRec.llm_backend, " intent=", intentToString(hybRec.primary_intent),
                " resp=", hybRec.grounded_response_text);
        CHECK(hybRec.validation_passed);
        CHECK(hybRec.actions_executed);
        if (hybRec.llm_backend.find("Gemini_HTTPS") != std::string::npos) {
            CHECK(liveCfg.llm_requests_used >= 1);
            CHECK(liveCfg.totalEstimatedCostUsd() > 0.0);
        }
    }

    if (!liveCfg.offline_mode && liveCfg.canUseRemoteTTS()) {
        TTSAndVisemeEngine hybTts;
        REQUIRE(hybTts.initialize(liveCfg));
        SimulationWorld dummySim;
        dummySim.initialize(assets, nullptr);

        // Frase breve (21 caracteres) para verificar PCM 22050Hz + timestamps reales sin malgastar cuota del usuario
        CHECK(hybTts.speakSpanishAsync("Ruta segura validada.", 0, glm::vec3(0.0f, 1.6f, 0.0f), &liveCfg));
        for (int w = 0; w < 350 && !hybTts.isSpeaking(); ++w) {
            hybTts.update(0.016f, dummySim.agents(), &liveCfg);
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
        }
        MESSAGE("TTS Hibrido -> backend=", hybTts.lastBackendUsed(), " dur=", hybTts.totalDurationSec(),
                "s keyframes=", hybTts.currentTimeline().size());
        CHECK(hybTts.totalDurationSec() > 0.35f);
        CHECK(hybTts.currentTimeline().size() >= 4);
        if (hybTts.lastBackendUsed().find("ElevenLabs") != std::string::npos) {
            CHECK(liveCfg.tts_requests_used >= 1);
        }
        hybTts.shutdown();
    }
}

TEST_CASE("12. Auditoria Ronda Revisor: Assimp .FBX Multi-Nodo Fuera de Escala, NLU/Gemini Contextual Real, 5 Voces + Failover TTS y Desfase > 0") {
    namespace fs = std::filesystem;
    EngineEnvConfig cfg = ConfigLoader::load();

    CampusWorldAssets assets;
    REQUIRE(assets.loadAll(cfg.workspace_root, false));
    SceneBVH bvh;
    bvh.buildFromModel(assets.campus_model);

    // 12.1 Importación Assimp de .FBX multi-nodo en centímetros (155 cm de alto, desplazado a X=500, Z=300) -> auto-normalizado y pickeable
    {
        std::string fbxPath = ConfigLoader::pathToUtf8((fs::u8path(cfg.engine_root) / "assets_demo" / "tripode_alerta_unt.fbx").generic_string());
        std::string fbxErr;
        int fbxIdx = assets.importExternalProp(fbxPath, &fbxErr);
        INFO("importExternalProp(.fbx) err=" << fbxErr);
        REQUIRE(fbxIdx >= 0);
        const ModelGLTF& fbxM = assets.imported_props[fbxIdx];
        REQUIRE_FALSE(fbxM.meshes.empty());
        CHECK(fbxM.meshes[0].primitives.size() == 2); // BaseTripode + CabezalLuminoso con jerarquía padre->hijo aplicada
        CHECK(fbxM.total_triangles == 18);
        // Las coordenadas en cm (155 unidades, trasladadas a 500,-120,300) deben haberse normalizado a escala humana (~1.8 m, base y=0)
        glm::vec3 span = fbxM.local_aabb_max - fbxM.local_aabb_min;
        CHECK(std::fabs(fbxM.local_aabb_min.y) < 1e-3f);
        CHECK(span.y > 1.5f);
        CHECK(span.y < 2.1f);

        SimulationWorld simFbx;
        simFbx.initialize(assets, &bvh);
        int obFbx = simFbx.addImportedMeshObstacle("Tripode_FBX_Test", fbxIdx, glm::vec3(-4.0f, kFloor2Y, -2.1f), 2, 1.0f);
        CHECK(simFbx.obstacles()[obFbx].local_half_extents.x > 0.45f);
        CHECK(simFbx.obstacles()[obFbx].local_half_extents.x < 1.2f);
        CHECK(simFbx.obstacles()[obFbx].hazard_radius >= 1.2f);
        CHECK(simFbx.obstacles()[obFbx].hazard_radius <= 3.0f);

        // Ray picking exacto sobre el cabezal superior (submalla 2 transformada por NodoCabezalSuperior)
        glm::vec3 targetTop(-4.0f, kFloor2Y + 1.45f, -2.1f);
        glm::vec3 ro(-1.8f, kFloor2Y + 1.45f, -2.1f);
        glm::vec3 rd = glm::normalize(targetTop - ro);
        RayPickHit hitFbx = SceneBVH::pickScene(ro, rd, glm::mat4(1.0f), assets, bvh, simFbx.agents(), simFbx.obstacles());
        REQUIRE(hitFbx.hit);
        CHECK(hitFbx.kind == PickTargetKind::DynamicObstacle);
        CHECK(hitFbx.object_id == obFbx);
        CHECK(hitFbx.primitive_index == 1); // Golpeó específicamente la submalla superior CabezalLuminoso!

        // Verificar que la barrera .obj de 1.50m de ancho bloquea realmente en su semiancho real (0.75m), no en un cubo fijo de 0.50m
        std::string objPath = ConfigLoader::pathToUtf8((fs::u8path(cfg.engine_root) / "assets_demo" / "barrera_contencion_unt.obj").generic_string());
        int objIdx = assets.importExternalProp(objPath);
        REQUIRE(objIdx >= 0);
        SimulationWorld simBar;
        simBar.initialize(assets, &bvh);
        int obBar = simBar.addImportedMeshObstacle("Barrera_150cm", objIdx, glm::vec3(8.5f, kFloor1Y, -2.2f), 1, 1.2f);
        CHECK(std::fabs(simBar.obstacles()[obBar].local_half_extents.x - 0.75f) < 0.02f);
        simBar.setControlledAvatar(4, true); // Jhordan en (10.35, 0.14, -2.2), radio 0.36 -> límite X = 8.5 + 0.75 + 0.36 = 9.61
        for (int s = 0; s < 45; ++s) {
            simBar.stepFixed(kFixedTimestepSec, glm::vec2(-1.0f, 0.0f), false, nullptr);
        }
        CHECK(simBar.agents()[4].wall_collisions > 0);
        CHECK(simBar.agents()[4].position.x > 9.58f);
    }

    // 12.2 Nodos semánticos faltantes antes de la revisión: acceso_oeste, banos_piso1 vs banos_piso2 y parámetros enriquecidos
    {
        EngineEnvConfig localCfg = cfg;
        localCfg.offline_mode = true;
        SimulationWorld simNav;
        simNav.initialize(assets, &bvh);
        AIOrchestratorAndValidator ai;

        int nidWest = simNav.navGraph().findSemanticNode("acceso_oeste", 1);
        REQUIRE(nidWest >= 0);
        CHECK(simNav.navGraph().nodes()[nidWest].semantic_tag == "acceso_oeste");

        // Avatar en Piso 2 ordenado ir al baño del primer piso debe ir a Piso 1, no quedarse en Piso 2
        int nidBath1FromF2 = simNav.navGraph().findSemanticNode("banos_piso1", 2);
        REQUIRE(nidBath1FromF2 >= 0);
        CHECK(simNav.navGraph().nodes()[nidBath1FromF2].floor == 1);

        auto rMoveWest = ai.processUserTurn("Dirígete al acceso oeste", 0.97f, 2.0, "Offline", "Docente", "Limpio", 4, localCfg, simNav, nullptr);
        CHECK(rMoveWest.validation_passed);
        CHECK(rMoveWest.actions_executed);

        // Bloquear acceso_oeste con fuego y verificar que "Comprueba si el acceso oeste está abierto" detecta BLOQUEADO (antes daba DESPEJADO por nid=-1!)
        simNav.addDynamicObstacle("Fuego_Oeste", simNav.navGraph().nodes()[nidWest].position, 1, true, 2.5f);
        auto rInspWest = ai.processUserTurn("Comprueba si el acceso oeste está abierto", 0.97f, 2.0, "Offline", "Docente", "Limpio", 4, localCfg, simNav, nullptr);
        CHECK(rInspWest.validation_passed);
        CHECK(rInspWest.grounded_response_text.find("BLOQUEADO") != std::string::npos);

        // Verificar resumen enriquecido de parámetros (#15)
        auto rLights = ai.processUserTurn("Apaga las luces principales, activa las de emergencia y compara la visibilidad",
                                          0.98f, 2.0, "Offline", "Docente", "Limpio", 0, localCfg, simNav, nullptr);
        CHECK(rLights.parameters_summary.find("modo=emergencia+comparar_visibilidad") != std::string::npos);
    }

    // 12.3 Sincronización en vivo de parámetros en Evacuación Masiva (#9)
    {
        SimulationWorld simLive;
        simLive.initialize(assets, &bvh);
        simLive.applyScenarioPreset(ScenarioPreset::MassEvacuationCongestion, 42u);
        CHECK(simLive.agents().size() == 20);
        simLive.params().extra_evacuees_count = 30;
        simLive.params().enable_moving_hazard_in_evac = false;
        simLive.applyLiveParameterChanges();
        CHECK(simLive.agents().size() == 35); // 5 integrantes + 30 evacuados actualizados al instante
        bool anyMov = false;
        for (const auto& ob : simLive.obstacles()) if (ob.is_kinematic_moving) anyMov = true;
        CHECK_FALSE(anyMov);

        simLive.params().extra_evacuees_count = 8;
        simLive.params().enable_moving_hazard_in_evac = true;
        simLive.applyLiveParameterChanges();
        CHECK(simLive.agents().size() == 13);
        for (const auto& ob : simLive.obstacles()) if (ob.is_kinematic_moving) anyMov = true;
        CHECK(anyMov);
    }

    // 12.4 Failover de ElevenLabs ante corte de red en pleno speakSpanishAsync + Desfase real > 0 ms + Sync MetricsLogger
    {
        EngineEnvConfig cutTtsCfg = cfg;
        cutTtsCfg.offline_mode          = false;
        cutTtsCfg.tts_provider          = "elevenlabs";
        cutTtsCfg.elevenlabs_api_key    = "simulated_key_wifi_cut";
        cutTtsCfg.elevenlabs_endpoint   = "https://127.0.0.1:1/tts_wifi_disconnected";
        cutTtsCfg.elevenlabs_timeout_ms = 180;

        SimulationWorld cutSim;
        cutSim.initialize(assets, nullptr);
        TTSAndVisemeEngine cutTts;
        REQUIRE(cutTts.initialize(cutTtsCfg));

        MetricsLogger cutLog;
        MultimodalTurnRecord pendingTurn;
        pendingTurn.tts_backend = "ElevenLabs_Pending";
        pendingTurn.measured_lipsync_offset_ms = 0.0f;
        cutLog.recordMultimodalTurn(pendingTurn);

        // 1er turno: ElevenLabs falla por corte de red -> hilo trabajador cae automáticamente a espeak-ng_Local sin perder el audio!
        CHECK(cutTts.speakSpanishAsync("Alerta de corte de red, conmutando a voz local.", 1, glm::vec3(0.0f, 1.6f, 0.0f), &cutTtsCfg));
        for (int w = 0; w < 200 && !cutTts.isSpeaking(); ++w) {
            cutTts.update(kFixedTimestepSec, cutSim.agents(), &cutTtsCfg);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        REQUIRE(cutTts.isSpeaking());
        CHECK(cutTts.lastBackendUsed() == "espeak-ng_Local");
        for (int u = 0; u < 10; ++u) cutTts.update(kFixedTimestepSec, cutSim.agents(), &cutTtsCfg);
        // L6: el desfase ahora es MEDIDO (correlación cruzada, ventana ±150 ms), no una fórmula
        CHECK(cutTts.measuredAudioVisemeDesfaseMs() >= -150.0f);
        CHECK(cutTts.measuredAudioVisemeDesfaseMs() <= 150.0f);

        cutLog.updateLatestTurnTtsMetrics(cutTts.lastBackendUsed(), cutTts.measuredAudioVisemeDesfaseMs());
        CHECK(cutLog.turnHistory().back().tts_backend == "espeak-ng_Local");
        CHECK(cutLog.turnHistory().back().measured_lipsync_offset_ms > -900.0f);

        // 2do turno consecutivo con red cortada: circuit-breaker conmuta a espeak-ng_Local en < 50 ms!
        auto t0 = std::chrono::high_resolution_clock::now();
        CHECK(cutTts.speakSpanish("Segundo aviso local instantaneo.", 2, glm::vec3(0.0f, 1.6f, 0.0f), &cutTtsCfg));
        auto t1 = std::chrono::high_resolution_clock::now();
        double ttsFailoverMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
        MESSAGE("Failover TTS con Wi-Fi cortado (circuit-breaker activo) = ", ttsFailoverMs, " ms");
        CHECK(ttsFailoverMs < 50.0);
        CHECK(cutTts.lastBackendUsed() == "espeak-ng_Local");
        cutTts.shutdown();
    }

    // 12.5 Gemini Contextual Real sin sobrescritura de preGuardActions + Retry 404 con :generateContent + Voces ElevenLabs adicionales
    if (!cfg.offline_mode && cfg.canUseRemoteAI()) {
        SimulationWorld ctxSim;
        ctxSim.initialize(assets, &bvh);
        // Colocar incendio específicamente en Escalera_Central (NO en Escalera_LadoB que es el fallback ciego del NLU local)
        int nidCentral = ctxSim.navGraph().findSemanticNode("escalera_central", 2);
        REQUIRE(nidCentral >= 0);
        ctxSim.addDynamicObstacle("Fuego_Escalera_Central", ctxSim.navGraph().nodes()[nidCentral].position, 2, true, 3.0f);

        AIOrchestratorAndValidator ctxAi;
        // Frase donde el NLU local produciría [Inspeccionar("escalera_lado_b")] (falso DESPEJADO), pero Gemini lee hazards_and_obstacles!
        auto rFireCtx = ctxAi.processUserTurn(
            "Inspecciona el tramo exacto donde está activo el fuego ahora mismo",
            0.98f, 3.0, "Test_Contextual", "Docente", "Limpio", 2, cfg, ctxSim, nullptr);
        MESSAGE("Gemini Contextual Fuego -> backend=", rFireCtx.llm_backend, " params=", rFireCtx.parameters_summary,
                " resp=", rFireCtx.grounded_response_text);
        CHECK(rFireCtx.validation_passed);
        CHECK(rFireCtx.llm_backend.find("Gemini_HTTPS") != std::string::npos);
        CHECK(rFireCtx.parameters_summary.find("escalera_central") != std::string::npos);
        CHECK(rFireCtx.grounded_response_text.find("BLOQUEADO") != std::string::npos);

        // Probar retry automático 404 cuando LLM_ENDPOINT trae un modelo retirado incrustado con :generateContent
        EngineEnvConfig legacyEpCfg = cfg;
        legacyEpCfg.llm_model    = "gemini-2.0-flash";
        legacyEpCfg.llm_endpoint = "https://generativelanguage.googleapis.com/v1beta/models/gemini-2.0-flash:generateContent";
        auto rRetry404 = ctxAi.processUserTurn(
            "Ve hacia la sala de informática del tercer piso",
            0.98f, 3.0, "Test_Retry404", "Docente", "Limpio", 0, legacyEpCfg, ctxSim, nullptr);
        MESSAGE("Gemini Retry404 -> backend=", rRetry404.llm_backend, " params=", rRetry404.parameters_summary);
        CHECK(rRetry404.validation_passed);
        CHECK(rRetry404.llm_backend.find("gemini-3.5-flash-lite") != std::string::npos);
        CHECK(rRetry404.parameters_summary.find("laboratorio_pool17_salon_301") != std::string::npos);
    }

    if (!cfg.offline_mode && cfg.canUseRemoteTTS()) {
        TTSAndVisemeEngine multiVoiceTts;
        REQUIRE(multiVoiceTts.initialize(cfg));
        // Verificar síntesis real en una segunda voz masculina distinta (Abdías, slot 1 != Omar slot 0)
        CHECK(multiVoiceTts.speakSpanish("Salida despejada.", 1, glm::vec3(0.0f, 1.6f, 0.0f), &cfg));
        CHECK(multiVoiceTts.lastBackendUsed().find("ElevenLabs") != std::string::npos);
        CHECK(multiVoiceTts.lastVoiceUsed() == cfg.elevenlabs_voice_ids[1]);
        CHECK(multiVoiceTts.lastVoiceUsed() != cfg.elevenlabs_voice_ids[0]);
        multiVoiceTts.shutdown();
    }
}

TEST_CASE("13. Colisiones Estrictas Anti-Traspaso de Paredes (0 Aristas ni Pasos Cruzando Muros + Evacuacion Completa)") {
    EngineEnvConfig cfg = ConfigLoader::load();
    CampusWorldAssets assets;
    std::string err;
    REQUIRE(assets.loadAll(cfg.workspace_root, false, &err));

    SceneBVH bvh;
    bvh.buildFromModel(assets.campus_model);
    REQUIRE(bvh.nodes().size() > 1000);

    SimulationWorld sim;
    sim.initialize(assets, &bvh);

    // 13.1 CERO aristas del grafo de navegación pueden cruzar un muro vertical real en campus_3_pisos.glb
    int wallCrossingEdges = 0;
    const auto& nodes = sim.navGraph().nodes();
    const auto& adj   = sim.navGraph().adjacency();
    for (size_t u = 0; u < nodes.size(); ++u) {
        for (const auto& e : adj[u]) {
            if (e.to_node <= static_cast<int>(u)) continue;
            if (bvh.segmentHitsWall(nodes[u].position, nodes[e.to_node].position, 0.0f)) {
                MESSAGE("ARISTA CRUZA MURO: ", nodes[u].name, " -> ", nodes[e.to_node].name);
                ++wallCrossingEdges;
            }
        }
    }
    CHECK(wallCrossingEdges == 0);

    // 13.2 Verificar ingreso real por puerta abierta al Laboratorio POOL-17 (Salón 301) y salida sin atravesar pared
    int labId = sim.navGraph().findSemanticNode("laboratorio_pool17_salon_301", 3);
    REQUIRE(labId >= 0);
    sim.commandAgentToPosition(0, nodes[labId].position, AgentState::Explorar, PathAlgorithm::AStar);
    int labWallCrossings = 0;
    for (int step = 0; step < 900; ++step) {
        glm::vec3 prevP = sim.agents()[0].position;
        sim.stepFixed(kFixedTimestepSec, glm::vec2(0.0f), false, nullptr);
        glm::vec3 curP  = sim.agents()[0].position;
        if (glm::length(curP - prevP) > 1e-4f && bvh.segmentHitsWall(prevP, curP, 0.0f)) {
            ++labWallCrossings;
        }
        if (!sim.agents()[0].has_active_goal) break;
    }
    CHECK(labWallCrossings == 0);
    CHECK(glm::length(glm::vec2(sim.agents()[0].position.x - nodes[labId].position.x,
                                sim.agents()[0].position.z - nodes[labId].position.z)) < 1.2f);

    // 13.3 Verificar evacuación COMPLETA y 0 traspasos de paredes en los 3 escenarios de emergencia (Incendio, Sismo, Masiva)
    const ScenarioPreset scenarios[3] = {
        ScenarioPreset::FireWithVisibilityLoss,
        ScenarioPreset::EarthquakeBlockedStairs,
        ScenarioPreset::MassEvacuationCongestion
    };
    const char* scNames[3] = {"Incendio+Humo", "Sismo_Escaleras_Bloq", "Evacuacion_Masiva_20"};

    for (int sc = 0; sc < 3; ++sc) {
        SimulationWorld evSim;
        evSim.initialize(assets, &bvh);
        if (scenarios[sc] == ScenarioPreset::MassEvacuationCongestion) {
            evSim.params().extra_evacuees_count = 15;
            evSim.params().enable_moving_hazard_in_evac = true;
        }
        evSim.applyScenarioPreset(scenarios[sc], 2026u);

        int totalPassThroughs = 0;
        const int maxSteps = 120 * 60; // hasta 120 s de simulación física real a 60 Hz
        for (int step = 0; step < maxSteps; ++step) {
            std::vector<glm::vec3> prevPos(evSim.agents().size());
            for (size_t i = 0; i < evSim.agents().size(); ++i) prevPos[i] = evSim.agents()[i].position;

            evSim.stepFixed(kFixedTimestepSec, glm::vec2(0.0f), false, nullptr);

            int evacCnt = 0;
            for (size_t i = 0; i < evSim.agents().size(); ++i) {
                if (evSim.agents()[i].evacuated) ++evacCnt;
                glm::vec3 curP = evSim.agents()[i].position;
                if (glm::length(curP - prevPos[i]) > 1e-4f && bvh.segmentHitsWall(prevPos[i], curP, 0.0f)) {
                    ++totalPassThroughs;
                }
            }
            if (evacCnt == static_cast<int>(evSim.agents().size())) break;
        }

        auto snap = evSim.buildMetricsSnapshot(60.0f, 18.0f, 85.6f);
        MESSAGE("Escenario ", std::string(scNames[sc]), ": evacuados=", snap.evacuated_count, "/", snap.total_agents,
                " t=", snap.sim_time_sec, "s dist_prom=", snap.avg_distance_m,
                "m traspasos_muro=", totalPassThroughs, " colisiones_borde=", snap.total_wall_hits);
        for (const auto& ag : evSim.agents()) {
            if (!ag.evacuated) {
                glm::vec3 wp = (ag.current_waypoint_idx < static_cast<int>(ag.current_path.waypoints.size()))
                               ? ag.current_path.waypoints[ag.current_waypoint_idx] : glm::vec3(0.0f);
                MESSAGE("  NO_EVAC ", ag.name, " P", ag.floor, " pos=(", ag.position.x, ",", ag.position.y, ",", ag.position.z,
                        ") trapped=", ag.trapped_no_route, " goal=", ag.has_active_goal,
                        " wp=(", wp.x, ",", wp.y, ",", wp.z, ") hits=", ag.wall_collisions);
            }
        }
        CHECK(totalPassThroughs == 0);
        CHECK(snap.evacuated_count == snap.total_agents);
    }
}

TEST_CASE("14. Camara Libre: collide-and-slide contra muros (no se traba al caminar pegado a la pared)") {
    // Muro sintético vertical en x = 1.0 (z de -10 a 10, alto 3 m)
    ModelGLTF wallModel;
    wallModel.meshes.resize(1);
    MeshPrimitive quad;
    const glm::vec3 corners[4] = { {1.0f, 0.0f, -10.0f}, {1.0f, 0.0f, 10.0f}, {1.0f, 3.0f, 10.0f}, {1.0f, 3.0f, -10.0f} };
    for (const auto& c : corners) { Vertex3D v; v.position = c; quad.vertices.push_back(v); }
    quad.indices = { 0, 1, 2, 0, 2, 3 };
    wallModel.meshes[0].primitives.push_back(quad);
    SceneNode node;
    node.mesh_index = 0;
    wallModel.nodes.push_back(node);
    wallModel.total_triangles = 2;

    SceneBVH bvh;
    bvh.buildFromModel(wallModel);
    const float r = 0.30f;

    // 1. De frente contra el muro: se detiene a ~radio del muro, sin atravesarlo
    glm::vec2 m1 = bvh.slideMoveXZ(glm::vec3(0.0f), glm::vec2(2.0f, 0.0f), r);
    CHECK(m1.x <= 1.0f - r + 1e-3f);
    CHECK(m1.x > 0.6f);
    CHECK(std::fabs(m1.y) < 1e-3f);

    // 2. En diagonal contra el muro: desliza a lo largo de él (antes se trababa en ambos ejes)
    glm::vec2 m2 = bvh.slideMoveXZ(glm::vec3(0.0f), glm::vec2(2.0f, 2.0f), r);
    CHECK(m2.x <= 1.0f - r + 1e-3f);
    CHECK(m2.y > 1.5f);

    // 3. Caminando en paralelo pegado a la pared (a 0.33 m): avanza completo
    glm::vec2 m3 = bvh.slideMoveXZ(glm::vec3(0.67f, 0.0f, 0.0f), glm::vec2(0.0f, 1.0f), r);
    CHECK(m3.y == doctest::Approx(1.0f).epsilon(0.01));
    CHECK(std::fabs(m3.x) < 1e-3f);

    // 4. Metido dentro de la holgura (a 0.15 m del muro): lo empuja hacia afuera
    glm::vec2 m4 = bvh.slideMoveXZ(glm::vec3(0.85f, 0.0f, 0.0f), glm::vec2(0.0f), r);
    CHECK(0.85f + m4.x <= 1.0f - r + 1e-3f);

    // 5. Alejándose del muro estando pegado: sale sin resistencia
    glm::vec2 m5 = bvh.slideMoveXZ(glm::vec3(0.69f, 0.0f, 0.0f), glm::vec2(-0.5f, 0.0f), r);
    CHECK(m5.x < -0.45f);
}

// Diagnóstico de movimiento con la misma secuencia del video de demostración: detecta agentes que dan vueltas
// en bucle, que se quedan trabados con un destino pendiente o que se meten unos dentro de otros.
TEST_CASE("15. Movimiento de agentes: sin bucles, sin trabarse y sin solaparse (secuencia del video demo)") {
    EngineEnvConfig cfg = ConfigLoader::load();
    cfg.offline_mode = true;
    CampusWorldAssets assets;
    std::string err;
    REQUIRE(assets.loadAll(cfg.workspace_root, false, &err));
    SceneBVH bvh;
    bvh.buildFromModel(assets.campus_model);
    AIOrchestratorAndValidator ai;

    struct MotionStats { int loops = 0; int stuck = 0; int overlapSamples = 0; float maxPenetration = 0.0f; };
    auto runPhase = [&](SimulationWorld& s, float seconds, const std::string& label) {
        MotionStats st;
        const size_t n = s.agents().size();
        std::vector<std::vector<glm::vec3>> hist(n);
        std::vector<float> lastLoopT(n, -100.0f), lastStuckT(n, -100.0f), lastStateChangeT(n, -100.0f);
        std::vector<int> prevState(n, -1);
        const int steps = static_cast<int>(seconds * 60.0f);
        for (int step = 0; step < steps; ++step) {
            s.stepFixed(kFixedTimestepSec, glm::vec2(0.0f), false, nullptr);
            if (step % 6 != 0) continue; // muestreo a 10 Hz
            const float t = static_cast<float>(step) / 60.0f;
            const auto& ags = s.agents();
            for (size_t i = 0; i < n; ++i) {
                const AgentRuntime& a = ags[i];
                // Un cambio de tarea (p. ej. alcanzó al compañero y ahora evacúa) puede implicar media vuelta legítima
                if (static_cast<int>(a.state) != prevState[i]) { prevState[i] = static_cast<int>(a.state); lastStateChangeT[i] = t; }
                if (a.evacuated || a.manual_control || !a.has_active_goal) { hist[i].clear(); continue; }
                hist[i].push_back(a.position);
                if (hist[i].size() > 40) hist[i].erase(hist[i].begin());
                if (hist[i].size() == 40) {
                    float traveled = 0.0f;
                    for (size_t k = 1; k < hist[i].size(); ++k) traveled += glm::length(hist[i][k] - hist[i][k - 1]);
                    const float net = glm::length(hist[i].back() - hist[i].front());
                    if (traveled > 3.0f && net < 1.0f && t - lastLoopT[i] > 4.0f && t - lastStateChangeT[i] > 4.0f) {
                        ++st.loops; lastLoopT[i] = t;
                        MESSAGE("  BUCLE ", label, " ", a.name, " t=", t, " recorrio=", traveled, "m neto=", net, "m");
                    }
                }
                if (hist[i].size() >= 20) {
                    const float net2 = glm::length(hist[i].back() - hist[i][hist[i].size() - 20]);
                    if (net2 < 0.15f && t - lastStuckT[i] > 2.0f) {
                        ++st.stuck; lastStuckT[i] = t;
                        MESSAGE("  TRABADO ", label, " ", a.name, " t=", t, " pos=(", a.position.x, ",", a.position.y, ",", a.position.z, ")");
                    }
                }
            }
            for (size_t i = 0; i < n; ++i) {
                for (size_t j = i + 1; j < n; ++j) { // incluye a los ya evacuados (antes se amontonaban en la salida)
                    if (std::fabs(ags[i].position.y - ags[j].position.y) > 1.0f) continue;
                    const float d = glm::length(glm::vec2(ags[i].position.x - ags[j].position.x, ags[i].position.z - ags[j].position.z));
                    const float minD = (ags[i].radius + ags[j].radius) * 0.70f;
                    if (d < minD) {
                        ++st.overlapSamples;
                        st.maxPenetration = std::max(st.maxPenetration, minD - d);
                    }
                }
            }
        }
        float walked = 0.0f;
        int evac = 0;
        for (const auto& a : s.agents()) { walked += a.distance_traveled_m; if (a.evacuated) ++evac; }
        MESSAGE(label, ": bucles=", st.loops, " trabados=", st.stuck, " muestras_solapadas=", st.overlapSamples,
                " max_penetracion=", st.maxPenetration, "m | recorrido_acumulado=", walked, "m evacuados=", evac,
                "/", s.agents().size());
        return st;
    };
    auto order = [&](SimulationWorld& s, const std::string& txt, int av) {
        ai.processUserTurn(txt, 0.98f, 4.2, "Texto_Docente", "Docente", "Limpio", av, cfg, s, nullptr);
    };

    MotionStats total;
    auto acc = [&](const MotionStats& m) {
        total.loops += m.loops; total.stuck += m.stuck; total.overlapSamples += m.overlapSamples;
        total.maxPenetration = std::max(total.maxPenetration, m.maxPenetration);
    };

    // A) Los 5 comandos oficiales encadenados (como en el video)
    SimulationWorld sim;
    sim.initialize(assets, &bvh);
    order(sim, "Dirígete al laboratorio, verifica si la salida está bloqueada y busca una ruta alternativa", 0);
    acc(runPhase(sim, 15.0f, "Cmd1"));
    order(sim, "Simula un incendio cerca de la escalera y dime cuántos agentes no pueden evacuar", 1);
    acc(runPhase(sim, 20.0f, "Cmd2"));
    order(sim, "Acompaña al avatar más alejado de la salida y explica por qué elegiste esa ruta", 2);
    const glm::vec3 danielBefore = sim.agents()[2].position;
    acc(runPhase(sim, 70.0f, "Cmd3")); // Omar espera en el piso 3: Daniel cruza el piso 1 y sube por la escalera central (~100 m)
    {
        const AgentRuntime& dan = sim.agents()[2];
        const AgentRuntime& om  = sim.agents()[0];
        MESSAGE("Cmd3 Omar: pos=(", om.position.x, ",", om.position.y, ",", om.position.z, ") estado=", static_cast<int>(om.state),
                " meta=", om.has_active_goal, " evacuado=", om.evacuated, " | Daniel pos=(", dan.position.x, ",", dan.position.y, ",",
                dan.position.z, ") dist=", glm::length(om.position - dan.position), " wp=", dan.current_waypoint_idx, "/",
                dan.current_path.waypoints.size(), " meta=(", dan.goal_position.x, ",", dan.goal_position.y, ",", dan.goal_position.z, ")",
                " atrapado=", dan.trapped_no_route);
        MESSAGE("Cmd3 Daniel: se movio ", glm::length(dan.position - danielBefore), " m, estado=", static_cast<int>(dan.state),
                " acompanando=", dan.companion_target_id, " evacuado=", dan.evacuated, " recorrido=", dan.distance_traveled_m, "m");
        CHECK((glm::length(dan.position - danielBefore) > 3.0f || dan.evacuated)); // acompañar implica desplazarse de verdad
        CHECK(dan.companion_target_id < 0); // alcanzó al compañero (luego evacúan juntos)
    }
    order(sim, "Apaga las luces principales, activa las de emergencia y compara la visibilidad", 3);
    acc(runPhase(sim, 10.0f, "Cmd4"));
    order(sim, "Detente, cancela la orden anterior y dime tu posición actual", 4);
    acc(runPhase(sim, 10.0f, "Cmd5"));

    // B) Evacuación masiva con 25 agentes y obstáculo móvil
    SimulationWorld mass;
    mass.initialize(assets, &bvh);
    mass.params().extra_evacuees_count = 20;
    mass.applyScenarioPreset(ScenarioPreset::MassEvacuationCongestion, 2026u);
    acc(runPhase(mass, 40.0f, "Masiva25"));

    // C) Prueba integradora: barrera movida por el docente + incendio en el acceso principal
    SimulationWorld integ;
    integ.initialize(assets, &bvh);
    const int ob = integ.addDynamicObstacle("Barrera_Docente_P2", glm::vec3(-9.6f, kFloor2Y, -2.10f), 2, false, 1.15f);
    integ.obstacles()[static_cast<size_t>(ob)].position.x += 2.4f;
    integ.notifyObstaclesChanged();
    order(integ, "Se ha producido un incendio en el acceso principal. Identifica a las personas en mayor riesgo, "
                 "calcula rutas alternativas y explícame tu decisión", 2);
    acc(runPhase(integ, 30.0f, "Integradora"));

    MESSAGE("TOTAL: bucles=", total.loops, " trabados=", total.stuck, " muestras_solapadas=", total.overlapSamples,
            " max_penetracion=", total.maxPenetration, "m");
    CHECK(total.loops == 0);
    CHECK(total.stuck <= 2);
    CHECK(total.maxPenetration < 0.10f);
}
