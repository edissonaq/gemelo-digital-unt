#include "sim/simulation.hpp"

#include <algorithm>
#include <cmath>
#include <cctype>
#include <random>

namespace unt {

int SimulationWorld::floorFromY(float y) {
    if (y >= 5.25f) return 3;
    if (y >= 1.85f) return 2;
    return 1;
}

void SimulationWorld::initialize(const CampusWorldAssets& assets, const SceneBVH* campusBvh) {
    assets_ = &assets;
    bvh_    = campusBvh;
    nav_.buildUNT3FloorGraph(assets, campusBvh);

    sim_time_sec_              = 0.0;
    accumulator_sec_           = 0.0;
    fixed_steps_               = 0;
    last_kinematic_replan_sec_ = -1.0;
    obstacles_.clear();
    spawnTeamAvatars();
}

void SimulationWorld::spawnTeamAvatars() {
    agents_.clear();
    animators_.clear();
    if (!assets_) return;

    for (size_t i = 0; i < assets_->avatar_spawns.size(); ++i) {
        const auto& sp = assets_->avatar_spawns[i];
        AgentRuntime ag;
        ag.id                  = static_cast<int>(i);
        ag.name                = sp.name;
        ag.is_main_team_avatar = true;
        ag.avatar_asset_index  = static_cast<int>(i);
        ag.floor               = sp.floor;
        ag.current_zone        = sp.zone;
        ag.position            = sp.position;
        // Orientación inicial natural hacia el corredor central
        ag.yaw_rad             = glm::radians(sp.yaw_deg + 180.0f);
        ag.state               = AgentState::Esperar;
        ag.desired_speed_mps   = params_.base_agent_speed_mps;
        ag.effective_speed_mps = params_.base_agent_speed_mps;
        agents_.push_back(ag);

        AvatarAnimator anim;
        if (i < assets_->avatar_models.size()) {
            anim.bindModel(&assets_->avatar_models[i]);
        }
        animators_.push_back(std::move(anim));
    }
    recomputeAgentRiskAndEnvironment(nullptr);
}

void SimulationWorld::applyLiveParameterChanges() {
    params_.extra_evacuees_count  = std::clamp(params_.extra_evacuees_count, 0, 40);
    params_.base_smoke_extinction = std::clamp(params_.base_smoke_extinction, 0.04f, 0.95f);
    params_.base_agent_speed_mps  = std::clamp(params_.base_agent_speed_mps, 0.80f, 4.50f);
    params_.max_accel_mps2        = std::clamp(params_.max_accel_mps2, 0.80f, 9.50f);
    params_.max_decel_mps2        = std::clamp(params_.max_decel_mps2, 1.00f, 12.0f);

    // Si estamos en Evacuación Masiva, sincronizar en vivo la cantidad de evacuados extra y el obstáculo móvil
    if (scenario_ == ScenarioPreset::MassEvacuationCongestion) {
        int currentExtra = 0;
        for (const auto& ag : agents_) if (!ag.is_main_team_avatar) ++currentExtra;
        if (currentExtra > params_.extra_evacuees_count) {
            int toRemove = currentExtra - params_.extra_evacuees_count;
            while (toRemove > 0 && !agents_.empty() && !agents_.back().is_main_team_avatar) {
                agents_.pop_back();
                --toRemove;
            }
            if (active_avatar_idx_ >= static_cast<int>(agents_.size())) active_avatar_idx_ = 0;
        } else if (currentExtra < params_.extra_evacuees_count) {
            const glm::vec3 extraSpawns[15] = {
                { 4.4f, kFloor3Y,  2.15f}, {-8.0f, kFloor3Y,  2.15f}, {-31.2f, kFloor3Y, -6.30f}, {-43.4f, kFloor3Y, -6.30f}, {-55.6f, kFloor3Y, -6.30f},
                { 4.4f, kFloor2Y,  2.15f}, {-8.0f, kFloor2Y,  2.15f}, {-20.2f, kFloor2Y,  2.15f}, {-31.2f, kFloor2Y, -6.30f}, {-43.4f, kFloor2Y, -6.30f},
                { 4.4f, kFloor1Y,  2.15f}, {-8.0f, kFloor1Y,  2.15f}, {-20.2f, kFloor1Y,  2.15f}, {-31.2f, kFloor1Y, -6.30f}, {-55.6f, kFloor1Y, -6.30f}
            };
            std::mt19937 rng(params_.scenario_seed + static_cast<uint32_t>(currentExtra));
            std::uniform_real_distribution<float> jitter(-0.22f, 0.22f);
            for (int k = currentExtra; k < params_.extra_evacuees_count; ++k) {
                AgentRuntime aux;
                aux.id                  = static_cast<int>(agents_.size());
                aux.name                = "Estudiante_" + std::to_string(k + 1);
                aux.is_main_team_avatar = false;
                aux.avatar_asset_index  = k % 5;
                aux.position            = extraSpawns[k % 15] + glm::vec3(jitter(rng), 0.0f, jitter(rng));
                aux.floor               = floorFromY(aux.position.y);
                aux.current_zone        = "Aula_Piso_" + std::to_string(aux.floor);
                aux.desired_speed_mps   = params_.base_agent_speed_mps * (0.88f + 0.06f * (k % 3));
                int newIdx = static_cast<int>(agents_.size());
                agents_.push_back(aux);
                commandAgentEvacuate(newIdx, PathAlgorithm::AStar);
            }
        }

        int movIdx = -1;
        for (size_t i = 0; i < obstacles_.size(); ++i) {
            if (obstacles_[i].is_kinematic_moving) { movIdx = static_cast<int>(i); break; }
        }
        if (params_.enable_moving_hazard_in_evac && movIdx < 0) {
            addKinematicMovingObstacle(
                "Escombro_Movil_Desprendimiento_P2",
                glm::vec3(-15.5f, kFloor2Y, -2.1f),
                glm::vec3(0.0f, 0.0f, 1.25f),
                2, 1.65f, 1.35f);
        } else if (!params_.enable_moving_hazard_in_evac && movIdx >= 0) {
            removeDynamicObstacle(movIdx);
        }
    }

    for (auto& ag : agents_) {
        ag.desired_speed_mps = ag.is_main_team_avatar ? params_.base_agent_speed_mps : (params_.base_agent_speed_mps * 0.92f);
    }
    for (auto& ob : obstacles_) {
        if (ob.is_fire_smoke) {
            ob.smoke_extinction = params_.base_smoke_extinction;
        }
    }
    recomputeAgentRiskAndEnvironment(nullptr);
}

void SimulationWorld::applyScenarioPreset(ScenarioPreset preset, uint32_t randomSeed) {
    scenario_                  = preset;
    params_.scenario_seed      = randomSeed;
    sim_time_sec_              = 0.0;
    accumulator_sec_           = 0.0;
    fixed_steps_               = 0;
    last_kinematic_replan_sec_ = -1.0;
    obstacles_.clear();
    next_obstacle_id_ = 1;
    spawnTeamAvatars();

    if (preset == ScenarioPreset::NormalExploration) {
        recommended_lighting_ = LightingPreset::DayNormal;
        nav_.updateDynamicHazards(obstacles_);
        // Poner a Eduardo en modo Explorar patrullando pasillo Piso 2 como demostración viva
        if (agents_.size() >= 4) {
            commandAgentToPosition(3, glm::vec3(-9.4f, kFloor2Y, -2.1f), AgentState::Explorar);
        }
        return;
    }

    if (preset == ScenarioPreset::FireWithVisibilityLoss) {
        // (a) Incendio activo con humo volumétrico bloqueando Escalera Lado B (Piso 3 y Piso 2)
        recommended_lighting_ = LightingPreset::FireAndSmoke;
        addDynamicObstacle("Fuego_Escalera_LadoB_P3", glm::vec3(12.6f, kFloor3Y, -0.3f), 3, true, 2.5f);
        addDynamicObstacle("Humo_Denso_Escalera_LadoB_P2", glm::vec3(12.6f, kFloor2Y, -0.3f), 2, true, 2.5f);
        nav_.updateDynamicHazards(obstacles_);

        // Omar advierte brevemente y todos los 5 integrantes evacúan recalculando por Escalera Central
        commandAllEvacuate(PathAlgorithm::AStar);
        if (!agents_.empty()) agents_[0].state = AgentState::Advertir;
    } else if (preset == ScenarioPreset::EarthquakeBlockedStairs) {
        // (b) Sismo con colapso de escombros dentro de las cajas de Escalera Lado B y Escalera Central
        //     -> bloquea ambas escaleras obligando la ruta larga segura por Escalera_LadoA_Oeste sin tapar el pasillo libre
        recommended_lighting_ = LightingPreset::EmergencyLights;
        addDynamicObstacle("Escombros_Sismo_Escalera_LadoB_P2",   glm::vec3(12.75f, kFloor2Y, 0.80f), 2, false, 2.0f);
        addDynamicObstacle("Escombros_Sismo_Escalera_Central_P2", glm::vec3(-31.90f, kFloor2Y, 0.80f), 2, false, 2.0f);
        addDynamicObstacle("Escombros_Sismo_Escalera_LadoB_P3",   glm::vec3(12.75f, kFloor3Y, 0.80f), 3, false, 2.0f);
        addDynamicObstacle("Escombros_Sismo_Escalera_Central_P3", glm::vec3(-31.90f, kFloor3Y, 0.80f), 3, false, 2.0f);
        nav_.updateDynamicHazards(obstacles_);
        commandAllEvacuate(PathAlgorithm::AStar);
    } else if (preset == ScenarioPreset::MassEvacuationCongestion) {
        // (c) Evacuación masiva reproducible (semilla parametrizable) + obstáculo dinámico en caída/desplazamiento
        recommended_lighting_ = LightingPreset::EmergencyLights;
        addDynamicObstacle("Obstaculo_Pasillo_Este_P2", glm::vec3(-6.80f, kFloor2Y, -2.10f), 2, false, 1.15f);

        if (params_.enable_moving_hazard_in_evac) {
            addKinematicMovingObstacle(
                "Escombro_Movil_Desprendimiento_P2",
                glm::vec3(-12.50f, kFloor2Y, -2.10f),
                glm::vec3(0.0f, 0.0f, 1.15f),
                2,
                1.65f,
                1.15f);
        }

        std::mt19937 rng(randomSeed);
        const glm::vec3 extraSpawns[15] = {
            { 4.4f, kFloor3Y,  2.15f}, {-8.0f, kFloor3Y,  2.15f}, {-31.2f, kFloor3Y, -6.30f}, {-43.4f, kFloor3Y, -6.30f}, {-55.6f, kFloor3Y, -6.30f},
            { 4.4f, kFloor2Y,  2.15f}, {-8.0f, kFloor2Y,  2.15f}, {-20.2f, kFloor2Y,  2.15f}, {-31.2f, kFloor2Y, -6.30f}, {-43.4f, kFloor2Y, -6.30f},
            { 4.4f, kFloor1Y,  2.15f}, {-8.0f, kFloor1Y,  2.15f}, {-20.2f, kFloor1Y,  2.15f}, {-31.2f, kFloor1Y, -6.30f}, {-55.6f, kFloor1Y, -6.30f}
        };
        std::uniform_real_distribution<float> jitter(-0.22f, 0.22f);
        const int extraCount = std::clamp(params_.extra_evacuees_count, 0, 40);
        for (int k = 0; k < extraCount; ++k) {
            AgentRuntime aux;
            aux.id                  = static_cast<int>(agents_.size());
            aux.name                = "Estudiante_" + std::to_string(k + 1);
            aux.is_main_team_avatar = false;
            aux.avatar_asset_index  = k % 5;
            aux.position            = extraSpawns[k % 15] + glm::vec3(jitter(rng), 0.0f, jitter(rng));
            aux.floor               = floorFromY(aux.position.y);
            aux.current_zone        = "Aula_Piso_" + std::to_string(aux.floor);
            aux.desired_speed_mps   = params_.base_agent_speed_mps * (0.88f + 0.06f * (k % 3));
            agents_.push_back(aux);
        }
        nav_.updateDynamicHazards(obstacles_);
        commandAllEvacuate(PathAlgorithm::AStar);
    }
}

int SimulationWorld::addDynamicObstacle(const std::string& name, const glm::vec3& pos, int floor, bool isFireSmoke, float radius) {
    DynamicObstacle ob;
    ob.id                = next_obstacle_id_++;
    ob.name              = name;
    ob.active            = true;
    ob.is_fire_smoke     = isFireSmoke;
    ob.blocks_navigation = true;
    ob.floor             = floor;
    ob.position          = pos;
    ob.scale             = isFireSmoke ? glm::vec3(1.1f, 1.0f, 1.1f) : glm::vec3(1.6f, 1.35f, 1.6f);
    ob.hazard_radius     = radius;
    ob.smoke_extinction  = isFireSmoke ? params_.base_smoke_extinction : 0.0f;
    obstacles_.push_back(ob);
    notifyObstaclesChanged();
    return static_cast<int>(obstacles_.size()) - 1;
}

int SimulationWorld::addKinematicMovingObstacle(const std::string& name,
                                                const glm::vec3& originPos,
                                                const glm::vec3& slideAmp,
                                                int floor,
                                                float dropHeight,
                                                float radius) {
    DynamicObstacle ob;
    ob.id                    = next_obstacle_id_++;
    ob.name                  = name;
    ob.active                = true;
    ob.is_fire_smoke         = false;
    ob.blocks_navigation     = true;
    ob.floor                 = floor;
    ob.kinematic_origin      = originPos;
    ob.kinematic_slide_amp   = slideAmp;
    ob.kinematic_speed_rad   = 1.25f;
    ob.kinematic_drop_from_y = originPos.y + std::max(0.0f, dropHeight);
    ob.position              = glm::vec3(originPos.x, ob.kinematic_drop_from_y, originPos.z);
    ob.scale                 = glm::vec3(1.35f, 1.15f, 1.35f);
    ob.hazard_radius         = radius;
    ob.is_kinematic_moving   = true;
    obstacles_.push_back(ob);
    notifyObstaclesChanged();
    return static_cast<int>(obstacles_.size()) - 1;
}

int SimulationWorld::addImportedMeshObstacle(const std::string& name,
                                             int customMeshIdx,
                                             const glm::vec3& pos,
                                             int floor,
                                             float radius) {
    DynamicObstacle ob;
    ob.id                = next_obstacle_id_++;
    ob.name              = name;
    ob.active            = true;
    ob.is_fire_smoke     = false;
    ob.blocks_navigation = true;
    ob.floor             = floor;
    ob.position          = pos;
    ob.scale             = glm::vec3(1.0f);
    ob.custom_mesh_idx   = customMeshIdx;
    if (assets_ && customMeshIdx >= 0 && customMeshIdx < static_cast<int>(assets_->imported_props.size())) {
        const auto& imp = assets_->imported_props[customMeshIdx];
        glm::vec3 maxAbs = glm::max(glm::abs(imp.local_aabb_min), glm::abs(imp.local_aabb_max));
        ob.local_half_extents = glm::clamp(maxAbs, glm::vec3(0.15f), glm::vec3(6.0f));
        glm::vec2 spanXZ(imp.local_aabb_max.x - imp.local_aabb_min.x, imp.local_aabb_max.z - imp.local_aabb_min.z);
        float autoRad = 0.5f * glm::length(spanXZ) + 0.55f;
        ob.hazard_radius = std::clamp(std::max(radius, autoRad), 0.9f, 5.5f);
    } else {
        ob.hazard_radius = radius;
    }
    obstacles_.push_back(ob);
    notifyObstaclesChanged();
    return static_cast<int>(obstacles_.size()) - 1;
}

void SimulationWorld::removeDynamicObstacle(int index) {
    if (index < 0 || index >= static_cast<int>(obstacles_.size())) return;
    obstacles_.erase(obstacles_.begin() + index);
    notifyObstaclesChanged();
}

void SimulationWorld::notifyObstaclesChanged() {
    nav_.updateDynamicHazards(obstacles_);
    recalculateActiveAgentPaths();
    recomputeAgentRiskAndEnvironment(nullptr);
}

// Línea recta caminable en el mismo nivel: sin muros (con holgura de hombros) ni escombros/props sólidos
bool SimulationWorld::clearStraightLine(const glm::vec3& from, const glm::vec3& to) const {
    if (std::fabs(to.y - from.y) > 0.65f) return false;
    if (bvh_ && bvh_->segmentHitsWall(from, to, 0.26f)) return false;
    for (float s = 0.25f; s < 1.0f; s += 0.25f) {
        if (isPositionBlockedBySolidObstacles(glm::mix(from, to, s), 0.20f)) return false;
    }
    return true;
}

// Las rutas empiezan en el nodo del grafo más cercano, que a menudo queda DETRÁS del agente: seguirlo lo hacía
// dar media vuelta en cada recálculo (bucles al acompañar a un avatar en movimiento). Se arranca en el waypoint
// más lejano (hasta 5 adelante) al que puede caminar en línea recta sin cambiar de nivel.
int SimulationWorld::pickStartWaypoint(const AgentRuntime& ag, const PathResult& p) const {
    const int n = static_cast<int>(p.waypoints.size());
    if (n < 2) return 0;
    const int maxLook = std::min(n - 1, 5);
    for (int k = maxLook; k >= 1; --k) {
        bool sameLevel = true;
        for (int j = 0; j <= k; ++j) {
            if (std::fabs(p.waypoints[j].y - ag.position.y) > 0.65f) { sameLevel = false; break; }
        }
        if (sameLevel && clearStraightLine(ag.position, p.waypoints[k])) return k;
    }
    return 0;
}

void SimulationWorld::replanAgentFromHere(AgentRuntime& ag) {
    if (ag.state == AgentState::Evacuar || ag.state == AgentState::Advertir) {
        PathResult p = nav_.findBestEvacuationPath(ag.position, ag.current_path.algorithm);
        ag.current_path = p;
        ag.trapped_no_route = !(p.reachable && !p.waypoints.empty());
        ag.has_active_goal  = !ag.trapped_no_route;
        if (ag.has_active_goal) ag.goal_position = p.waypoints.back();
    } else if (ag.has_active_goal) {
        const glm::vec3 goal = ag.goal_position;
        PathResult p = nav_.findPath(nav_.findNearestNode(ag.position, false), nav_.findNearestNode(goal, false),
                                     ag.current_path.algorithm);
        if (p.reachable && !p.waypoints.empty() && glm::length(p.waypoints.back() - goal) > 0.3f &&
            (!bvh_ || !bvh_->segmentHitsWall(p.waypoints.back(), goal, 0.22f))) {
            p.waypoints.push_back(goal);
        }
        ag.current_path = p;
        ag.trapped_no_route = !p.reachable;
    }
    ag.current_waypoint_idx = pickStartWaypoint(ag, ag.current_path);
}

void SimulationWorld::recalculateActiveAgentPaths() {
    auto initialWaypointForAgent = [&](const AgentRuntime& ag, const PathResult& p) -> int {
        return pickStartWaypoint(ag, p);
    };

    for (size_t i = 0; i < agents_.size(); ++i) {
        AgentRuntime& ag = agents_[i];
        if (ag.manual_control || ag.evacuated) continue;
        if (ag.state == AgentState::Evacuar || ag.state == AgentState::Advertir) {
            PathResult p = nav_.findBestEvacuationPath(ag.position, ag.current_path.algorithm);
            bool prevHadPath = ag.current_path.reachable;
            ag.current_path = p;
            ag.current_waypoint_idx = initialWaypointForAgent(ag, p);
            if (p.reachable && !p.waypoints.empty()) {
                ag.trapped_no_route = false;
                ag.has_active_goal  = true;
                ag.goal_position    = p.waypoints.back();
                ag.current_path.used_alt_route = prevHadPath;
            } else {
                ag.trapped_no_route = true;
                ag.has_active_goal  = false;
            }
        } else if (ag.has_active_goal) {
            int sId = nav_.findNearestNode(ag.position, false);
            int gId = nav_.findNearestNode(ag.goal_position, false);
            PathResult p = nav_.findPath(sId, gId, ag.current_path.algorithm);
            ag.current_path = p;
            ag.current_waypoint_idx = initialWaypointForAgent(ag, p);
            ag.trapped_no_route = !p.reachable;
        }
    }
}

void SimulationWorld::setControlledAvatar(int agentIdx, bool manualControl) {
    if (agentIdx < 0 || agentIdx >= static_cast<int>(agents_.size())) return;
    for (auto& ag : agents_) ag.manual_control = false;
    active_avatar_idx_ = agentIdx;
    agents_[agentIdx].manual_control = manualControl;
    if (manualControl) {
        agents_[agentIdx].has_active_goal = false;
    }
}

void SimulationWorld::commandAgentToPosition(int agentIdx, const glm::vec3& targetPos, AgentState desiredState, PathAlgorithm algo) {
    if (agentIdx < 0 || agentIdx >= static_cast<int>(agents_.size())) return;
    AgentRuntime& ag = agents_[agentIdx];
    ag.manual_control      = false;
    ag.companion_target_id = -1;
    ag.evacuated           = false;
    ag.state               = desiredState;

    int sId = nav_.findNearestNode(ag.position, false);
    int gId = nav_.findNearestNode(targetPos, false);
    ag.current_path = nav_.findPath(sId, gId, algo);
    ag.current_waypoint_idx = 0;
    if (ag.current_path.reachable && !ag.current_path.waypoints.empty()) {
        if (!bvh_ || !bvh_->segmentHitsWall(ag.current_path.waypoints.back(), targetPos, 0.22f)) {
            ag.current_path.waypoints.push_back(targetPos);
        }
        ag.current_waypoint_idx = pickStartWaypoint(ag, ag.current_path);
        ag.goal_position    = ag.current_path.waypoints.back();
        ag.has_active_goal  = true;
        ag.trapped_no_route = false;
        ag.stuck_anchor     = ag.position;
        ag.stuck_timer_sec  = 0.0f;
    } else {
        ag.has_active_goal  = false;
        ag.trapped_no_route = true;
    }
}

void SimulationWorld::commandAgentEvacuate(int agentIdx, PathAlgorithm algo, const std::string& avoidStair) {
    if (agentIdx < 0 || agentIdx >= static_cast<int>(agents_.size())) return;
    AgentRuntime& ag = agents_[agentIdx];
    ag.manual_control      = false;
    ag.companion_target_id = -1;
    ag.state               = AgentState::Evacuar;
    ag.current_path        = nav_.findBestEvacuationPath(ag.position, algo, avoidStair);
    ag.current_waypoint_idx= pickStartWaypoint(ag, ag.current_path);
    if (ag.current_path.reachable && !ag.current_path.waypoints.empty()) {
        ag.goal_position    = ag.current_path.waypoints.back();
        ag.has_active_goal  = true;
        ag.trapped_no_route = false;
        ag.stuck_anchor     = ag.position;
        ag.stuck_timer_sec  = 0.0f;
    } else {
        ag.has_active_goal  = false;
        ag.trapped_no_route = true;
    }
}

void SimulationWorld::commandAllEvacuate(PathAlgorithm algo) {
    for (int i = 0; i < static_cast<int>(agents_.size()); ++i) {
        if (!agents_[i].manual_control && !agents_[i].evacuated) {
            commandAgentEvacuate(i, algo);
        }
    }
}

void SimulationWorld::commandStopAndCancel(int agentIdx) {
    if (agentIdx < 0 || agentIdx >= static_cast<int>(agents_.size())) return;
    AgentRuntime& ag       = agents_[agentIdx];
    ag.has_active_goal     = false;
    ag.companion_target_id = -1;
    ag.velocity            = glm::vec3(0.0f);
    ag.acceleration        = glm::vec3(0.0f);
    ag.speed_mps           = 0.0f;
    ag.accel_mps2          = 0.0f;
    ag.state               = AgentState::Esperar;
    ag.current_path        = PathResult{};
}

void SimulationWorld::commandFollowAvatar(int followerIdx, int leaderIdx) {
    if (followerIdx < 0 || followerIdx >= static_cast<int>(agents_.size())) return;
    if (leaderIdx < 0 || leaderIdx >= static_cast<int>(agents_.size()) || followerIdx == leaderIdx) return;
    AgentRuntime& ag       = agents_[followerIdx];
    ag.manual_control      = false;
    ag.companion_target_id = leaderIdx;
    ag.state               = AgentState::Auxiliar;
    // El acompañado espera la ayuda en su lugar: si seguía caminando a la misma velocidad, nunca se encontraban
    AgentRuntime& leader = agents_[leaderIdx];
    if (!leader.evacuated && !leader.manual_control) {
        commandStopAndCancel(leaderIdx);
    }
    ag.last_follow_replan_sec = sim_time_sec_;
    commandAgentToPosition(followerIdx, agents_[leaderIdx].position, AgentState::Auxiliar);
    ag.companion_target_id = leaderIdx;
}

void SimulationWorld::markEvacuated(AgentRuntime& ag) {
    ag.evacuated           = true;
    ag.evacuation_time_sec = static_cast<float>(sim_time_sec_);
    ag.state               = AgentState::Esperar;
    ag.risk_score          = 0.0f;
    ag.has_active_goal     = false;
    assignAssemblySlot(ag);
}

// Cuadrícula de 5 columnas a partir de 1.6 m fuera de la salida, en la dirección en que se venía caminando.
void SimulationWorld::assignAssemblySlot(AgentRuntime& ag) {
    const auto& wps = ag.current_path.waypoints;
    const glm::vec3 exitP = wps.empty() ? ag.position : wps.back();
    glm::vec2 out(0.0f, 1.0f);
    if (wps.size() >= 2) {
        const glm::vec3 d = wps.back() - wps[wps.size() - 2];
        if (glm::length(glm::vec2(d.x, d.z)) > 1e-3f) out = glm::normalize(glm::vec2(d.x, d.z));
    }
    const glm::vec2 lat(-out.y, out.x);
    int k = 0;
    for (const auto& o : agents_) {
        if (&o != &ag && o.assembly_assigned && glm::length(o.assembly_pos - exitP) < 9.0f) ++k;
    }
    for (int attempt = 0; attempt < 15; ++attempt, ++k) {
        const int row = k / 5, col = k % 5;
        const glm::vec2 off = out * (1.6f + 1.0f * static_cast<float>(row)) + lat * (static_cast<float>(col - 2) * 0.95f);
        const glm::vec3 slot = exitP + glm::vec3(off.x, 0.0f, off.y);
        if (clearStraightLine(exitP, slot)) {
            ag.assembly_pos      = slot;
            ag.assembly_assigned = true;
            ag.going_to_assembly = true;
            return;
        }
    }
    ag.assembly_pos      = exitP; // sin espacio libre alrededor: queda en la salida
    ag.assembly_assigned = true;
    ag.going_to_assembly = false;
}

int SimulationWorld::findAvatarByName(const std::string& query) const {
    std::string q = query;
    for (char& c : q) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    for (size_t i = 0; i < agents_.size(); ++i) {
        std::string nm = agents_[i].name;
        for (char& c : nm) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        if (q.find(nm) != std::string::npos || nm.find(q) != std::string::npos) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

int SimulationWorld::findAvatarFarthestFromExit() const {
    int bestIdx = 0;
    float maxDist = -1.0f;
    for (int i = 0; i < static_cast<int>(agents_.size()); ++i) {
        if (!agents_[i].is_main_team_avatar || agents_[i].evacuated) continue;
        PathResult pr = nav_.findBestEvacuationPath(agents_[i].position, PathAlgorithm::AStar);
        float d = pr.reachable ? pr.total_distance_m : 999.0f;
        if (d > maxDist) {
            maxDist = d;
            bestIdx = i;
        }
    }
    return bestIdx;
}

std::vector<int> SimulationWorld::findHighestRiskAgents() const {
    std::vector<int> order;
    for (int i = 0; i < static_cast<int>(agents_.size()); ++i) {
        if (agents_[i].is_main_team_avatar) order.push_back(i);
    }
    std::sort(order.begin(), order.end(), [&](int a, int b) {
        if (agents_[a].evacuated != agents_[b].evacuated) {
            return !agents_[a].evacuated; // Los agentes aún dentro del edificio tienen prioridad sobre los ya evacuados
        }
        return agents_[a].risk_score > agents_[b].risk_score;
    });
    return order;
}

void SimulationWorld::updateAgentBehaviorFSM(AgentRuntime& ag, float /*dt*/) {
    // Transiciones automáticas del árbol/máquina de comportamiento
    if (ag.state == AgentState::Advertir && sim_time_sec_ > 1.8) {
        // Tras alertar a los compañeros cercanos, pasa a Evacuar
        ag.state = AgentState::Evacuar;
    }
    if (ag.companion_target_id >= 0 && ag.companion_target_id < static_cast<int>(agents_.size())) {
        const AgentRuntime& target = agents_[ag.companion_target_id];
        float d = glm::length(target.position - ag.position);
        if (d < 1.85f) {
            // Al alcanzar al compañero acompañado, ambos evacúan juntos hacia la salida óptima
            int mateId = ag.companion_target_id;
            ag.companion_target_id = -1;
            commandAgentEvacuate(ag.id, PathAlgorithm::AStar);
            if (!agents_[mateId].evacuated && !agents_[mateId].has_active_goal) {
                commandAgentEvacuate(mateId, PathAlgorithm::AStar);
            }
        } else if (glm::length(ag.goal_position - target.position) > 2.2f &&
                   (sim_time_sec_ - ag.last_follow_replan_sec) > 0.8) {
            // Antes se recalculaba en CADA paso (60 Hz) mientras el compañero caminaba, y cada ruta nueva
            // arrancaba en un nodo detrás del agente: avanzaba y retrocedía en bucle. Ahora: máximo cada 0.8 s,
            // y si el compañero está a la vista en el mismo nivel se camina directo hacia él.
            ag.last_follow_replan_sec = sim_time_sec_;
            const int mateId = ag.companion_target_id;
            if (clearStraightLine(ag.position, target.position)) {
                ag.current_path           = PathResult{};
                ag.current_path.reachable = true;
                ag.current_path.waypoints = {target.position};
                ag.current_waypoint_idx   = 0;
                ag.goal_position          = target.position;
                ag.has_active_goal        = true;
                ag.trapped_no_route       = false;
                ag.state                  = AgentState::Auxiliar;
            } else {
                commandAgentToPosition(ag.id, target.position, AgentState::Auxiliar);
            }
            ag.companion_target_id = mateId;
        }
    }
}

void SimulationWorld::recomputeAgentRiskAndEnvironment(const RendererGL* optionalRenderer) {
    // Estimación analítica Beer-Lambert local cuando optionalRenderer no se pasa (p. ej. en modo consola/test o mitad de turno)
    auto fallbackVis = [&](const glm::vec3& pos) -> float {
        float baseSigma = 0.035f;
        if (recommended_lighting_ == LightingPreset::Blackout) baseSigma = 0.42f;
        else if (recommended_lighting_ == LightingPreset::EmergencyLights) baseSigma = 0.105f;
        else if (recommended_lighting_ == LightingPreset::FireAndSmoke) baseSigma = 0.155f;
        float localSmoke = 0.0f;
        for (const auto& ob : obstacles_) {
            if (!ob.active || !ob.is_fire_smoke) continue;
            float d = glm::length(pos - ob.position);
            float inf = std::exp(-(d * d) / std::max(1.0f, 4.4f * ob.hazard_radius * ob.hazard_radius));
            localSmoke += ob.smoke_extinction * 2.4f * inf;
        }
        return std::clamp(2.995732f / (baseSigma + localSmoke), 1.8f, 90.0f);
    };

    for (size_t i = 0; i < agents_.size(); ++i) {
        AgentRuntime& ag = agents_[i];
        int nearby = 0;
        for (size_t j = 0; j < agents_.size(); ++j) {
            if (i == j || agents_[j].evacuated) continue;
            if (std::fabs(agents_[j].position.y - ag.position.y) < 1.5f &&
                glm::length(agents_[j].position - ag.position) < 2.2f) {
                ++nearby;
            }
        }
        ag.local_congestion   = static_cast<float>(nearby);
        ag.local_visibility_m = optionalRenderer
                                ? optionalRenderer->computeEffectiveVisibilityMeters(ag.position, obstacles_)
                                : fallbackVis(ag.position);

        if (ag.evacuated) {
            ag.risk_score = 0.0f;
            continue;
        }

        float fireProxRisk = 0.0f;
        for (const auto& ob : obstacles_) {
            if (!ob.active) continue;
            float d = glm::length(ag.position - ob.position);
            if (d < 22.0f) fireProxRisk += (ob.is_fire_smoke ? 42.0f : 18.0f) / std::max(0.8f, d);
        }
        ag.risk_score = (ag.trapped_no_route ? 100.0f : 0.0f)
                      + static_cast<float>(ag.floor - 1) * 14.0f
                      + fireProxRisk
                      + std::max(0.0f, (30.0f - ag.local_visibility_m) * 0.6f);
    }
}

bool SimulationWorld::isPositionBlockedBySolidObstacles(const glm::vec3& candidatePos, float agentRadius, bool /*ignoreNavSafeWaypoints*/) const {
    if (assets_) {
        for (const auto& co : assets_->closed_obstacles) {
            if (candidatePos.y + 1.5f < co.aabb_min.y || candidatePos.y > co.aabb_max.y) continue;
            if (candidatePos.x + agentRadius > co.aabb_min.x && candidatePos.x - agentRadius < co.aabb_max.x &&
                candidatePos.z + agentRadius > co.aabb_min.z && candidatePos.z - agentRadius < co.aabb_max.z) {
                return true;
            }
        }
    }
    for (const auto& ob : obstacles_) {
        if (!ob.active || ob.is_fire_smoke) continue; // Bloques sólidos de escombro / props importados
        if (std::fabs(candidatePos.y - ob.position.y) > 1.8f) continue;
        float halfX = ob.local_half_extents.x * ob.scale.x + agentRadius;
        float halfZ = ob.local_half_extents.z * ob.scale.z + agentRadius;
        if (std::fabs(candidatePos.x - ob.position.x) < halfX &&
            std::fabs(candidatePos.z - ob.position.z) < halfZ) {
            return true;
        }
    }
    return false;
}

void SimulationWorld::stepFixed(float fixedDt,
                                const glm::vec2& manualMoveInputXZ,
                                bool manualSprint,
                                const RendererGL* optionalRenderer) {
    sim_time_sec_ += fixedDt;
    fixed_steps_++;

    // 0. Actualizar obstáculos dinámicos en caída / desplazamiento durante la evacuación (Sección 8)
    bool anyMovingHazard = false;
    for (auto& ob : obstacles_) {
        if (!ob.active || !ob.is_kinematic_moving) continue;
        anyMovingHazard = true;
        const float t = static_cast<float>(sim_time_sec_);
        // Caída gravitatoria inicial hasta tocar la losa del piso + desplazamiento oscilante transversal
        float dropY = ob.kinematic_drop_from_y - 0.5f * 9.81f * t * t;
        float curY  = std::max(ob.kinematic_origin.y, dropY);
        float phase = std::sin(t * ob.kinematic_speed_rad);
        ob.position = glm::vec3(
            ob.kinematic_origin.x + ob.kinematic_slide_amp.x * phase,
            curY,
            ob.kinematic_origin.z + ob.kinematic_slide_amp.z * phase
        );
        ob.rotation_euler_deg.y = phase * 22.0f;
    }
    if (anyMovingHazard && (last_kinematic_replan_sec_ < 0.0 || (sim_time_sec_ - last_kinematic_replan_sec_) >= 0.45)) {
        last_kinematic_replan_sec_ = sim_time_sec_;
        nav_.updateDynamicHazards(obstacles_);
        // Solo recalcular individualmente los agentes atrapados o cuyo TRAMO RESTANTE cruce un nodo bloqueado/penalizado
        // (sin alterar ni reiniciar agentes que ya bajan limpiamente por escaleras en otros pisos)
        for (size_t i = 0; i < agents_.size(); ++i) {
            AgentRuntime& ag = agents_[i];
            if (ag.manual_control || ag.evacuated) continue;
            bool agentNeedsReplan = ag.trapped_no_route;
            if (!agentNeedsReplan && !ag.current_path.node_ids.empty()) {
                size_t startK = static_cast<size_t>(std::max(0, ag.current_waypoint_idx));
                for (size_t k = startK; k < ag.current_path.node_ids.size(); ++k) {
                    int nid = ag.current_path.node_ids[k];
                    if (nid >= 0 && nid < static_cast<int>(nav_.nodes().size()) &&
                        (nav_.nodes()[nid].blocked || nav_.nodes()[nid].hazard_penalty > 1.0f)) {
                        agentNeedsReplan = true;
                        break;
                    }
                    if (k + 1 < ag.current_path.node_ids.size() && nid >= 0 && nid < static_cast<int>(nav_.adjacency().size())) {
                        int nextId = ag.current_path.node_ids[k + 1];
                        for (const auto& ed : nav_.adjacency()[nid]) {
                            if (ed.to_node == nextId && (ed.blocked || ed.hazard_penalty > 1.0f)) {
                                agentNeedsReplan = true;
                                break;
                            }
                        }
                        if (agentNeedsReplan) break;
                    }
                }
            }
            if (!agentNeedsReplan) continue;
            if (ag.state == AgentState::Evacuar || ag.state == AgentState::Advertir) {
                PathResult p = nav_.findBestEvacuationPath(ag.position, ag.current_path.algorithm);
                ag.current_path = p;
                ag.current_waypoint_idx = pickStartWaypoint(ag, p);
                ag.trapped_no_route = !(p.reachable && !p.waypoints.empty());
                ag.has_active_goal  = !ag.trapped_no_route;
                if (ag.has_active_goal) ag.goal_position = p.waypoints.back();
            }
        }
    }

    // 1. Calcular congestión local, visibilidad y puntaje de riesgo por agente
    recomputeAgentRiskAndEnvironment(optionalRenderer);

    // 2. Movimiento con aceleración física acotada (m/s^2), seguimiento de waypoints, evitación y colisión BVH
    for (size_t i = 0; i < agents_.size(); ++i) {
        AgentRuntime& ag = agents_[i];
        updateAgentBehaviorFSM(ag, fixedDt);

        float visFactor  = std::clamp(ag.local_visibility_m / 25.0f, 0.52f, 1.0f);
        float congFactor = 1.0f / (1.0f + 0.16f * ag.local_congestion);
        ag.effective_speed_mps = ag.desired_speed_mps * visFactor * congFactor;
        if (ag.companion_target_id >= 0) ag.effective_speed_mps *= 1.3f; // va a auxiliar: trote ligero

        glm::vec3 desiredVel(0.0f);
        bool movingOnStairSlope = false;
        float stairTargetSlopeRatio = 0.0f;

        if (ag.manual_control && static_cast<int>(i) == active_avatar_idx_) {
            float spd = manualSprint ? 4.8f : 2.8f;
            if (glm::length(manualMoveInputXZ) > 1e-3f) {
                glm::vec2 dir = glm::normalize(manualMoveInputXZ);
                desiredVel = glm::vec3(dir.x * spd, 0.0f, dir.y * spd);
            }
        } else if (!ag.evacuated && ag.has_active_goal && !ag.current_path.waypoints.empty()) {
            while (ag.current_waypoint_idx < static_cast<int>(ag.current_path.waypoints.size())) {
                glm::vec3 wp = ag.current_path.waypoints[ag.current_waypoint_idx];
                glm::vec2 dXZ(wp.x - ag.position.x, wp.z - ag.position.z);
                float dy = std::fabs(wp.y - ag.position.y);
                if (glm::length(dXZ) < 0.42f && dy < 0.65f) {
                    ag.current_waypoint_idx++;
                } else {
                    break;
                }
            }

            if (ag.current_waypoint_idx >= static_cast<int>(ag.current_path.waypoints.size())) {
                ag.has_active_goal = false;
                if (ag.state == AgentState::Evacuar) {
                    markEvacuated(ag);
                } else {
                    ag.state = AgentState::Esperar;
                }
            } else {
                glm::vec3 wp = ag.current_path.waypoints[ag.current_waypoint_idx];
                glm::vec3 toWp = wp - ag.position;
                float dist3D = glm::length(toWp);
                if (dist3D > 1e-4f) {
                    // Desaceleración suave de llegada al último waypoint (cuando no es salida abierta de carrera)
                    float arrivalFactor = 1.0f;
                    if (ag.current_waypoint_idx + 1 == static_cast<int>(ag.current_path.waypoints.size()) && ag.state != AgentState::Evacuar) {
                        arrivalFactor = std::clamp(dist3D / 1.10f, 0.25f, 1.0f);
                    }
                    desiredVel = (toWp / dist3D) * (ag.effective_speed_mps * arrivalFactor);
                    if (std::fabs(toWp.y) > 0.25f) {
                        movingOnStairSlope = true;
                        float horizD = std::max(0.15f, glm::length(glm::vec2(toWp.x, toWp.z)));
                        stairTargetSlopeRatio = toWp.y / horizD;
                    }
                }
            }
        }

        // Ya evacuado: caminar a su lugar en la zona de reunión (fuera de la salida) y quedarse ahí
        if (ag.evacuated && ag.going_to_assembly && !ag.manual_control) {
            glm::vec3 to = ag.assembly_pos - ag.position;
            to.y = 0.0f;
            const float d = glm::length(to);
            if (d < 0.25f) {
                ag.going_to_assembly = false;
            } else {
                desiredVel = (to / d) * (std::min(1.4f, ag.effective_speed_mps) * std::clamp(d / 1.0f, 0.3f, 1.0f));
            }
        }

        // Anticipación: si alguien viene de frente o está parado en mi carril (a menos de 2.4 m), esquivarlo con
        // tiempo por un costado (regla de mantener la derecha) en vez de chocar y quedarse empujando.
        if (!ag.manual_control && !movingOnStairSlope) {
            const glm::vec2 dv(desiredVel.x, desiredVel.z);
            const float spd = glm::length(dv);
            if (spd > 0.2f) {
                const glm::vec2 f = dv / spd;
                const glm::vec2 right(-f.y, f.x);
                glm::vec2 steer(0.0f);
                for (size_t j = 0; j < agents_.size(); ++j) {
                    if (j == i) continue; // los ya evacuados también ocupan espacio y se esquivan
                    if (std::fabs(agents_[j].position.y - ag.position.y) > 1.0f) continue;
                    const glm::vec2 rel(agents_[j].position.x - ag.position.x, agents_[j].position.z - ag.position.z);
                    const float ahead = glm::dot(rel, f);
                    if (ahead < 0.15f || ahead > 2.4f) continue;
                    const float side = glm::dot(rel, right);
                    const float lane = ag.radius + agents_[j].radius + 0.15f;
                    if (std::fabs(side) > lane) continue;
                    // A quien camina delante en mi misma dirección no se le esquiva (se le sigue)
                    const glm::vec2 vj(agents_[j].velocity.x, agents_[j].velocity.z);
                    if (glm::dot(vj, f) > spd * 0.8f) continue;
                    const float urgency = (1.0f - ahead / 2.4f) * (1.0f - std::fabs(side) / lane);
                    const float dirSign = (side > 0.05f) ? -1.0f : 1.0f; // el otro a mi derecha -> voy por la izquierda
                    steer += right * (dirSign * urgency);
                }
                const float sl = glm::length(steer);
                if (sl > 1e-4f) {
                    glm::vec2 nv = dv + steer / std::max(1.0f, sl) * (spd * 0.75f);
                    const float nl = glm::length(nv);
                    if (nl > 1e-4f) nv *= spd / nl; // misma rapidez, otra dirección
                    desiredVel.x = nv.x;
                    desiredVel.z = nv.y;
                }
            }
        }

        // Fuerza repulsiva suave de evitación entre agentes (estilo Social Force / RVO ligero)
        // En escaleras o tramos angostos de puerta se atenúa lateralmente para mantener centrado el flujo sin empujar contra muros
        glm::vec2 sepForce(0.0f);
        for (size_t j = 0; j < agents_.size(); ++j) {
            if (i == j) continue;
            if (std::fabs(agents_[j].position.y - ag.position.y) > 1.25f) continue;
            glm::vec2 diff(ag.position.x - agents_[j].position.x, ag.position.z - agents_[j].position.z);
            float d = glm::length(diff);
            float minSep = ag.radius + agents_[j].radius + 0.14f;
            if (d > 1e-4f && d < minSep) {
                sepForce += (diff / d) * ((minSep - d) / minSep) * 1.95f;
                ag.agent_avoidances++;
            }
        }
        const float sepScale = movingOnStairSlope ? 0.22f : 0.72f;
        desiredVel.x += sepForce.x * sepScale;
        desiredVel.z += sepForce.y * sepScale;

        // Integración cinemática con aceleración/desaceleración humana físicamente acotada (m/s^2)
        const glm::vec3 prevVel = ag.velocity;
        const glm::vec2 curVelXZ(prevVel.x, prevVel.z);
        const glm::vec2 desVelXZ(desiredVel.x, desiredVel.z);
        glm::vec2 deltaVelXZ = desVelXZ - curVelXZ;
        const float deltaVelLen = glm::length(deltaVelXZ);
        const float maxRateMps2 = (glm::length(desVelXZ) < glm::length(curVelXZ))
                                  ? params_.max_decel_mps2
                                  : params_.max_accel_mps2;
        const float maxDv = maxRateMps2 * fixedDt;
        if (deltaVelLen > maxDv && deltaVelLen > 1e-6f) {
            deltaVelXZ *= (maxDv / deltaVelLen);
        }
        const glm::vec2 integratedVelXZ = curVelXZ + deltaVelXZ;

        glm::vec2 stepXZ = integratedVelXZ * fixedDt;
        float stepLen    = glm::length(stepXZ);
        glm::vec3 oldPos = ag.position;
        float absDiffYaw = 0.0f;

        if (stepLen > 1e-5f || glm::length(desVelXZ) > 1e-4f) {
            // Colisión BVH SIEMPRE activa para todos los agentes (autónomos y manuales): ningún personaje atraviesa muros
            const bool checkBvh = (bvh_ != nullptr);
            const float bvhRad  = ag.manual_control ? ag.radius : 0.24f;

            bool hitWallThisStep = false;
            if (checkBvh && !movingOnStairSlope) {
                // En planta: collide-and-slide contra muros (desliza a lo largo de la pared en vez de trabarse por eje
                // cuando camina pegado a ella) y luego deslizamiento por ejes contra escombros/props sólidos.
                const glm::vec2 applied = bvh_->slideMoveXZ(ag.position, stepXZ, bvhRad);
                if (glm::length(applied - stepXZ) > 0.25f * stepLen + 1e-4f) {
                    ag.wall_collisions++;
                    hitWallThisStep = true;
                }
                const glm::vec3 cand = ag.position + glm::vec3(applied.x, 0.0f, applied.y);
                if (!isPositionBlockedBySolidObstacles(cand, ag.radius)) {
                    ag.position = cand;
                } else {
                    hitWallThisStep = true;
                    ag.wall_collisions++; // choque contra escombro / prop sólido
                    const glm::vec3 cx = ag.position + glm::vec3(applied.x, 0.0f, 0.0f);
                    if (!isPositionBlockedBySolidObstacles(cx, ag.radius)) ag.position.x = cx.x;
                    const glm::vec3 cz = ag.position + glm::vec3(0.0f, 0.0f, applied.y);
                    if (!isPositionBlockedBySolidObstacles(cz, ag.radius)) ag.position.z = cz.z;
                }
            } else {
            // En escaleras (o sin BVH): movimiento deslizante por ejes (X luego Z) contra muros y escombros sólidos
            if (std::fabs(stepXZ.x) > 1e-6f) {
                float dyX = movingOnStairSlope ? (stairTargetSlopeRatio * std::fabs(stepXZ.x)) : 0.0f;
                glm::vec3 candX = ag.position + glm::vec3(stepXZ.x, dyX, 0.0f);
                bool blockedX = isPositionBlockedBySolidObstacles(candX, ag.radius) ||
                                (checkBvh && bvh_->segmentHitsWall(ag.position, candX, 0.0f)) ||
                                (checkBvh && !movingOnStairSlope &&
                                 bvh_->isHorizontalBlocked(ag.position, glm::vec2(stepXZ.x > 0 ? 1.0f : -1.0f, 0.0f), bvhRad, std::fabs(stepXZ.x)));
                if (!blockedX) {
                    ag.position.x = candX.x;
                } else {
                    ag.wall_collisions++;
                    hitWallThisStep = true;
                }
            }
            if (std::fabs(stepXZ.y) > 1e-6f) {
                float dyZ = movingOnStairSlope ? (stairTargetSlopeRatio * std::fabs(stepXZ.y)) : 0.0f;
                glm::vec3 candZ = ag.position + glm::vec3(0.0f, dyZ, stepXZ.y);
                bool blockedZ = isPositionBlockedBySolidObstacles(candZ, ag.radius) ||
                                (checkBvh && bvh_->segmentHitsWall(ag.position, candZ, 0.0f)) ||
                                (checkBvh && !movingOnStairSlope &&
                                 bvh_->isHorizontalBlocked(ag.position, glm::vec2(0.0f, stepXZ.y > 0 ? 1.0f : -1.0f), bvhRad, std::fabs(stepXZ.y)));
                if (!blockedZ) {
                    ag.position.z = candZ.z;
                } else {
                    ag.wall_collisions++;
                    hitWallThisStep = true;
                }
            }
            } // fin movimiento en escaleras

            // Si un empujón lateral bloqueó el paso hacia un marco de puerta, corregir limpiamente siguiendo el eje directo al waypoint libre de muros
            if (hitWallThisStep && !ag.manual_control && ag.has_active_goal &&
                ag.current_waypoint_idx < static_cast<int>(ag.current_path.waypoints.size())) {
                glm::vec3 wp = ag.current_path.waypoints[ag.current_waypoint_idx];
                glm::vec2 toWp2(wp.x - ag.position.x, wp.z - ag.position.z);
                float d2 = glm::length(toWp2);
                if (d2 > 1e-4f) {
                    glm::vec2 dir2 = toWp2 / d2;
                    float nudge = std::min(d2, ag.effective_speed_mps * fixedDt);
                    glm::vec3 cand = ag.position + glm::vec3(dir2.x * nudge, movingOnStairSlope ? (stairTargetSlopeRatio * nudge) : 0.0f, dir2.y * nudge);
                    if (!isPositionBlockedBySolidObstacles(cand, ag.radius) &&
                        (!checkBvh || !bvh_->segmentHitsWall(ag.position, cand, 0.14f))) {
                        ag.position.x = cand.x;
                        ag.position.z = cand.z;
                    }
                }
            }

            // Salvaguarda final absoluta: si el paso compuesto oldPos -> ag.position cruzara cualquier plano vertical del BVH, revertir
            float actualHorizStep = glm::length(glm::vec2(ag.position.x - oldPos.x, ag.position.z - oldPos.z));
            float nextY = ag.position.y;
            if (movingOnStairSlope) {
                nextY = oldPos.y + stairTargetSlopeRatio * actualHorizStep;
            } else if (bvh_ && ag.position.x > kFootprintMinX && ag.position.x < kFootprintMaxX) {
                float floorY = ag.position.y;
                if (bvh_->sampleWalkableHeight(ag.position, ag.position.y, floorY)) {
                    nextY = glm::mix(ag.position.y, floorY, std::min(1.0f, fixedDt * 16.0f));
                }
            }
            glm::vec3 finalCand(ag.position.x, nextY, ag.position.z);
            if (checkBvh && actualHorizStep > 1e-5f && bvh_->segmentHitsWall(oldPos, finalCand, 0.0f)) {
                ag.position = oldPos;
                ag.wall_collisions++;
            } else {
                ag.position = finalCand;
            }

            glm::vec2 faceDir = (glm::length(desVelXZ) > 1e-4f) ? desVelXZ : integratedVelXZ;
            if (glm::length(faceDir) > 1e-4f) {
                float targetYaw = std::atan2(faceDir.x, faceDir.y);
                float diffYaw   = std::atan2(std::sin(targetYaw - ag.yaw_rad), std::cos(targetYaw - ag.yaw_rad));
                absDiffYaw      = std::fabs(diffYaw);
                ag.yaw_rad     += diffYaw * std::min(1.0f, fixedDt * 10.0f);
            }
            ag.velocity     = (ag.position - oldPos) / fixedDt;
            ag.acceleration = (ag.velocity - prevVel) / fixedDt;
            float accNorm   = glm::length(ag.acceleration);
            float maxPhysA  = std::max(params_.max_accel_mps2, params_.max_decel_mps2) * 1.35f;
            if (accNorm > maxPhysA && accNorm > 1e-5f) {
                ag.acceleration *= (maxPhysA / accNorm);
            }
            ag.distance_traveled_m += glm::length(ag.position - oldPos);
        } else {
            ag.acceleration = (glm::vec3(0.0f) - prevVel) / fixedDt;
            float accNorm   = glm::length(ag.acceleration);
            if (accNorm > params_.max_decel_mps2) {
                ag.acceleration *= (params_.max_decel_mps2 / accNorm);
            }
            ag.velocity = glm::vec3(0.0f);
        }

        ag.speed_mps  = glm::length(ag.velocity);
        ag.accel_mps2 = glm::length(ag.acceleration);

        if (!ag.manual_control && ag.has_active_goal && !ag.evacuated &&
            ag.current_waypoint_idx < static_cast<int>(ag.current_path.waypoints.size())) {
            const int nWp = static_cast<int>(ag.current_path.waypoints.size());
            // Suavizado de ruta: cada 0.5 s, si el siguiente waypoint ya se ve en línea recta, ir directo a él
            if ((fixed_steps_ + i) % 30 == 0 && ag.current_waypoint_idx + 1 < nWp &&
                std::fabs(ag.current_path.waypoints[ag.current_waypoint_idx].y - ag.position.y) < 0.65f &&
                clearStraightLine(ag.position, ag.current_path.waypoints[ag.current_waypoint_idx + 1])) {
                ag.current_waypoint_idx++;
            }
            // Seguro anti-atascos: con destino pendiente y sin avanzar 0.3 m en 1.5 s -> recalcular desde aquí.
            // Si el destino final está a menos de 1.2 m (p. ej. ocupado por otro agente), darlo por alcanzado.
            if (glm::length(ag.position - ag.stuck_anchor) > 0.30f) {
                ag.stuck_anchor    = ag.position;
                ag.stuck_timer_sec = 0.0f;
            } else {
                ag.stuck_timer_sec += fixedDt;
                if (ag.stuck_timer_sec > 1.5f) {
                    ag.stuck_timer_sec = 0.0f;
                    ag.stuck_anchor    = ag.position;
                    const glm::vec3 lastWp = ag.current_path.waypoints.back();
                    if (glm::length(lastWp - ag.position) < 1.5f) {
                        // Llegó (el punto exacto está ocupado por otro agente): en evacuación cuenta como evacuado
                        ag.current_waypoint_idx = nWp;
                        ag.has_active_goal = false;
                        if (ag.state == AgentState::Evacuar) markEvacuated(ag);
                        else ag.state = AgentState::Esperar;
                    } else {
                        replanAgentFromHere(ag);
                    }
                }
            }
        } else {
            ag.stuck_anchor    = ag.position;
            ag.stuck_timer_sec = 0.0f;
        }

        ag.floor      = floorFromY(ag.position.y);
        int nearNode  = nav_.findNearestNode(ag.position, true);
        if (nearNode >= 0) ag.current_zone = nav_.nodes()[nearNode].name;

        // 3. Actualizar clip esquelético (01_Idle / 02_Walk / 03_Turn / 04_React) o respetar selector manual de UI
        float horizSpeed = glm::length(glm::vec2(ag.velocity.x, ag.velocity.z));
        if (ag.manual_clip_override) {
            ag.active_clip = ag.forced_clip;
        } else if (ag.trapped_no_route || ag.state == AgentState::Advertir) {
            ag.active_clip = AnimClipId::React;
        } else if (absDiffYaw > 0.50f && horizSpeed > 0.08f && horizSpeed < 0.60f) {
            // 03_Turn solo al arrancar girando; en plena marcha el giro lo hace el yaw del agente
            // (el clip gira el cuerpo 90° y regresa: en marcha sumaba un giro extra y un tirón)
            ag.active_clip = AnimClipId::Turn;
        } else if (horizSpeed > ((ag.active_clip == AnimClipId::Walk) ? 0.12f : 0.22f)) {
            // histéresis: no parpadear entre Idle y Walk cuando la velocidad ronda el umbral
            ag.active_clip = AnimClipId::Walk;
        } else {
            ag.active_clip = AnimClipId::Idle;
        }

        if (ag.is_main_team_avatar && i < animators_.size()) {
            animators_[i].requestClip(ag.active_clip, 0.20f);
            // Ritmo del paso = velocidad real / velocidad para la que está hecho el clip de ese avatar -> los pies no patinan
            const float walkNatural = animators_[i].walkNaturalSpeedMps();
            float animRate = 1.0f;
            if (!ag.manual_clip_override && ag.active_clip == AnimClipId::Walk) {
                animRate = (walkNatural > 0.2f) ? std::clamp(horizSpeed / walkNatural, 0.5f, 2.6f)
                                                : std::clamp(horizSpeed / 2.2f, 0.65f, 1.45f);
            }
            animators_[i].update(fixedDt, animRate);
        }
    }

    // 4. Restricción de no-solapamiento entre agentes (los cuerpos no se atraviesan)
    resolveAgentOverlaps();
}

// La fuerza de separación es "blanda": con mucha gente empujando hacia el mismo waypoint los cuerpos llegaban a
// meterse 40 cm uno dentro de otro. Se corrige la posición repartiendo el solapamiento entre ambos agentes,
// sin empujar a ninguno a través de un muro ni dentro de un obstáculo sólido.
void SimulationWorld::resolveAgentOverlaps() {
    for (int iter = 0; iter < 2; ++iter) {
        for (size_t i = 0; i < agents_.size(); ++i) {
            for (size_t j = i + 1; j < agents_.size(); ++j) {
                AgentRuntime& a = agents_[i];
                AgentRuntime& b = agents_[j];
                if (std::fabs(a.position.y - b.position.y) > 1.0f) continue;
                const glm::vec2 diff(a.position.x - b.position.x, a.position.z - b.position.z);
                const float d    = glm::length(diff);
                const float minD = (a.radius + b.radius) * 0.85f; // se permite contacto de hombros
                if (d >= minD) continue;
                const glm::vec2 n = (d > 1e-4f) ? diff / d
                                                : glm::vec2(std::cos(static_cast<float>(i) * 2.39996f), std::sin(static_cast<float>(i) * 2.39996f));
                // El avatar que controla el usuario no es empujado por los autónomos
                const float shareA = a.manual_control ? 0.0f : (b.manual_control ? 1.0f : 0.5f);
                const float shareB = 1.0f - shareA;
                auto tryPush = [&](AgentRuntime& ag, const glm::vec2& delta) {
                    if (glm::length(delta) < 1e-5f) return;
                    const glm::vec3 cand = ag.position + glm::vec3(delta.x, 0.0f, delta.y);
                    if (isPositionBlockedBySolidObstacles(cand, ag.radius)) return;
                    if (bvh_ && bvh_->segmentHitsWall(ag.position, cand, 0.0f)) return;
                    ag.position = cand;
                };
                const float overlap = minD - d;
                tryPush(a,  n * (overlap * shareA));
                tryPush(b, -n * (overlap * shareB));
            }
        }
    }
}

int SimulationWorld::updateRealTime(float frameDt,
                                    const glm::vec2& manualMoveInputXZ,
                                    bool manualSprint,
                                    const RendererGL* optionalRenderer) {
    float clampedDt = std::clamp(frameDt, 0.0f, 0.10f);
    accumulator_sec_ += clampedDt;
    int stepsRun = 0;
    while (accumulator_sec_ >= kFixedTimestepSec && stepsRun < 8) {
        stepFixed(kFixedTimestepSec, manualMoveInputXZ, manualSprint, optionalRenderer);
        accumulator_sec_ -= kFixedTimestepSec;
        ++stepsRun;
    }
    return stepsRun;
}

SimulationMetricsSnapshot SimulationWorld::buildMetricsSnapshot(float currentFps, float currentVisM, float dayVisM) const {
    SimulationMetricsSnapshot s;
    s.scenario             = scenario_;
    s.lighting             = recommended_lighting_;
    s.sim_time_sec         = sim_time_sec_;
    s.fixed_steps          = fixed_steps_;
    s.fps                  = currentFps;
    s.total_agents         = static_cast<int>(agents_.size());
    s.day_visibility_m     = dayVisM;
    s.current_visibility_m = currentVisM;

    float distSum = 0.0f;
    for (const auto& ag : agents_) {
        if (ag.evacuated) s.evacuated_count++;
        if (ag.trapped_no_route) s.trapped_count++;
        s.total_wall_hits  += ag.wall_collisions;
        s.total_avoidances += ag.agent_avoidances;
        distSum            += ag.distance_traveled_m;
        s.max_congestion    = std::max(s.max_congestion, ag.local_congestion);
    }
    s.avg_distance_m = agents_.empty() ? 0.0f : (distSum / static_cast<float>(agents_.size()));
    return s;
}

} // namespace unt
