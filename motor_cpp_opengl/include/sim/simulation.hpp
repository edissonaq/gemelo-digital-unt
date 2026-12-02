#pragma once

#include "animation/animator.hpp"
#include "core/types.hpp"
#include "graphics/renderer.hpp"
#include "nav/nav_graph.hpp"
#include "scene/bvh.hpp"
#include "scene/gltf_asset.hpp"
#include <vector>

namespace unt {

struct SimulationParams {
    int      extra_evacuees_count        = 15;       // Evacuados adicionales en modo masivo (0..40 -> 5..45 agentes)
    float    base_smoke_extinction       = 0.28f;    // Coeficiente Beer-Lambert sigma_ext (1/m)
    float    base_agent_speed_mps        = 2.00f;    // Velocidad peatonal deseada base (m/s) - antes 2.45 (trote)
    float    max_accel_mps2              = 4.20f;    // Aceleración humana máxima físicamente acotada (m/s^2)
    float    max_decel_mps2              = 6.00f;    // Desaceleración / frenado humano máximo (m/s^2)
    uint32_t scenario_seed               = 20261129u;// Semilla determinista reproducible
    bool     enable_moving_hazard_in_evac= true;     // Obstáculo móvil / caída dinámica durante evacuación
};

class SimulationWorld {
public:
    void initialize(const CampusWorldAssets& assets, const SceneBVH* campusBvh);

    // Aplica uno de los 3 escenarios reproducibles + modo exploración base
    void applyScenarioPreset(ScenarioPreset preset, uint32_t randomSeed = 20261129u);
    ScenarioPreset currentScenario() const { return scenario_; }

    SimulationParams&       params()       { return params_; }
    const SimulationParams& params() const { return params_; }
    void applyLiveParameterChanges();

    // Timestep fijo desacoplado de los FPS (acumulador de tiempo real)
    int updateRealTime(float frameDt,
                       const glm::vec2& manualMoveInputXZ,
                       bool manualSprint,
                       const RendererGL* optionalRenderer = nullptr);

    void stepFixed(float fixedDt,
                   const glm::vec2& manualMoveInputXZ,
                   bool manualSprint,
                   const RendererGL* optionalRenderer = nullptr);

    // Manipulación en vivo de obstáculos / incendios / objetos móviles / props importados (.obj/.fbx)
    int  addDynamicObstacle(const std::string& name, const glm::vec3& pos, int floor, bool isFireSmoke, float radius = 2.8f);
    int  addKinematicMovingObstacle(const std::string& name, const glm::vec3& originPos, const glm::vec3& slideAmp, int floor, float dropHeight = 1.6f, float radius = 1.55f);
    int  addImportedMeshObstacle(const std::string& name, int customMeshIdx, const glm::vec3& pos, int floor, float radius = 1.6f);
    void removeDynamicObstacle(int index);
    void notifyObstaclesChanged();

    // Control de agentes e interacciones
    void setControlledAvatar(int agentIdx, bool manualControl);
    int  controlledAvatarIndex() const { return active_avatar_idx_; }
    void commandAgentToPosition(int agentIdx, const glm::vec3& targetPos, AgentState desiredState, PathAlgorithm algo = PathAlgorithm::AStar);
    void commandAgentEvacuate(int agentIdx, PathAlgorithm algo = PathAlgorithm::AStar, const std::string& avoidStair = "");
    void commandAllEvacuate(PathAlgorithm algo = PathAlgorithm::AStar);
    void commandStopAndCancel(int agentIdx);
    void commandFollowAvatar(int followerIdx, int leaderIdx);

    int findAvatarByName(const std::string& query) const;
    int findAvatarFarthestFromExit() const;
    std::vector<int> findHighestRiskAgents() const;

    NavGraph&                           navGraph()   { return nav_; }
    const NavGraph&                     navGraph() const { return nav_; }
    std::vector<AgentRuntime>&          agents()     { return agents_; }
    const std::vector<AgentRuntime>&    agents() const { return agents_; }
    std::vector<AvatarAnimator>&        animators()  { return animators_; }
    const std::vector<AvatarAnimator>&  animators() const { return animators_; }
    std::vector<DynamicObstacle>&       obstacles()  { return obstacles_; }
    const std::vector<DynamicObstacle>& obstacles() const { return obstacles_; }

    LightingPreset recommendedLighting() const { return recommended_lighting_; }
    void setRecommendedLighting(LightingPreset lp) { recommended_lighting_ = lp; }

    double simTimeSec() const { return sim_time_sec_; }
    SimulationMetricsSnapshot buildMetricsSnapshot(float currentFps, float currentVisM, float dayVisM) const;
    static int floorFromY(float y);

private:
    const CampusWorldAssets*     assets_      = nullptr;
    const SceneBVH*              bvh_         = nullptr;
    NavGraph                     nav_;
    std::vector<AgentRuntime>    agents_;
    std::vector<AvatarAnimator>  animators_;
    std::vector<DynamicObstacle> obstacles_;
    SimulationParams             params_;

    ScenarioPreset               scenario_             = ScenarioPreset::NormalExploration;
    LightingPreset               recommended_lighting_ = LightingPreset::DayNormal;
    int                          active_avatar_idx_    = 0;
    double                       sim_time_sec_         = 0.0;
    double                       accumulator_sec_      = 0.0;
    uint64_t                     fixed_steps_          = 0;
    int                          next_obstacle_id_     = 1;
    double                       last_kinematic_replan_sec_ = -1.0;

    void spawnTeamAvatars();
    void recalculateActiveAgentPaths();
    void recomputeAgentRiskAndEnvironment(const RendererGL* optionalRenderer = nullptr);
    bool isPositionBlockedBySolidObstacles(const glm::vec3& candidatePos, float agentRadius, bool ignoreNavSafeWaypoints = false) const;
    void updateAgentBehaviorFSM(AgentRuntime& ag, float dt);
    // Primer waypoint a seguir de una ruta nueva: el más lejano visible en el mismo nivel (evita volver atrás)
    int  pickStartWaypoint(const AgentRuntime& ag, const PathResult& p) const;
    bool clearStraightLine(const glm::vec3& from, const glm::vec3& to) const;
    void replanAgentFromHere(AgentRuntime& ag);
    void markEvacuated(AgentRuntime& ag);
    void assignAssemblySlot(AgentRuntime& ag);
    void resolveAgentOverlaps();
};

} // namespace unt
