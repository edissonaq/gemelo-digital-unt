#pragma once

#include "core/types.hpp"
#include "scene/bvh.hpp"
#include "scene/gltf_asset.hpp"
#include <string>
#include <vector>

namespace unt {

struct NavNode {
    int         id          = 0;
    std::string name;
    std::string semantic_tag; // "corridor", "classroom", "stair_lado_b", "stair_central", "stair_lado_a", "exit_safe", "bathroom", "office"
    int         floor       = 1;
    glm::vec3   position    = glm::vec3(0.0f);
    bool        is_exit     = false;
    bool        blocked     = false;
    float       hazard_penalty = 0.0f; // penalización dinámica por proximidad a humo/congestión
};

struct NavEdge {
    int   to_node        = 0;
    float base_dist_m    = 1.0f;
    bool  is_stair       = false;
    bool  blocked        = false;
    float hazard_penalty = 0.0f;
    std::string stair_group; // "", "Escalera_LadoB", "Escalera_Central", "Escalera_LadoA_Oeste"
};

class NavGraph {
public:
    void buildUNT3FloorGraph(const CampusWorldAssets& assets, const SceneBVH* optionalBvh = nullptr);

    // Recalcula bloqueos y costos de peligro en tiempo real frente a fuegos/escombros dinámicos
    void updateDynamicHazards(const std::vector<DynamicObstacle>& obstacles);

    int findNearestNode(const glm::vec3& worldPos, bool allowBlocked = false) const;
    int findSemanticNode(const std::string& semanticQuery, int preferredFloor = -1) const;
    std::vector<int> exitNodeIds() const;

    // Búsqueda exacta A* o Dijkstra hacia nodo destino específico
    PathResult findPath(int startNodeId,
                        int goalNodeId,
                        PathAlgorithm algo = PathAlgorithm::AStar,
                        const std::string& forbiddenStairGroup = "") const;

    // Búsqueda de ruta óptima hacia la salida segura abierta más cercana en Piso 1
    PathResult findBestEvacuationPath(const glm::vec3& startWorldPos,
                                      PathAlgorithm algo = PathAlgorithm::AStar,
                                      const std::string& forbiddenStairGroup = "") const;

    // Compara A* vs Dijkstra y evalúa explícitamente las 3 escaleras reales
    RouteComparisonReport compareEvacuationRoutes(const glm::vec3& startWorldPos) const;

    const std::vector<NavNode>& nodes() const { return nodes_; }
    const std::vector<std::vector<NavEdge>>& adjacency() const { return adj_; }

private:
    const SceneBVH*                   bvh_ = nullptr;
    std::vector<NavNode>              nodes_;
    std::vector<std::vector<NavEdge>> adj_;

    int addNode(const std::string& name, const std::string& tag, int floor, const glm::vec3& pos, bool isExit = false);
    void addUndirectedEdge(int a, int b, bool isStair = false, const std::string& stairGroup = "");
};

} // namespace unt
