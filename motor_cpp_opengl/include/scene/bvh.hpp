#pragma once

#include "scene/gltf_asset.hpp"
#include <vector>

namespace unt {

struct BVHTriangle {
    glm::vec3 v0, v1, v2;
    glm::vec3 centroid;
    glm::vec3 world_normal;
    int       node_index      = -1;
    int       mesh_index      = -1;
    int       primitive_index = -1;
    int       triangle_index  = -1; // índice de triángulo dentro de la primitiva
};

struct BVHNode {
    glm::vec3 aabb_min   = glm::vec3(0.0f);
    glm::vec3 aabb_max   = glm::vec3(0.0f);
    int       left_child = -1; // < 0 si es hoja
    int       right_child= -1;
    int       first_tri  = 0;
    int       tri_count  = 0;
    int       depth      = 0;
};

class SceneBVH {
public:
    void buildFromModel(const ModelGLTF& model);

    // Ray casting exacto (Möller–Trumbore) acelerado por BVH
    bool raycast(const glm::vec3& origin,
                 const glm::vec3& dir,
                 float maxDist,
                 RayPickHit& outHit,
                 bool doubleSided = true) const;

    // Consulta rápida de piso/peldaño caminable (normal.y > 0.65)
    bool sampleWalkableHeight(const glm::vec3& posXZ,
                              float currentFootY,
                              float& outFloorY) const;

    // Consulta rápida de bloqueo horizontal contra muros/puertas cerradas/barandas/roperos (|normal.y| < 0.48)
    bool isHorizontalBlocked(const glm::vec3& footPos,
                             const glm::vec2& moveDirXZ,
                             float radius,
                             float stepDist) const;

    // Collide-and-slide de un cuerpo cilíndrico (radio en XZ) para la cámara en primera persona:
    // avanza hasta el muro, desliza lo que sobra a lo largo de él y empuja hacia afuera si quedó
    // dentro de la holgura. Devuelve el desplazamiento XZ realmente aplicable.
    glm::vec2 slideMoveXZ(const glm::vec3& footPos, const glm::vec2& desiredMoveXZ, float radius) const;

    // Verifica línea de vista caminable entre dos puntos (para autovalidar aristas del grafo de navegación)
    bool hasClearLineOfSight(const glm::vec3& footA, const glm::vec3& footB) const;

    // Verifica si el segmento A->B (opcionalmente con holgura lateral ±radius) cruza algún muro vertical (|ny| < 0.48)
    bool segmentHitsWall(const glm::vec3& footA, const glm::vec3& footB, float radius = 0.0f) const;

    const std::vector<BVHNode>&     nodes() const { return nodes_; }
    const std::vector<BVHTriangle>& triangles() const { return tris_; }

    // Selección espacial unificada contra Campus + 204 Pupitres + 5 Avatares + Obstáculos Dinámicos
    static RayPickHit pickScene(const glm::vec3& rayOrigin,
                                const glm::vec3& rayDir,
                                const glm::mat4& invPV,
                                const CampusWorldAssets& assets,
                                const SceneBVH& campusBvh,
                                const std::vector<AgentRuntime>& agents,
                                const std::vector<DynamicObstacle>& obstacles);

private:
    std::vector<BVHTriangle> tris_;
    std::vector<int>         tri_indices_;
    std::vector<BVHNode>     nodes_;

    int buildRecursive(int start, int count, int depth);
};

} // namespace unt
