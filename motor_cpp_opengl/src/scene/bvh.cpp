#include "scene/bvh.hpp"

#include <algorithm>
#include <cmath>

namespace unt {

static bool intersectRayAABB(const glm::vec3& orig,
                             const glm::vec3& invDir,
                             const glm::vec3& bmin,
                             const glm::vec3& bmax,
                             float maxT) {
    glm::vec3 t0 = (bmin - orig) * invDir;
    glm::vec3 t1 = (bmax - orig) * invDir;
    glm::vec3 tsmaller = glm::min(t0, t1);
    glm::vec3 tbigger  = glm::max(t0, t1);
    float tmin = std::max({0.0f, tsmaller.x, tsmaller.y, tsmaller.z});
    float tmax = std::min({maxT, tbigger.x, tbigger.y, tbigger.z});
    return tmax >= tmin;
}

static bool intersectRayTriangleMT(const glm::vec3& orig,
                                   const glm::vec3& dir,
                                   const glm::vec3& v0,
                                   const glm::vec3& v1,
                                   const glm::vec3& v2,
                                   bool doubleSided,
                                   float& outT,
                                   glm::vec3& outBary) {
    constexpr float kEps = 1e-7f;
    glm::vec3 e1 = v1 - v0;
    glm::vec3 e2 = v2 - v0;
    glm::vec3 pvec = glm::cross(dir, e2);
    float det = glm::dot(e1, pvec);
    if (doubleSided) {
        if (std::fabs(det) < kEps) return false;
    } else {
        if (det < kEps) return false;
    }
    float invDet = 1.0f / det;
    glm::vec3 tvec = orig - v0;
    float u = glm::dot(tvec, pvec) * invDet;
    if (u < 0.0f || u > 1.0f) return false;

    glm::vec3 qvec = glm::cross(tvec, e1);
    float v = glm::dot(dir, qvec) * invDet;
    if (v < 0.0f || (u + v) > 1.0f) return false;

    float t = glm::dot(e2, qvec) * invDet;
    if (t <= 1e-5f) return false;

    outT = t;
    outBary = glm::vec3(1.0f - u - v, u, v);
    return true;
}

void SceneBVH::buildFromModel(const ModelGLTF& model) {
    tris_.clear();
    tri_indices_.clear();
    nodes_.clear();

    tris_.reserve(model.total_triangles);
    for (const auto& node : model.nodes) {
        if (node.mesh_index < 0 || node.mesh_index >= static_cast<int>(model.meshes.size())) continue;
        const MeshAsset& mesh = model.meshes[node.mesh_index];
        for (int pi = 0; pi < static_cast<int>(mesh.primitives.size()); ++pi) {
            const MeshPrimitive& prim = mesh.primitives[pi];
            const int numTris = static_cast<int>(prim.indices.size() / 3);
            for (int ti = 0; ti < numTris; ++ti) {
                uint32_t i0 = prim.indices[ti * 3 + 0];
                uint32_t i1 = prim.indices[ti * 3 + 1];
                uint32_t i2 = prim.indices[ti * 3 + 2];

                glm::vec3 w0 = glm::vec3(node.world_matrix * glm::vec4(prim.vertices[i0].position, 1.0f));
                glm::vec3 w1 = glm::vec3(node.world_matrix * glm::vec4(prim.vertices[i1].position, 1.0f));
                glm::vec3 w2 = glm::vec3(node.world_matrix * glm::vec4(prim.vertices[i2].position, 1.0f));

                glm::vec3 cr = glm::cross(w1 - w0, w2 - w0);
                float len = glm::length(cr);
                if (len < 1e-8f) continue;

                BVHTriangle bt;
                bt.v0 = w0;
                bt.v1 = w1;
                bt.v2 = w2;
                bt.centroid = (w0 + w1 + w2) * (1.0f / 3.0f);
                bt.world_normal = cr / len;
                bt.node_index = node.index;
                bt.mesh_index = node.mesh_index;
                bt.primitive_index = pi;
                bt.triangle_index = ti;
                tris_.push_back(bt);
            }
        }
    }

    tri_indices_.resize(tris_.size());
    for (size_t i = 0; i < tris_.size(); ++i) tri_indices_[i] = static_cast<int>(i);

    if (!tris_.empty()) {
        nodes_.reserve(tris_.size() * 2);
        buildRecursive(0, static_cast<int>(tris_.size()), 0);
    }
}

int SceneBVH::buildRecursive(int start, int count, int depth) {
    int nodeIdx = static_cast<int>(nodes_.size());
    nodes_.push_back(BVHNode{});

    glm::vec3 bmin( 1e30f), bmax(-1e30f);
    glm::vec3 cmin( 1e30f), cmax(-1e30f);
    for (int i = start; i < start + count; ++i) {
        const BVHTriangle& t = tris_[tri_indices_[i]];
        bmin = glm::min(bmin, glm::min(t.v0, glm::min(t.v1, t.v2)));
        bmax = glm::max(bmax, glm::max(t.v0, glm::max(t.v1, t.v2)));
        cmin = glm::min(cmin, t.centroid);
        cmax = glm::max(cmax, t.centroid);
    }

    nodes_[nodeIdx].aabb_min = bmin;
    nodes_[nodeIdx].aabb_max = bmax;
    nodes_[nodeIdx].depth    = depth;

    if (count <= 8 || depth >= 22) {
        nodes_[nodeIdx].first_tri = start;
        nodes_[nodeIdx].tri_count = count;
        return nodeIdx;
    }

    glm::vec3 extent = cmax - cmin;
    int axis = 0;
    if (extent.y > extent.x && extent.y >= extent.z) axis = 1;
    else if (extent.z > extent.x && extent.z > extent.y) axis = 2;

    if (extent[axis] < 1e-4f) {
        nodes_[nodeIdx].first_tri = start;
        nodes_[nodeIdx].tri_count = count;
        return nodeIdx;
    }

    float splitPos = 0.5f * (cmin[axis] + cmax[axis]);
    auto midIt = std::partition(tri_indices_.begin() + start,
                                tri_indices_.begin() + start + count,
                                [&](int idx) { return tris_[idx].centroid[axis] < splitPos; });
    int leftCount = static_cast<int>(midIt - (tri_indices_.begin() + start));
    if (leftCount == 0 || leftCount == count) {
        leftCount = count / 2;
        std::nth_element(tri_indices_.begin() + start,
                         tri_indices_.begin() + start + leftCount,
                         tri_indices_.begin() + start + count,
                         [&](int a, int b) { return tris_[a].centroid[axis] < tris_[b].centroid[axis]; });
    }

    int leftChild  = buildRecursive(start, leftCount, depth + 1);
    int rightChild = buildRecursive(start + leftCount, count - leftCount, depth + 1);
    nodes_[nodeIdx].left_child  = leftChild;
    nodes_[nodeIdx].right_child = rightChild;
    nodes_[nodeIdx].tri_count   = 0;
    return nodeIdx;
}

bool SceneBVH::raycast(const glm::vec3& origin,
                       const glm::vec3& dir,
                       float maxDist,
                       RayPickHit& outHit,
                       bool doubleSided) const {
    outHit = RayPickHit{};
    outHit.ray_origin_world = origin;
    outHit.ray_dir_world    = dir;
    if (nodes_.empty()) return false;

    glm::vec3 safeDir = dir;
    for (int a = 0; a < 3; ++a) {
        if (std::fabs(safeDir[a]) < 1e-8f) safeDir[a] = (safeDir[a] >= 0.0f) ? 1e-8f : -1e-8f;
    }
    glm::vec3 invDir = 1.0f / safeDir;

    int stack[64];
    int sp = 0;
    stack[sp++] = 0;

    float closestT = maxDist;
    int   bestTriGlobal = -1;
    glm::vec3 bestBary(0.0f);

    while (sp > 0) {
        int ni = stack[--sp];
        const BVHNode& node = nodes_[ni];
        if (!intersectRayAABB(origin, invDir, node.aabb_min, node.aabb_max, closestT)) continue;

        if (node.tri_count > 0) {
            for (int i = 0; i < node.tri_count; ++i) {
                int ti = tri_indices_[node.first_tri + i];
                const BVHTriangle& tri = tris_[ti];
                float t = 0.0f;
                glm::vec3 bary;
                if (intersectRayTriangleMT(origin, dir, tri.v0, tri.v1, tri.v2, doubleSided, t, bary)) {
                    if (t < closestT) {
                        closestT = t;
                        bestTriGlobal = ti;
                        bestBary = bary;
                    }
                }
            }
        } else {
            if (node.left_child >= 0 && sp < 63)  stack[sp++] = node.left_child;
            if (node.right_child >= 0 && sp < 63) stack[sp++] = node.right_child;
        }
    }

    if (bestTriGlobal < 0) return false;

    const BVHTriangle& hitTri = tris_[bestTriGlobal];
    outHit.hit             = true;
    outHit.kind            = PickTargetKind::CampusMesh;
    outHit.t_distance      = closestT;
    outHit.object_id       = hitTri.node_index;
    outHit.mesh_index      = hitTri.mesh_index;
    outHit.primitive_index = hitTri.primitive_index;
    outHit.triangle_index  = hitTri.triangle_index;
    outHit.barycentric     = bestBary;
    outHit.p_world_hit     = origin + dir * closestT;
    outHit.world_normal    = (glm::dot(hitTri.world_normal, dir) > 0.0f) ? -hitTri.world_normal : hitTri.world_normal;
    return true;
}

bool SceneBVH::sampleWalkableHeight(const glm::vec3& posXZ,
                                    float currentFootY,
                                    float& outFloorY) const {
    if (nodes_.empty()) return false;
    // Lanza rayo hacia abajo desde cintura (+1.10 m) para detectar piso o peldaño de escalera
    const glm::vec3 origin(posXZ.x, currentFootY + 1.05f, posXZ.z);
    const glm::vec3 dir(0.0f, -1.0f, 0.0f);
    const glm::vec3 invDir(1e8f, -1.0f, 1e8f);

    int stack[64];
    int sp = 0;
    stack[sp++] = 0;

    float bestDy = 1e30f;
    float bestY  = currentFootY;
    bool  found  = false;

    while (sp > 0) {
        int ni = stack[--sp];
        const BVHNode& node = nodes_[ni];
        if (!intersectRayAABB(origin, invDir, node.aabb_min, node.aabb_max, 3.8f)) continue;

        if (node.tri_count > 0) {
            for (int i = 0; i < node.tri_count; ++i) {
                const BVHTriangle& tri = tris_[tri_indices_[node.first_tri + i]];
                if (std::fabs(tri.world_normal.y) < 0.62f) continue; // solo losas y peldaños horizontales/inclinados caminables
                float t = 0.0f;
                glm::vec3 bary;
                if (intersectRayTriangleMT(origin, dir, tri.v0, tri.v1, tri.v2, true, t, bary)) {
                    float hitY = origin.y - t;
                    float dy = hitY - currentFootY;
                    if (dy <= 0.72f && dy >= -2.45f) {
                        if (std::fabs(dy) < bestDy) {
                            bestDy = std::fabs(dy);
                            bestY  = hitY;
                            found  = true;
                        }
                    }
                }
            }
        } else {
            if (node.left_child >= 0 && sp < 63)  stack[sp++] = node.left_child;
            if (node.right_child >= 0 && sp < 63) stack[sp++] = node.right_child;
        }
    }

    if (found) outFloorY = bestY;
    return found;
}

bool SceneBVH::isHorizontalBlocked(const glm::vec3& footPos,
                                   const glm::vec2& moveDirXZ,
                                   float radius,
                                   float stepDist) const {
    if (nodes_.empty()) return false;
    float len = glm::length(moveDirXZ);
    if (len < 1e-6f) return false;
    float baseAng = std::atan2(moveDirXZ.y, moveDirXZ.x);
    const float angles[5]  = { baseAng, baseAng - 0.55f, baseAng + 0.55f, baseAng - 1.05f, baseAng + 1.05f };
    const float heights[2] = { footPos.y + 0.92f, footPos.y + 1.40f }; // Sobre contrahuellas de escalera
    const float maxD = radius + stepDist;

    for (float oy : heights) {
        for (float ang : angles) {
            glm::vec3 orig(footPos.x, oy, footPos.z);
            glm::vec3 dir(std::cos(ang), 0.0f, std::sin(ang));
            RayPickHit hit;
            if (raycast(orig, dir, maxD, hit, true)) {
                if (std::fabs(hit.world_normal.y) < 0.48f) {
                    return true;
                }
            }
        }
    }
    return false;
}

glm::vec2 SceneBVH::slideMoveXZ(const glm::vec3& footPos, const glm::vec2& desiredMoveXZ, float radius) const {
    if (nodes_.empty()) return desiredMoveXZ;
    constexpr float kWallMaxNy = 0.48f;              // mismo criterio de "muro" que isHorizontalBlocked
    constexpr float kSkin      = 0.02f;              // holgura para no quedar tocando el muro
    const float heights[2] = { 0.92f, 1.40f };       // sobre las contrahuellas de escalera
    const glm::vec2 start(footPos.x, footPos.z);
    glm::vec2 pos = start;

    auto isWall = [&](const RayPickHit& h) { return std::fabs(h.world_normal.y) < kWallMaxNy; };

    // 1. Despenetración: si el cuerpo quedó a menos del radio de un muro (esquinas, marcos, giros),
    //    empujarlo hacia afuera por el rayo más penetrado. Antes quedaba "pegado" y no podía salir.
    for (int pass = 0; pass < 2; ++pass) {
        float bestPen = 0.0f;
        glm::vec2 bestDir(0.0f);
        for (float oy : heights) {
            for (int k = 0; k < 8; ++k) {
                const float ang = static_cast<float>(k) * 0.78539816f;
                const glm::vec3 dir(std::cos(ang), 0.0f, std::sin(ang));
                RayPickHit hit;
                if (raycast(glm::vec3(pos.x, footPos.y + oy, pos.y), dir, radius, hit, true) && isWall(hit)) {
                    const float pen = radius - hit.t_distance;
                    if (pen > bestPen) { bestPen = pen; bestDir = glm::vec2(dir.x, dir.z); }
                }
            }
        }
        if (bestPen <= 1e-4f) break;
        pos -= bestDir * (bestPen + kSkin * 0.5f);
    }

    // 2. Collide-and-slide: hasta 3 rebotes contra muros por cuadro (resuelve esquinas en L)
    glm::vec2 remaining = desiredMoveXZ;
    for (int iter = 0; iter < 3; ++iter) {
        const float len = glm::length(remaining);
        if (len < 1e-5f) break;
        const glm::vec2 d = remaining / len;
        const glm::vec2 perp(-d.y, d.x);
        const float lats[3] = { 0.0f, -0.75f * radius, 0.75f * radius };

        float bestAllowed = len;
        glm::vec2 bestN(0.0f);
        bool hitAny = false;
        for (float oy : heights) {
            for (float lat : lats) {
                // Distancia del borde del cuerpo al plano frontal en ese carril lateral
                const float fwdR = std::sqrt(std::max(0.0f, radius * radius - lat * lat));
                const glm::vec2 o = pos + perp * lat;
                RayPickHit hit;
                if (raycast(glm::vec3(o.x, footPos.y + oy, o.y), glm::vec3(d.x, 0.0f, d.y),
                            len + fwdR + kSkin, hit, true) && isWall(hit)) {
                    const float allowed = hit.t_distance - fwdR - kSkin;
                    if (allowed < bestAllowed) {
                        bestAllowed = allowed;
                        const glm::vec2 nh(hit.world_normal.x, hit.world_normal.z);
                        bestN = (glm::length(nh) > 1e-4f) ? glm::normalize(nh) : -d;
                        hitAny = true;
                    }
                }
            }
        }
        if (!hitAny) { pos += remaining; break; }

        const float adv = std::clamp(bestAllowed, 0.0f, len);
        pos += d * adv;
        // Lo que sobra se proyecta sobre el plano del muro (la normal mira hacia el cuerpo)
        glm::vec2 rest = d * (len - adv);
        rest -= bestN * glm::dot(rest, bestN);
        remaining = rest;
    }
    return pos - start;
}

bool SceneBVH::segmentHitsWall(const glm::vec3& footA, const glm::vec3& footB, float radius) const {
    if (nodes_.empty()) return false;
    glm::vec3 delta = footB - footA;
    float dist = glm::length(delta);
    if (dist < 1e-4f) return false;
    glm::vec3 dir = delta / dist;
    glm::vec2 hDir(delta.x, delta.z);
    float hLen = glm::length(hDir);
    glm::vec3 perp = (hLen > 1e-4f) ? glm::vec3(-hDir.y / hLen, 0.0f, hDir.x / hLen) : glm::vec3(1.0f, 0.0f, 0.0f);

    const float heights[2] = { 0.96f, 1.42f };
    const float lats[3]    = { 0.0f, -radius, radius };
    const int latCount     = (radius > 1e-3f) ? 3 : 1;

    for (float oy : heights) {
        for (int li = 0; li < latCount; ++li) {
            glm::vec3 orig = footA + perp * lats[li] + glm::vec3(0.0f, oy, 0.0f);
            RayPickHit hit;
            if (raycast(orig, dir, dist + 0.02f, hit, true)) {
                if (std::fabs(hit.world_normal.y) < 0.48f) {
                    return true;
                }
            }
        }
    }
    return false;
}

bool SceneBVH::hasClearLineOfSight(const glm::vec3& footA, const glm::vec3& footB) const {
    return !segmentHitsWall(footA, footB, 0.0f);
}

RayPickHit SceneBVH::pickScene(const glm::vec3& rayOrigin,
                               const glm::vec3& rayDir,
                               const glm::mat4& invPV,
                               const CampusWorldAssets& assets,
                               const SceneBVH& campusBvh,
                               const std::vector<AgentRuntime>& agents,
                               const std::vector<DynamicObstacle>& obstacles) {
    RayPickHit best;
    best.ray_origin_world = rayOrigin;
    best.ray_dir_world    = rayDir;
    best.inv_pv_matrix    = invPV;

    // 1. Campus principal (exacto a nivel de triángulo con BVH)
    RayPickHit campusHit;
    if (campusBvh.raycast(rayOrigin, rayDir, 250.0f, campusHit, true)) {
        best = campusHit;
        best.inv_pv_matrix = invPV;
        const SceneNode& sn = assets.campus_model.nodes[best.object_id];
        best.object_name  = sn.name;
        best.model_matrix = sn.world_matrix;
        glm::mat4 invM    = glm::inverse(sn.world_matrix);
        best.p_local_hit  = glm::vec3(invM * glm::vec4(best.p_world_hit, 1.0f));

        // Recuperar el vértice exacto más cercano (mayor peso baricéntrico) para el Inspector Matemático
        const MeshPrimitive& prim = assets.campus_model.meshes[best.mesh_index].primitives[best.primitive_index];
        int baseIdx = best.triangle_index * 3;
        int corner = 0;
        if (best.barycentric.y >= best.barycentric.x && best.barycentric.y >= best.barycentric.z) corner = 1;
        else if (best.barycentric.z >= best.barycentric.x && best.barycentric.z >= best.barycentric.y) corner = 2;
        uint32_t vIdx = prim.indices[baseIdx + corner];
        best.nearest_vert_idx = static_cast<int>(vIdx);
        best.p_local_vertex   = prim.vertices[vIdx].position;
    }

    // 2. Los 204 pupitres instanciados (transformando el rayo al espacio local del prop)
    if (!assets.desk_prop_model.meshes.empty() && !assets.desk_prop_model.meshes[0].primitives.empty()) {
        const MeshPrimitive& dPrim = assets.desk_prop_model.meshes[0].primitives[0];
        for (int i = 0; i < static_cast<int>(assets.desk_instances.size()); ++i) {
            const DeskInstance& inst = assets.desk_instances[i];
            glm::vec3 locOrig = glm::vec3(inst.inv_model * glm::vec4(rayOrigin, 1.0f));
            glm::vec3 locDir  = glm::normalize(glm::vec3(inst.inv_model * glm::vec4(rayDir, 0.0f)));
            glm::vec3 invLocDir = 1.0f / glm::max(glm::abs(locDir), glm::vec3(1e-7f)) * glm::sign(locDir + glm::vec3(1e-12f));
            if (!intersectRayAABB(locOrig, invLocDir, dPrim.aabb_min, dPrim.aabb_max, best.t_distance)) continue;

            for (int ti = 0; ti < static_cast<int>(dPrim.indices.size() / 3); ++ti) {
                uint32_t i0 = dPrim.indices[ti * 3 + 0];
                uint32_t i1 = dPrim.indices[ti * 3 + 1];
                uint32_t i2 = dPrim.indices[ti * 3 + 2];
                float tLoc = 0.0f;
                glm::vec3 bary;
                if (intersectRayTriangleMT(locOrig, locDir,
                                           dPrim.vertices[i0].position,
                                           dPrim.vertices[i1].position,
                                           dPrim.vertices[i2].position,
                                           true, tLoc, bary)) {
                    glm::vec3 pLoc = locOrig + locDir * tLoc;
                    glm::vec3 pW   = glm::vec3(inst.model_matrix * glm::vec4(pLoc, 1.0f));
                    float tWorld   = glm::length(pW - rayOrigin);
                    if (tWorld < best.t_distance) {
                        uint32_t triIdx[3] = {i0, i1, i2};
                        int corner = 0;
                        if (bary.y >= bary.x && bary.y >= bary.z) corner = 1;
                        else if (bary.z >= bary.x && bary.z >= bary.y) corner = 2;
                        uint32_t bestVert = triIdx[corner];

                        best.hit              = true;
                        best.kind             = PickTargetKind::InstancedDesk;
                        best.t_distance       = tWorld;
                        best.object_id        = i;
                        best.object_name      = "Pupitre_Instancia_" + std::to_string(i) + "_Piso" + std::to_string(inst.floor);
                        best.mesh_index       = 0;
                        best.primitive_index  = 0;
                        best.triangle_index   = ti;
                        best.barycentric      = bary;
                        best.p_local_hit      = pLoc;
                        best.p_local_vertex   = dPrim.vertices[bestVert].position;
                        best.nearest_vert_idx = static_cast<int>(bestVert);
                        best.model_matrix     = inst.model_matrix;
                        best.p_world_hit      = pW;
                        glm::vec3 nLoc        = glm::normalize(glm::cross(dPrim.vertices[i1].position - dPrim.vertices[i0].position,
                                                                          dPrim.vertices[i2].position - dPrim.vertices[i0].position));
                        glm::mat3 nMat        = glm::transpose(glm::inverse(glm::mat3(inst.model_matrix)));
                        glm::vec3 nW          = glm::normalize(nMat * nLoc);
                        best.world_normal     = (glm::dot(nW, rayDir) > 0.0f) ? -nW : nW;
                    }
                }
            }
        }
    }

    // Cubo unitario exacto (8 vértices, 12 triángulos) idéntico al usado por RendererGL para obstáculos dinámicos y proxies
    static const glm::vec3 kUnitCubeVerts[8] = {
        {-0.5f,0.0f,-0.5f}, { 0.5f,0.0f,-0.5f}, { 0.5f,1.0f,-0.5f}, {-0.5f,1.0f,-0.5f},
        {-0.5f,0.0f, 0.5f}, { 0.5f,0.0f, 0.5f}, { 0.5f,1.0f, 0.5f}, {-0.5f,1.0f, 0.5f}
    };
    static const int kUnitCubeTris[12][3] = {
        {4,5,6},{4,6,7}, {1,0,3},{1,3,2}, {0,4,7},{0,7,3},
        {5,1,2},{5,2,6}, {3,7,6},{3,6,2}, {0,1,5},{0,5,4}
    };

    // 3. Obstáculos dinámicos y modelos externos importados vía Assimp (.obj/.fbx)
    for (int i = 0; i < static_cast<int>(obstacles.size()); ++i) {
        const DynamicObstacle& ob = obstacles[i];
        if (!ob.active) continue;
        glm::mat4 M = ob.computeModelMatrix();
        if (ob.is_fire_smoke) {
            M = glm::scale(M, glm::vec3(0.75f, 0.22f, 0.75f));
        }
        glm::mat4 invM = glm::inverse(M);
        glm::vec3 locO = glm::vec3(invM * glm::vec4(rayOrigin, 1.0f));
        glm::vec3 locD = glm::normalize(glm::vec3(invM * glm::vec4(rayDir, 0.0f)));
        glm::mat3 nMat = glm::transpose(glm::inverse(glm::mat3(M)));

        if (!ob.is_fire_smoke && ob.custom_mesh_idx >= 0 && ob.custom_mesh_idx < static_cast<int>(assets.imported_props.size())) {
            const ModelGLTF& extM = assets.imported_props[ob.custom_mesh_idx];
            const glm::mat4 obBaseM = ob.computeModelMatrix();
            for (const auto& node : extM.nodes) {
                if (node.mesh_index < 0 || node.mesh_index >= static_cast<int>(extM.meshes.size())) continue;
                glm::mat4 fullM    = obBaseM * node.world_matrix;
                glm::mat4 invFullM = glm::inverse(fullM);
                glm::vec3 nLocO    = glm::vec3(invFullM * glm::vec4(rayOrigin, 1.0f));
                glm::vec3 nLocD    = glm::normalize(glm::vec3(invFullM * glm::vec4(rayDir, 0.0f)));
                glm::vec3 safeND   = nLocD;
                for (int a = 0; a < 3; ++a) if (std::fabs(safeND[a]) < 1e-7f) safeND[a] = (safeND[a] >= 0.0f) ? 1e-7f : -1e-7f;
                glm::vec3 invNLocD = 1.0f / safeND;
                glm::mat3 nNodeMat = glm::transpose(glm::inverse(glm::mat3(fullM)));

                const int mi = node.mesh_index;
                for (int pi = 0; pi < static_cast<int>(extM.meshes[mi].primitives.size()); ++pi) {
                    const MeshPrimitive& prim = extM.meshes[mi].primitives[pi];
                    // Culling rápido Ray-AABB en espacio local de la primitiva antes de Möller-Trumbore
                    if (!intersectRayAABB(nLocO, invNLocD, prim.aabb_min, prim.aabb_max, 1e20f)) continue;
                    int numTris = static_cast<int>(prim.indices.size() / 3);
                    for (int ti = 0; ti < numTris; ++ti) {
                        uint32_t i0 = prim.indices[ti * 3 + 0];
                        uint32_t i1 = prim.indices[ti * 3 + 1];
                        uint32_t i2 = prim.indices[ti * 3 + 2];
                        float tLoc = 0.0f;
                        glm::vec3 bary(0.0f);
                        if (intersectRayTriangleMT(nLocO, nLocD,
                                                   prim.vertices[i0].position,
                                                   prim.vertices[i1].position,
                                                   prim.vertices[i2].position,
                                                   true, tLoc, bary)) {
                            glm::vec3 pLoc = nLocO + nLocD * tLoc;
                            glm::vec3 pW   = glm::vec3(fullM * glm::vec4(pLoc, 1.0f));
                            float tWorld   = glm::length(pW - rayOrigin);
                            if (tWorld < best.t_distance) {
                                uint32_t triIdx[3] = {i0, i1, i2};
                                int corner = (bary.y >= bary.x && bary.y >= bary.z) ? 1 : ((bary.z >= bary.x && bary.z >= bary.y) ? 2 : 0);
                                uint32_t vIdx = triIdx[corner];
                                best.hit              = true;
                                best.kind             = PickTargetKind::DynamicObstacle;
                                best.t_distance       = tWorld;
                                best.object_id        = i;
                                best.object_name      = ob.name;
                                best.mesh_index       = mi;
                                best.primitive_index  = pi;
                                best.triangle_index   = ti;
                                best.nearest_vert_idx = static_cast<int>(vIdx);
                                best.barycentric      = bary;
                                best.p_local_hit      = pLoc;
                                best.p_local_vertex   = prim.vertices[vIdx].position;
                                best.model_matrix     = fullM;
                                best.p_world_hit      = pW;
                                glm::vec3 e1          = prim.vertices[i1].position - prim.vertices[i0].position;
                                glm::vec3 e2          = prim.vertices[i2].position - prim.vertices[i0].position;
                                glm::vec3 cr          = glm::cross(e1, e2);
                                glm::vec3 nLoc        = (glm::length(cr) > 1e-7f) ? glm::normalize(cr) : prim.vertices[vIdx].normal;
                                glm::vec3 nW          = glm::normalize(nNodeMat * nLoc);
                                best.world_normal     = (glm::dot(nW, rayDir) > 0.0f) ? -nW : nW;
                            }
                        }
                    }
                }
            }
            continue;
        }

        for (int ti = 0; ti < 12; ++ti) {
            int i0 = kUnitCubeTris[ti][0], i1 = kUnitCubeTris[ti][1], i2 = kUnitCubeTris[ti][2];
            float tLoc = 0.0f;
            glm::vec3 bary(0.0f);
            if (intersectRayTriangleMT(locO, locD, kUnitCubeVerts[i0], kUnitCubeVerts[i1], kUnitCubeVerts[i2], true, tLoc, bary)) {
                glm::vec3 pLoc = locO + locD * tLoc;
                glm::vec3 pW   = glm::vec3(M * glm::vec4(pLoc, 1.0f));
                float tWorld   = glm::length(pW - rayOrigin);
                if (tWorld < best.t_distance) {
                    int corner = 0;
                    if (bary.y >= bary.x && bary.y >= bary.z) corner = 1;
                    else if (bary.z >= bary.x && bary.z >= bary.y) corner = 2;
                    int vIdx = kUnitCubeTris[ti][corner];

                    best.hit              = true;
                    best.kind             = PickTargetKind::DynamicObstacle;
                    best.t_distance       = tWorld;
                    best.object_id        = i;
                    best.object_name      = ob.name;
                    best.mesh_index       = 0;
                    best.primitive_index  = 0;
                    best.triangle_index   = ti;
                    best.nearest_vert_idx = vIdx;
                    best.barycentric      = bary;
                    best.p_local_hit      = pLoc;
                    best.p_local_vertex   = kUnitCubeVerts[vIdx];
                    best.model_matrix     = ob.computeModelMatrix(); // Matriz TRS limpia para el inspector
                    best.p_world_hit      = pW;
                    glm::vec3 nLoc        = glm::normalize(glm::cross(kUnitCubeVerts[i1] - kUnitCubeVerts[i0], kUnitCubeVerts[i2] - kUnitCubeVerts[i0]));
                    glm::vec3 nW          = glm::normalize(nMat * nLoc);
                    best.world_normal     = (glm::dot(nW, rayDir) > 0.0f) ? -nW : nW;
                }
            }
        }
    }

    // 4. Avatares de los integrantes (filtro rápido AABB + Möller-Trumbore exacto sobre la malla glTF real de ~29k triángulos)
    for (int i = 0; i < static_cast<int>(agents.size()); ++i) {
        const AgentRuntime& ag = agents[i];
        glm::vec3 bmin = ag.position + glm::vec3(-0.52f, -0.05f, -0.52f);
        glm::vec3 bmax = ag.position + glm::vec3( 0.52f,  1.88f,  0.52f);
        glm::vec3 safeD = rayDir;
        for (int a = 0; a < 3; ++a) if (std::fabs(safeD[a]) < 1e-7f) safeD[a] = (safeD[a] >= 0.0f) ? 1e-7f : -1e-7f;
        glm::vec3 invRayDir = 1.0f / safeD;
        if (!intersectRayAABB(rayOrigin, invRayDir, bmin, bmax, best.t_distance)) continue;

        glm::mat4 M = glm::translate(glm::mat4(1.0f), ag.position) *
                      glm::rotate(glm::mat4(1.0f), ag.yaw_rad, glm::vec3(0.0f, 1.0f, 0.0f));

        if (ag.is_main_team_avatar && ag.avatar_asset_index >= 0 && ag.avatar_asset_index < static_cast<int>(assets.avatar_models.size())) {
            const ModelGLTF& avM = assets.avatar_models[ag.avatar_asset_index];
            for (const auto& node : avM.nodes) {
                if (node.mesh_index < 0 || node.mesh_index >= static_cast<int>(avM.meshes.size())) continue;
                glm::mat4 fullM    = M * node.world_matrix;
                glm::mat4 invFullM = glm::inverse(fullM);
                glm::vec3 locO     = glm::vec3(invFullM * glm::vec4(rayOrigin, 1.0f));
                glm::vec3 locD     = glm::normalize(glm::vec3(invFullM * glm::vec4(rayDir, 0.0f)));
                glm::mat3 nMat     = glm::transpose(glm::inverse(glm::mat3(fullM)));

                const MeshAsset& mesh = avM.meshes[node.mesh_index];
                for (int pi = 0; pi < static_cast<int>(mesh.primitives.size()); ++pi) {
                    const MeshPrimitive& prim = mesh.primitives[pi];
                    const int numTris = static_cast<int>(prim.indices.size() / 3);
                    for (int ti = 0; ti < numTris; ++ti) {
                        uint32_t i0 = prim.indices[ti * 3 + 0];
                        uint32_t i1 = prim.indices[ti * 3 + 1];
                        uint32_t i2 = prim.indices[ti * 3 + 2];
                        float tLoc = 0.0f;
                        glm::vec3 bary(0.0f);
                        if (intersectRayTriangleMT(locO, locD,
                                                   prim.vertices[i0].position,
                                                   prim.vertices[i1].position,
                                                   prim.vertices[i2].position,
                                                   true, tLoc, bary)) {
                            glm::vec3 pLoc = locO + locD * tLoc;
                            glm::vec3 pW   = glm::vec3(fullM * glm::vec4(pLoc, 1.0f));
                            float tWorld   = glm::length(pW - rayOrigin);
                            if (tWorld < best.t_distance) {
                                uint32_t triIdx[3] = {i0, i1, i2};
                                int corner = 0;
                                if (bary.y >= bary.x && bary.y >= bary.z) corner = 1;
                                else if (bary.z >= bary.x && bary.z >= bary.y) corner = 2;
                                uint32_t bestVert = triIdx[corner];

                                best.hit              = true;
                                best.kind             = PickTargetKind::Avatar;
                                best.t_distance       = tWorld;
                                best.object_id        = i;
                                best.object_name      = "Avatar_" + ag.name;
                                best.mesh_index       = node.mesh_index;
                                best.primitive_index  = pi;
                                best.triangle_index   = ti;
                                best.nearest_vert_idx = static_cast<int>(bestVert);
                                best.barycentric      = bary;
                                best.p_local_hit      = pLoc;
                                best.p_local_vertex   = prim.vertices[bestVert].position;
                                best.model_matrix     = fullM;
                                best.p_world_hit      = pW;
                                glm::vec3 e1          = prim.vertices[i1].position - prim.vertices[i0].position;
                                glm::vec3 e2          = prim.vertices[i2].position - prim.vertices[i0].position;
                                glm::vec3 cr          = glm::cross(e1, e2);
                                glm::vec3 nLoc        = (glm::length(cr) > 1e-7f) ? glm::normalize(cr) : prim.vertices[bestVert].normal;
                                glm::vec3 nW          = glm::normalize(nMat * nLoc);
                                best.world_normal     = (glm::dot(nW, rayDir) > 0.0f) ? -nW : nW;
                            }
                        }
                    }
                }
            }
        } else {
            // Proxy articulado de evacuación masiva (12 triángulos exactos)
            glm::mat4 proxyM    = M * glm::scale(glm::mat4(1.0f), glm::vec3(0.55f, 1.68f, 0.42f));
            glm::mat4 invProxyM = glm::inverse(proxyM);
            glm::vec3 locO      = glm::vec3(invProxyM * glm::vec4(rayOrigin, 1.0f));
            glm::vec3 locD      = glm::normalize(glm::vec3(invProxyM * glm::vec4(rayDir, 0.0f)));
            glm::mat3 nMat      = glm::transpose(glm::inverse(glm::mat3(proxyM)));
            for (int ti = 0; ti < 12; ++ti) {
                int i0 = kUnitCubeTris[ti][0], i1 = kUnitCubeTris[ti][1], i2 = kUnitCubeTris[ti][2];
                float tLoc = 0.0f;
                glm::vec3 bary(0.0f);
                if (intersectRayTriangleMT(locO, locD, kUnitCubeVerts[i0], kUnitCubeVerts[i1], kUnitCubeVerts[i2], true, tLoc, bary)) {
                    glm::vec3 pLoc = locO + locD * tLoc;
                    glm::vec3 pW   = glm::vec3(proxyM * glm::vec4(pLoc, 1.0f));
                    float tWorld   = glm::length(pW - rayOrigin);
                    if (tWorld < best.t_distance) {
                        int corner = (bary.y >= bary.x && bary.y >= bary.z) ? 1 : ((bary.z >= bary.x && bary.z >= bary.y) ? 2 : 0);
                        int vIdx = kUnitCubeTris[ti][corner];
                        best.hit              = true;
                        best.kind             = PickTargetKind::Avatar;
                        best.t_distance       = tWorld;
                        best.object_id        = i;
                        best.object_name      = "Evacuado_" + ag.name;
                        best.mesh_index       = 0;
                        best.primitive_index  = 0;
                        best.triangle_index   = ti;
                        best.nearest_vert_idx = vIdx;
                        best.barycentric      = bary;
                        best.p_local_hit      = pLoc;
                        best.p_local_vertex   = kUnitCubeVerts[vIdx];
                        best.model_matrix     = proxyM;
                        best.p_world_hit      = pW;
                        glm::vec3 nLoc        = glm::normalize(glm::cross(kUnitCubeVerts[i1] - kUnitCubeVerts[i0], kUnitCubeVerts[i2] - kUnitCubeVerts[i0]));
                        glm::vec3 nW          = glm::normalize(nMat * nLoc);
                        best.world_normal     = (glm::dot(nW, rayDir) > 0.0f) ? -nW : nW;
                    }
                }
            }
        }
    }

    return best;
}

} // namespace unt
