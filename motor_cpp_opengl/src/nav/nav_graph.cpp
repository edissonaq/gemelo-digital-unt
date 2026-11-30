#include "nav/nav_graph.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cctype>
#include <queue>
#include <sstream>

namespace unt {

static std::string toLowerAscii(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

int NavGraph::addNode(const std::string& name, const std::string& tag, int floor, const glm::vec3& pos, bool isExit) {
    int id = static_cast<int>(nodes_.size());
    NavNode n;
    n.id           = id;
    n.name         = name;
    n.semantic_tag = tag;
    n.floor        = floor;
    n.position     = pos;
    n.is_exit      = isExit;
    nodes_.push_back(n);
    adj_.emplace_back();
    return id;
}

void NavGraph::addUndirectedEdge(int a, int b, bool isStair, const std::string& stairGroup) {
    if (a < 0 || b < 0 || a == b || a >= static_cast<int>(nodes_.size()) || b >= static_cast<int>(nodes_.size())) return;
    float d = glm::length(nodes_[b].position - nodes_[a].position);
    adj_[a].push_back({b, d, isStair, false, 0.0f, stairGroup});
    adj_[b].push_back({a, d, isStair, false, 0.0f, stairGroup});
}

void NavGraph::buildUNT3FloorGraph(const CampusWorldAssets& assets, const SceneBVH* optionalBvh) {
    bvh_ = optionalBvh;
    nodes_.clear();
    adj_.clear();

    const float floorY[3] = { kFloor1Y, kFloor2Y, kFloor3Y };
    // Coordenadas X exactas a lo largo del corredor de 89.5m (Z = -2.10m), alineadas 1:1 con los vanos abiertos de puertas y escaleras reales.
    // En Piso 3 la terraza termina en el muro X = +14.0m (no existe puente ni baños en Piso 3).
    constexpr int kTotalCorrX = 18;
    const float corridorXs[kTotalCorrX] = {
        -61.60f, // 0: Escalera Lado A Oeste
        -59.45f, // 1: Puerta real Aulas 106/206/306
        -54.30f, // 2: Pasillo Oeste
        -47.22f, // 3: Puerta real Aulas 105/205/305
        -42.00f, // 4: Pasillo Oeste
        -34.92f, // 5: Puerta real Aulas 104/204/304
        -34.30f, // 6: Desembarco Escalera Central P1/P2
        -29.80f, // 7: Acceso Escalera Central P3/P2
        -25.50f, // 8: Unión Ala Oeste/Este
        -21.60f, // 9: Pasillo Este
        -16.53f, // 10: Puerta real Aulas 103/203 y Oficinas Acreditación P3
        -9.40f,  // 11: Pasillo Este
        -4.23f,  // 12: Puerta real Aulas 102/202/302
        2.90f,   // 13: Pasillo Este
        8.08f,   // 14: Puerta real Aulas 101/201/301 (POOL-17)
        10.35f,  // 15: Escalera Lado B (fin caminable Piso 3)
        16.50f,  // 16: Salida Jardín P1 / Puente Inox P2 (solo Pisos 1 y 2)
        19.55f   // 17: Puerta real SS.HH. Lado B (solo Pisos 1 y 2)
    };

    int corrIds[3][kTotalCorrX];
    for (int f = 0; f < 3; ++f) {
        int fl = f + 1;
        int maxXi = (fl == 3) ? 16 : kTotalCorrX;
        for (int xi = 0; xi < kTotalCorrX; ++xi) corrIds[f][xi] = -1;
        for (int xi = 0; xi < maxXi; ++xi) {
            std::string nm = "P" + std::to_string(fl) + "_Pasillo_X" + std::to_string(static_cast<int>(std::round(corridorXs[xi])));
            corrIds[f][xi] = addNode(nm, "corridor", fl, glm::vec3(corridorXs[xi], floorY[f], -2.10f), false);
            if (xi > 0) {
                addUndirectedEdge(corrIds[f][xi - 1], corrIds[f][xi], false, "");
            }
        }
    }

    // Salidas reales abiertas en Piso 1 hacia el campus universitario:
    // 1) Salida Oeste / Lado A (X = -65.30 -> zona segura exterior -68.2)
    int exitWestApproach = addNode("P1_Acceso_Salida_LadoA_Oeste", "acceso_oeste", 1, glm::vec3(-65.30f, kFloor1Y, -2.10f), false);
    int exitWestSafe     = addNode("Salida_Segura_Campus_Oeste_LadoA", "exit_safe", 1, glm::vec3(-68.20f, kFloor1Y, -2.10f), true);
    addUndirectedEdge(corrIds[0][0], exitWestApproach);
    addUndirectedEdge(exitWestApproach, exitWestSafe);

    // 2) Salida Principal / Jardín Lado B (tramo abierto X = +14..+19m en Piso 1)
    int exitEastApproach = addNode("P1_Acceso_Principal_Jardin_LadoB", "acceso_principal", 1, glm::vec3(16.50f, kFloor1Y, -4.50f), false);
    int exitEastSafe     = addNode("Salida_Segura_Jardin_Principal_LadoB", "exit_safe", 1, glm::vec3(16.50f, kFloor1Y, -7.80f), true);
    addUndirectedEdge(corrIds[0][16], exitEastApproach);
    addUndirectedEdge(exitEastApproach, exitEastSafe);

    // Conectar las 17 aulas KIRI + 3 oficinas de acreditación + 2 baños atravesando EXACTAMENTE los vanos abiertos de sus puertas 3D reales
    struct RoomSpec { int floor; int corrIdx; const char* name; const char* tag; float doorX; float roomX; float doorOutZ; float doorInZ; float roomZ; };
    const RoomSpec rooms[] = {
        // Ala Este (puertas reales en Z=0.0 con vano abierto de 1.35 m; giro de hoja hasta Z=+1.35 -> doorInZ=+2.05)
        {1, 14, "P1_Salon_101", "salon_101",  8.08f,  4.20f, -0.75f,  2.05f,  2.15f},
        {2, 14, "P2_Salon_201", "salon_201",  8.08f,  4.20f, -0.75f,  2.05f,  2.15f},
        {3, 14, "P3_Salon_301_Laboratorio_POOL17", "laboratorio_pool17_salon_301", 8.08f, 4.20f, -0.75f, 2.05f, 2.15f},
        {1, 12, "P1_Salon_102", "salon_102", -4.23f, -8.10f, -0.75f,  2.05f,  2.15f},
        {2, 12, "P2_Salon_202", "salon_202", -4.23f, -8.10f, -0.75f,  2.05f,  2.15f},
        {3, 12, "P3_Salon_302", "salon_302", -4.23f, -8.10f, -0.75f,  2.05f,  2.15f},
        {1, 10, "P1_Salon_103", "salon_103", -16.53f, -20.40f, -0.75f, 2.05f, 2.15f},
        {2, 10, "P2_Salon_203", "salon_203", -16.53f, -20.40f, -0.75f, 2.05f, 2.15f},
        {3, 10, "P3_Oficinas_Acreditacion", "oficinas_acreditacion", -16.38f, -17.40f, -0.75f, 2.05f, 2.35f},
        // Ala Oeste / Lado A (puertas reales en Z=-4.2 con vano abierto de 1.20-1.35 m; giro de hoja hasta Z=-5.55 -> doorInZ=-6.25)
        {1, 5,  "P1_Salon_104_LadoA", "salon_104", -34.92f, -31.00f, -3.45f, -6.25f, -6.35f},
        {2, 5,  "P2_Salon_204_LadoA", "salon_204", -34.92f, -31.00f, -3.45f, -6.25f, -6.35f},
        {3, 5,  "P3_Salon_304_LadoA", "salon_304", -34.92f, -31.00f, -3.45f, -6.25f, -6.35f},
        {1, 3,  "P1_Salon_105_LadoA", "salon_105", -47.22f, -43.30f, -3.45f, -6.25f, -6.35f},
        {2, 3,  "P2_Salon_205_LadoA", "salon_205", -47.22f, -43.30f, -3.45f, -6.25f, -6.35f},
        {3, 3,  "P3_Salon_305_LadoA", "salon_305", -47.22f, -43.30f, -3.45f, -6.25f, -6.35f},
        {1, 1,  "P1_Salon_106_LadoA", "salon_106", -59.45f, -55.60f, -3.45f, -6.25f, -6.35f},
        {2, 1,  "P2_Salon_206_LadoA", "salon_206", -59.45f, -55.60f, -3.45f, -6.25f, -6.35f},
        {3, 1,  "P3_Salon_306_LadoA", "salon_306", -59.45f, -55.60f, -3.45f, -6.25f, -6.35f},
        // Baños Lado B (Piso 1 y Piso 2 — vano abierto real Varones en X=+19.55 m)
        {1, 17, "P1_Banos_LadoB", "banos_piso1", 19.55f, 20.10f, -0.75f, 1.10f, 1.80f},
        {2, 17, "P2_Banos_LadoB", "banos_piso2", 19.55f, 20.10f, -0.75f, 1.10f, 1.80f}
    };
    for (const auto& rm : rooms) {
        float fy = floorY[rm.floor - 1];
        int doorOutId = addNode(std::string(rm.name) + "_PuertaExt", "door", rm.floor, glm::vec3(rm.doorX, fy, rm.doorOutZ), false);
        int doorInId  = addNode(std::string(rm.name) + "_PuertaInt", "door", rm.floor, glm::vec3(rm.doorX, fy, rm.doorInZ),  false);
        int roomId    = addNode(rm.name, rm.tag, rm.floor, glm::vec3(rm.roomX, fy, rm.roomZ), false);
        addUndirectedEdge(corrIds[rm.floor - 1][rm.corrIdx], doorOutId);
        addUndirectedEdge(doorOutId, doorInId);
        addUndirectedEdge(doorInId, roomId);
    }

    // Construir las 3 escaleras reales multicapa (Piso 3 <-> Piso 2 <-> Piso 1) usando los waypoints exactos del layout
    auto buildStairChain = [&](const std::vector<glm::vec3>& pts,
                               const std::string& stairGroup,
                               int corrIdxEntryP3,
                               int corrIdxLandingP2P1) {
        if (pts.size() < 9) return;
        std::vector<int> chainIds;
        chainIds.push_back(corrIds[2][corrIdxEntryP3]); // Boca real de entrada en Piso 3
        for (size_t i = 1; i < pts.size(); ++i) {
            int fl = (pts[i].y > 5.2f) ? 3 : ((pts[i].y > 1.8f) ? 2 : 1);
            int nid = addNode(stairGroup + "_WP" + std::to_string(i), stairGroup, fl, pts[i], false);
            chainIds.push_back(nid);
            if (i == 4) {
                addUndirectedEdge(nid, corrIds[1][corrIdxLandingP2P1], true, stairGroup);
            }
            if (i == 5 && corrIdxEntryP3 != corrIdxLandingP2P1) {
                addUndirectedEdge(nid, corrIds[1][corrIdxEntryP3], true, stairGroup);
            }
            if (i == 8) {
                addUndirectedEdge(nid, corrIds[0][corrIdxLandingP2P1], true, stairGroup);
            }
        }
        for (size_t i = 0; i + 1 < chainIds.size(); ++i) {
            addUndirectedEdge(chainIds[i], chainIds[i + 1], true, stairGroup);
        }
    };

    const std::vector<glm::vec3> fallbackLadoB = {
        {4.2f,6.99f,-2.1f},{12.75f,6.99f,-0.5f},{12.75f,5.39f,4.1f},{10.35f,5.39f,4.1f},
        {10.35f,3.64f,-1.8f},{12.75f,3.64f,-0.5f},{12.75f,1.89f,4.1f},{10.35f,1.89f,4.1f},{10.35f,0.14f,-2.2f}
    };
    const std::vector<glm::vec3> fallbackCentral = {
        {-25.5f,6.99f,-2.1f},{-31.9f,6.99f,-0.5f},{-31.9f,5.39f,4.1f},{-34.3f,5.39f,4.1f},
        {-34.3f,3.64f,-1.8f},{-31.9f,3.64f,-0.5f},{-31.9f,1.89f,4.1f},{-34.3f,1.89f,4.1f},{-34.3f,0.14f,-2.2f}
    };
    const std::vector<glm::vec3> fallbackLadoA = {
        {-55.0f,6.99f,-2.1f},{-64.0f,6.99f,-3.7f},{-64.0f,5.39f,-8.3f},{-61.6f,5.39f,-8.3f},
        {-61.6f,3.64f,-2.4f},{-64.0f,3.64f,-3.7f},{-64.0f,1.89f,-8.3f},{-61.6f,1.89f,-8.3f},{-61.6f,0.14f,-2.1f}
    };

    buildStairChain(assets.route_stair_lado_b.size() >= 9 ? assets.route_stair_lado_b : fallbackLadoB,   "Escalera_LadoB",      15, 15);
    buildStairChain(assets.route_stair_central.size() >= 9 ? assets.route_stair_central : fallbackCentral, "Escalera_Central",     7,  6);
    buildStairChain(assets.route_stair_lado_a.size() >= 9 ? assets.route_stair_lado_a : fallbackLadoA,   "Escalera_LadoA_Oeste", 0,  0);
}

void NavGraph::updateDynamicHazards(const std::vector<DynamicObstacle>& obstacles) {
    for (auto& n : nodes_) {
        n.blocked = false;
        n.hazard_penalty = 0.0f;
    }
    for (auto& edgeList : adj_) {
        for (auto& e : edgeList) {
            e.blocked = false;
            e.hazard_penalty = 0.0f;
        }
    }
    for (const auto& ob : obstacles) {
        if (!ob.active || !ob.blocks_navigation) continue;
        for (auto& n : nodes_) {
            if (n.is_exit) continue; // Las zonas seguras exteriores en sí mismas permanecen válidas
            float dy = std::fabs(n.position.y - ob.position.y);
            if (dy > 2.35f) continue; // Solo afecta el piso o tramo de escalera correspondiente
            float dXZ = glm::length(glm::vec2(n.position.x - ob.position.x, n.position.z - ob.position.z));
            if (dXZ <= ob.hazard_radius) {
                n.blocked = true;
            } else if (ob.is_fire_smoke && dXZ <= ob.hazard_radius * 2.2f) {
                // Penalización térmica/humo gradual para que A* y Dijkstra prefieran escaleras limpias
                n.hazard_penalty += 22.0f * (1.0f - (dXZ - ob.hazard_radius) / (ob.hazard_radius * 1.2f));
            }
        }

        // También evaluar intersección segmento-obstáculo en ARISTAS (bloquea obstáculos a mitad de pasillo entre dos nodos)
        const float effBlockRad = ob.is_fire_smoke
                                  ? ob.hazard_radius
                                  : std::max(ob.hazard_radius, std::max(ob.local_half_extents.x * ob.scale.x, ob.local_half_extents.z * ob.scale.z) + 0.38f);
        for (size_t u = 0; u < adj_.size(); ++u) {
            const glm::vec3& pA = nodes_[u].position;
            for (auto& e : adj_[u]) {
                const glm::vec3& pB = nodes_[e.to_node].position;
                if (nodes_[u].is_exit || nodes_[e.to_node].is_exit) continue;
                glm::vec2 a2(pA.x, pA.z), b2(pB.x, pB.z), o2(ob.position.x, ob.position.z);
                glm::vec2 ab = b2 - a2;
                float abLen2 = glm::dot(ab, ab);
                float t = (abLen2 > 1e-6f) ? std::clamp(glm::dot(o2 - a2, ab) / abLen2, 0.0f, 1.0f) : 0.0f;
                glm::vec3 closest = glm::mix(pA, pB, t);
                if (std::fabs(closest.y - ob.position.y) > 2.35f) continue;
                float dXZ = glm::length(glm::vec2(closest.x - ob.position.x, closest.z - ob.position.z));
                if (dXZ <= effBlockRad) {
                    e.blocked = true;
                } else if (ob.is_fire_smoke && dXZ <= ob.hazard_radius * 2.2f) {
                    e.hazard_penalty += 18.0f * (1.0f - (dXZ - ob.hazard_radius) / (ob.hazard_radius * 1.2f));
                }
            }
        }
    }
}

int NavGraph::findNearestNode(const glm::vec3& worldPos, bool allowBlocked) const {
    int bestVis = -1;
    float bestVisScore = 1e30f;
    int bestFallback = -1;
    float bestFallbackScore = 1e30f;

    for (const auto& n : nodes_) {
        if (!allowBlocked && n.blocked) continue;
        // Ponderar fuertemente diferencia vertical para no saltar de piso a través de una losa
        float dy = std::fabs(n.position.y - worldPos.y);
        float dXZ = glm::length(glm::vec2(n.position.x - worldPos.x, n.position.z - worldPos.z));
        float score = dXZ + dy * 4.5f;
        if (score < bestFallbackScore) {
            bestFallbackScore = score;
            bestFallback = n.id;
        }
        // Priorizar nodos con línea de vista 100 % libre de muros (evita enganchar un pasillo al otro lado de una pared)
        if (bvh_ != nullptr && dy < 1.35f && score < bestVisScore) {
            if (!bvh_->segmentHitsWall(worldPos, n.position, 0.0f)) {
                bestVisScore = score;
                bestVis = n.id;
            }
        }
    }
    return (bestVis >= 0) ? bestVis : bestFallback;
}

int NavGraph::findSemanticNode(const std::string& semanticQuery, int preferredFloor) const {
    std::string q = toLowerAscii(semanticQuery);
    int explicitFloor = -1;
    if (q.find("piso1") != std::string::npos || q.find("piso_1") != std::string::npos || q.find("piso 1") != std::string::npos || q.find("primer piso") != std::string::npos) {
        explicitFloor = 1;
    } else if (q.find("piso2") != std::string::npos || q.find("piso_2") != std::string::npos || q.find("piso 2") != std::string::npos || q.find("segundo piso") != std::string::npos) {
        explicitFloor = 2;
    } else if (q.find("piso3") != std::string::npos || q.find("piso_3") != std::string::npos || q.find("piso 3") != std::string::npos || q.find("tercer piso") != std::string::npos) {
        explicitFloor = 3;
    }

    auto match = [&](const NavNode& n) -> int {
        std::string nm = toLowerAscii(n.name);
        std::string tg = toLowerAscii(n.semantic_tag);
        int sc = 0;
        if (q.find("laboratorio") != std::string::npos || q.find("pool") != std::string::npos ||
            q.find("computo") != std::string::npos || q.find("informatica") != std::string::npos ||
            q.find("301") != std::string::npos) {
            if (tg.find("laboratorio") != std::string::npos) sc += 105;
        }
        if (q.find("acreditacion") != std::string::npos || q.find("oficina") != std::string::npos) {
            if (tg.find("acreditacion") != std::string::npos) sc += 100;
        }
        if (q.find("bano") != std::string::npos || q.find("baño") != std::string::npos || q.find("urinario") != std::string::npos) {
            if (tg.find("banos") != std::string::npos) sc += 90;
        }
        if (q.find("acceso_oeste") != std::string::npos ||
            ((q.find("acceso") != std::string::npos || q.find("salida") != std::string::npos) &&
             (q.find("oeste") != std::string::npos || q.find("lado a") != std::string::npos || q.find("lado_a") != std::string::npos))) {
            if (tg == "acceso_oeste") sc += 110;
        } else if (q.find("acceso_principal") != std::string::npos || q.find("jardin") != std::string::npos || q.find("principal") != std::string::npos) {
            if (tg.find("acceso_principal") != std::string::npos) sc += 105;
        } else if (q.find("salida_evacuacion") != std::string::npos || q.find("salida_segura") != std::string::npos || q.find("exit_safe") != std::string::npos) {
            if (n.is_exit && !n.blocked) sc += 95;
            else if (n.is_exit) sc += 60;
        }
        if (q.find("escalera_central") != std::string::npos || (q.find("escalera") != std::string::npos && q.find("central") != std::string::npos)) {
            if (nm.find("escalera_central_wp1") != std::string::npos || nm.find("escalera_central_wp4") != std::string::npos) sc += 95;
        } else if (q.find("escalera") != std::string::npos && (q.find("oeste") != std::string::npos || q.find("lado a") != std::string::npos || q.find("lado_a") != std::string::npos)) {
            if (nm.find("escalera_ladoa") != std::string::npos) sc += 95;
        } else if (q.find("escalera") != std::string::npos) {
            if (nm.find("escalera_ladob_wp4") != std::string::npos || nm.find("escalera_ladob_wp1") != std::string::npos) sc += 90;
        }
        for (const char* code : {"101","102","103","104","105","106","201","202","203","204","205","206","301","302","304","305","306"}) {
            if (q.find(code) != std::string::npos && tg.find(code) != std::string::npos) sc += 115;
        }
        if (sc > 0) {
            if (explicitFloor > 0) {
                if (n.floor == explicitFloor) sc += 35;
            } else if (preferredFloor > 0 && n.floor == preferredFloor) {
                sc += 15;
            }
        }
        return sc;
    };

    int bestId = -1, bestSc = 0;
    for (const auto& n : nodes_) {
        int s = match(n);
        if (s > bestSc) {
            bestSc = s;
            bestId = n.id;
        }
    }
    return bestId;
}

std::vector<int> NavGraph::exitNodeIds() const {
    std::vector<int> out;
    for (const auto& n : nodes_) {
        if (n.is_exit && !n.blocked) out.push_back(n.id);
    }
    return out;
}

PathResult NavGraph::findPath(int startNodeId,
                              int goalNodeId,
                              PathAlgorithm algo,
                              const std::string& forbiddenStairGroup) const {
    auto t0 = std::chrono::high_resolution_clock::now();
    PathResult res;
    res.algorithm = algo;

    const int N = static_cast<int>(nodes_.size());
    if (startNodeId < 0 || goalNodeId < 0 || startNodeId >= N || goalNodeId >= N) return res;
    if (nodes_[goalNodeId].blocked) return res;

    std::vector<float> gScore(N, 1e30f);
    std::vector<int>   parent(N, -1);
    std::vector<bool>  closed(N, false);

    struct QItem {
        float f;
        int   u;
        bool operator>(const QItem& o) const { return f > o.f; }
    };
    std::priority_queue<QItem, std::vector<QItem>, std::greater<QItem>> openQ;

    auto heuristic = [&](int u) -> float {
        if (algo == PathAlgorithm::Dijkstra) return 0.0f; // Dijkstra = heurística nula exacta
        return glm::length(nodes_[goalNodeId].position - nodes_[u].position);
    };

    gScore[startNodeId] = 0.0f;
    openQ.push({heuristic(startNodeId), startNodeId});

    while (!openQ.empty()) {
        QItem cur = openQ.top();
        openQ.pop();
        if (closed[cur.u]) continue;
        closed[cur.u] = true;
        res.expanded_nodes++;

        if (cur.u == goalNodeId) break;

        for (const auto& e : adj_[cur.u]) {
            int v = e.to_node;
            if (closed[v] || e.blocked || nodes_[v].blocked) continue;
            if (!forbiddenStairGroup.empty() && e.stair_group == forbiddenStairGroup) continue;

            float edgeCost = e.base_dist_m + nodes_[v].hazard_penalty + e.hazard_penalty;
            float tentativeG = gScore[cur.u] + edgeCost;
            if (tentativeG < gScore[v]) {
                gScore[v] = tentativeG;
                parent[v] = cur.u;
                openQ.push({tentativeG + heuristic(v), v});
            }
        }
    }

    auto t1 = std::chrono::high_resolution_clock::now();
    res.compute_time_us = std::chrono::duration<double, std::micro>(t1 - t0).count();

    if (gScore[goalNodeId] >= 1e29f) return res;

    res.reachable  = true;
    res.total_cost = gScore[goalNodeId];

    int cur = goalNodeId;
    while (cur != -1) {
        res.node_ids.push_back(cur);
        res.waypoints.push_back(nodes_[cur].position);
        cur = parent[cur];
    }
    std::reverse(res.node_ids.begin(), res.node_ids.end());
    std::reverse(res.waypoints.begin(), res.waypoints.end());

    float distSum = 0.0f;
    for (size_t i = 0; i + 1 < res.node_ids.size(); ++i) {
        int u = res.node_ids[i];
        int v = res.node_ids[i + 1];
        distSum += glm::length(nodes_[v].position - nodes_[u].position);
        for (const auto& e : adj_[u]) {
            if (e.to_node == v && !e.stair_group.empty()) {
                res.chosen_stair_name = e.stair_group;
            }
        }
    }
    res.total_distance_m = distSum;
    res.chosen_exit_name = nodes_[goalNodeId].name;
    return res;
}

PathResult NavGraph::findBestEvacuationPath(const glm::vec3& startWorldPos,
                                            PathAlgorithm algo,
                                            const std::string& forbiddenStairGroup) const {
    int startId = findNearestNode(startWorldPos, false);
    if (startId < 0) startId = findNearestNode(startWorldPos, true);
    if (startId < 0 || nodes_[startId].blocked) return PathResult{};

    PathResult best;
    best.total_cost = 1e30f;
    int totalExpanded = 0;
    double totalUs    = 0.0;

    for (int exId : exitNodeIds()) {
        PathResult cand = findPath(startId, exId, algo, forbiddenStairGroup);
        totalExpanded += cand.expanded_nodes;
        totalUs       += cand.compute_time_us;
        if (cand.reachable && cand.total_cost < best.total_cost) {
            best = cand;
        }
    }
    if (best.reachable) {
        best.expanded_nodes  = totalExpanded;
        best.compute_time_us = totalUs;
    }
    return best;
}

RouteComparisonReport NavGraph::compareEvacuationRoutes(const glm::vec3& startWorldPos) const {
    RouteComparisonReport rep;
    rep.astar_result    = findBestEvacuationPath(startWorldPos, PathAlgorithm::AStar);
    rep.dijkstra_result = findBestEvacuationPath(startWorldPos, PathAlgorithm::Dijkstra);
    rep.best_stair_name = rep.astar_result.chosen_stair_name;

    // Evaluar costo obligando cada una de las 3 escaleras individualmente (si aplica desde Piso 2 o 3)
    auto evalOnlyStair = [&](const std::string& targetStair) -> float {
        int sId = findNearestNode(startWorldPos, false);
        if (sId < 0) return -1.0f;
        float bestC = 1e30f;
        for (int exId : exitNodeIds()) {
            // Prohibir las otras dos escaleras
            const int N = static_cast<int>(nodes_.size());
            std::vector<float> g(N, 1e30f);
            std::priority_queue<std::pair<float,int>, std::vector<std::pair<float,int>>, std::greater<>> pq;
            g[sId] = 0.0f;
            pq.push({0.0f, sId});
            while (!pq.empty()) {
                auto [d, u] = pq.top(); pq.pop();
                if (d > g[u]) continue;
                if (u == exId) break;
                for (const auto& e : adj_[u]) {
                    if (e.blocked || nodes_[e.to_node].blocked) continue;
                    if (e.is_stair && e.stair_group != targetStair) continue;
                    float ng = d + e.base_dist_m + nodes_[e.to_node].hazard_penalty + e.hazard_penalty;
                    if (ng < g[e.to_node]) {
                        g[e.to_node] = ng;
                        pq.push({ng, e.to_node});
                    }
                }
            }
            if (g[exId] < bestC) bestC = g[exId];
        }
        return (bestC < 1e29f) ? bestC : -1.0f;
    };

    rep.stair_lado_b_cost  = evalOnlyStair("Escalera_LadoB");
    rep.stair_central_cost = evalOnlyStair("Escalera_Central");
    rep.stair_lado_a_cost  = evalOnlyStair("Escalera_LadoA_Oeste");

    std::ostringstream oss;
    oss.precision(1);
    oss << std::fixed;
    if (!rep.astar_result.reachable) {
        oss << "Ninguna ruta abierta disponible desde esta posicion.";
    } else {
        oss << "Ruta optima por " << rep.astar_result.chosen_stair_name
            << " hacia " << rep.astar_result.chosen_exit_name
            << " (" << rep.astar_result.total_distance_m << " m, costo " << rep.astar_result.total_cost
            << "). A* expandio " << rep.astar_result.expanded_nodes
            << " nodos (" << rep.astar_result.compute_time_us << " us) vs Dijkstra "
            << rep.dijkstra_result.expanded_nodes << " nodos (" << rep.dijkstra_result.compute_time_us << " us).";
    }
    rep.decision_rationale = oss.str();
    return rep;
}

} // namespace unt
