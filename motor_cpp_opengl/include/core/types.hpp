#pragma once

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include <array>
#include <cctype>
#include <cstdint>
#include <string>
#include <vector>

namespace unt {

// ============================================================================
// 1. CONSTANTES FÍSICAS, GEOMÉTRICAS Y AVISO ACADÉMICO OFICIAL (PARTE 1)
// ============================================================================
constexpr const char* kAcademicDisclaimer =
    "Simulación académica — No constituye una certificación de seguridad";

constexpr float kFixedTimestepSec  = 1.0f / 60.0f;
constexpr int   kMaxSkinJoints     = 64;   // Los 5 avatares tienen 27 articulaciones reales
constexpr int   kNumMorphTargets   = 9;    // 8 visemas + eyeBlink embebidos en cada .glb
constexpr int   kMaxPointLights    = 16;
constexpr int   kMaxSpotLights     = 8;

constexpr float kFloor1Y           = 0.14f;
constexpr float kFloor2Y           = 3.64f;
constexpr float kFloor3Y           = 6.99f;
constexpr float kFootprintMinX     = -65.30f;
constexpr float kFootprintMaxX     =  24.20f;

// ============================================================================
// 2. PIPELINE GRÁFICO COMPLETO, CÁMARAS E INTERACCIÓN INVERSA (SECCIÓN 6)
// ============================================================================
enum class CameraMode : int {
    Free         = 0,  // Cámara libre (vuelo / caminata WASD + mouse)
    Orbital      = 1,  // Cámara orbital alrededor de pivote seleccionable
    FollowAvatar = 2,  // Cámara de seguimiento en 3ra persona sobre integrante activo
    Cenital      = 3,  // Cámara cenital (planta superior por piso o edificio completo)
    Inspection   = 4   // Cámara de inspección cercana sobre nodo/obstáculo/avatar
};

enum class ProjectionMode : int {
    Perspective  = 0,
    Orthographic = 1
};

enum class GizmoMode : int {
    None      = 0,
    Translate = 1,
    Rotate    = 2,
    Scale     = 3
};

struct DebugVisFlags {
    bool show_frustum            = false;
    bool freeze_frustum_snapshot = false;
    bool show_normals            = false;
    bool show_tangents           = false;
    bool enable_user_clip_plane  = false;
    bool show_clip_plane_quad    = false;
    bool highlight_clipped_tris  = false;
    bool show_bvh                = false;
    int  bvh_max_depth           = 5;
    bool show_nav_graph          = true;
    bool show_active_paths       = true;
    bool show_colliders_hazards  = true;
    bool show_skeleton_bones     = false; // Visualiza en 3D las 27 articulaciones/huesos de los avatares
    bool wireframe_mode          = false;
    float normal_tangent_length  = 0.18f;
};

// Inspector matemático exacto de un vértice a través de las 6 etapas del pipeline
struct VertexPipelineReport {
    bool        valid            = false;
    std::string source_label     = "Ninguno (haz clic en la escena 3D)";
    int         node_index       = -1;
    int         mesh_index       = -1;
    int         primitive_index  = -1;
    int         triangle_index   = -1;
    int         vertex_index     = -1;
    glm::vec3   barycentric      = glm::vec3(1.0f, 0.0f, 0.0f);

    glm::vec4   p_local          = glm::vec4(0.0f, 0.0f, 0.0f, 1.0f);
    glm::mat4   M                = glm::mat4(1.0f);
    glm::vec4   p_world          = glm::vec4(0.0f, 0.0f, 0.0f, 1.0f);
    glm::mat4   V                = glm::mat4(1.0f);
    glm::vec4   p_view           = glm::vec4(0.0f, 0.0f, 0.0f, 1.0f);
    glm::mat4   P                = glm::mat4(1.0f);
    glm::mat4   inv_PV           = glm::mat4(1.0f); // (P * V)^-1 exacta para proceso inverso
    glm::mat4   viewport_matrix  = glm::mat4(1.0f); // Matriz 4x4 de Viewport NDC -> Ventana
    glm::vec4   p_clip           = glm::vec4(0.0f, 0.0f, 0.0f, 1.0f);
    glm::vec3   p_ndc            = glm::vec3(0.0f);
    glm::ivec4  viewport         = glm::ivec4(0, 0, 1280, 720);
    glm::vec3   p_window         = glm::vec3(0.0f); // (x_px, y_px_gl, depth_01)

    // Estado de clipping homogéneo (-w <= x,y,z <= w) + plano de usuario
    bool        clip_left        = false; // x < -w
    bool        clip_right       = false; // x > +w
    bool        clip_bottom      = false; // y < -w
    bool        clip_top         = false; // y > +w
    bool        clip_near        = false; // z < -w
    bool        clip_far         = false; // z > +w
    bool        clip_user_plane  = false; // dot(user_plane, p_world) < 0
    bool        inside_frustum   = true;
    float       verify_max_error = 0.0f;  // Residual numérico máximo de comprobación
};

enum class PickTargetKind : int {
    None            = 0,
    CampusMesh      = 1,
    InstancedDesk   = 2,
    Avatar          = 3,
    DynamicObstacle = 4
};

struct RayPickHit {
    bool           hit              = false;
    PickTargetKind kind             = PickTargetKind::None;
    glm::vec3      ray_origin_world = glm::vec3(0.0f);
    glm::vec3      ray_dir_world    = glm::vec3(0.0f, 0.0f, -1.0f);
    glm::mat4      inv_pv_matrix    = glm::mat4(1.0f);
    float          t_distance       = 1e30f;

    int            object_id        = -1; // node_idx, instance_idx, avatar_idx u obstacle_idx
    std::string    object_name;
    int            mesh_index       = -1;
    int            primitive_index  = -1;
    int            triangle_index   = -1;
    int            nearest_vert_idx = -1;
    glm::vec3      barycentric      = glm::vec3(0.0f);
    glm::vec3      p_local_hit      = glm::vec3(0.0f);
    glm::vec3      p_local_vertex   = glm::vec3(0.0f);
    glm::mat4      model_matrix     = glm::mat4(1.0f);
    glm::vec3      p_world_hit      = glm::vec3(0.0f);
    glm::vec3      world_normal     = glm::vec3(0.0f, 1.0f, 0.0f);
};

// ============================================================================
// 3. ILUMINACIÓN, PBR/BLINN-PHONG, SOMBRAS Y PELIGROS DINÁMICOS (SECCIÓN 7)
// ============================================================================
enum class LightingPreset : int {
    DayNormal       = 0, // Día normal Trujillo + luz hemisférica + sombras solares
    Blackout        = 1, // Apagón total (corte de suministro eléctrico principal)
    EmergencyLights = 2, // Apagón + luces puntuales/focales de emergencia en pasillos y escaleras
    FireAndSmoke    = 3  // Emergencia con fuego activo + humo volumétrico GLSL y pérdida de visibilidad
};

struct DirectionalLight {
    glm::vec3 direction = glm::normalize(glm::vec3(-0.22f, -0.85f, 0.48f));
    glm::vec3 color     = glm::vec3(1.0f, 0.965f, 0.90f);
    float     intensity = 1.65f;
    bool      cast_shadows = true;
};

struct PointLight {
    bool      enabled   = false;
    glm::vec3 position  = glm::vec3(0.0f);
    glm::vec3 color     = glm::vec3(1.0f);
    float     intensity = 1.0f;
    float     constant  = 1.0f;
    float     linear    = 0.09f;
    float     quadratic = 0.032f;
};

struct SpotLight {
    bool      enabled          = false;
    glm::vec3 position         = glm::vec3(0.0f);
    glm::vec3 direction        = glm::vec3(0.0f, -1.0f, 0.0f);
    glm::vec3 color            = glm::vec3(1.0f, 0.92f, 0.78f);
    float     intensity        = 2.0f;
    float     inner_cutoff_cos = 0.94f; // cos(~20 deg)
    float     outer_cutoff_cos = 0.82f; // cos(~35 deg)
    float     constant         = 1.0f;
    float     linear           = 0.07f;
    float     quadratic        = 0.017f;
};

// Obstáculos móviles, props importados (.obj/.fbx) y focos de peligro manipulables con Gizmo TRS o por voz/IA
struct DynamicObstacle {
    int         id                 = 0;
    std::string name               = "Obstaculo";
    bool        active             = true;
    bool        is_fire_smoke      = false; // true = fuego + penacho de humo GLSL, false = escombro/prop sólido
    bool        blocks_navigation  = true;
    int         floor              = 1;
    glm::vec3   position           = glm::vec3(0.0f);
    glm::vec3   rotation_euler_deg = glm::vec3(0.0f); // (pitch, yaw, roll)
    glm::vec3   scale              = glm::vec3(1.0f); // multiplicador de escala sobre malla base
    glm::vec3   local_half_extents = glm::vec3(0.5f); // semidimensiones locales reales (0.5m cubo base o AABB Assimp)
    float       hazard_radius      = 2.6f;            // radio de bloqueo/penalización térmica o humo
    float       smoke_extinction   = 0.22f;           // coef. extinción Beer-Lambert (1/m)
    int         custom_mesh_idx    = -1;              // >= 0 si usa malla externa importada vía Assimp (.obj/.fbx)

    // Cinemática de obstáculo móvil / desprendimiento durante evacuación (Sección 8)
    bool        is_kinematic_moving  = false;
    glm::vec3   kinematic_origin     = glm::vec3(0.0f);
    glm::vec3   kinematic_slide_amp  = glm::vec3(0.0f);
    float       kinematic_speed_rad  = 1.15f;
    float       kinematic_drop_from_y= 0.0f;

    glm::mat4 computeTranslationMatrix() const {
        return glm::translate(glm::mat4(1.0f), position);
    }

    glm::mat4 computeRotationMatrix() const {
        glm::mat4 r(1.0f);
        r = glm::rotate(r, glm::radians(rotation_euler_deg.y), glm::vec3(0.0f, 1.0f, 0.0f));
        r = glm::rotate(r, glm::radians(rotation_euler_deg.x), glm::vec3(1.0f, 0.0f, 0.0f));
        r = glm::rotate(r, glm::radians(rotation_euler_deg.z), glm::vec3(0.0f, 0.0f, 1.0f));
        return r;
    }

    glm::mat4 computeScaleMatrix() const {
        return glm::scale(glm::mat4(1.0f), scale);
    }

    glm::mat4 computeModelMatrix() const {
        return computeTranslationMatrix() * computeRotationMatrix() * computeScaleMatrix();
    }
};

// ============================================================================
// 4. ANIMACIÓN ESQUELÉTICA Y >=6 CATEGORÍAS DE VISEMAS REALES (SECCIONES 5 Y 9)
// ============================================================================
enum class AnimClipId : int {
    Idle  = 0, // 01_Idle
    Walk  = 1, // 02_Walk
    Turn  = 2, // 03_Turn
    React = 3  // 04_React
};

// Correspondencia 1:1 con mesh.extras.targetNames de los 5 .glb del equipo:
// ['viseme_sil', 'viseme_AA', 'viseme_E', 'viseme_I', 'viseme_O', 'viseme_U', 'viseme_FF', 'viseme_PP', 'eyeBlink']
enum class VisemeId : int {
    Sil      = 0, // Silencio / reposo labial
    AA       = 1, // Vocal abierta /a/
    E        = 2, // Vocal media anterior /e/
    I        = 3, // Vocal cerrada anterior /i/, /j/
    O        = 4, // Vocal media posterior redondeada /o/
    U        = 5, // Vocal cerrada redondeada /u/, /w/
    FF       = 6, // Labiodental / fricativa dental-alveolar /f/, /s/, /t/, /d/
    PP       = 7, // Bilabial oclusiva/nasal /p/, /b/, /m/
    EyeBlink = 8  // Parpadeo natural independiente
};

struct VisemeKeyframe {
    float    start_sec = 0.0f;
    float    end_sec   = 0.08f;
    VisemeId viseme    = VisemeId::Sil;
    float    weight    = 1.0f;
    std::string phoneme_label;
};

// ============================================================================
// 5. NAVEGACIÓN A*/DIJKSTRA, ESCENARIOS Y AGENTES (SECCIÓN 8)
// ============================================================================
enum class PathAlgorithm : int {
    AStar    = 0,
    Dijkstra = 1
};

enum class ScenarioPreset : int {
    NormalExploration        = 0,
    FireWithVisibilityLoss   = 1, // (a) Incendio con humo y pérdida real de visibilidad
    EarthquakeBlockedStairs  = 2, // (b) Sismo con rutas/escaleras bloqueadas por escombros
    MassEvacuationCongestion = 3  // (c) Evacuación masiva con congestión y obstáculos dinámicos
};

enum class AgentState : int {
    Explorar = 0,
    Advertir = 1,
    Evacuar  = 2,
    Auxiliar = 3,
    Esperar  = 4
};

struct PathResult {
    bool                   reachable          = false;
    PathAlgorithm          algorithm          = PathAlgorithm::AStar;
    std::vector<int>       node_ids;
    std::vector<glm::vec3> waypoints;
    float                  total_distance_m   = 0.0f;
    float                  total_cost         = 0.0f;
    int                    expanded_nodes     = 0;
    double                 compute_time_us    = 0.0;
    std::string            chosen_stair_name  = "Directo_Piso1";
    std::string            chosen_exit_name   = "Ninguna";
    bool                   used_alt_route     = false;
};

struct RouteComparisonReport {
    PathResult  astar_result;
    PathResult  dijkstra_result;
    std::string best_stair_name;
    float       stair_lado_b_cost   = -1.0f; // < 0 indica bloqueada
    float       stair_central_cost  = -1.0f;
    float       stair_lado_a_cost   = -1.0f;
    std::string decision_rationale;
};

struct AgentRuntime {
    int         id                   = 0;
    std::string name;                        // Omar, Abdias, Daniel, Eduardo, Jhordan (+ evacuados aux)
    bool        is_main_team_avatar  = true; // true para los 5 integrantes digitalizados
    int         avatar_asset_index   = 0;    // 0..4
    int         floor                = 1;
    std::string current_zone         = "Pasillo";

    glm::vec3   position             = glm::vec3(0.0f);
    glm::vec3   velocity             = glm::vec3(0.0f);
    glm::vec3   acceleration         = glm::vec3(0.0f); // Aceleración física acotada (m/s^2)
    float       speed_mps            = 0.0f;            // |v| instantánea (m/s)
    float       accel_mps2           = 0.0f;            // |a| instantánea (m/s^2)
    float       yaw_rad              = 0.0f;
    float       radius               = 0.36f;
    float       desired_speed_mps    = 2.35f;
    float       effective_speed_mps  = 2.35f;

    AgentState  state                = AgentState::Esperar;
    bool        manual_control       = false;
    bool        evacuated            = false;
    bool        trapped_no_route     = false;
    int         companion_target_id  = -1;   // >=0 cuando ejecuta intención Seguir / Auxiliar

    // Ruta activa
    PathResult  current_path;
    int         current_waypoint_idx = 0;
    glm::vec3   goal_position        = glm::vec3(0.0f);
    bool        has_active_goal      = false;

    // Control anti-bucle / anti-atasco de la navegación
    double      last_follow_replan_sec = -100.0;            // último recálculo al acompañar a otro avatar
    glm::vec3   stuck_anchor           = glm::vec3(0.0f);   // posición de referencia para detectar que no avanza
    float       stuck_timer_sec        = 0.0f;

    // Zona de reunión tras evacuar: cada agente ocupa su propio lugar fuera de la salida (no se amontonan)
    bool        assembly_assigned      = false;
    bool        going_to_assembly      = false;
    glm::vec3   assembly_pos           = glm::vec3(0.0f);

    // Métricas individuales reales
    float       distance_traveled_m  = 0.0f;
    float       evacuation_time_sec  = 0.0f;
    int         wall_collisions      = 0;
    int         agent_avoidances     = 0;
    float       local_congestion     = 0.0f; // agentes dentro de radio 2.2 m
    float       local_visibility_m   = 60.0f;
    float       risk_score           = 0.0f;

    // Estado de animación y selector manual de clips en vivo (Sección 5)
    AnimClipId  active_clip          = AnimClipId::Idle;
    bool        manual_clip_override = false;
    AnimClipId  forced_clip          = AnimClipId::Idle;
    std::array<float, kNumMorphTargets> morph_weights = {0.0f};
};

// ============================================================================
// 6. COMUNICACIÓN MULTIMODAL STT -> IA VALIDADA -> MOTOR -> TTS (SECCIÓN 9)
// ============================================================================
enum class IntentType : int {
    Moverse          = 0,  // 1. moverse
    Detenerse        = 1,  // 2. detenerse / cancelar orden
    Seguir           = 2,  // 3. seguir / acompañar avatar
    Inspeccionar     = 3,  // 4. inspeccionar ambiente / salida
    Localizar        = 4,  // 5. localizar agente o personas en mayor riesgo
    Evacuar          = 5,  // 6. evacuar hacia salida segura
    BloquearRuta     = 6,  // 7. bloquear ruta / simular incendio o escombro en escalera/acceso
    ActivarLuces     = 7,  // 8. activar/apagar luces y comparar visibilidad
    ConsultarEstado  = 8,  // 9. consultar posición / estado / métricas
    CompararRutas    = 9,  // 10. comparar rutas A* vs Dijkstra y escaleras
    Rechazado        = 10  // Instrucción inválida, peligrosa, fuera de límites o inyección
};

struct ParsedSubAction {
    IntentType  intent          = IntentType::ConsultarEstado;
    std::string target_zone;     // p.ej. "laboratorio", "escalera_central", "acceso_principal", "salon_201"
    std::string target_avatar;   // p.ej. "Omar", "mas_alejado", "mayor_riesgo"
    glm::vec3   target_coords    = glm::vec3(0.0f);
    bool        has_explicit_xyz = false;
    std::string light_mode_req;  // "apagon", "emergencia", "dia", "comparar_visibilidad"
    bool        spawn_fire       = false;
};

struct MultimodalTurnRecord {
    uint64_t    turn_id                 = 0;
    std::string timestamp_iso;
    std::string speaker_id              = "Usuario_Local";
    std::string noise_condition         = "Limpio";
    std::string stt_backend             = "Offline_Local";
    std::string llm_backend             = "Offline_NLU";
    std::string tts_backend             = "espeak-ng_Local";
    std::string raw_transcription;
    float       stt_confidence          = 1.0f;
    double      stt_latency_ms          = 0.0;

    // Interpretación e intenciones (soporta órdenes simples y compuestas como los 5 comandos oficiales)
    IntentType  primary_intent          = IntentType::ConsultarEstado;
    std::vector<ParsedSubAction> actions;
    std::string parameters_summary;

    // Validación de seguridad
    bool        validation_passed       = true;
    std::string validation_reason       = "OK";

    // Ejecución real en el motor y respuesta fundamentada
    int         responding_avatar_id    = 0;
    std::string responder_name          = "Omar";
    bool        actions_executed        = false;
    std::string grounded_response_text;
    double      end_to_action_latency_ms= 0.0;
    float       measured_lipsync_offset_ms = 0.0f;
};

struct SimulationMetricsSnapshot {
    ScenarioPreset scenario             = ScenarioPreset::NormalExploration;
    LightingPreset lighting             = LightingPreset::DayNormal;
    double         sim_time_sec         = 0.0;
    uint64_t       fixed_steps          = 0;
    float          fps                  = 60.0f;

    int            total_agents         = 5;
    int            evacuated_count      = 0;
    int            trapped_count        = 0;
    int            total_wall_hits      = 0;
    int            total_avoidances     = 0;
    float          avg_distance_m       = 0.0f;
    float          max_congestion       = 0.0f;
    float          day_visibility_m     = 85.0f;
    float          current_visibility_m = 85.0f;
};

// Helpers de nombres legibles para UI y logs
inline const char* intentToString(IntentType i) {
    switch (i) {
        case IntentType::Moverse:         return "moverse";
        case IntentType::Detenerse:       return "detenerse";
        case IntentType::Seguir:          return "seguir";
        case IntentType::Inspeccionar:    return "inspeccionar";
        case IntentType::Localizar:       return "localizar";
        case IntentType::Evacuar:         return "evacuar";
        case IntentType::BloquearRuta:    return "bloquear_ruta";
        case IntentType::ActivarLuces:    return "activar_luces";
        case IntentType::ConsultarEstado: return "consultar_estado";
        case IntentType::CompararRutas:   return "comparar_rutas";
        case IntentType::Rechazado:       return "rechazado";
    }
    return "desconocido";
}

inline IntentType intentFromString(const std::string& raw) {
    std::string s;
    s.reserve(raw.size());
    for (char c : raw) s.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
    if (s == "moverse" || s == "move") return IntentType::Moverse;
    if (s == "detenerse" || s == "stop" || s == "cancelar") return IntentType::Detenerse;
    if (s == "seguir" || s == "follow" || s == "acompanar") return IntentType::Seguir;
    if (s == "inspeccionar" || s == "inspect") return IntentType::Inspeccionar;
    if (s == "localizar" || s == "locate") return IntentType::Localizar;
    if (s == "evacuar" || s == "evacuate") return IntentType::Evacuar;
    if (s == "bloquear_ruta" || s == "block_route" || s == "incendio") return IntentType::BloquearRuta;
    if (s == "activar_luces" || s == "lights") return IntentType::ActivarLuces;
    if (s == "consultar_estado" || s == "status") return IntentType::ConsultarEstado;
    if (s == "comparar_rutas" || s == "compare_routes") return IntentType::CompararRutas;
    return IntentType::Rechazado;
}

inline const char* animClipToString(AnimClipId c) {
    switch (c) {
        case AnimClipId::Idle:  return "01_Idle (Reposo)";
        case AnimClipId::Walk:  return "02_Walk (Caminar)";
        case AnimClipId::Turn:  return "03_Turn (Giro)";
        case AnimClipId::React: return "04_React (Reacción)";
    }
    return "01_Idle";
}

inline const char* agentStateToString(AgentState s) {
    switch (s) {
        case AgentState::Explorar: return "Explorar";
        case AgentState::Advertir: return "Advertir";
        case AgentState::Evacuar:  return "Evacuar";
        case AgentState::Auxiliar: return "Auxiliar";
        case AgentState::Esperar:  return "Esperar";
    }
    return "Esperar";
}

inline const char* cameraModeToString(CameraMode m) {
    switch (m) {
        case CameraMode::Free:         return "1. Libre (WASD/Vuelo)";
        case CameraMode::Orbital:      return "2. Orbital";
        case CameraMode::FollowAvatar: return "3. Seguimiento Avatar";
        case CameraMode::Cenital:      return "4. Cenital (Planta)";
        case CameraMode::Inspection:   return "5. Inspección Cercana";
    }
    return "Libre";
}

inline const char* visemeToString(VisemeId v) {
    switch (v) {
        case VisemeId::Sil:      return "sil (Reposo)";
        case VisemeId::AA:       return "AA (/a/)";
        case VisemeId::E:        return "E (/e/)";
        case VisemeId::I:        return "I (/i/)";
        case VisemeId::O:        return "O (/o/)";
        case VisemeId::U:        return "U (/u/)";
        case VisemeId::FF:       return "FF (/f,s,t/)";
        case VisemeId::PP:       return "PP (/p,b,m/)";
        case VisemeId::EyeBlink: return "eyeBlink";
    }
    return "sil";
}

// Detector de flanco ascendente (pressed && !wasPressed) para teclas discretas (1-9, 0, F12)
struct HotkeyEdgeDetector {
    static constexpr size_t kSlotCount = 13; // 0..8 -> '1'..'9', 9 -> '0', 10 -> 'F12', 11 -> 'Tab', 12 -> 'F11'
    std::array<bool, kSlotCount> prev_pressed = {};

    bool consumeRisingEdge(size_t slot, bool isPressedNow) {
        if (slot >= kSlotCount) return false;
        bool triggered = isPressedNow && !prev_pressed[slot];
        prev_pressed[slot] = isPressedNow;
        return triggered;
    }

    void syncStateWithoutFiring(size_t slot, bool isPressedNow) {
        if (slot < kSlotCount) {
            prev_pressed[slot] = isPressedNow;
        }
    }
};

} // namespace unt
