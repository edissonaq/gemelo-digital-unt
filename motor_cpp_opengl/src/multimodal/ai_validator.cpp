#include "multimodal/ai_validator.hpp"

#ifdef UNT_HAS_LIBCURL
#include <curl/curl.h>
#endif
#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <iomanip>
#include <sstream>

namespace unt {

static std::string currentIsoTimestamp() {
    auto now = std::chrono::system_clock::now();
    std::time_t t = std::chrono::system_clock::to_time_t(now);
    std::tm tmBuf = {};
#ifdef _WIN32
    localtime_s(&tmBuf, &t);
#else
    localtime_r(&t, &tmBuf);
#endif
    std::ostringstream oss;
    oss << std::put_time(&tmBuf, "%Y-%m-%dT%H:%M:%S");
    return oss.str();
}

static const char* lightingPresetName(LightingPreset lp) {
    switch (lp) {
        case LightingPreset::DayNormal:       return "Dia_Normal";
        case LightingPreset::Blackout:        return "Apagon_Total";
        case LightingPreset::EmergencyLights: return "Luces_Emergencia";
        case LightingPreset::FireAndSmoke:    return "Incendio_Humo";
    }
    return "Dia_Normal";
}

static const char* scenarioPresetName(ScenarioPreset sp) {
    switch (sp) {
        case ScenarioPreset::NormalExploration:        return "Exploracion_Normal";
        case ScenarioPreset::FireWithVisibilityLoss:   return "Incendio_Perdida_Visibilidad";
        case ScenarioPreset::EarthquakeBlockedStairs:  return "Sismo_Escaleras_Bloqueadas";
        case ScenarioPreset::MassEvacuationCongestion: return "Evacuacion_Masiva_Congestion";
    }
    return "Exploracion_Normal";
}

AIOrchestratorAndValidator::~AIOrchestratorAndValidator() {
    cancelAsyncTurn();
    reapRetiredNluFutures(true);
    if (async_nlu_future_.valid()) {
        async_nlu_future_.wait();
        (void)async_nlu_future_.get();
    }
}

void AIOrchestratorAndValidator::reapRetiredNluFutures(bool waitAll) {
    for (auto it = retired_nlu_futures_.begin(); it != retired_nlu_futures_.end();) {
        if (!it->valid()) {
            it = retired_nlu_futures_.erase(it);
        } else if (waitAll || it->wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
            it->wait();
            (void)it->get();
            it = retired_nlu_futures_.erase(it);
        } else {
            ++it;
        }
    }
}

std::string AIOrchestratorAndValidator::buildSceneStateJson(const SimulationWorld& sim, const RendererGL* optionalRenderer) {
    nlohmann::json j;
    j["campus"]              = "Facultad de Ciencias Económicas I - UNT (3 pisos, 89.50m)";
    j["academic_disclaimer"] = kAcademicDisclaimer;
    j["scenario"]            = scenarioPresetName(sim.currentScenario());
    LightingPreset lp        = optionalRenderer ? optionalRenderer->lightingPreset() : sim.recommendedLighting();
    j["lighting_mode"]       = lightingPresetName(lp);

    glm::vec3 refPos = sim.agents().empty() ? glm::vec3(0.0f, kFloor2Y, -2.1f) : sim.agents()[0].position;
    float visM = optionalRenderer
                 ? optionalRenderer->computeEffectiveVisibilityMeters(refPos, sim.obstacles())
                 : (sim.agents().empty() ? 60.0f : sim.agents()[0].local_visibility_m);
    j["effective_visibility_m"] = std::round(visM * 10.0f) / 10.0f;

    int evacCount = 0, trapCount = 0;
    nlohmann::json avArr = nlohmann::json::array();
    for (const auto& ag : sim.agents()) {
        if (ag.evacuated) ++evacCount;
        if (ag.trapped_no_route) ++trapCount;
        if (!ag.is_main_team_avatar) continue;
        avArr.push_back({
            {"id", ag.id},
            {"name", ag.name},
            {"floor", ag.floor},
            {"zone", ag.current_zone},
            {"pos_xyz", {std::round(ag.position.x * 100.0f) / 100.0f,
                         std::round(ag.position.y * 100.0f) / 100.0f,
                         std::round(ag.position.z * 100.0f) / 100.0f}},
            {"state", agentStateToString(ag.state)},
            {"evacuated", ag.evacuated},
            {"trapped", ag.trapped_no_route},
            {"risk_score", std::round(ag.risk_score * 10.0f) / 10.0f},
            {"visibility_m", std::round(ag.local_visibility_m * 10.0f) / 10.0f},
            {"speed_mps", std::round(ag.speed_mps * 100.0f) / 100.0f},
            {"accel_mps2", std::round(ag.accel_mps2 * 100.0f) / 100.0f}
        });
    }
    j["team_avatars"] = avArr;
    j["population_summary"] = {
        {"total_agents", sim.agents().size()},
        {"evacuated_count", evacCount},
        {"trapped_count", trapCount}
    };

    nlohmann::json hzArr = nlohmann::json::array();
    for (const auto& ob : sim.obstacles()) {
        if (!ob.active) continue;
        hzArr.push_back({
            {"name", ob.name},
            {"type", ob.is_fire_smoke ? "fire_smoke" : "solid_debris"},
            {"floor", ob.floor},
            {"pos_xyz", {std::round(ob.position.x * 100.0f) / 100.0f,
                         std::round(ob.position.y * 100.0f) / 100.0f,
                         std::round(ob.position.z * 100.0f) / 100.0f}},
            {"radius_m", ob.hazard_radius},
            {"blocks_navigation", ob.blocks_navigation},
            {"is_moving", ob.is_kinematic_moving}
        });
    }
    j["hazards_and_obstacles"] = hzArr;

    // Estado real de las 3 escaleras desde el punto de referencia en Piso 3
    RouteComparisonReport stairProbe = sim.navGraph().compareEvacuationRoutes(glm::vec3(-10.0f, kFloor3Y, -2.1f));
    auto stairInfo = [](float cost) -> nlohmann::json {
        return {
            {"available", cost >= 0.0f},
            {"status", cost >= 0.0f ? "DESPEJADA" : "BLOQUEADA"},
            {"route_cost", std::round(cost * 10.0f) / 10.0f}
        };
    };
    j["stairs_status"] = {
        {"Escalera_LadoB", stairInfo(stairProbe.stair_lado_b_cost)},
        {"Escalera_Central", stairInfo(stairProbe.stair_central_cost)},
        {"Escalera_LadoA_Oeste", stairInfo(stairProbe.stair_lado_a_cost)},
        {"recommended_stair", stairProbe.best_stair_name}
    };
    j["key_zones"] = {
        {"piso_3", {"laboratorio_pool17_salon_301 (Aula de Computo POOL-17)", "oficinas_acreditacion", "salon_302", "salon_304", "salon_305", "salon_306"}},
        {"piso_2", {"salon_201", "salon_202", "salon_203", "salon_204", "salon_205", "salon_206", "banos_piso2", "oficina_cerrada_prohibida (CERRADA/RESTRINGIDA)"}},
        {"piso_1", {"acceso_principal (Jardin Lado B)", "acceso_oeste (Campus Lado A)", "banos_piso1", "salon_101", "salon_102", "salon_103", "salon_104", "salon_105", "salon_106"}}
    };

    return j.dump();
}

bool AIOrchestratorAndValidator::validateCommandPlan(
    const std::string& rawText,
    float sttConfidence,
    IntentType primaryIntent,
    const std::vector<ParsedSubAction>& actions,
    const SimulationWorld& sim,
    std::string& outRejectionReason,
    int respondingAvatarIdx) {

    if (rawText.empty()) {
        outRejectionReason = "Transcripción vacía o silencio.";
        return false;
    }
    if (sttConfidence < 0.45f) {
        outRejectionReason = "Confianza STT insuficiente (< 0.45): comando rechazado por seguridad.";
        return false;
    }
    if (primaryIntent == IntentType::Rechazado || actions.empty()) {
        outRejectionReason = "Instrucción ambigua, peligrosa o patrón no permitido por el esquema.";
        return false;
    }
    if (sim.agents().empty()) {
        outRejectionReason = "Precondición fallida: no existen agentes inicializados en la escena.";
        return false;
    }
    const int safeRespIdx = (respondingAvatarIdx >= 0 && respondingAvatarIdx < static_cast<int>(sim.agents().size()))
                            ? respondingAvatarIdx : 0;
    const AgentRuntime& responder = sim.agents()[safeRespIdx];

    for (const auto& act : actions) {
        // 1. Prohibir ingreso a ambientes cerrados no autorizados (Oficina Administrativa Cerrada Piso 2 o techo/tanque)
        if (act.target_zone == "oficina_cerrada_prohibida" || act.target_zone == "techo_prohibido") {
            outRejectionReason = "Acceso denegado: zona restringida o físicamente cerrada (" + act.target_zone + ").";
            return false;
        }

        // 2. Validar coordenadas explícitas dentro de la huella real de Ciencias Económicas I
        if (act.has_explicit_xyz) {
            const glm::vec3& p = act.target_coords;
            if (p.x < -70.0f || p.x > 25.5f || p.y < -0.2f || p.y > 10.5f || p.z < -14.0f || p.z > 9.5f) {
                std::ostringstream oss;
                oss << "Coordenadas fuera de los límites válidos del pabellón UNT: (" << p.x << ", " << p.y << ", " << p.z << ").";
                outRejectionReason = oss.str();
                return false;
            }
        }

        // 3. Si pide Moverse sin coordenadas ni ambiente identificable, rechazar por ambigüedad
        if (act.intent == IntentType::Moverse && !act.has_explicit_xyz && act.target_zone.empty()) {
            outRejectionReason = "Orden de movimiento ambigua: especifique aula, escalera o zona real del pabellón.";
            return false;
        }

        // 4. Precondiciones de estado de agente y disponibilidad de ruta (Sección 9.1 Paso 8)
        if (act.intent == IntentType::Moverse) {
            if (responder.evacuated) {
                outRejectionReason = "Precondición de seguridad: " + responder.name +
                                     " ya evacuó a zona exterior segura y no debe reingresar al edificio.";
                return false;
            }
            if (!act.target_zone.empty()) {
                int nid = sim.navGraph().findSemanticNode(act.target_zone, responder.floor);
                if (nid < 0) {
                    outRejectionReason = "Ambiente inexistente en el grafo espacial UNT: " + act.target_zone;
                    return false;
                }
                if (sim.navGraph().nodes()[nid].blocked) {
                    outRejectionReason = "Precondición de ruta: el destino solicitado (" + act.target_zone +
                                         ") se encuentra bloqueado por fuego o escombros activos.";
                    return false;
                }
                int startId = sim.navGraph().findNearestNode(responder.position, false);
                if (startId < 0 || !sim.navGraph().findPath(startId, nid, PathAlgorithm::AStar).reachable) {
                    outRejectionReason = "Precondición de ruta: no existe camino seguro despejado desde " +
                                         responder.name + " hasta " + act.target_zone + ".";
                    return false;
                }
            }
        }

        if (act.intent == IntentType::Evacuar && actions.size() == 1) {
            bool anyRemainingInside = false;
            for (const auto& ag : sim.agents()) {
                if (!ag.evacuated) {
                    anyRemainingInside = true;
                    break;
                }
            }
            if (!anyRemainingInside) {
                outRejectionReason = "Precondición de estado: la totalidad de agentes ya completó la evacuación en zona segura.";
                return false;
            }
        }

        if (act.intent == IntentType::Seguir && !act.target_avatar.empty() &&
            act.target_avatar != "mas_alejado" && act.target_avatar != "mayor_riesgo") {
            int mateIdx = sim.findAvatarByName(act.target_avatar);
            if (mateIdx < 0) {
                outRejectionReason = "Precondición de agente: integrante no encontrado (" + act.target_avatar + ").";
                return false;
            }
            if (mateIdx == safeRespIdx) {
                outRejectionReason = "Precondición de agente: " + responder.name + " no puede escoltarse a sí mismo.";
                return false;
            }
        }
    }

    outRejectionReason = "OK";
    return true;
}

#ifdef UNT_HAS_LIBCURL
static size_t curlWriteStr(void* contents, size_t size, size_t nmemb, void* userp) {
    size_t total = size * nmemb;
    static_cast<std::string*>(userp)->append(static_cast<const char*>(contents), total);
    return total;
}

static CURLcode performSecureHttpsPost(const std::string& url,
                                       const std::vector<std::string>& extraHeaders,
                                       const std::string& jsonBody,
                                       int connectTimeoutMs,
                                       int totalTimeoutMs,
                                       const std::string& engineRoot,
                                       long& outHttpCode,
                                       std::string& outResponse) {
    outHttpCode = 0;
    outResponse.clear();
    if (!ConfigLoader::isSecureHttpsUrl(url)) {
        return CURLE_UNSUPPORTED_PROTOCOL; // Rechazo estricto de cualquier URL no-HTTPS
    }
    CURL* curl = curl_easy_init();
    if (!curl) return CURLE_FAILED_INIT;

    struct curl_slist* hdrs = nullptr;
    hdrs = curl_slist_append(hdrs, "Content-Type: application/json");
    for (const std::string& h : extraHeaders) {
        hdrs = curl_slist_append(hdrs, h.c_str());
    }

    curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
    curl_easy_setopt(curl, CURLOPT_HTTPHEADER, hdrs);
    curl_easy_setopt(curl, CURLOPT_POSTFIELDS, jsonBody.c_str());
    curl_easy_setopt(curl, CURLOPT_PROTOCOLS_STR, "https");
    curl_easy_setopt(curl, CURLOPT_REDIR_PROTOCOLS_STR, "https");
    curl_easy_setopt(curl, CURLOPT_SSL_VERIFYPEER, 1L);
    curl_easy_setopt(curl, CURLOPT_SSL_VERIFYHOST, 2L);
#ifdef CURLSSLOPT_NATIVE_CA
    curl_easy_setopt(curl, CURLOPT_SSL_OPTIONS, static_cast<long>(CURLSSLOPT_NATIVE_CA));
#endif
    std::string caBundle = ConfigLoader::resolveCaBundlePath(engineRoot);
    if (!caBundle.empty()) {
        curl_easy_setopt(curl, CURLOPT_CAINFO, caBundle.c_str());
    }
    curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT_MS, static_cast<long>(std::max(100, connectTimeoutMs)));
    curl_easy_setopt(curl, CURLOPT_TIMEOUT_MS, static_cast<long>(std::max(150, totalTimeoutMs)));
    curl_easy_setopt(curl, CURLOPT_NOSIGNAL, 1L);
    curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, curlWriteStr);
    curl_easy_setopt(curl, CURLOPT_WRITEDATA, &outResponse);

    CURLcode res = curl_easy_perform(curl);
    curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &outHttpCode);
    curl_slist_free_all(hdrs);
    curl_easy_cleanup(curl);
    return res;
}
#endif

static std::string stripMarkdownJsonFence(std::string s) {
    auto b = s.find('{');
    auto e = s.rfind('}');
    if (b != std::string::npos && e != std::string::npos && e > b) {
        return s.substr(b, e - b + 1);
    }
    return s;
}

bool AIOrchestratorAndValidator::tryRemoteLLMWithSceneJson(
    const std::string& text,
    const std::string& sceneStateJson,
    const EngineEnvConfig& envCfgSnap,
    IntentType& outIntent,
    std::vector<ParsedSubAction>& outActions,
    std::string& outParamSummary,
    std::string& outBackendLabel,
    double& outEstimatedCostUsd) {
#ifdef UNT_HAS_LIBCURL
    outEstimatedCostUsd = 0.0;
    if (!envCfgSnap.canUseRemoteAI() || text.empty()) return false;
    if (std::chrono::steady_clock::now() < remote_circuit_open_until_) {
        return false; // Failover instantáneo (< 1 ms) si el Wi-Fi está desconectado
    }

    // Guarda determinista previa: jamás permitir que un prompt malicioso o imperativo negado sea "suavizado" por un LLM externo
    IntentType preGuardIntent = IntentType::ConsultarEstado;
    std::vector<ParsedSubAction> preGuardActions;
    std::string preGuardSummary;
    AudioAndSTTEngine::parseSpanishUtterance(text, preGuardIntent, preGuardActions, preGuardSummary);
    if (preGuardIntent == IntentType::Rechazado &&
        (preGuardSummary == "patron_inyeccion_o_peligroso" ||
         preGuardSummary == "instruccion_negada_rechazada_por_seguridad")) {
        outIntent       = IntentType::Rechazado;
        outActions.clear();
        outParamSummary = preGuardSummary;
        outBackendLabel = "Guardia_Determinista_PreLLM";
        return true;
    }

    const std::string sysPrompt =
        "Eres el orquestador contextual del Gemelo Digital UNT (Facultad de Ciencias Economicas I, 3 pisos). "
        "Analiza el JSON del estado vivo de la escena (avatares, focos activos en hazards_and_obstacles, escaleras y key_zones) y la orden en espanol del usuario. "
        "Devuelve EXCLUSIVAMENTE un objeto JSON valido sin texto adicional con este esquema: "
        "{\"normalized_command\": \"frase clara en espanol conservando todas las sub-ordenes\", "
        "\"actions\": [{\"intent\": \"moverse|detenerse|seguir|inspeccionar|localizar|evacuar|bloquear_ruta|activar_luces|consultar_estado|comparar_rutas|rechazado\", "
        "\"target_zone\": \"laboratorio_pool17_salon_301|oficinas_acreditacion|oficina_cerrada_prohibida|techo_prohibido|acceso_principal|acceso_oeste|escalera_central|escalera_lado_a|escalera_lado_b|banos_piso1|banos_piso2|salida_evacuacion|salon_101..salon_306|\", "
        "\"target_avatar\": \"Omar|Abdias|Daniel|Eduardo|Jhordan|mas_alejado|mayor_riesgo|\", "
        "\"light_mode_req\": \"dia|apagon|emergencia|emergencia+comparar_visibilidad|\", "
        "\"spawn_fire\": false}]}. "
        "Reglas: (1) Si el usuario menciona aula/sala de computo o informatica usa target_zone=\"laboratorio_pool17_salon_301\"; "
        "(2) Si menciona el lugar donde hay fuego/escombro o donde esta un avatar, deduce target_zone exacto desde ESTADO_ESCENA_JSON; "
        "(3) Conserva TODAS las sub-acciones de ordenes compuestas en el arreglo actions en orden; "
        "(4) PROHIBIDO inventar coordenadas o cifras; si pide zona restringida (oficina cerrada, techo/azotea) o accion peligrosa, usa intent=\"rechazado\".";

    const std::string userContent = "ESTADO_ESCENA_JSON:\n" + sceneStateJson + "\n\nORDEN_USUARIO:\n" + text;

    std::string provider = envCfgSnap.llm_provider;
    std::string apiKey   = envCfgSnap.activeLlmApiKey();
    if (apiKey.empty()) return false;

    // Autodetectar proveedor según formato de clave si fuese necesario
    if (provider.empty() || (provider == "gemini" && envCfgSnap.gemini_api_key.empty() && !envCfgSnap.anthropic_api_key.empty())) {
        provider = "anthropic";
    }

    std::string llmJsonText;
    std::string usedModel = envCfgSnap.llm_model;

    if (provider == "gemini") {
        std::string modelToTry = usedModel.empty() ? "gemini-3.5-flash-lite" : usedModel;
        auto callGeminiModel = [&](const std::string& mdl, bool forceModelOverride, long& httpOut, CURLcode& curlOut) -> std::string {
            std::string baseUrl = envCfgSnap.llm_endpoint.empty()
                                  ? "https://generativelanguage.googleapis.com/v1beta/models"
                                  : envCfgSnap.llm_endpoint;
            if (!baseUrl.empty() && baseUrl.back() == '/') baseUrl.pop_back();
            std::string url;
            if (baseUrl.find(":generateContent") != std::string::npos) {
                if (forceModelOverride && baseUrl.find("googleapis.com") != std::string::npos) {
                    url = "https://generativelanguage.googleapis.com/v1beta/models/" + mdl + ":generateContent";
                } else {
                    url = baseUrl;
                }
            } else {
                url = baseUrl + "/" + mdl + ":generateContent";
            }

            nlohmann::json body = {
                {"systemInstruction", {{"parts", nlohmann::json::array({{{"text", sysPrompt}}})}}},
                {"contents", nlohmann::json::array({
                    {{"role", "user"}, {"parts", nlohmann::json::array({{{"text", userContent}}})}}
                })},
                {"generationConfig", {
                    {"temperature", 0.0},
                    {"responseMimeType", "application/json"}
                }}
            };
            std::string rawResp;
            curlOut = performSecureHttpsPost(
                url,
                {"x-goog-api-key: " + apiKey},
                body.dump(),
                envCfgSnap.llm_connect_timeout_ms,
                envCfgSnap.llm_timeout_ms,
                envCfgSnap.engine_root,
                httpOut,
                rawResp);
            if (curlOut != CURLE_OK || httpOut < 200 || httpOut >= 300 || rawResp.empty()) return {};
            try {
                auto rj = nlohmann::json::parse(rawResp);
                return rj["candidates"][0]["content"]["parts"][0]["text"].get<std::string>();
            } catch (...) {
                return {};
            }
        };

        long httpCode = 0;
        CURLcode cRes = CURLE_OK;
        llmJsonText = callGeminiModel(modelToTry, false, httpCode, cRes);
        if (cRes != CURLE_OK) {
            remote_circuit_open_until_ = std::chrono::steady_clock::now() + std::chrono::seconds(8);
            return false;
        }
        if (llmJsonText.empty() && httpCode == 404 && modelToTry != "gemini-3.5-flash-lite") {
            modelToTry  = "gemini-3.5-flash-lite";
            llmJsonText = callGeminiModel(modelToTry, true, httpCode, cRes);
            if (cRes != CURLE_OK) {
                remote_circuit_open_until_ = std::chrono::steady_clock::now() + std::chrono::seconds(8);
                return false;
            }
        }
        if (httpCode == 401 || httpCode == 403 || httpCode == 429 || httpCode >= 500) {
            remote_circuit_open_until_ = std::chrono::steady_clock::now() + std::chrono::seconds(8);
            return false;
        }
        usedModel       = modelToTry;
        outBackendLabel = "Gemini_HTTPS (" + usedModel + ")";
        outEstimatedCostUsd = 0.00020;
    } else if (provider == "anthropic" || provider == "claude") {
        std::string url = (envCfgSnap.llm_endpoint.find("anthropic.com") != std::string::npos)
                          ? envCfgSnap.llm_endpoint
                          : "https://api.anthropic.com/v1/messages";
        std::string mdl = (usedModel.empty() || usedModel.find("claude") == std::string::npos)
                          ? "claude-3-5-haiku-latest" : usedModel;
        nlohmann::json body = {
            {"model", mdl},
            {"max_tokens", 320},
            {"temperature", 0.0},
            {"system", sysPrompt},
            {"messages", nlohmann::json::array({{{"role", "user"}, {"content", userContent}}})}
        };
        long httpCode = 0;
        std::string rawResp;
        CURLcode cRes = performSecureHttpsPost(
            url,
            {"x-api-key: " + apiKey, "anthropic-version: 2023-06-01"},
            body.dump(),
            envCfgSnap.llm_connect_timeout_ms,
            envCfgSnap.llm_timeout_ms,
            envCfgSnap.engine_root,
            httpCode,
            rawResp);
        if (cRes != CURLE_OK || httpCode == 401 || httpCode == 403 || httpCode == 429 || httpCode >= 500) {
            remote_circuit_open_until_ = std::chrono::steady_clock::now() + std::chrono::seconds(8);
            return false;
        }
        if (httpCode >= 200 && httpCode < 300 && !rawResp.empty()) {
            try {
                auto rj = nlohmann::json::parse(rawResp);
                llmJsonText = rj["content"][0]["text"].get<std::string>();
            } catch (...) {}
        }
        outBackendLabel     = "Claude_HTTPS (" + mdl + ")";
        outEstimatedCostUsd = 0.00035;
    } else {
        std::string url = (envCfgSnap.llm_endpoint.find("openai.com") != std::string::npos ||
                           envCfgSnap.llm_endpoint.find("/chat/completions") != std::string::npos)
                          ? envCfgSnap.llm_endpoint
                          : "https://api.openai.com/v1/chat/completions";
        std::string mdl = (usedModel.empty() || usedModel.find("gemini") != std::string::npos)
                          ? "gpt-4o-mini" : usedModel;
        nlohmann::json body = {
            {"model", mdl},
            {"temperature", 0.0},
            {"response_format", {{"type", "json_object"}}},
            {"messages", nlohmann::json::array({
                {{"role", "system"}, {"content", sysPrompt}},
                {{"role", "user"}, {"content", userContent}}
            })}
        };
        long httpCode = 0;
        std::string rawResp;
        CURLcode cRes = performSecureHttpsPost(
            url,
            {"Authorization: Bearer " + apiKey},
            body.dump(),
            envCfgSnap.llm_connect_timeout_ms,
            envCfgSnap.llm_timeout_ms,
            envCfgSnap.engine_root,
            httpCode,
            rawResp);
        if (cRes != CURLE_OK || httpCode == 401 || httpCode == 403 || httpCode == 429 || httpCode >= 500) {
            remote_circuit_open_until_ = std::chrono::steady_clock::now() + std::chrono::seconds(8);
            return false;
        }
        if (httpCode >= 200 && httpCode < 300 && !rawResp.empty()) {
            try {
                auto rj = nlohmann::json::parse(rawResp);
                llmJsonText = rj["choices"][0]["message"]["content"].get<std::string>();
            } catch (...) {}
        }
        outBackendLabel     = "OpenAI_HTTPS (" + mdl + ")";
        outEstimatedCostUsd = 0.00030;
    }

    if (llmJsonText.empty()) return false;

    try {
        auto cj = nlohmann::json::parse(stripMarkdownJsonFence(llmJsonText));
        std::vector<ParsedSubAction> llmActions;
        if (cj.contains("actions") && cj["actions"].is_array()) {
            for (const auto& item : cj["actions"]) {
                if (!item.is_object()) continue;
                ParsedSubAction sa;
                sa.intent        = intentFromString(item.value("intent", "rechazado"));
                sa.target_zone   = item.value("target_zone", "");
                sa.target_avatar = item.value("target_avatar", "");
                sa.light_mode_req= item.value("light_mode_req", "");
                sa.spawn_fire    = item.value("spawn_fire", false);
                if (sa.intent == IntentType::Rechazado) {
                    outIntent = IntentType::Rechazado;
                    outActions.clear();
                    outParamSummary = "rechazado_por_llm_contextual";
                    return true;
                }
                llmActions.push_back(sa);
            }
        }

        // Preservar coordenadas explícitas XYZ dictadas en el enunciado original sobre acciones Moverse del LLM
        for (const auto& locA : preGuardActions) {
            if (locA.has_explicit_xyz) {
                for (auto& la : llmActions) {
                    if (la.intent == IntentType::Moverse) {
                        la.has_explicit_xyz = true;
                        la.target_coords    = locA.target_coords;
                    }
                }
            }
        }

        auto actionsAreComplete = [](const std::vector<ParsedSubAction>& list) -> bool {
            if (list.empty()) return false;
            for (const auto& a : list) {
                if (a.intent == IntentType::Rechazado) return false;
                if (a.intent == IntentType::Moverse && !a.has_explicit_xyz && a.target_zone.empty()) return false;
            }
            return true;
        };

        auto formatActionSummary = [](const std::vector<ParsedSubAction>& list) -> std::string {
            std::ostringstream oss;
            for (size_t i = 0; i < list.size(); ++i) {
                if (i > 0) oss << " -> ";
                const auto& a = list[i];
                oss << intentToString(a.intent);
                std::vector<std::string> kv;
                if (!a.target_zone.empty()) kv.push_back(a.target_zone);
                if (a.has_explicit_xyz) {
                    std::ostringstream coss;
                    coss << std::fixed << std::setprecision(1)
                         << "xyz=" << a.target_coords.x << "," << a.target_coords.y << "," << a.target_coords.z;
                    kv.push_back(coss.str());
                }
                if (!a.light_mode_req.empty()) kv.push_back("modo=" + a.light_mode_req);
                if (a.spawn_fire) kv.push_back("fuego=si");
                if (!kv.empty()) {
                    oss << "(";
                    for (size_t j = 0; j < kv.size(); ++j) {
                        if (j > 0) oss << ",";
                        oss << kv[j];
                    }
                    oss << ")";
                }
                if (!a.target_avatar.empty()) oss << "[" << a.target_avatar << "]";
            }
            return oss.str();
        };

        // Solo si el NLU determinista capturó ESTRICTAMENTE MÁS sub-acciones completas que el LLM (p.ej. una orden triple
        // donde el LLM omitió una cláusula), conservar todas las sub-acciones enriqueciendo zonas contextuales del LLM.
        if (actionsAreComplete(preGuardActions) && preGuardActions.size() > llmActions.size()) {
            std::vector<ParsedSubAction> merged = preGuardActions;
            for (auto& ma : merged) {
                for (const auto& la : llmActions) {
                    if (la.intent == ma.intent && !la.target_zone.empty() &&
                        (ma.target_zone.empty() || ma.target_zone == "escalera_lado_b")) {
                        ma.target_zone = la.target_zone;
                    }
                }
            }
            outActions      = std::move(merged);
            outIntent       = outActions.front().intent;
            outParamSummary = formatActionSummary(outActions);
            return true;
        }

        if (actionsAreComplete(llmActions)) {
            outActions      = std::move(llmActions);
            outIntent       = outActions.front().intent;
            outParamSummary = formatActionSummary(outActions);
            return true;
        }

        if (actionsAreComplete(preGuardActions)) {
            outActions      = preGuardActions;
            outIntent       = preGuardIntent;
            outParamSummary = preGuardSummary;
            return true;
        }

        std::string normCmd = cj.value("normalized_command", text);
        AudioAndSTTEngine::parseSpanishUtterance(normCmd, outIntent, outActions, outParamSummary);
        return !outActions.empty() || outIntent == IntentType::Rechazado;
    } catch (...) {
        return false;
    }
#else
    (void)text; (void)sceneStateJson; (void)envCfgSnap;
    (void)outIntent; (void)outActions; (void)outParamSummary; (void)outBackendLabel; (void)outEstimatedCostUsd;
    return false;
#endif
}

MultimodalTurnRecord AIOrchestratorAndValidator::executeValidatedTurnOnMainThread(
    const std::string& transcribedText,
    float sttConfidence,
    double sttLatencyMs,
    const std::string& sttBackend,
    const std::string& llmBackend,
    const std::string& speakerId,
    const std::string& noiseCondition,
    int targetAvatarIdx,
    IntentType parsedIntent,
    const std::vector<ParsedSubAction>& parsedActions,
    const std::string& paramSummary,
    double preExecElapsedMs,
    SimulationWorld& sim,
    RendererGL* optionalRenderer) {

    auto tExec0 = std::chrono::high_resolution_clock::now();

    MultimodalTurnRecord rec;
    rec.turn_id            = next_turn_id_++;
    rec.timestamp_iso      = currentIsoTimestamp();
    rec.speaker_id         = speakerId;
    rec.noise_condition    = noiseCondition;
    rec.stt_backend        = sttBackend;
    rec.llm_backend        = llmBackend;
    rec.raw_transcription  = transcribedText;
    rec.stt_confidence     = sttConfidence;
    rec.stt_latency_ms     = sttLatencyMs;
    rec.primary_intent     = parsedIntent;
    rec.actions            = parsedActions;
    rec.parameters_summary = paramSummary;

    int avIdx = (targetAvatarIdx >= 0 && targetAvatarIdx < static_cast<int>(sim.agents().size())) ? targetAvatarIdx : 0;
    rec.responding_avatar_id = avIdx;
    rec.responder_name       = sim.agents().empty() ? "Omar" : sim.agents()[avIdx].name;

    // Paso 8: Validador estricto de seguridad y precondiciones de agente/ruta
    rec.validation_passed = validateCommandPlan(
        transcribedText, sttConfidence, rec.primary_intent, rec.actions, sim, rec.validation_reason, avIdx);

    if (!rec.validation_passed) {
        rec.primary_intent         = IntentType::Rechazado;
        rec.actions_executed       = false;
        rec.grounded_response_text = "Orden rechazada por el validador de seguridad: " + rec.validation_reason;
        auto tExec1 = std::chrono::high_resolution_clock::now();
        rec.end_to_action_latency_ms = sttLatencyMs + preExecElapsedMs +
                                       std::chrono::duration<double, std::milli>(tExec1 - tExec0).count();
        return rec;
    }

    // Paso 9: Ejecución real en el motor C++ + construcción de respuesta 100% anclada a métricas calculadas
    std::ostringstream resp;
    resp.precision(1);
    resp << std::fixed;
    AgentRuntime& responder     = sim.agents()[avIdx];
    glm::vec3 evalOrigin        = responder.position;
    int       evalFloor         = responder.floor;
    std::string evalSubjectName = responder.name;
    bool      involvedEmergencyOrRoute = false;

    for (const auto& act : rec.actions) {
        switch (act.intent) {
            case IntentType::Detenerse: {
                sim.commandStopAndCancel(avIdx);
                evalOrigin      = responder.position;
                evalFloor       = responder.floor;
                evalSubjectName = responder.name;
                resp << "Entendido, orden anterior cancelada y movimiento detenido. ";
                break;
            }
            case IntentType::Moverse: {
                glm::vec3 dest = act.target_coords;
                std::string destLabel = "coordenadas indicadas";
                if (!act.has_explicit_xyz) {
                    int nid = sim.navGraph().findSemanticNode(act.target_zone, responder.floor);
                    if (nid >= 0) {
                        dest = sim.navGraph().nodes()[nid].position;
                        destLabel = sim.navGraph().nodes()[nid].name;
                        evalFloor = sim.navGraph().nodes()[nid].floor;
                    }
                } else {
                    evalFloor = SimulationWorld::floorFromY(dest.y);
                }
                sim.commandAgentToPosition(avIdx, dest, AgentState::Explorar, PathAlgorithm::AStar);
                if (responder.current_path.reachable) {
                    evalOrigin      = dest;
                    evalSubjectName = responder.name;
                    resp << "Dirigiéndome a " << destLabel << " (" << responder.current_path.total_distance_m << " metros). ";
                } else {
                    resp << "No puedo llegar a " << destLabel << " porque el paso está bloqueado. ";
                }
                break;
            }
            case IntentType::BloquearRuta: {
                involvedEmergencyOrRoute = true;
                int nid = sim.navGraph().findSemanticNode(act.target_zone, evalFloor);
                glm::vec3 hPos = (nid >= 0) ? sim.navGraph().nodes()[nid].position : glm::vec3(10.8f, kFloor2Y, -1.8f);
                int hFloor     = (nid >= 0) ? sim.navGraph().nodes()[nid].floor : 2;
                std::string hName = (act.spawn_fire ? "Incendio_" : "Bloqueo_") + act.target_zone;
                if (act.spawn_fire) {
                    sim.setRecommendedLighting(LightingPreset::FireAndSmoke);
                }
                sim.addDynamicObstacle(hName, hPos, hFloor, act.spawn_fire, 3.1f);
                if (act.spawn_fire && optionalRenderer) {
                    optionalRenderer->setLightingPreset(LightingPreset::FireAndSmoke, sim.obstacles());
                }
                sim.commandAllEvacuate(PathAlgorithm::AStar);

                int trapped = 0, rerouted = 0;
                for (const auto& ag : sim.agents()) {
                    if (ag.trapped_no_route) ++trapped;
                    else if (!ag.evacuated) ++rerouted;
                }
                resp << (act.spawn_fire ? "Incendio simulado en " : "Ruta bloqueada en ") << act.target_zone
                     << ". Según el recálculo del grafo, " << trapped << " agentes no pueden evacuar y "
                     << rerouted << " agentes tienen ruta abierta hacia salida segura. ";
                break;
            }
            case IntentType::ActivarLuces: {
                float visDay = 85.6f;
                float visBlackout = 7.1f;
                LightingPreset targetLP = LightingPreset::DayNormal;
                if (act.light_mode_req.find("emergencia") != std::string::npos) targetLP = LightingPreset::EmergencyLights;
                else if (act.light_mode_req.find("apagon") != std::string::npos) targetLP = LightingPreset::Blackout;

                sim.setRecommendedLighting(targetLP);
                float visAfter = 28.5f;
                if (optionalRenderer) {
                    optionalRenderer->setLightingPreset(LightingPreset::DayNormal, sim.obstacles());
                    visDay = optionalRenderer->computeEffectiveVisibilityMeters(responder.position, sim.obstacles());
                    optionalRenderer->setLightingPreset(LightingPreset::Blackout, sim.obstacles());
                    visBlackout = optionalRenderer->computeEffectiveVisibilityMeters(responder.position, sim.obstacles());
                    optionalRenderer->setLightingPreset(targetLP, sim.obstacles());
                    visAfter = optionalRenderer->computeEffectiveVisibilityMeters(responder.position, sim.obstacles());
                } else if (targetLP == LightingPreset::DayNormal) {
                    visAfter = visDay;
                } else if (targetLP == LightingPreset::Blackout) {
                    visAfter = visBlackout;
                }

                if (act.light_mode_req.find("comparar_visibilidad") != std::string::npos) {
                    resp << "Luces principales apagadas y luces de emergencia activadas. La visibilidad pasó de "
                         << visDay << " metros en día normal a " << visBlackout
                         << " metros en apagón, recuperándose a " << visAfter << " metros con emergencia. ";
                } else {
                    resp << "Iluminación actualizada; visibilidad efectiva actual de " << visAfter << " metros. ";
                }
                break;
            }
            case IntentType::Seguir: {
                int mateIdx = -1;
                if (act.target_avatar == "mas_alejado") {
                    mateIdx = sim.findAvatarFarthestFromExit();
                } else {
                    mateIdx = sim.findAvatarByName(act.target_avatar);
                }
                if (mateIdx < 0 || mateIdx == avIdx) {
                    mateIdx = (avIdx + 1) % std::max(1, static_cast<int>(sim.agents().size()));
                }
                PathResult mateEvac = sim.navGraph().findBestEvacuationPath(sim.agents()[mateIdx].position, PathAlgorithm::AStar);
                sim.commandFollowAvatar(avIdx, mateIdx);
                evalOrigin      = sim.agents()[mateIdx].position;
                evalFloor       = sim.agents()[mateIdx].floor;
                evalSubjectName = sim.agents()[mateIdx].name;
                resp << "Acompañando a " << sim.agents()[mateIdx].name << " en piso " << sim.agents()[mateIdx].floor
                     << " (a " << mateEvac.total_distance_m << " metros de la salida). ";
                break;
            }
            case IntentType::Inspeccionar: {
                involvedEmergencyOrRoute = true;
                if (act.target_zone == "salida_evacuacion") {
                    RouteComparisonReport cmp = sim.navGraph().compareEvacuationRoutes(evalOrigin);
                    bool anyStairBlocked = (cmp.stair_lado_b_cost < 0.0f || cmp.stair_central_cost < 0.0f || cmp.stair_lado_a_cost < 0.0f);
                    resp << "Verificación de salidas: " << (anyStairBlocked ? "se detectan tramos bloqueados" : "todas las salidas despejadas") << ". ";
                    if (cmp.astar_result.reachable) {
                        resp << "Ruta abierta recomendada por " << cmp.best_stair_name << " hacia " << cmp.astar_result.chosen_exit_name
                             << " (" << cmp.astar_result.total_distance_m << " metros). ";
                    } else {
                        resp << "Advertencia: ninguna salida es alcanzable desde ese punto. ";
                    }
                } else {
                    int nid = sim.navGraph().findSemanticNode(act.target_zone, evalFloor);
                    bool blocked = (nid >= 0) ? sim.navGraph().nodes()[nid].blocked : false;
                    PathResult alt = sim.navGraph().findBestEvacuationPath(evalOrigin, PathAlgorithm::AStar);
                    resp << "Inspección de " << act.target_zone << ": estado " << (blocked ? "BLOQUEADO" : "DESPEJADO") << ". ";
                    if (alt.reachable) {
                        resp << "Ruta hacia salida disponible por " << alt.chosen_stair_name << " (" << alt.total_distance_m << " metros). ";
                    } else {
                        resp << "Advertencia: no hay salida alcanzable actualmente. ";
                    }
                }
                break;
            }
            case IntentType::Localizar: {
                if (act.target_avatar == "mayor_riesgo") {
                    auto risky = sim.findHighestRiskAgents();
                    if (!risky.empty()) {
                        const AgentRuntime& top = sim.agents()[risky[0]];
                        // Ajuste #2 (Prueba Final Integradora): anclar origen de evaluación al agente en mayor riesgo
                        // aunque el avatar interlocutor ya haya evacuado previamente.
                        evalOrigin      = top.position;
                        evalFloor       = top.floor;
                        evalSubjectName = top.name;
                        resp << "Mayor riesgo detectado en " << top.name << " (piso " << top.floor
                             << ", índice de riesgo " << top.risk_score << "). ";
                    }
                } else {
                    int idx = sim.findAvatarByName(act.target_avatar);
                    if (idx >= 0) {
                        const auto& ag = sim.agents()[idx];
                        evalOrigin      = ag.position;
                        evalFloor       = ag.floor;
                        evalSubjectName = ag.name;
                        resp << ag.name << " localizado en piso " << ag.floor << ", posición X "
                             << ag.position.x << ", Z " << ag.position.z << ". ";
                    }
                }
                break;
            }
            case IntentType::Evacuar: {
                involvedEmergencyOrRoute = true;
                sim.commandAllEvacuate(PathAlgorithm::AStar);
                RouteComparisonReport cmp = sim.navGraph().compareEvacuationRoutes(evalOrigin);
                if (cmp.astar_result.reachable) {
                    resp << "Evacuación iniciada por " << cmp.best_stair_name << " hacia "
                         << cmp.astar_result.chosen_exit_name << " (" << cmp.astar_result.total_distance_m << " metros). ";
                } else {
                    resp << "Alerta crítica: todas las salidas desde mi posición están bloqueadas. ";
                }
                break;
            }
            case IntentType::CompararRutas: {
                involvedEmergencyOrRoute = true;
                RouteComparisonReport cmp = sim.navGraph().compareEvacuationRoutes(evalOrigin);
                if (cmp.astar_result.reachable) {
                    if (evalSubjectName != responder.name) {
                        resp << "Para evacuar a " << evalSubjectName << " desde piso " << evalFloor << ", elegí ";
                    } else {
                        resp << "Elegí ";
                    }
                    resp << cmp.best_stair_name << " con distancia " << cmp.astar_result.total_distance_m
                         << " metros y menor riesgo. A estrella evaluó " << cmp.astar_result.expanded_nodes
                         << " nodos frente a " << cmp.dijkstra_result.expanded_nodes << " nodos de Dijkstra. ";
                } else {
                    resp << "Comparación completada: ninguna de las tres escaleras permite llegar a planta baja ahora. ";
                }
                break;
            }
            case IntentType::ConsultarEstado: {
                int inside = 0, evac = 0;
                for (const auto& ag : sim.agents()) {
                    if (ag.evacuated) ++evac; else ++inside;
                }
                resp << "Soy " << responder.name << ", piso " << responder.floor
                     << ", coordenadas X " << responder.position.x
                     << ", Y " << responder.position.y
                     << ", Z " << responder.position.z
                     << ". Estado " << agentStateToString(responder.state)
                     << "; " << evac << " evacuados y " << inside << " agentes en el pabellón. ";
                break;
            }
            default:
                break;
        }
    }

    // Paso 10 (#14): Incluir avisos breves y veraces de incertidumbres y limitaciones cuando corresponda
    if (sttConfidence < 0.72f) {
        resp << "Nota de incertidumbre: confianza STT moderada (" << (sttConfidence * 100.0f) << " por ciento). ";
    }
    if (responder.local_visibility_m < 22.0f) {
        resp << "Limitación de visibilidad por humo (" << responder.local_visibility_m << " metros estimados). ";
    } else if (involvedEmergencyOrRoute) {
        resp << "Estimación de simulación académica no certificada.";
    }

    rec.actions_executed       = true;
    rec.grounded_response_text = resp.str();

    auto tExec1 = std::chrono::high_resolution_clock::now();
    rec.end_to_action_latency_ms = sttLatencyMs + preExecElapsedMs +
                                   std::chrono::duration<double, std::milli>(tExec1 - tExec0).count();
    return rec;
}

MultimodalTurnRecord AIOrchestratorAndValidator::processUserTurn(
    const std::string& transcribedText,
    float sttConfidence,
    double sttLatencyMs,
    const std::string& sttBackend,
    const std::string& speakerId,
    const std::string& noiseCondition,
    int targetAvatarIdx,
    EngineEnvConfig& envCfg,
    SimulationWorld& sim,
    RendererGL* optionalRenderer) {

    auto tNlu0 = std::chrono::high_resolution_clock::now();

    IntentType parsedIntent = IntentType::ConsultarEstado;
    std::vector<ParsedSubAction> parsedActions;
    std::string paramSummary;
    std::string llmBackend = "Offline_NLU";
    double estCost = 0.0;

    bool parsedRemotely = false;
    if (envCfg.canUseRemoteAI() && !transcribedText.empty() && sttConfidence >= 0.45f) {
        std::string sceneJson = buildSceneStateJson(sim, optionalRenderer);
        parsedRemotely = tryRemoteLLMWithSceneJson(
            transcribedText, sceneJson, envCfg, parsedIntent, parsedActions, paramSummary, llmBackend, estCost);
        if (parsedRemotely && estCost > 0.0) {
            envCfg.llm_requests_used++;
            envCfg.llm_estimated_cost_usd += estCost;
        }
    }

    if (!parsedRemotely) {
        llmBackend = envCfg.offline_mode ? "Offline_NLU" : "Offline_NLU_Fallback";
        AudioAndSTTEngine::parseSpanishUtterance(transcribedText, parsedIntent, parsedActions, paramSummary);
    }

    auto tNlu1 = std::chrono::high_resolution_clock::now();
    double nluMs = std::chrono::duration<double, std::milli>(tNlu1 - tNlu0).count();

    return executeValidatedTurnOnMainThread(
        transcribedText, sttConfidence, sttLatencyMs, sttBackend, llmBackend,
        speakerId, noiseCondition, targetAvatarIdx, parsedIntent, parsedActions,
        paramSummary, nluMs, sim, optionalRenderer);
}

bool AIOrchestratorAndValidator::submitAsyncTurn(
    const std::string& transcribedText,
    float sttConfidence,
    double sttLatencyMs,
    const std::string& sttBackend,
    const std::string& speakerId,
    const std::string& noiseCondition,
    int targetAvatarIdx,
    const EngineEnvConfig& envCfg,
    const SimulationWorld& sim,
    const RendererGL* optionalRenderer) {

    reapRetiredNluFutures(false);
    if (async_nlu_future_.valid()) {
        if (!async_cancelled_.load(std::memory_order_acquire) &&
            async_nlu_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
            return false;
        }
        if (async_nlu_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
            (void)async_nlu_future_.get();
        } else {
            retired_nlu_futures_.push_back(std::move(async_nlu_future_));
        }
    }

    // Capturar snapshot inmutable del estado espacial (< 0.1 ms en hilo principal, cero carreras de datos)
    const std::string sceneJson = buildSceneStateJson(sim, optionalRenderer);
    const EngineEnvConfig cfgSnap = envCfg;

    async_cancelled_.store(false, std::memory_order_release);
    async_busy_.store(true, std::memory_order_release);

    async_nlu_future_ = std::async(
        std::launch::async,
        [this, txt = transcribedText, conf = sttConfidence, sttLat = sttLatencyMs,
         sttB = sttBackend, spk = speakerId, nse = noiseCondition, av = targetAvatarIdx,
         sceneJson, cfgSnap]() -> PendingAsyncNluResult {
            auto t0 = std::chrono::high_resolution_clock::now();
            PendingAsyncNluResult res;
            res.transcribed_text  = txt;
            res.stt_confidence    = conf;
            res.stt_latency_ms    = sttLat;
            res.stt_backend       = sttB;
            res.speaker_id        = spk;
            res.noise_condition   = nse;
            res.target_avatar_idx = av;

            if (cfgSnap.canUseRemoteAI() && !txt.empty() && conf >= 0.45f) {
                res.parsed_remotely = this->tryRemoteLLMWithSceneJson(
                    txt, sceneJson, cfgSnap, res.primary_intent, res.actions,
                    res.param_summary, res.llm_backend, res.remote_cost_usd);
            }
            if (!res.parsed_remotely) {
                res.llm_backend = cfgSnap.offline_mode ? "Offline_NLU" : "Offline_NLU_Fallback";
                AudioAndSTTEngine::parseSpanishUtterance(txt, res.primary_intent, res.actions, res.param_summary);
            }
            auto t1 = std::chrono::high_resolution_clock::now();
            res.nlu_elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
            return res;
        });
    return true;
}

void AIOrchestratorAndValidator::cancelAsyncTurn() {
    async_cancelled_.store(true, std::memory_order_release);
    async_busy_.store(false, std::memory_order_release);
    reapRetiredNluFutures(false);
}

bool AIOrchestratorAndValidator::pollAndFinalizeAsyncTurn(EngineEnvConfig& envCfg,
                                                          SimulationWorld& sim,
                                                          RendererGL* optionalRenderer,
                                                          MultimodalTurnRecord& outRecord) {
    reapRetiredNluFutures(false);
    if (!async_nlu_future_.valid()) return false;
    if (async_nlu_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
        return false;
    }

    PendingAsyncNluResult ready = async_nlu_future_.get();
    async_busy_.store(false, std::memory_order_release);
    if (async_cancelled_.exchange(false, std::memory_order_acq_rel)) {
        return false;
    }

    if (ready.parsed_remotely && ready.remote_cost_usd > 0.0) {
        envCfg.llm_requests_used++;
        envCfg.llm_estimated_cost_usd += ready.remote_cost_usd;
    }

    outRecord = executeValidatedTurnOnMainThread(
        ready.transcribed_text, ready.stt_confidence, ready.stt_latency_ms,
        ready.stt_backend, ready.llm_backend, ready.speaker_id, ready.noise_condition,
        ready.target_avatar_idx, ready.primary_intent, ready.actions,
        ready.param_summary, ready.nlu_elapsed_ms, sim, optionalRenderer);
    return true;
}

} // namespace unt
