#include "graphics/camera_system.hpp"

#include <algorithm>
#include <cmath>

namespace unt {

CameraSystem::CameraSystem() {
    teleportPreset(8); // Inicia en vista panorámica del pabellón completo de 3 pisos
}

void CameraSystem::setMode(CameraMode m) {
    mode_ = m;
    if (m == CameraMode::Cenital) {
        position_      = glm::vec3(-18.0f, 68.0f, -2.1f);
        target_        = glm::vec3(-18.0f, 0.0f, -2.1f);
        ortho_half_h_  = 24.0f;
    } else if (m == CameraMode::Orbital) {
        orbit_radius_  = std::clamp(glm::length(position_ - target_), 3.0f, 95.0f);
    } else if (m == CameraMode::Inspection) {
        orbit_radius_  = 3.4f;
    }
}

void CameraSystem::teleportPreset(int presetIdx) {
    mode_ = CameraMode::Free;
    proj_mode_ = ProjectionMode::Perspective;
    switch (presetIdx) {
        case 0: // 3° Piso Terraza + Omar avanzando a Escalera Lado B
            position_ = glm::vec3(-1.5f, 8.65f, -1.8f);
            yaw_rad_ = -1.35f; pitch_rad_ = -0.05f; free_walk_mode_ = true; break;
        case 1: // Escalera Lado B (3° -> 2°)
            position_ = glm::vec3(12.75f, 8.65f, -1.15f);
            yaw_rad_ = 3.14159f; pitch_rad_ = -0.45f; free_walk_mode_ = true; break;
        case 2: // 2° Piso Oficina Cerrada + Roperos + Daniel
            position_ = glm::vec3(6.10f, 5.25f, -1.35f);
            yaw_rad_ = -1.15f; pitch_rad_ = -0.05f; free_walk_mode_ = true; break;
        case 3: // Laboratorio / Salón POOL-17 Piso 3
            position_ = glm::vec3(-2.40f, 8.65f, 1.80f);
            yaw_rad_ = -1.85f; pitch_rad_ = -0.06f; free_walk_mode_ = true; break;
        case 4: // Salón 201 KIRI con pupitres instanciados
            position_ = glm::vec3(-2.20f, 5.32f, 1.90f);
            yaw_rad_ = -1.85f; pitch_rad_ = -0.08f; free_walk_mode_ = true; break;
        case 5: // Salón 101 Piso 1
            position_ = glm::vec3(-2.40f, 1.82f, 6.20f);
            yaw_rad_ = -1.25f; pitch_rad_ = -0.05f; free_walk_mode_ = true; break;
        case 6: // Fachada Baños Lado B + Jhordan
            position_ = glm::vec3(16.50f, 1.82f, -3.20f);
            yaw_rad_ = -2.20f; pitch_rad_ = -0.04f; free_walk_mode_ = true; break;
        case 7: // Interior Baño Hombres Piso 1
            position_ = glm::vec3(23.35f, 1.74f, 5.35f);
            yaw_rad_ = 1.5708f; pitch_rad_ = -0.14f; free_walk_mode_ = true; break;
        case 9: // Ala Oeste / Escalera Central + Eduardo
            position_ = glm::vec3(-22.0f, 5.25f, -1.95f);
            yaw_rad_ = 1.5708f; pitch_rad_ = -0.04f; free_walk_mode_ = true; break;
        case 8:
        default: // Vista Aérea Completa de 89.5m
            position_ = glm::vec3(-16.5f, 29.0f, 46.0f);
            target_   = glm::vec3(-18.0f, 4.2f, -2.0f);
            yaw_rad_  = -0.03f; pitch_rad_ = -0.50f; free_walk_mode_ = false; break;
    }
}

void CameraSystem::focusInspectionOn(const glm::vec3& worldPoint, float distance) {
    mode_         = CameraMode::Inspection;
    target_       = worldPoint;
    orbit_radius_ = std::clamp(distance, 0.8f, 35.0f);
    pitch_rad_    = -0.32f;
}

void CameraSystem::updateFollowAvatar(const AgentRuntime& avatar, float dt) {
    if (mode_ != CameraMode::FollowAvatar) return;
    glm::vec3 headTarget = avatar.position + glm::vec3(0.0f, 1.55f, 0.0f);
    glm::vec3 fwd(std::sin(avatar.yaw_rad), 0.0f, std::cos(avatar.yaw_rad));
    glm::vec3 desiredCam = headTarget - fwd * 3.15f + glm::vec3(0.0f, 0.85f, 0.0f);
    float alpha = std::min(1.0f, dt * 8.0f);
    position_ = glm::mix(position_, desiredCam, alpha);
    target_   = glm::mix(target_, headTarget + fwd * 1.2f, alpha);
}

void CameraSystem::orbitDrag(float deltaX, float deltaY, float scrollDelta) {
    yaw_rad_      -= deltaX * 0.006f;
    pitch_rad_     = std::clamp(pitch_rad_ - deltaY * 0.006f, -1.48f, 1.48f);
    orbit_radius_  = std::clamp(orbit_radius_ * (1.0f - scrollDelta * 0.10f), 0.75f, 120.0f);
}

void CameraSystem::lookDrag(float deltaX, float deltaY) {
    yaw_rad_   -= deltaX * 0.0032f;
    pitch_rad_  = std::clamp(pitch_rad_ - deltaY * 0.0032f, -1.50f, 1.50f);
}

void CameraSystem::panCenital(float dxWorld, float dzWorld, float zoomScrollDelta) {
    target_.x   = std::clamp(target_.x + dxWorld, -75.0f, 32.0f);
    target_.z   = std::clamp(target_.z + dzWorld, -22.0f, 18.0f);
    position_.x = target_.x;
    position_.z = target_.z;
    if (std::fabs(zoomScrollDelta) > 1e-4f) {
        if (proj_mode_ == ProjectionMode::Orthographic) {
            ortho_half_h_ = std::clamp(ortho_half_h_ * (1.0f - zoomScrollDelta * 0.10f), 2.0f, 55.0f);
        } else {
            position_.y = std::clamp(position_.y * (1.0f - zoomScrollDelta * 0.10f), 10.0f, 120.0f);
        }
    }
}

glm::vec3 CameraSystem::forwardVector() const {
    if (mode_ == CameraMode::Cenital) {
        return glm::vec3(0.0f, -1.0f, 0.0f);
    }
    if (mode_ == CameraMode::Orbital || mode_ == CameraMode::Inspection || mode_ == CameraMode::FollowAvatar) {
        glm::vec3 d = target_ - position_;
        float l = glm::length(d);
        return (l > 1e-5f) ? (d / l) : glm::vec3(0.0f, 0.0f, -1.0f);
    }
    return glm::normalize(glm::vec3(
        -std::sin(yaw_rad_) * std::cos(pitch_rad_),
         std::sin(pitch_rad_),
        -std::cos(yaw_rad_) * std::cos(pitch_rad_)
    ));
}

glm::vec3 CameraSystem::rightVector() const {
    if (mode_ == CameraMode::Cenital) return glm::vec3(1.0f, 0.0f, 0.0f);
    glm::vec3 fwd = forwardVector();
    return glm::normalize(glm::cross(fwd, glm::vec3(0.0f, 1.0f, 0.0f)));
}

glm::mat4 CameraSystem::viewMatrix() const {
    if (mode_ == CameraMode::Cenital) {
        float camY = std::max(target_.y + 8.0f, position_.y);
        glm::vec3 eye(target_.x, camY, target_.z);
        const_cast<CameraSystem*>(this)->position_ = eye;
        return glm::lookAt(eye, target_, glm::vec3(0.0f, 0.0f, -1.0f));
    }
    if (mode_ == CameraMode::Orbital || mode_ == CameraMode::Inspection) {
        glm::vec3 offset(
            orbit_radius_ * std::cos(pitch_rad_) * std::sin(yaw_rad_),
           -orbit_radius_ * std::sin(pitch_rad_),
            orbit_radius_ * std::cos(pitch_rad_) * std::cos(yaw_rad_)
        );
        const_cast<CameraSystem*>(this)->position_ = target_ + offset;
        return glm::lookAt(position_, target_, glm::vec3(0.0f, 1.0f, 0.0f));
    }
    if (mode_ == CameraMode::FollowAvatar) {
        return glm::lookAt(position_, target_, glm::vec3(0.0f, 1.0f, 0.0f));
    }
    glm::vec3 fwd = forwardVector();
    return glm::lookAt(position_, position_ + fwd, glm::vec3(0.0f, 1.0f, 0.0f));
}

glm::mat4 CameraSystem::projectionMatrix(float aspect) const {
    float safeAspect = std::max(0.1f, aspect);
    float n = std::max(0.02f, near_plane_);
    float f = std::max(n + 1.0f, far_plane_);
    if (proj_mode_ == ProjectionMode::Orthographic) {
        float hh = std::max(0.5f, ortho_half_h_);
        float hw = hh * safeAspect;
        return glm::ortho(-hw, hw, -hh, hh, n, f);
    }
    return glm::perspective(glm::radians(std::clamp(fov_deg_, 12.0f, 120.0f)), safeAspect, n, f);
}

void CameraSystem::captureFrustumSnapshot(float aspect) {
    glm::mat4 invPV = glm::inverse(projectionMatrix(aspect) * viewMatrix());
    const glm::vec3 ndcCube[8] = {
        {-1, -1, -1}, { 1, -1, -1}, { 1,  1, -1}, {-1,  1, -1}, // Near
        {-1, -1,  1}, { 1, -1,  1}, { 1,  1,  1}, {-1,  1,  1}  // Far
    };
    for (int i = 0; i < 8; ++i) {
        glm::vec4 w = invPV * glm::vec4(ndcCube[i], 1.0f);
        frustum_corners_[i] = glm::vec3(w) / (std::fabs(w.w) > 1e-7f ? w.w : 1.0f);
    }
    has_frozen_frustum_ = true;
}

const std::array<glm::vec3, 8>& CameraSystem::snapshotFrustumCorners(float currentAspect) {
    if (!has_frozen_frustum_) {
        captureFrustumSnapshot(currentAspect);
    }
    return frustum_corners_;
}

VertexPipelineReport CameraSystem::evaluateVertexPipeline(
    const glm::vec3& pLocal,
    const glm::mat4& M,
    const glm::mat4& V,
    const glm::mat4& P,
    const glm::ivec4& viewport,
    const glm::vec4& userClipPlane,
    bool userClipEnabled) {

    VertexPipelineReport r;
    r.valid    = true;
    r.p_local  = glm::vec4(pLocal, 1.0f);
    r.M        = M;
    r.p_world  = M * r.p_local;
    r.V        = V;
    r.p_view   = V * r.p_world;
    r.P        = P;
    r.inv_PV   = glm::inverse(P * V);
    r.p_clip   = P * r.p_view;
    r.viewport = viewport;

    // Matriz explícita 4x4 de transformación de Viewport OpenGL (NDC -> Coordenadas de Ventana)
    {
        const float vx = static_cast<float>(viewport.x);
        const float vy = static_cast<float>(viewport.y);
        const float vw = static_cast<float>(viewport.z);
        const float vh = static_cast<float>(viewport.w);
        glm::mat4 W(1.0f);
        W[0][0] = 0.5f * vw;
        W[1][1] = 0.5f * vh;
        W[2][2] = 0.5f;
        W[3][0] = vx + 0.5f * vw;
        W[3][1] = vy + 0.5f * vh;
        W[3][2] = 0.5f;
        r.viewport_matrix = W;
    }

    const float w = r.p_clip.w;
    // Pruebas de recorte en espacio homogéneo antes de la división en perspectiva: -w <= x, y, z <= +w
    r.clip_left       = (r.p_clip.x < -w);
    r.clip_right      = (r.p_clip.x >  w);
    r.clip_bottom     = (r.p_clip.y < -w);
    r.clip_top        = (r.p_clip.y >  w);
    r.clip_near       = (r.p_clip.z < -w);
    r.clip_far        = (r.p_clip.z >  w);
    r.clip_user_plane = userClipEnabled && (glm::dot(userClipPlane, r.p_world) < 0.0f);
    r.inside_frustum  = !(r.clip_left || r.clip_right || r.clip_bottom || r.clip_top || r.clip_near || r.clip_far || r.clip_user_plane);

    float safeW = (std::fabs(w) > 1e-7f) ? w : ((w >= 0.0f) ? 1e-7f : -1e-7f);
    r.p_ndc = glm::vec3(r.p_clip.x / safeW, r.p_clip.y / safeW, r.p_clip.z / safeW);

    // Transformación de Viewport OpenGL estándar:
    // x_win = vx + (ndc.x + 1) * 0.5 * vw
    // y_win = vy + (ndc.y + 1) * 0.5 * vh   (origen inferior-izquierdo OpenGL)
    // z_win = (ndc.z + 1) * 0.5             (rango [0, 1] glDepthRange estándar)
    r.p_window.x = static_cast<float>(viewport.x) + (r.p_ndc.x + 1.0f) * 0.5f * static_cast<float>(viewport.z);
    r.p_window.y = static_cast<float>(viewport.y) + (r.p_ndc.y + 1.0f) * 0.5f * static_cast<float>(viewport.w);
    r.p_window.z = (r.p_ndc.z + 1.0f) * 0.5f;

    // Comprobación directa con matriz compuesta P*V*M
    glm::vec4 directClip = (P * V * M) * r.p_local;
    r.verify_max_error = glm::length(directClip - r.p_clip);
    return r;
}

void CameraSystem::screenPointToWorldRay(
    float mouseXTopLeft,
    float mouseYTopLeft,
    const glm::ivec4& viewport,
    const glm::mat4& V,
    const glm::mat4& P,
    glm::vec3& outRayOrigin,
    glm::vec3& outRayDir,
    glm::mat4& outInvPV) {

    float vw = std::max(1.0f, static_cast<float>(viewport.z));
    float vh = std::max(1.0f, static_cast<float>(viewport.w));

    // Invertir eje Y de ventana (GLFW top-left -> OpenGL bottom-left) y normalizar a NDC [-1, +1]
    float xGL  = mouseXTopLeft - static_cast<float>(viewport.x);
    float yGL  = (vh - mouseYTopLeft) - static_cast<float>(viewport.y);
    float ndcX = (2.0f * xGL) / vw - 1.0f;
    float ndcY = (2.0f * yGL) / vh - 1.0f;

    outInvPV = glm::inverse(P * V);
    glm::vec4 pNearH = outInvPV * glm::vec4(ndcX, ndcY, -1.0f, 1.0f);
    glm::vec4 pFarH  = outInvPV * glm::vec4(ndcX, ndcY,  1.0f, 1.0f);

    glm::vec3 pNear = glm::vec3(pNearH) / (std::fabs(pNearH.w) > 1e-7f ? pNearH.w : 1.0f);
    glm::vec3 pFar  = glm::vec3(pFarH)  / (std::fabs(pFarH.w)  > 1e-7f ? pFarH.w  : 1.0f);

    outRayOrigin = pNear;
    glm::vec3 d  = pFar - pNear;
    float len    = glm::length(d);
    outRayDir    = (len > 1e-7f) ? (d / len) : glm::vec3(0.0f, 0.0f, -1.0f);
}

static float raySegmentClosestDist(const glm::vec3& ro, const glm::vec3& rd, const glm::vec3& a, const glm::vec3& b) {
    glm::vec3 u = rd;
    glm::vec3 v = b - a;
    glm::vec3 w = ro - a;
    float A = glm::dot(u, u);
    float B = glm::dot(u, v);
    float C = glm::dot(v, v);
    float D = glm::dot(u, w);
    float E = glm::dot(v, w);
    float denom = A * C - B * B;
    float sc = 0.0f, tc = 0.0f;
    if (denom < 1e-6f) {
        sc = 0.0f;
        tc = (B > C ? D / B : E / C);
    } else {
        sc = (B * E - C * D) / denom;
        tc = (A * E - B * D) / denom;
    }
    sc = std::max(0.0f, sc);
    tc = std::clamp(tc, 0.0f, 1.0f);
    glm::vec3 dP = w + sc * u - tc * v;
    return glm::length(dP);
}

int CameraSystem::pickGizmoAxis(const glm::vec3& rayOrigin, const glm::vec3& rayDir, const glm::vec3& gizmoCenter, GizmoMode gmode) const {
    if (gmode == GizmoMode::None) return -1;
    const float camDist = glm::length(position_ - gizmoCenter);
    const float axisLen = std::clamp(camDist * 0.16f, 1.45f, 3.60f);
    const float pickTol = std::clamp(axisLen * 0.17f, 0.24f, 0.65f);

    const glm::vec3 axes[3] = {
        {1.0f, 0.0f, 0.0f},
        {0.0f, 1.0f, 0.0f},
        {0.0f, 0.0f, 1.0f}
    };
    int bestAxis = -1;
    float bestD  = pickTol;

    if (gmode == GizmoMode::Rotate) {
        // Intersectar exclusivamente los 3 anillos ortogonales de rotación (YZ=X, XZ=Y, XY=Z) sin ambigüedad con los ejes rectos
        const float ringR = axisLen * 0.78f;
        const int segs = 32;
        for (int axis = 0; axis < 3; ++axis) {
            glm::vec3 u = axes[(axis + 1) % 3];
            glm::vec3 v = axes[(axis + 2) % 3];
            for (int s = 0; s < segs; ++s) {
                float a0 = (2.0f * 3.14159265f * s) / segs;
                float a1 = (2.0f * 3.14159265f * (s + 1)) / segs;
                glm::vec3 p0 = gizmoCenter + (u * std::cos(a0) + v * std::sin(a0)) * ringR;
                glm::vec3 p1 = gizmoCenter + (u * std::cos(a1) + v * std::sin(a1)) * ringR;
                float d = raySegmentClosestDist(rayOrigin, rayDir, p0, p1);
                if (d < bestD) {
                    bestD = d;
                    bestAxis = axis;
                }
            }
        }
        return bestAxis;
    }

    for (int i = 0; i < 3; ++i) {
        float d = raySegmentClosestDist(rayOrigin, rayDir, gizmoCenter, gizmoCenter + axes[i] * axisLen);
        if (d < bestD) {
            bestD = d;
            bestAxis = i;
        }
    }
    return bestAxis;
}

static glm::vec2 projectWorldToTopLeftScreen(const glm::vec3& pWorld, const glm::mat4& PV, const glm::ivec4& vp) {
    glm::vec4 clip = PV * glm::vec4(pWorld, 1.0f);
    float safeW = (std::fabs(clip.w) > 1e-6f) ? clip.w : ((clip.w >= 0.0f) ? 1e-6f : -1e-6f);
    glm::vec2 ndc(clip.x / safeW, clip.y / safeW);
    float sx = static_cast<float>(vp.x) + (ndc.x + 1.0f) * 0.5f * static_cast<float>(vp.z);
    float sy = static_cast<float>(vp.w) - (static_cast<float>(vp.y) + (ndc.y + 1.0f) * 0.5f * static_cast<float>(vp.w));
    return glm::vec2(sx, sy);
}

void CameraSystem::applyGizmoDrag(DynamicObstacle& obs,
                                  GizmoMode gmode,
                                  int axis,
                                  float mouseDX,
                                  float mouseDY,
                                  const glm::ivec4& viewport,
                                  const glm::mat4& V,
                                  const glm::mat4& P) {
    if (axis < 0 || axis > 2 || gmode == GizmoMode::None) return;
    if (std::fabs(mouseDX) < 1e-5f && std::fabs(mouseDY) < 1e-5f) return;

    const glm::vec3 axes[3] = {
        {1.0f, 0.0f, 0.0f},
        {0.0f, 1.0f, 0.0f},
        {0.0f, 0.0f, 1.0f}
    };
    const glm::vec3 gc = obs.position + glm::vec3(0.0f, 0.6f, 0.0f);
    const glm::mat4 PV = P * V;
    const float vh     = std::max(200.0f, static_cast<float>(viewport.w));

    // Proyectar dirección 3D del eje (o tangente de rotación) al espacio pantalla (P*V) para invariancia de 360 grados
    glm::vec3 worldDir3D = axes[axis];
    if (gmode == GizmoMode::Rotate) {
        glm::vec3 viewVec = glm::normalize(gc - position_);
        glm::vec3 tang    = glm::cross(axes[axis], viewVec);
        if (glm::length(tang) < 1e-4f) {
            tang = axes[(axis + 1) % 3];
        } else {
            tang = glm::normalize(tang);
        }
        worldDir3D = tang;
    }

    glm::vec2 s0   = projectWorldToTopLeftScreen(gc, PV, viewport);
    glm::vec2 s1   = projectWorldToTopLeftScreen(gc + worldDir3D, PV, viewport);
    glm::vec2 sVec = s1 - s0;
    float sLenPx   = glm::length(sVec);
    glm::vec2 sDir = (sLenPx > 1e-3f) ? (sVec / sLenPx) : glm::vec2(1.0f, 0.0f);

    float signedPixels = mouseDX * sDir.x + mouseDY * sDir.y;

    if (gmode == GizmoMode::Translate) {
        // Si 1 metro del eje mide sLenPx píxeles en pantalla, mover signedPixels equivale exactamente a signedPixels / sLenPx metros!
        float metersPerPx = (sLenPx > 6.0f) ? (1.0f / sLenPx) : (std::clamp(glm::length(position_ - gc) * 0.45f, 1.5f, 25.0f) / vh);
        obs.position[axis] += signedPixels * std::clamp(metersPerPx, 0.0015f, 0.18f);
    } else if (gmode == GizmoMode::Rotate) {
        obs.rotation_euler_deg[axis] += (signedPixels / vh) * 240.0f;
    } else if (gmode == GizmoMode::Scale) {
        float metersPerPx = (sLenPx > 6.0f) ? (1.0f / sLenPx) : (3.0f / vh);
        obs.scale[axis] = std::clamp(obs.scale[axis] + signedPixels * std::clamp(metersPerPx, 0.002f, 0.08f), 0.25f, 8.0f);
        float effSpanXZ = 2.0f * std::max(obs.local_half_extents.x * obs.scale.x, obs.local_half_extents.z * obs.scale.z);
        obs.hazard_radius = std::max(1.2f, 1.8f * effSpanXZ);
    }
}

void CameraSystem::applyGizmoDrag(DynamicObstacle& obs, GizmoMode gmode, int axis, float mouseDX, float mouseDY, float viewportH) {
    int vh = std::max(200, static_cast<int>(viewportH));
    glm::ivec4 vp(0, 0, static_cast<int>(vh * 1.67f), vh);
    applyGizmoDrag(obs, gmode, axis, mouseDX, mouseDY, vp, viewMatrix(), projectionMatrix(1.67f));
}

} // namespace unt
