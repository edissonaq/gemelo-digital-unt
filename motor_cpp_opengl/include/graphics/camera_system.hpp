#pragma once

#include "core/types.hpp"
#include <array>

namespace unt {

class CameraSystem {
public:
    CameraSystem();

    void setMode(CameraMode m);
    CameraMode mode() const { return mode_; }

    void setProjectionMode(ProjectionMode pm) { proj_mode_ = pm; }
    ProjectionMode projectionMode() const { return proj_mode_; }

    // Parámetros editables en vivo por el docente en sustentación
    float& fovDeg()          { return fov_deg_; }
    float  fovDeg() const    { return fov_deg_; }
    float& orthoHalfHeight() { return ortho_half_h_; }
    float& nearPlane()       { return near_plane_; }
    float& farPlane()        { return far_plane_; }
    bool&  walkGravityMode() { return free_walk_mode_; }

    glm::vec3& position()    { return position_; }
    const glm::vec3& position() const { return position_; }
    glm::vec3& orbitTarget() { return target_; }
    float&     orbitRadius() { return orbit_radius_; }
    float&     yawRad()      { return yaw_rad_; }
    float&     pitchRad()    { return pitch_rad_; }

    void teleportPreset(int presetIdx);
    void focusInspectionOn(const glm::vec3& worldPoint, float distance = 3.2f);
    void updateFollowAvatar(const AgentRuntime& avatar, float dt);
    void orbitDrag(float deltaX, float deltaY, float scrollDelta);
    void lookDrag(float deltaX, float deltaY);
    void panCenital(float dxWorld, float dzWorld, float zoomScrollDelta = 0.0f);

    glm::mat4 viewMatrix() const;
    glm::mat4 projectionMatrix(float aspect) const;
    glm::vec3 forwardVector() const;
    glm::vec3 rightVector() const;

    // Captura/congela frustum actual para inspeccionar la pirámide desde otra cámara
    void captureFrustumSnapshot(float aspect);
    const std::array<glm::vec3, 8>& snapshotFrustumCorners(float currentAspect);

    // Transformación matemática completa local -> mundo -> vista -> clip -> NDC -> ventana
    static VertexPipelineReport evaluateVertexPipeline(
        const glm::vec3& pLocal,
        const glm::mat4& M,
        const glm::mat4& V,
        const glm::mat4& P,
        const glm::ivec4& viewport,
        const glm::vec4& userClipPlane = glm::vec4(0.0f, 1.0f, 0.0f, 1000.0f),
        bool userClipEnabled = false);

    // Proceso inverso analítico: clic en ventana (x_win, y_win_top_left) -> rayo en mundo usando (P*V)^-1
    static void screenPointToWorldRay(
        float mouseXTopLeft,
        float mouseYTopLeft,
        const glm::ivec4& viewport,
        const glm::mat4& V,
        const glm::mat4& P,
        glm::vec3& outRayOrigin,
        glm::vec3& outRayDir,
        glm::mat4& outInvPV);

    // Gizmo interactivo 3D (Traslación, Rotación, Escala) invariante al ángulo de cámara
    int  pickGizmoAxis(const glm::vec3& rayOrigin, const glm::vec3& rayDir, const glm::vec3& gizmoCenter, GizmoMode gmode) const;
    void applyGizmoDrag(DynamicObstacle& obs,
                        GizmoMode gmode,
                        int axis,
                        float mouseDX,
                        float mouseDY,
                        const glm::ivec4& viewport,
                        const glm::mat4& V,
                        const glm::mat4& P);
    // Sobrecarga compatible para tests sin matriz explícita (usa vista/proyección actuales de la cámara)
    void applyGizmoDrag(DynamicObstacle& obs, GizmoMode gmode, int axis, float mouseDX, float mouseDY, float viewportH);

private:
    CameraMode     mode_           = CameraMode::Free;
    ProjectionMode proj_mode_      = ProjectionMode::Perspective;
    bool           free_walk_mode_ = false;

    glm::vec3      position_       = glm::vec3(-16.0f, 26.0f, 42.0f);
    glm::vec3      target_         = glm::vec3(-15.0f, 4.5f, -2.0f);
    float          yaw_rad_        = -0.05f;
    float          pitch_rad_      = -0.48f;
    float          orbit_radius_   = 38.0f;
    int            cenital_floor_  = 0; // 0 = edificio completo

    float          fov_deg_        = 60.0f;
    float          ortho_half_h_   = 18.0f;
    float          near_plane_     = 0.12f;
    float          far_plane_      = 220.0f;

    bool                      has_frozen_frustum_ = false;
    std::array<glm::vec3, 8>  frustum_corners_;
};

} // namespace unt
