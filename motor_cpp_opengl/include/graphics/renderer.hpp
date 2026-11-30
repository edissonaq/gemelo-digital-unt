#pragma once

#include "animation/animator.hpp"
#include "core/types.hpp"
#include "graphics/camera_system.hpp"
#include "graphics/shader.hpp"
#include "nav/nav_graph.hpp"
#include "scene/bvh.hpp"
#include "scene/gltf_asset.hpp"

#include <string>
#include <vector>

namespace unt {

struct DebugLineVertex {
    glm::vec3 pos;
    glm::vec4 color;
};

class RendererGL {
public:
    RendererGL() = default;
    ~RendererGL();

    bool initialize(const std::string& shadersDir, CampusWorldAssets& assets, std::string* errOut = nullptr);
    void shutdown();

    // Sube a GPU una malla externa importada en caliente (.obj / .fbx vía Assimp)
    void uploadImportedPropToGPU(ModelGLTF& propModel) { uploadModelToGPU(propModel, false); }

    void setLightingPreset(LightingPreset preset, const std::vector<DynamicObstacle>& obstacles);
    LightingPreset lightingPreset() const { return lighting_preset_; }

    DirectionalLight& sunLight() { return sun_light_; }
    glm::vec4& userClipPlane()   { return user_clip_plane_; }
    float& shadowBias()          { return shadow_bias_; }
    bool&  shadowsEnabled()      { return shadows_enabled_; }

    // Calcula visibilidad efectiva horizontal (metros, ley de Beer-Lambert + lux ambiente)
    float computeEffectiveVisibilityMeters(const glm::vec3& pos, const std::vector<DynamicObstacle>& obstacles) const;

    void renderFrame(const glm::ivec4& viewport,
                     CameraSystem& camera,
                     const CampusWorldAssets& assets,
                     const SceneBVH& bvh,
                     const NavGraph& nav,
                     const std::vector<AgentRuntime>& agents,
                     const std::vector<AvatarAnimator>& animators,
                     const std::vector<DynamicObstacle>& obstacles,
                     const DebugVisFlags& debugFlags,
                     const RayPickHit& lastPick,
                     int selectedObstacleIdx,
                     GizmoMode gizmoMode,
                     float simTimeSec);

    // Captura real del framebuffer OpenGL a disco (.png) para verificación visual y bitácora
    static bool saveFramebufferPNG(int width, int height, const std::string& outputPath);

private:
    ShaderProgram world_shader_;
    ShaderProgram shadow_shader_;
    ShaderProgram debug_shader_;
    ShaderProgram hazard_shader_;

    uint32_t white_tex_       = 0;
    uint32_t flat_normal_tex_ = 0;
    uint32_t default_mr_tex_  = 0;

    // Shadow map FBO 2048x2048
    uint32_t shadow_fbo_      = 0;
    uint32_t shadow_depth_tex_= 0;
    int      shadow_map_res_  = 2048;
    bool     shadows_enabled_ = true;
    float    shadow_bias_     = 0.0018f;
    glm::mat4 light_space_mat_= glm::mat4(1.0f);

    // Geometría procedural para obstáculos dinámicos, partículas de fuego/humo y líneas de depuración
    uint32_t cube_vao_ = 0, cube_vbo_ = 0, cube_ebo_ = 0;
    uint32_t quad_vao_ = 0, quad_vbo_ = 0;
    uint32_t line_vao_ = 0, line_vbo_ = 0;
    std::vector<DebugLineVertex> debug_lines_;
    std::vector<DebugLineVertex> gizmo_lines_;

    LightingPreset   lighting_preset_ = LightingPreset::DayNormal;
    DirectionalLight sun_light_;
    glm::vec3        sky_zenith_color_= glm::vec3(0.56f, 0.74f, 0.91f);
    glm::vec3        ambient_sky_     = glm::vec3(0.55f, 0.62f, 0.72f);
    glm::vec3        ambient_ground_  = glm::vec3(0.32f, 0.29f, 0.26f);
    float            global_fog_dens_ = 0.0028f;
    glm::vec3        global_fog_color_= glm::vec3(0.62f, 0.77f, 0.92f);
    glm::vec4        user_clip_plane_ = glm::vec4(0.0f, -1.0f, 0.0f, 8.50f); // corta techo Piso 3 al activarse

    std::array<PointLight, kMaxPointLights> point_lights_;
    std::array<SpotLight,  kMaxSpotLights>  spot_lights_;

    void uploadModelToGPU(ModelGLTF& model, bool createMorphTBO);
    uint32_t uploadTexture(const TextureCPU& tex);
    void initProceduralMeshes();
    void initShadowMap();
    void updateDynamicFireLights(const std::vector<DynamicObstacle>& obstacles, float simTimeSec);
    void renderShadowPass(const CampusWorldAssets& assets,
                          const std::vector<AgentRuntime>& agents,
                          const std::vector<AvatarAnimator>& animators,
                          const std::vector<DynamicObstacle>& obstacles);
    void bindMaterial(const ModelGLTF& model, int matIdx);
    void appendDebugLine(const glm::vec3& a, const glm::vec3& b, const glm::vec4& col);
    void buildDebugOverlays(CameraSystem& camera,
                            float aspect,
                            const CampusWorldAssets& assets,
                            const SceneBVH& bvh,
                            const NavGraph& nav,
                            const std::vector<AgentRuntime>& agents,
                            const std::vector<AvatarAnimator>& animators,
                            const std::vector<DynamicObstacle>& obstacles,
                            const DebugVisFlags& flags,
                            const RayPickHit& lastPick,
                            int selectedObstacleIdx,
                            GizmoMode gizmoMode);
    void renderVolumetricHazards(const glm::mat4& V,
                                 const glm::mat4& P,
                                 const glm::vec3& camPos,
                                 const std::vector<DynamicObstacle>& obstacles,
                                 float simTimeSec);
};

} // namespace unt
