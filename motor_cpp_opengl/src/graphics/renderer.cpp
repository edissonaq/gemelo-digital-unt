#include "graphics/renderer.hpp"

#include <GL/glew.h>
#include <stb/stb_image_write.h>

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace unt {

RendererGL::~RendererGL() {
    shutdown();
}

void RendererGL::shutdown() {
    if (shadow_fbo_) { glDeleteFramebuffers(1, &shadow_fbo_); shadow_fbo_ = 0; }
    if (shadow_depth_tex_) { glDeleteTextures(1, &shadow_depth_tex_); shadow_depth_tex_ = 0; }
    if (white_tex_) { glDeleteTextures(1, &white_tex_); white_tex_ = 0; }
    if (flat_normal_tex_) { glDeleteTextures(1, &flat_normal_tex_); flat_normal_tex_ = 0; }
    if (default_mr_tex_) { glDeleteTextures(1, &default_mr_tex_); default_mr_tex_ = 0; }
    if (cube_vao_) { glDeleteVertexArrays(1, &cube_vao_); cube_vao_ = 0; }
    if (cube_vbo_) { glDeleteBuffers(1, &cube_vbo_); cube_vbo_ = 0; }
    if (cube_ebo_) { glDeleteBuffers(1, &cube_ebo_); cube_ebo_ = 0; }
    if (quad_vao_) { glDeleteVertexArrays(1, &quad_vao_); quad_vao_ = 0; }
    if (quad_vbo_) { glDeleteBuffers(1, &quad_vbo_); quad_vbo_ = 0; }
    if (line_vao_) { glDeleteVertexArrays(1, &line_vao_); line_vao_ = 0; }
    if (line_vbo_) { glDeleteBuffers(1, &line_vbo_); line_vbo_ = 0; }
}

static uint32_t createSolidTex1x1(uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
    uint32_t tex = 0;
    uint8_t px[4] = {r, g, b, a};
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    return tex;
}

uint32_t RendererGL::uploadTexture(const TextureCPU& tex) {
    if (tex.pixels.empty() || tex.width <= 0 || tex.height <= 0) return white_tex_;
    uint32_t id = 0;
    glGenTextures(1, &id);
    glBindTexture(GL_TEXTURE_2D, id);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, tex.width, tex.height, 0, GL_RGBA, GL_UNSIGNED_BYTE, tex.pixels.data());
    glGenerateMipmap(GL_TEXTURE_2D);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
#ifdef GL_TEXTURE_MAX_ANISOTROPY_EXT
    if (GLEW_EXT_texture_filter_anisotropic) {
        float maxAniso = 1.0f;
        glGetFloatv(GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT, &maxAniso);
        glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MAX_ANISOTROPY_EXT, std::clamp(maxAniso, 1.0f, 8.0f));
    }
#endif
    return id;
}

void RendererGL::uploadModelToGPU(ModelGLTF& model, bool createMorphTBO) {
    for (auto& tex : model.textures) {
        tex.gl_id = uploadTexture(tex);
    }

    for (auto& mesh : model.meshes) {
        for (auto& prim : mesh.primitives) {
            if (prim.vertices.empty() || prim.indices.empty()) continue;

            glGenVertexArrays(1, &prim.vao);
            glGenBuffers(1, &prim.vbo);
            glGenBuffers(1, &prim.ebo);

            glBindVertexArray(prim.vao);
            glBindBuffer(GL_ARRAY_BUFFER, prim.vbo);
            glBufferData(GL_ARRAY_BUFFER,
                         static_cast<GLsizeiptr>(prim.vertices.size() * sizeof(Vertex3D)),
                         prim.vertices.data(),
                         GL_STATIC_DRAW);

            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, prim.ebo);
            glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                         static_cast<GLsizeiptr>(prim.indices.size() * sizeof(uint32_t)),
                         prim.indices.data(),
                         GL_STATIC_DRAW);

            glEnableVertexAttribArray(0);
            glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex3D), reinterpret_cast<void*>(offsetof(Vertex3D, position)));

            glEnableVertexAttribArray(1);
            glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex3D), reinterpret_cast<void*>(offsetof(Vertex3D, normal)));

            glEnableVertexAttribArray(2);
            glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, sizeof(Vertex3D), reinterpret_cast<void*>(offsetof(Vertex3D, uv)));

            glEnableVertexAttribArray(3);
            glVertexAttribPointer(3, 4, GL_FLOAT, GL_FALSE, sizeof(Vertex3D), reinterpret_cast<void*>(offsetof(Vertex3D, tangent)));

            glEnableVertexAttribArray(4);
            glVertexAttribIPointer(4, 4, GL_INT, sizeof(Vertex3D), reinterpret_cast<void*>(offsetof(Vertex3D, joints)));

            glEnableVertexAttribArray(5);
            glVertexAttribPointer(5, 4, GL_FLOAT, GL_FALSE, sizeof(Vertex3D), reinterpret_cast<void*>(offsetof(Vertex3D, weights)));

            // Subir 9 morph targets a GL_TEXTURE_BUFFER (GL_RGBA32F, 100% estándar en OpenGL 3.3 Core)
            if (createMorphTBO && prim.has_morph_targets && !prim.morph_pos_deltas.empty()) {
                std::vector<glm::vec4> packed(prim.morph_pos_deltas.size());
                for (size_t i = 0; i < prim.morph_pos_deltas.size(); ++i) {
                    packed[i] = glm::vec4(prim.morph_pos_deltas[i], 0.0f);
                }
                glGenBuffers(1, &prim.morph_tbo_buf);
                glBindBuffer(GL_TEXTURE_BUFFER, prim.morph_tbo_buf);
                glBufferData(GL_TEXTURE_BUFFER,
                             static_cast<GLsizeiptr>(packed.size() * sizeof(glm::vec4)),
                             packed.data(),
                             GL_STATIC_DRAW);

                glGenTextures(1, &prim.morph_tbo_tex);
                glBindTexture(GL_TEXTURE_BUFFER, prim.morph_tbo_tex);
                glTexBuffer(GL_TEXTURE_BUFFER, GL_RGBA32F, prim.morph_tbo_buf);
                glBindBuffer(GL_TEXTURE_BUFFER, 0);
            }

            glBindVertexArray(0);
        }
    }
}

void RendererGL::initProceduralMeshes() {
    // 1. Cubo unitario [-0.5..0.5] x [0..1] x [-0.5..0.5] para escombros y bloques dinámicos
    const glm::vec3 p[8] = {
        {-0.5f,0.0f,-0.5f}, { 0.5f,0.0f,-0.5f}, { 0.5f,1.0f,-0.5f}, {-0.5f,1.0f,-0.5f},
        {-0.5f,0.0f, 0.5f}, { 0.5f,0.0f, 0.5f}, { 0.5f,1.0f, 0.5f}, {-0.5f,1.0f, 0.5f}
    };
    const int faces[6][4] = {
        {4,5,6,7}, {1,0,3,2}, {0,4,7,3}, {5,1,2,6}, {3,7,6,2}, {0,1,5,4}
    };
    const glm::vec3 nrms[6] = {
        {0,0,1}, {0,0,-1}, {-1,0,0}, {1,0,0}, {0,1,0}, {0,-1,0}
    };
    std::vector<Vertex3D> cv;
    std::vector<uint32_t> ci;
    for (int f = 0; f < 6; ++f) {
        uint32_t base = static_cast<uint32_t>(cv.size());
        for (int k = 0; k < 4; ++k) {
            Vertex3D v;
            v.position = p[faces[f][k]];
            v.normal   = nrms[f];
            v.uv       = glm::vec2((k == 1 || k == 2) ? 1.0f : 0.0f, (k >= 2) ? 1.0f : 0.0f);
            v.tangent  = glm::vec4(1.0f, 0.0f, 0.0f, 1.0f);
            cv.push_back(v);
        }
        ci.insert(ci.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
    }
    glGenVertexArrays(1, &cube_vao_);
    glGenBuffers(1, &cube_vbo_);
    glGenBuffers(1, &cube_ebo_);
    glBindVertexArray(cube_vao_);
    glBindBuffer(GL_ARRAY_BUFFER, cube_vbo_);
    glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(cv.size() * sizeof(Vertex3D)), cv.data(), GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, cube_ebo_);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, static_cast<GLsizeiptr>(ci.size() * sizeof(uint32_t)), ci.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex3D), reinterpret_cast<void*>(offsetof(Vertex3D, position)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex3D), reinterpret_cast<void*>(offsetof(Vertex3D, normal)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, sizeof(Vertex3D), reinterpret_cast<void*>(offsetof(Vertex3D, uv)));
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(3, 4, GL_FLOAT, GL_FALSE, sizeof(Vertex3D), reinterpret_cast<void*>(offsetof(Vertex3D, tangent)));

    // 2. Quad [-1,1]^2 para billboards GLSL de fuego y humo
    const float qverts[12] = {
        -1.0f, -1.0f,  1.0f, -1.0f,  1.0f,  1.0f,
        -1.0f, -1.0f,  1.0f,  1.0f, -1.0f,  1.0f
    };
    glGenVertexArrays(1, &quad_vao_);
    glGenBuffers(1, &quad_vbo_);
    glBindVertexArray(quad_vao_);
    glBindBuffer(GL_ARRAY_BUFFER, quad_vbo_);
    glBufferData(GL_ARRAY_BUFFER, sizeof(qverts), qverts, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 2 * sizeof(float), nullptr);

    // 3. Buffer dinámico para visualizadores de líneas (Frustum, Normales, Tangentes, BVH, NavGraph, Gizmos)
    glGenVertexArrays(1, &line_vao_);
    glGenBuffers(1, &line_vbo_);
    glBindVertexArray(line_vao_);
    glBindBuffer(GL_ARRAY_BUFFER, line_vbo_);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(DebugLineVertex), reinterpret_cast<void*>(offsetof(DebugLineVertex, pos)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(DebugLineVertex), reinterpret_cast<void*>(offsetof(DebugLineVertex, color)));
    glBindVertexArray(0);
}

void RendererGL::initShadowMap() {
    glGenFramebuffers(1, &shadow_fbo_);
    glGenTextures(1, &shadow_depth_tex_);
    glBindTexture(GL_TEXTURE_2D, shadow_depth_tex_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, shadow_map_res_, shadow_map_res_, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_BORDER);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_BORDER);
    const float borderCol[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    glTexParameterfv(GL_TEXTURE_2D, GL_TEXTURE_BORDER_COLOR, borderCol);

    glBindFramebuffer(GL_FRAMEBUFFER, shadow_fbo_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, shadow_depth_tex_, 0);
    glDrawBuffer(GL_NONE);
    glReadBuffer(GL_NONE);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

bool RendererGL::initialize(const std::string& shadersDir, CampusWorldAssets& assets, std::string* errOut) {
    if (!world_shader_.loadFromFiles(shadersDir + "/world_pbr.vert", shadersDir + "/world_pbr.frag", errOut)) return false;
    if (!shadow_shader_.loadFromFiles(shadersDir + "/shadow_depth.vert", shadersDir + "/shadow_depth.frag", errOut)) return false;
    if (!debug_shader_.loadFromFiles(shadersDir + "/debug_lines.vert", shadersDir + "/debug_lines.frag", errOut)) return false;
    if (!hazard_shader_.loadFromFiles(shadersDir + "/hazard_fx.vert", shadersDir + "/hazard_fx.frag", errOut)) return false;

    white_tex_       = createSolidTex1x1(255, 255, 255, 255);
    flat_normal_tex_ = createSolidTex1x1(128, 128, 255, 255);
    default_mr_tex_  = createSolidTex1x1(255, 200,   0, 255);

    uploadModelToGPU(assets.campus_model, false);
    uploadModelToGPU(assets.desk_prop_model, false);
    for (auto& av : assets.avatar_models) {
        uploadModelToGPU(av, true);
    }

    // Configurar VBO de matrices instanciadas (locations 6..9) para los 204 pupitres universitarios
    if (!assets.desk_prop_model.meshes.empty() && !assets.desk_prop_model.meshes[0].primitives.empty()) {
        std::vector<glm::mat4> mats;
        mats.reserve(assets.desk_instances.size());
        for (const auto& inst : assets.desk_instances) mats.push_back(inst.model_matrix);

        for (auto& prim : assets.desk_prop_model.meshes[0].primitives) {
            glBindVertexArray(prim.vao);
            glGenBuffers(1, &prim.instance_vbo);
            glBindBuffer(GL_ARRAY_BUFFER, prim.instance_vbo);
            glBufferData(GL_ARRAY_BUFFER,
                         static_cast<GLsizeiptr>(mats.size() * sizeof(glm::mat4)),
                         mats.data(),
                         GL_STATIC_DRAW);
            for (int col = 0; col < 4; ++col) {
                uint32_t loc = 6 + col;
                glEnableVertexAttribArray(loc);
                glVertexAttribPointer(loc, 4, GL_FLOAT, GL_FALSE, sizeof(glm::mat4), reinterpret_cast<void*>(sizeof(glm::vec4) * col));
                glVertexAttribDivisor(loc, 1);
            }
            glBindVertexArray(0);
        }
    }

    initProceduralMeshes();
    initShadowMap();
    setLightingPreset(LightingPreset::DayNormal, {});
    return true;
}

void RendererGL::setLightingPreset(LightingPreset preset, const std::vector<DynamicObstacle>& obstacles) {
    lighting_preset_ = preset;
    for (auto& pl : point_lights_) pl.enabled = false;
    for (auto& sl : spot_lights_)  sl.enabled = false;

    if (preset == LightingPreset::DayNormal) {
        sun_light_.direction = glm::normalize(glm::vec3(-0.22f, -0.84f, 0.49f));
        sun_light_.color     = glm::vec3(1.0f, 0.965f, 0.90f);
        sun_light_.intensity = 1.75f;
        sky_zenith_color_    = glm::vec3(0.56f, 0.74f, 0.91f);
        ambient_sky_         = glm::vec3(0.58f, 0.65f, 0.76f);
        ambient_ground_      = glm::vec3(0.34f, 0.31f, 0.28f);
        global_fog_dens_     = 0.0028f;
        global_fog_color_    = glm::vec3(0.62f, 0.77f, 0.92f);
    } else if (preset == LightingPreset::Blackout) {
        sun_light_.intensity = 0.02f;
        sky_zenith_color_    = glm::vec3(0.02f, 0.03f, 0.05f);
        ambient_sky_         = glm::vec3(0.018f, 0.022f, 0.035f);
        ambient_ground_      = glm::vec3(0.008f, 0.008f, 0.012f);
        global_fog_dens_     = 0.024f;
        global_fog_color_    = glm::vec3(0.02f, 0.025f, 0.04f);
    } else if (preset == LightingPreset::EmergencyLights || preset == LightingPreset::FireAndSmoke) {
        sun_light_.intensity = (preset == LightingPreset::FireAndSmoke) ? 0.14f : 0.04f;
        sky_zenith_color_    = (preset == LightingPreset::FireAndSmoke) ? glm::vec3(0.14f, 0.10f, 0.09f) : glm::vec3(0.04f, 0.05f, 0.08f);
        ambient_sky_         = glm::vec3(0.065f, 0.07f, 0.095f);
        ambient_ground_      = glm::vec3(0.035f, 0.03f, 0.035f);
        global_fog_dens_     = (preset == LightingPreset::FireAndSmoke) ? 0.019f : 0.009f;
        global_fog_color_    = (preset == LightingPreset::FireAndSmoke) ? glm::vec3(0.16f, 0.14f, 0.13f) : glm::vec3(0.06f, 0.07f, 0.10f);

        // Luminarias puntuales ámbar/rojas de emergencia en las 3 escaleras y pasillos de los 3 pisos
        const glm::vec3 emergPositions[9] = {
            { 11.2f, 2.95f, -1.8f}, { 11.2f, 6.35f, -1.8f}, { 11.2f, 9.55f, -1.8f}, // Escalera Lado B
            {-33.1f, 2.95f, -1.8f}, {-33.1f, 6.35f, -1.8f}, {-33.1f, 9.55f, -1.8f}, // Escalera Central
            {-62.8f, 2.95f, -2.2f}, {-62.8f, 6.35f, -2.2f}, {-62.8f, 9.55f, -2.2f}  // Escalera Lado A
        };
        for (int i = 0; i < 9; ++i) {
            point_lights_[i].enabled   = true;
            point_lights_[i].position  = emergPositions[i];
            point_lights_[i].color     = (i % 3 == 0) ? glm::vec3(0.25f, 1.0f, 0.55f) : glm::vec3(1.0f, 0.48f, 0.12f); // Verde en salidas P1, ámbar en pisos 2 y 3
            point_lights_[i].intensity = 3.4f;
            point_lights_[i].constant  = 1.0f;
            point_lights_[i].linear    = 0.14f;
            point_lights_[i].quadratic = 0.045f;
        }

        // Reflectores focales (Spotlights) apuntando a lo largo de los pasillos de evacuación y salidas
        const struct { glm::vec3 pos; glm::vec3 dir; glm::vec3 col; } spots[4] = {
            {{ 15.8f, 3.1f, -2.1f}, {-0.65f, -0.45f,  0.0f}, {0.35f, 1.0f, 0.60f}}, // Salida Jardín Lado B
            {{-64.5f, 3.1f, -2.1f}, { 0.65f, -0.45f,  0.0f}, {0.35f, 1.0f, 0.60f}}, // Salida Campus Lado A
            {{ -8.0f, 6.4f, -2.1f}, { 0.85f, -0.35f,  0.0f}, {1.0f, 0.86f, 0.62f}}, // Corredor Piso 2 Este
            {{-42.0f, 9.7f, -2.1f}, { 0.80f, -0.40f,  0.0f}, {1.0f, 0.86f, 0.62f}}  // Corredor Piso 3 Oeste
        };
        for (int s = 0; s < 4; ++s) {
            spot_lights_[s].enabled          = true;
            spot_lights_[s].position         = spots[s].pos;
            spot_lights_[s].direction        = glm::normalize(spots[s].dir);
            spot_lights_[s].color            = spots[s].col;
            spot_lights_[s].intensity        = 5.8f;
            spot_lights_[s].inner_cutoff_cos = 0.91f;
            spot_lights_[s].outer_cutoff_cos = 0.74f;
        }
    }

    // Añadir resplandor naranja dinámico por cada foco de incendio activo (slots 9..15)
    updateDynamicFireLights(obstacles, 0.0f);
}

void RendererGL::updateDynamicFireLights(const std::vector<DynamicObstacle>& obstacles, float simTimeSec) {
    for (int li = 9; li < kMaxPointLights; ++li) {
        point_lights_[li].enabled = false;
    }
    int slot = 9;
    for (const auto& ob : obstacles) {
        if (!ob.active || !ob.is_fire_smoke || slot >= kMaxPointLights) continue;
        auto& pl = point_lights_[slot];
        pl.enabled   = true;
        glm::vec3 basePos = ob.position + glm::vec3(0.0f, 1.1f, 0.0f);
        float phase  = static_cast<float>(slot) * 2.37f + basePos.x * 0.41f;
        float wave1  = std::sin(simTimeSec * 9.7f + phase);
        float wave2  = std::sin(simTimeSec * 17.3f + phase * 1.7f);
        float wave3  = std::cos(simTimeSec * 27.1f + phase * 0.6f);
        float thermalPulse = std::clamp(0.5f + 0.26f * wave1 + 0.16f * wave2 + 0.08f * wave3, 0.08f, 1.0f);
        pl.intensity = 3.6f + 3.4f * thermalPulse;
        pl.color     = glm::mix(glm::vec3(1.0f, 0.26f, 0.03f), glm::vec3(1.0f, 0.56f, 0.13f), thermalPulse);
        pl.position  = basePos + glm::vec3(0.06f * wave2, 0.05f * wave1, 0.06f * wave3);
        pl.constant  = 1.0f;
        pl.linear    = 0.12f;
        pl.quadratic = 0.04f;
        ++slot;
    }
}

float RendererGL::computeEffectiveVisibilityMeters(const glm::vec3& pos, const std::vector<DynamicObstacle>& obstacles) const {
    // Rango óptico meteorológico (Koschmieder / Beer-Lambert: V = -ln(0.05) / sigma_ext, con -ln(0.05) = 2.9957)
    float baseSigma = 0.035f; // Día despejado ~85.6 m
    if (lighting_preset_ == LightingPreset::Blackout) baseSigma = 0.42f;        // ~7.1 m sin luces
    else if (lighting_preset_ == LightingPreset::EmergencyLights) baseSigma = 0.105f; // ~28.5 m con luminarias de emergencia
    else if (lighting_preset_ == LightingPreset::FireAndSmoke) baseSigma = 0.155f;    // ~19.3 m base con humo ambiental

    float localSmokeSigma = 0.0f;
    for (const auto& ob : obstacles) {
        if (!ob.active || !ob.is_fire_smoke) continue;
        float d = glm::length(pos - ob.position);
        float influence = std::exp(- (d * d) / std::max(1.0f, 2.0f * ob.hazard_radius * ob.hazard_radius * 2.2f));
        localSmokeSigma += ob.smoke_extinction * 2.4f * influence;
    }
    return std::clamp(2.995732f / (baseSigma + localSmokeSigma), 1.8f, 90.0f);
}

void RendererGL::bindMaterial(const ModelGLTF& model, int matIdx) {
    MaterialPBR defaultMat;
    const MaterialPBR& m = (matIdx >= 0 && matIdx < static_cast<int>(model.materials.size()))
                           ? model.materials[matIdx] : defaultMat;

    uint32_t bcTex = (m.base_color_tex >= 0 && m.base_color_tex < static_cast<int>(model.textures.size()) && model.textures[m.base_color_tex].gl_id)
                     ? model.textures[m.base_color_tex].gl_id : white_tex_;
    bool hasNorm   = (m.normal_tex >= 0 && m.normal_tex < static_cast<int>(model.textures.size()) && model.textures[m.normal_tex].gl_id != 0);
    uint32_t nmTex = hasNorm ? model.textures[m.normal_tex].gl_id : flat_normal_tex_;
    bool hasMR     = (m.metal_rough_tex >= 0 && m.metal_rough_tex < static_cast<int>(model.textures.size()) && model.textures[m.metal_rough_tex].gl_id != 0);
    uint32_t mrTex = hasMR ? model.textures[m.metal_rough_tex].gl_id : default_mr_tex_;

    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, bcTex);
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, nmTex);
    glActiveTexture(GL_TEXTURE2);
    glBindTexture(GL_TEXTURE_2D, mrTex);

    world_shader_.setVec4("u_BaseColorFactor", m.base_color_factor);
    world_shader_.setFloat("u_MetallicFactor", m.metallic_factor);
    world_shader_.setFloat("u_RoughnessFactor", m.roughness_factor);
    world_shader_.setFloat("u_NormalScale", m.normal_scale);
    world_shader_.setBool("u_HasNormalMap", hasNorm);
    world_shader_.setBool("u_HasMetalRoughMap", hasMR);

    if (m.double_sided) glDisable(GL_CULL_FACE);
    else                glEnable(GL_CULL_FACE);
}

void RendererGL::renderShadowPass(const CampusWorldAssets& assets,
                                  const std::vector<AgentRuntime>& agents,
                                  const std::vector<AvatarAnimator>& animators,
                                  const std::vector<DynamicObstacle>& obstacles) {
    if (!shadows_enabled_ || sun_light_.intensity <= 0.05f) return;

    glm::vec3 center(-18.0f, 4.0f, -2.0f);
    glm::vec3 safeSunDir = (glm::length(sun_light_.direction) > 1e-4f)
                           ? glm::normalize(sun_light_.direction)
                           : glm::vec3(0.0f, -1.0f, 0.0f);
    glm::vec3 lightPos = center - safeSunDir * 78.0f;
    glm::mat4 lightView = glm::lookAt(lightPos, center, glm::vec3(0.0f, 1.0f, 0.0f));
    glm::mat4 lightProj = glm::ortho(-58.0f, 52.0f, -38.0f, 38.0f, 5.0f, 165.0f);
    light_space_mat_ = lightProj * lightView;

    glViewport(0, 0, shadow_map_res_, shadow_map_res_);
    glBindFramebuffer(GL_FRAMEBUFFER, shadow_fbo_);
    glClear(GL_DEPTH_BUFFER_BIT);
    glDisable(GL_CULL_FACE);

    shadow_shader_.use();
    shadow_shader_.setMat4("u_LightSpaceMat", light_space_mat_);

    // 1. Campus
    shadow_shader_.setBool("u_UseInstancing", false);
    shadow_shader_.setBool("u_UseSkinning", false);
    for (const auto& node : assets.campus_model.nodes) {
        if (node.mesh_index < 0) continue;
        shadow_shader_.setMat4("u_Model", node.world_matrix);
        for (const auto& prim : assets.campus_model.meshes[node.mesh_index].primitives) {
            if (!prim.vao) continue;
            glBindVertexArray(prim.vao);
            glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(prim.indices.size()), GL_UNSIGNED_INT, nullptr);
        }
    }

    // 2. 204 pupitres instanciados
    if (!assets.desk_prop_model.meshes.empty() && !assets.desk_instances.empty()) {
        shadow_shader_.setBool("u_UseInstancing", true);
        for (const auto& prim : assets.desk_prop_model.meshes[0].primitives) {
            if (!prim.vao) continue;
            glBindVertexArray(prim.vao);
            glDrawElementsInstanced(GL_TRIANGLES,
                                    static_cast<GLsizei>(prim.indices.size()),
                                    GL_UNSIGNED_INT,
                                    nullptr,
                                    static_cast<GLsizei>(assets.desk_instances.size()));
        }
        shadow_shader_.setBool("u_UseInstancing", false);
    }

    // 3. Avatares con skinning
    for (size_t i = 0; i < agents.size(); ++i) {
        const AgentRuntime& ag = agents[i];
        glm::mat4 M = glm::translate(glm::mat4(1.0f), ag.position) *
                      glm::rotate(glm::mat4(1.0f), ag.yaw_rad, glm::vec3(0.0f, 1.0f, 0.0f));
        if (ag.is_main_team_avatar && ag.avatar_asset_index >= 0 && ag.avatar_asset_index < static_cast<int>(assets.avatar_models.size())) {
            const ModelGLTF& avM = assets.avatar_models[ag.avatar_asset_index];
            shadow_shader_.setBool("u_UseSkinning", true);
            shadow_shader_.setMat4("u_Model", M);
            if (i < animators.size() && !animators[i].jointMatrices().empty()) {
                shadow_shader_.setMat4Array("u_JointMatrices[0]",
                                            animators[i].jointMatrices().data(),
                                            static_cast<int>(animators[i].jointMatrices().size()));
            }
            for (const auto& mesh : avM.meshes) {
                for (const auto& prim : mesh.primitives) {
                    if (!prim.vao) continue;
                    glBindVertexArray(prim.vao);
                    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(prim.indices.size()), GL_UNSIGNED_INT, nullptr);
                }
            }
        }
    }
    shadow_shader_.setBool("u_UseSkinning", false);

    // 4. Escombros sólidos y modelos externos importados (.obj/.fbx/.glb)
    for (const auto& ob : obstacles) {
        if (!ob.active || ob.is_fire_smoke) continue;
        glm::mat4 baseM = ob.computeModelMatrix();
        if (ob.custom_mesh_idx >= 0 && ob.custom_mesh_idx < static_cast<int>(assets.imported_props.size())) {
            const ModelGLTF& extM = assets.imported_props[ob.custom_mesh_idx];
            for (const auto& node : extM.nodes) {
                if (node.mesh_index < 0 || node.mesh_index >= static_cast<int>(extM.meshes.size())) continue;
                shadow_shader_.setMat4("u_Model", baseM * node.world_matrix);
                for (const auto& prim : extM.meshes[node.mesh_index].primitives) {
                    if (!prim.vao) continue;
                    glBindVertexArray(prim.vao);
                    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(prim.indices.size()), GL_UNSIGNED_INT, nullptr);
                }
            }
        } else {
            shadow_shader_.setMat4("u_Model", baseM);
            glBindVertexArray(cube_vao_);
            glDrawElements(GL_TRIANGLES, 36, GL_UNSIGNED_INT, nullptr);
        }
    }

    glBindVertexArray(0);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

void RendererGL::appendDebugLine(const glm::vec3& a, const glm::vec3& b, const glm::vec4& col) {
    debug_lines_.push_back({a, col});
    debug_lines_.push_back({b, col});
}

static void appendBoxWireframe(std::vector<DebugLineVertex>& out, const glm::vec3& bmin, const glm::vec3& bmax, const glm::vec4& col) {
    const glm::vec3 c[8] = {
        {bmin.x, bmin.y, bmin.z}, {bmax.x, bmin.y, bmin.z}, {bmax.x, bmax.y, bmin.z}, {bmin.x, bmax.y, bmin.z},
        {bmin.x, bmin.y, bmax.z}, {bmax.x, bmin.y, bmax.z}, {bmax.x, bmax.y, bmax.z}, {bmin.x, bmax.y, bmax.z}
    };
    const int edges[12][2] = {
        {0,1},{1,2},{2,3},{3,0}, {4,5},{5,6},{6,7},{7,4}, {0,4},{1,5},{2,6},{3,7}
    };
    for (const auto& e : edges) {
        out.push_back({c[e[0]], col});
        out.push_back({c[e[1]], col});
    }
}

void RendererGL::buildDebugOverlays(CameraSystem& camera,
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
                                    GizmoMode gizmoMode) {
    debug_lines_.clear();
    gizmo_lines_.clear();

    // 0. Visualización 3D rayos-X de las 27 articulaciones óseas y jerarquía esquelética (Sección 5)
    if (flags.show_skeleton_bones) {
        std::vector<std::pair<glm::vec3, glm::vec3>> locBones;
        std::vector<glm::vec3> locJoints;
        const glm::vec4 boneCol(0.15f, 1.0f, 0.72f, 1.0f);
        const glm::vec4 jointCol(1.0f, 0.92f, 0.18f, 1.0f);
        for (size_t i = 0; i < agents.size() && i < animators.size(); ++i) {
            const AgentRuntime& ag = agents[i];
            if (!ag.is_main_team_avatar) continue;
            glm::mat4 avM = glm::translate(glm::mat4(1.0f), ag.position) *
                            glm::rotate(glm::mat4(1.0f), ag.yaw_rad, glm::vec3(0.0f, 1.0f, 0.0f));
            animators[i].extractSkeletonLocalLines(locBones, locJoints);
            for (const auto& seg : locBones) {
                glm::vec3 wA = glm::vec3(avM * glm::vec4(seg.first, 1.0f));
                glm::vec3 wB = glm::vec3(avM * glm::vec4(seg.second, 1.0f));
                gizmo_lines_.push_back({wA, boneCol});
                gizmo_lines_.push_back({wB, boneCol});
            }
            const float jR = 0.025f;
            for (const glm::vec3& lj : locJoints) {
                glm::vec3 wJ = glm::vec3(avM * glm::vec4(lj, 1.0f));
                gizmo_lines_.push_back({wJ - glm::vec3(jR, 0, 0), jointCol});
                gizmo_lines_.push_back({wJ + glm::vec3(jR, 0, 0), jointCol});
                gizmo_lines_.push_back({wJ - glm::vec3(0, jR, 0), jointCol});
                gizmo_lines_.push_back({wJ + glm::vec3(0, jR, 0), jointCol});
                gizmo_lines_.push_back({wJ - glm::vec3(0, 0, jR), jointCol});
                gizmo_lines_.push_back({wJ + glm::vec3(0, 0, jR), jointCol});
            }
        }
    }

    // 1. Frustum de cámara (con opción de congelar snapshot para observarlo desde afuera)
    if (flags.show_frustum) {
        if (!flags.freeze_frustum_snapshot) {
            camera.captureFrustumSnapshot(aspect);
        }
        const auto& c = camera.snapshotFrustumCorners(aspect);
        const glm::vec4 nearCol(0.15f, 1.0f, 0.45f, 1.0f);
        const glm::vec4 farCol (1.0f, 0.35f, 0.25f, 1.0f);
        const glm::vec4 rayCol (1.0f, 0.90f, 0.25f, 1.0f);
        // Congelado = se inspecciona desde otra cámara, casi siempre desde fuera del ambiente: se dibuja encima
        // de la geometría (pasada sin prueba de profundidad, como los gizmos) para que los muros no lo oculten.
        auto addFrustumLine = [&](const glm::vec3& a, const glm::vec3& b, const glm::vec4& col) {
            if (flags.freeze_frustum_snapshot) {
                gizmo_lines_.push_back({a, col});
                gizmo_lines_.push_back({b, col});
            } else {
                appendDebugLine(a, b, col);
            }
        };
        for (int i = 0; i < 4; ++i) {
            addFrustumLine(c[i], c[(i + 1) % 4], nearCol);
            addFrustumLine(c[4 + i], c[4 + (i + 1) % 4], farCol);
            addFrustumLine(c[i], c[4 + i], rayCol);
        }
    }

    // 2. Normales y Tangentes TBN (muestreo ligero sobre el nodo seleccionado o campus)
    if (flags.show_normals || flags.show_tangents) {
        const float len = flags.normal_tangent_length;
        int targetNode = (lastPick.hit && lastPick.kind == PickTargetKind::CampusMesh) ? lastPick.object_id : -1;
        for (const auto& node : assets.campus_model.nodes) {
            if (node.mesh_index < 0) continue;
            if (targetNode >= 0 && node.index != targetNode) continue;
            int stride = (targetNode >= 0) ? 3 : 28;
            glm::mat3 nMat = glm::transpose(glm::inverse(glm::mat3(node.world_matrix)));
            for (const auto& prim : assets.campus_model.meshes[node.mesh_index].primitives) {
                for (size_t v = 0; v < prim.vertices.size(); v += stride) {
                    glm::vec3 wp = glm::vec3(node.world_matrix * glm::vec4(prim.vertices[v].position, 1.0f));
                    if (flags.show_normals) {
                        glm::vec3 wn = glm::normalize(nMat * prim.vertices[v].normal);
                        appendDebugLine(wp, wp + wn * len, glm::vec4(0.20f, 0.65f, 1.0f, 1.0f));
                    }
                    if (flags.show_tangents) {
                        glm::vec3 wt = glm::normalize(nMat * glm::vec3(prim.vertices[v].tangent));
                        appendDebugLine(wp, wp + wt * len, glm::vec4(1.0f, 0.25f, 0.25f, 1.0f));
                    }
                }
            }
        }
    }

    // 3. Visualización exacta del plano de recorte de usuario: dot(rawN, p) + w = 0
    if (flags.show_clip_plane_quad) {
        glm::vec3 rawN = glm::vec3(user_clip_plane_);
        float nLen = glm::length(rawN);
        if (nLen > 1e-6f) {
            glm::vec3 n = rawN / nLen;
            float d = user_clip_plane_.w / nLen;
            glm::vec3 anchor(-18.0f, 4.5f, -2.1f);
            glm::vec3 center = anchor - n * (glm::dot(n, anchor) + d);
            glm::vec3 ref = (std::fabs(n.y) < 0.9f) ? glm::vec3(0, 1, 0) : glm::vec3(1, 0, 0);
            glm::vec3 u = glm::normalize(glm::cross(ref, n)) * 45.0f;
            glm::vec3 v = glm::normalize(glm::cross(n, u)) * 18.0f;
            glm::vec4 pc(0.0f, 0.95f, 0.95f, 1.0f);
            for (int k = -4; k <= 4; ++k) {
                float f = static_cast<float>(k) / 4.0f;
                appendDebugLine(center - u + v * f, center + u + v * f, pc);
                appendDebugLine(center - v + u * f, center + v + u * f, pc);
            }
        }
    }

    // 4. BVH espacial jerárquico
    if (flags.show_bvh) {
        for (const auto& bn : bvh.nodes()) {
            if (bn.depth == flags.bvh_max_depth || (bn.tri_count > 0 && bn.depth <= flags.bvh_max_depth)) {
                float t = static_cast<float>(bn.depth) / std::max(1, flags.bvh_max_depth);
                appendBoxWireframe(debug_lines_, bn.aabb_min, bn.aabb_max, glm::vec4(0.2f + 0.8f * t, 0.9f - 0.5f * t, 0.3f, 0.85f));
            }
        }
    }

    // 5. Grafo de navegación multicapa de 3 pisos + las 3 escaleras
    if (flags.show_nav_graph) {
        const auto& nodes = nav.nodes();
        const auto& adj   = nav.adjacency();
        for (size_t i = 0; i < nodes.size(); ++i) {
            const glm::vec3 p = nodes[i].position + glm::vec3(0.0f, 0.12f, 0.0f);
            glm::vec4 nc = nodes[i].blocked ? glm::vec4(1.0f, 0.15f, 0.15f, 1.0f)
                         : (nodes[i].is_exit ? glm::vec4(0.1f, 1.0f, 0.35f, 1.0f) : glm::vec4(0.35f, 0.78f, 1.0f, 0.9f));
            appendDebugLine(p - glm::vec3(0.18f, 0, 0), p + glm::vec3(0.18f, 0, 0), nc);
            appendDebugLine(p - glm::vec3(0, 0, 0.18f), p + glm::vec3(0, 0, 0.18f), nc);

            for (const auto& e : adj[i]) {
                if (e.to_node > static_cast<int>(i)) {
                    glm::vec3 q = nodes[e.to_node].position + glm::vec3(0.0f, 0.12f, 0.0f);
                    glm::vec4 ec = (nodes[i].blocked || nodes[e.to_node].blocked)
                                   ? glm::vec4(0.95f, 0.20f, 0.20f, 0.85f)
                                   : (e.is_stair ? glm::vec4(1.0f, 0.72f, 0.18f, 0.95f) : glm::vec4(0.25f, 0.62f, 0.92f, 0.65f));
                    appendDebugLine(p, q, ec);
                }
            }
        }
    }

    // 6. Rutas A*/Dijkstra activas de cada agente
    if (flags.show_active_paths) {
        const glm::vec4 agentCols[5] = {
            {0.15f, 1.0f, 0.45f, 1.0f}, {1.0f, 0.85f, 0.15f, 1.0f}, {0.25f, 0.90f, 1.0f, 1.0f},
            {1.0f, 0.45f, 0.85f, 1.0f}, {0.65f, 1.0f, 0.25f, 1.0f}
        };
        for (size_t i = 0; i < agents.size(); ++i) {
            const auto& ag = agents[i];
            if (!ag.has_active_goal || ag.current_path.waypoints.empty()) continue;
            glm::vec4 col = agentCols[i % 5];
            glm::vec3 prev = ag.position + glm::vec3(0.0f, 0.22f, 0.0f);
            for (size_t w = static_cast<size_t>(std::max(0, ag.current_waypoint_idx)); w < ag.current_path.waypoints.size(); ++w) {
                glm::vec3 nxt = ag.current_path.waypoints[w] + glm::vec3(0.0f, 0.22f, 0.0f);
                appendDebugLine(prev, nxt, col);
                prev = nxt;
            }
        }
    }

    // 7. Radios de bloqueo/peligro y obstáculos cerrados
    if (flags.show_colliders_hazards) {
        for (const auto& co : assets.closed_obstacles) {
            appendBoxWireframe(debug_lines_, co.aabb_min, co.aabb_max, glm::vec4(0.95f, 0.35f, 0.15f, 0.75f));
        }
        for (const auto& ob : obstacles) {
            if (!ob.active) continue;
            glm::vec4 hc = ob.is_fire_smoke ? glm::vec4(1.0f, 0.32f, 0.08f, 1.0f) : glm::vec4(0.95f, 0.78f, 0.22f, 1.0f);
            const int segs = 24;
            for (int s = 0; s < segs; ++s) {
                float a0 = (2.0f * 3.14159265f * s) / segs;
                float a1 = (2.0f * 3.14159265f * (s + 1)) / segs;
                glm::vec3 p0 = ob.position + glm::vec3(std::cos(a0) * ob.hazard_radius, 0.15f, std::sin(a0) * ob.hazard_radius);
                glm::vec3 p1 = ob.position + glm::vec3(std::cos(a1) * ob.hazard_radius, 0.15f, std::sin(a1) * ob.hazard_radius);
                appendDebugLine(p0, p1, hc);
            }
        }
    }

    // 8. Rayo de selección inversa + triángulo golpeado + Gizmo TRS interactivo
    if (lastPick.hit) {
        glm::vec3 p = lastPick.p_world_hit;
        appendDebugLine(p, p + lastPick.world_normal * 0.75f, glm::vec4(1.0f, 1.0f, 0.15f, 1.0f));
        appendDebugLine(p - glm::vec3(0.20f, 0, 0), p + glm::vec3(0.20f, 0, 0), glm::vec4(1.0f, 0.15f, 0.9f, 1.0f));
        appendDebugLine(p - glm::vec3(0, 0.20f, 0), p + glm::vec3(0, 0.20f, 0), glm::vec4(1.0f, 0.15f, 0.9f, 1.0f));
        appendDebugLine(p - glm::vec3(0, 0, 0.20f), p + glm::vec3(0, 0, 0.20f), glm::vec4(1.0f, 0.15f, 0.9f, 1.0f));

        auto drawPickedTri = [&](const MeshPrimitive& pr, const glm::mat4& M) {
            int b = lastPick.triangle_index * 3;
            if (b >= 0 && b + 2 < static_cast<int>(pr.indices.size())) {
                glm::vec3 w0 = glm::vec3(M * glm::vec4(pr.vertices[pr.indices[b + 0]].position, 1.0f)) + lastPick.world_normal * 0.015f;
                glm::vec3 w1 = glm::vec3(M * glm::vec4(pr.vertices[pr.indices[b + 1]].position, 1.0f)) + lastPick.world_normal * 0.015f;
                glm::vec3 w2 = glm::vec3(M * glm::vec4(pr.vertices[pr.indices[b + 2]].position, 1.0f)) + lastPick.world_normal * 0.015f;
                glm::vec4 tc(0.0f, 1.0f, 0.95f, 1.0f);
                appendDebugLine(w0, w1, tc);
                appendDebugLine(w1, w2, tc);
                appendDebugLine(w2, w0, tc);
            }
        };

        if (lastPick.kind == PickTargetKind::CampusMesh && lastPick.object_id >= 0) {
            const SceneNode& sn = assets.campus_model.nodes[lastPick.object_id];
            drawPickedTri(assets.campus_model.meshes[lastPick.mesh_index].primitives[lastPick.primitive_index], sn.world_matrix);
        } else if (lastPick.kind == PickTargetKind::InstancedDesk && lastPick.object_id >= 0 &&
                   !assets.desk_prop_model.meshes.empty() && !assets.desk_prop_model.meshes[0].primitives.empty()) {
            drawPickedTri(assets.desk_prop_model.meshes[0].primitives[0], lastPick.model_matrix);
        } else if (lastPick.kind == PickTargetKind::Avatar && lastPick.object_id >= 0 &&
                   lastPick.object_id < static_cast<int>(agents.size()) && agents[lastPick.object_id].is_main_team_avatar) {
            int avAsset = agents[lastPick.object_id].avatar_asset_index;
            if (avAsset >= 0 && avAsset < static_cast<int>(assets.avatar_models.size())) {
                const auto& avM = assets.avatar_models[avAsset];
                if (lastPick.mesh_index >= 0 && lastPick.mesh_index < static_cast<int>(avM.meshes.size()) &&
                    lastPick.primitive_index >= 0 && lastPick.primitive_index < static_cast<int>(avM.meshes[lastPick.mesh_index].primitives.size())) {
                    drawPickedTri(avM.meshes[lastPick.mesh_index].primitives[lastPick.primitive_index], lastPick.model_matrix);
                }
            }
        } else if (lastPick.kind == PickTargetKind::DynamicObstacle && lastPick.object_id >= 0 &&
                   lastPick.object_id < static_cast<int>(obstacles.size())) {
            int cIdx = obstacles[lastPick.object_id].custom_mesh_idx;
            if (cIdx >= 0 && cIdx < static_cast<int>(assets.imported_props.size())) {
                const auto& extM = assets.imported_props[cIdx];
                if (lastPick.mesh_index >= 0 && lastPick.mesh_index < static_cast<int>(extM.meshes.size()) &&
                    lastPick.primitive_index >= 0 && lastPick.primitive_index < static_cast<int>(extM.meshes[lastPick.mesh_index].primitives.size())) {
                    drawPickedTri(extM.meshes[lastPick.mesh_index].primitives[lastPick.primitive_index], lastPick.model_matrix);
                }
            }
        }
    }

    // 9. Gizmos 3D diferenciados (Traslación con puntas de flecha, Rotación con 3 anillos ortogonales, Escala con cubos)
    if (selectedObstacleIdx >= 0 && selectedObstacleIdx < static_cast<int>(obstacles.size()) &&
        obstacles[selectedObstacleIdx].active && gizmoMode != GizmoMode::None) {
        glm::vec3 gc = obstacles[selectedObstacleIdx].position + glm::vec3(0.0f, 0.6f, 0.0f);
        float camDist = glm::length(camera.position() - gc);
        const float L = std::clamp(camDist * 0.16f, 1.45f, 3.60f);

        auto pushGizmo = [&](const glm::vec3& a, const glm::vec3& b, const glm::vec4& col) {
            gizmo_lines_.push_back({a, col});
            gizmo_lines_.push_back({b, col});
        };

        const glm::vec3 axes[3] = {{1,0,0}, {0,1,0}, {0,0,1}};
        const glm::vec4 cols[3] = {
            {1.0f, 0.18f, 0.18f, 1.0f}, // X Rojo
            {0.18f, 1.0f, 0.28f, 1.0f}, // Y Verde
            {0.24f, 0.58f, 1.0f, 1.0f}  // Z Azul
        };

        for (int a = 0; a < 3; ++a) {
            glm::vec3 tip = gc + axes[a] * L;
            glm::vec3 u   = axes[(a + 1) % 3];
            glm::vec3 v   = axes[(a + 2) % 3];
            pushGizmo(gc, tip, cols[a]);

            if (gizmoMode == GizmoMode::Translate) {
                float ah = L * 0.16f, aw = L * 0.07f;
                glm::vec3 base = tip - axes[a] * ah;
                pushGizmo(tip, base + u * aw, cols[a]);
                pushGizmo(tip, base - u * aw, cols[a]);
                pushGizmo(tip, base + v * aw, cols[a]);
                pushGizmo(tip, base - v * aw, cols[a]);
            } else if (gizmoMode == GizmoMode::Scale) {
                float cs = L * 0.065f;
                appendBoxWireframe(gizmo_lines_, tip - glm::vec3(cs), tip + glm::vec3(cs), cols[a]);
            } else if (gizmoMode == GizmoMode::Rotate) {
                float r = L * 0.78f;
                const int segs = 32;
                for (int s = 0; s < segs; ++s) {
                    float a0 = (2.0f * 3.14159265f * s) / segs;
                    float a1 = (2.0f * 3.14159265f * (s + 1)) / segs;
                    glm::vec3 p0 = gc + (u * std::cos(a0) + v * std::sin(a0)) * r;
                    glm::vec3 p1 = gc + (u * std::cos(a1) + v * std::sin(a1)) * r;
                    pushGizmo(p0, p1, cols[a]);
                }
            }
        }
    }
}

void RendererGL::renderVolumetricHazards(const glm::mat4& V,
                                         const glm::mat4& P,
                                         const glm::vec3& camPos,
                                         const std::vector<DynamicObstacle>& obstacles,
                                         float simTimeSec) {
    struct BillboardItem {
        glm::vec3 pos;
        glm::vec2 size;
        float     seed;
        bool      smoke;
        float     dist2;
    };
    std::vector<BillboardItem> items;
    for (const auto& ob : obstacles) {
        if (!ob.active || !ob.is_fire_smoke) continue;
        // 3 columnas entrelazadas de humo + núcleo de fuego FBM animado
        for (int k = 0; k < 3; ++k) {
            float ang = static_cast<float>(k) * 2.094f + simTimeSec * 0.35f;
            glm::vec3 sp = ob.position + glm::vec3(std::cos(ang) * 0.55f, 0.6f + k * 0.65f, std::sin(ang) * 0.55f);
            items.push_back({sp, glm::vec2(ob.hazard_radius * 1.45f, 3.1f), static_cast<float>(ob.id * 7 + k), true, glm::dot(sp - camPos, sp - camPos)});
        }
        for (int k = 0; k < 2; ++k) {
            glm::vec3 fp = ob.position + glm::vec3((k == 0 ? -0.22f : 0.22f), 0.05f, 0.0f);
            items.push_back({fp, glm::vec2(ob.hazard_radius * 0.85f, 2.05f), static_cast<float>(ob.id * 13 + k), false, glm::dot(fp - camPos, fp - camPos)});
        }
    }
    if (items.empty()) return;

    std::sort(items.begin(), items.end(), [](const BillboardItem& a, const BillboardItem& b) {
        return a.dist2 > b.dist2;
    });

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);

    hazard_shader_.use();
    hazard_shader_.setMat4("u_View", V);
    hazard_shader_.setMat4("u_Proj", P);
    hazard_shader_.setFloat("u_Time", simTimeSec);

    glBindVertexArray(quad_vao_);
    for (const auto& it : items) {
        hazard_shader_.setVec3("u_CenterWorld", it.pos);
        hazard_shader_.setVec2("u_BillboardSize", it.size);
        hazard_shader_.setFloat("u_Seed", it.seed);
        hazard_shader_.setBool("u_IsSmokeLayer", it.smoke);
        glDrawArrays(GL_TRIANGLES, 0, 6);
    }
    glBindVertexArray(0);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
}

void RendererGL::renderFrame(const glm::ivec4& viewport,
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
                             float simTimeSec) {
    // Actualizar únicamente las luces puntuales térmicas de focos activos (slots 9..15) sin sobrescribir sliders manuales del Sol (Pestaña 3)
    updateDynamicFireLights(obstacles, simTimeSec);

    // Paso 1: Shadow Mapping Direccional
    renderShadowPass(assets, agents, animators, obstacles);

    // Paso 2: Escena Principal Blinn-Phong / PBR + Normal Mapping TBN + Instancing + Skinning + Morphs
    glViewport(viewport.x, viewport.y, viewport.z, viewport.w);
    glClearColor(sky_zenith_color_.r, sky_zenith_color_.g, sky_zenith_color_.b, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);

    if (debugFlags.enable_user_clip_plane) glEnable(GL_CLIP_DISTANCE0);
    else                                   glDisable(GL_CLIP_DISTANCE0);

    if (debugFlags.wireframe_mode) glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
    else                           glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);

    const float aspect = static_cast<float>(std::max(1, viewport.z)) / static_cast<float>(std::max(1, viewport.w));
    const glm::mat4 V = camera.viewMatrix();
    const glm::mat4 P = camera.projectionMatrix(aspect);

    world_shader_.use();
    world_shader_.setInt("u_BaseColorTex", 0);
    world_shader_.setInt("u_NormalTex", 1);
    world_shader_.setInt("u_MetalRoughTex", 2);
    world_shader_.setInt("u_ShadowMap", 3);
    world_shader_.setInt("u_MorphBuffer", 4);

    glActiveTexture(GL_TEXTURE3);
    glBindTexture(GL_TEXTURE_2D, shadow_depth_tex_);

    world_shader_.setMat4("u_View", V);
    world_shader_.setMat4("u_Proj", P);
    world_shader_.setMat4("u_LightSpaceMat", light_space_mat_);
    world_shader_.setVec3("u_CamPos", camera.position());
    world_shader_.setVec3("u_AmbientSky", ambient_sky_);
    world_shader_.setVec3("u_AmbientGround", ambient_ground_);
    world_shader_.setFloat("u_GlobalFogDensity", global_fog_dens_);
    world_shader_.setVec3("u_GlobalFogColor", global_fog_color_);
    world_shader_.setBool("u_EnableUserClip", debugFlags.enable_user_clip_plane);
    world_shader_.setVec4("u_UserClipPlane", user_clip_plane_);
    world_shader_.setBool("u_HighlightClipZone", debugFlags.highlight_clipped_tris);

    glm::vec3 safeSunDir = (glm::length(sun_light_.direction) > 1e-4f)
                           ? glm::normalize(sun_light_.direction)
                           : glm::vec3(0.0f, -1.0f, 0.0f);
    world_shader_.setVec3("u_SunDir", safeSunDir);
    world_shader_.setVec3("u_SunColor", sun_light_.color);
    world_shader_.setFloat("u_SunIntensity", sun_light_.intensity);
    world_shader_.setBool("u_ShadowsEnabled", shadows_enabled_);
    world_shader_.setFloat("u_ShadowBias", shadow_bias_);

    int numPL = 0;
    for (const auto& pl : point_lights_) {
        if (!pl.enabled || numPL >= kMaxPointLights) continue;
        std::string pfx = "u_PointLights[" + std::to_string(numPL) + "]";
        world_shader_.setVec3((pfx + ".pos").c_str(), pl.position);
        world_shader_.setVec3((pfx + ".color").c_str(), pl.color);
        world_shader_.setFloat((pfx + ".intensity").c_str(), pl.intensity);
        world_shader_.setFloat((pfx + ".kc").c_str(), pl.constant);
        world_shader_.setFloat((pfx + ".kl").c_str(), pl.linear);
        world_shader_.setFloat((pfx + ".kq").c_str(), pl.quadratic);
        ++numPL;
    }
    world_shader_.setInt("u_NumPointLights", numPL);

    int numSL = 0;
    for (const auto& sl : spot_lights_) {
        if (!sl.enabled || numSL >= kMaxSpotLights) continue;
        std::string pfx = "u_SpotLights[" + std::to_string(numSL) + "]";
        world_shader_.setVec3((pfx + ".pos").c_str(), sl.position);
        world_shader_.setVec3((pfx + ".dir").c_str(), sl.direction);
        world_shader_.setVec3((pfx + ".color").c_str(), sl.color);
        world_shader_.setFloat((pfx + ".intensity").c_str(), sl.intensity);
        world_shader_.setFloat((pfx + ".innerCos").c_str(), sl.inner_cutoff_cos);
        world_shader_.setFloat((pfx + ".outerCos").c_str(), sl.outer_cutoff_cos);
        world_shader_.setFloat((pfx + ".kc").c_str(), sl.constant);
        world_shader_.setFloat((pfx + ".kl").c_str(), sl.linear);
        world_shader_.setFloat((pfx + ".kq").c_str(), sl.quadratic);
        ++numSL;
    }
    world_shader_.setInt("u_NumSpotLights", numSL);

    int numSmoke = 0;
    for (const auto& ob : obstacles) {
        if (!ob.active || !ob.is_fire_smoke || numSmoke >= 8) continue;
        std::string posName = "u_SmokeZonePosRad[" + std::to_string(numSmoke) + "]";
        std::string extName = "u_SmokeZoneExt[" + std::to_string(numSmoke) + "]";
        world_shader_.setVec4(posName.c_str(), glm::vec4(ob.position + glm::vec3(0.0f, 1.4f, 0.0f), ob.hazard_radius));
        world_shader_.setFloat(extName.c_str(), ob.smoke_extinction);
        ++numSmoke;
    }
    world_shader_.setInt("u_NumSmokeZones", numSmoke);

    // 2.1 Renderizar Campus UNT de 3 Pisos (22 nodos jerárquicos, 43 materiales PBR con normal/roughness maps)
    world_shader_.setBool("u_UseInstancing", false);
    world_shader_.setBool("u_UseSkinning", false);
    world_shader_.setBool("u_UseMorphTargets", false);

    for (const auto& node : assets.campus_model.nodes) {
        if (node.mesh_index < 0) continue;
        world_shader_.setMat4("u_Model", node.world_matrix);
        bool pickedNode = (lastPick.hit && lastPick.kind == PickTargetKind::CampusMesh && lastPick.object_id == node.index);
        world_shader_.setVec3("u_TintHighlight", pickedNode ? glm::vec3(0.05f, 0.09f, 0.14f) : glm::vec3(0.0f));

        const MeshAsset& mesh = assets.campus_model.meshes[node.mesh_index];
        for (const auto& prim : mesh.primitives) {
            if (!prim.vao) continue;
            bindMaterial(assets.campus_model, prim.material_index);
            glBindVertexArray(prim.vao);
            glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(prim.indices.size()), GL_UNSIGNED_INT, nullptr);
        }
    }

    // 2.2 Renderizar los 204 pupitres universitarios en UNA SOLA llamada GPU (glDrawElementsInstanced)
    if (!assets.desk_prop_model.meshes.empty() && !assets.desk_instances.empty()) {
        world_shader_.setBool("u_UseInstancing", true);
        world_shader_.setVec3("u_TintHighlight", glm::vec3(0.0f));
        for (const auto& prim : assets.desk_prop_model.meshes[0].primitives) {
            if (!prim.vao) continue;
            bindMaterial(assets.desk_prop_model, prim.material_index);
            glBindVertexArray(prim.vao);
            glDrawElementsInstanced(GL_TRIANGLES,
                                    static_cast<GLsizei>(prim.indices.size()),
                                    GL_UNSIGNED_INT,
                                    nullptr,
                                    static_cast<GLsizei>(assets.desk_instances.size()));
        }
        world_shader_.setBool("u_UseInstancing", false);
    }

    // 2.3 Renderizar los 5 Avatares Digitalizados con LBS Skinning de 27 huesos + 9 Morph Targets en GPU
    for (size_t i = 0; i < agents.size(); ++i) {
        const AgentRuntime& ag = agents[i];
        glm::mat4 M = glm::translate(glm::mat4(1.0f), ag.position) *
                      glm::rotate(glm::mat4(1.0f), ag.yaw_rad, glm::vec3(0.0f, 1.0f, 0.0f));

        if (ag.is_main_team_avatar && ag.avatar_asset_index >= 0 && ag.avatar_asset_index < static_cast<int>(assets.avatar_models.size())) {
            const ModelGLTF& avM = assets.avatar_models[ag.avatar_asset_index];
            world_shader_.setMat4("u_Model", M);
            world_shader_.setBool("u_UseSkinning", true);
            bool pickedAv = (lastPick.hit && lastPick.kind == PickTargetKind::Avatar && lastPick.object_id == static_cast<int>(i));
            world_shader_.setVec3("u_TintHighlight", pickedAv ? glm::vec3(0.10f, 0.16f, 0.05f) : glm::vec3(0.0f));

            if (i < animators.size() && !animators[i].jointMatrices().empty()) {
                world_shader_.setMat4Array("u_JointMatrices[0]",
                                           animators[i].jointMatrices().data(),
                                           static_cast<int>(animators[i].jointMatrices().size()));
            }
            world_shader_.setFloatArray("u_MorphWeights[0]", ag.morph_weights.data(), kNumMorphTargets);

            for (const auto& mesh : avM.meshes) {
                for (const auto& prim : mesh.primitives) {
                    if (!prim.vao) continue;
                    bindMaterial(avM, prim.material_index);
                    if (prim.has_morph_targets && prim.morph_tbo_tex != 0) {
                        glActiveTexture(GL_TEXTURE4);
                        glBindTexture(GL_TEXTURE_BUFFER, prim.morph_tbo_tex);
                        world_shader_.setBool("u_UseMorphTargets", true);
                        world_shader_.setInt("u_VertexCount", static_cast<int>(prim.vertices.size()));
                    } else {
                        world_shader_.setBool("u_UseMorphTargets", false);
                    }
                    // La cavidad de la boca (material MouthInterior, casi negro) es solo el fondo de la boca: se dibuja
                    // sin escribir profundidad para que nunca tape dientes ni lengua (en algunos avatares, p. ej. Omar,
                    // la malla de la cavidad sobresale por delante de los dientes y se veía un "diente faltante").
                    // Sigue oculta por los labios porque la cara se dibuja antes con prueba de profundidad.
                    const bool mouthCavity = prim.material_index >= 0 &&
                                             prim.material_index < static_cast<int>(avM.materials.size()) &&
                                             avM.materials[static_cast<size_t>(prim.material_index)].name.find("MouthInterior") != std::string::npos;
                    if (mouthCavity) glDepthMask(GL_FALSE);
                    glBindVertexArray(prim.vao);
                    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(prim.indices.size()), GL_UNSIGNED_INT, nullptr);
                    if (mouthCavity) glDepthMask(GL_TRUE);
                }
            }
        } else {
            // Evacuados adicionales en modo Evacuación Masiva (proxies articulados distinguibles)
            world_shader_.setBool("u_UseSkinning", false);
            world_shader_.setBool("u_UseMorphTargets", false);
            glm::mat4 proxyM = M * glm::scale(glm::mat4(1.0f), glm::vec3(0.55f, 1.68f, 0.42f));
            world_shader_.setMat4("u_Model", proxyM);
            glActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_2D, white_tex_);
            world_shader_.setVec4("u_BaseColorFactor", glm::vec4(0.22f, 0.56f, 0.88f, 1.0f));
            world_shader_.setFloat("u_MetallicFactor", 0.05f);
            world_shader_.setFloat("u_RoughnessFactor", 0.65f);
            world_shader_.setBool("u_HasNormalMap", false);
            world_shader_.setBool("u_HasMetalRoughMap", false);
            world_shader_.setVec3("u_TintHighlight", glm::vec3(0.0f));
            glBindVertexArray(cube_vao_);
            glDrawElements(GL_TRIANGLES, 36, GL_UNSIGNED_INT, nullptr);
        }
    }
    world_shader_.setBool("u_UseSkinning", false);
    world_shader_.setBool("u_UseMorphTargets", false);

    // 2.4 Renderizar bloques de escombros, modelos externos importados (.obj/.fbx/.glb) y braseros base de incendios manipulables con Gizmo
    for (int i = 0; i < static_cast<int>(obstacles.size()); ++i) {
        const auto& ob = obstacles[i];
        if (!ob.active) continue;
        glm::mat4 M = ob.computeModelMatrix();
        if (!ob.is_fire_smoke && ob.custom_mesh_idx >= 0 && ob.custom_mesh_idx < static_cast<int>(assets.imported_props.size())) {
            const ModelGLTF& extM = assets.imported_props[ob.custom_mesh_idx];
            world_shader_.setVec3("u_TintHighlight", (i == selectedObstacleIdx) ? glm::vec3(0.18f, 0.14f, 0.03f) : glm::vec3(0.0f));
            for (const auto& node : extM.nodes) {
                if (node.mesh_index < 0 || node.mesh_index >= static_cast<int>(extM.meshes.size())) continue;
                world_shader_.setMat4("u_Model", M * node.world_matrix);
                for (const auto& prim : extM.meshes[node.mesh_index].primitives) {
                    if (!prim.vao) continue;
                    bindMaterial(extM, prim.material_index);
                    glBindVertexArray(prim.vao);
                    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(prim.indices.size()), GL_UNSIGNED_INT, nullptr);
                }
            }
            continue;
        }

        glBindVertexArray(cube_vao_);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, white_tex_);
        world_shader_.setBool("u_HasNormalMap", false);
        world_shader_.setBool("u_HasMetalRoughMap", false);
        if (ob.is_fire_smoke) {
            M = glm::scale(M, glm::vec3(0.75f, 0.22f, 0.75f));
            world_shader_.setVec4("u_BaseColorFactor", glm::vec4(0.85f, 0.22f, 0.04f, 1.0f));
            world_shader_.setVec3("u_TintHighlight", glm::vec3(0.45f, 0.12f, 0.01f));
        } else {
            world_shader_.setVec4("u_BaseColorFactor", glm::vec4(0.54f, 0.49f, 0.43f, 1.0f));
            world_shader_.setVec3("u_TintHighlight", (i == selectedObstacleIdx) ? glm::vec3(0.18f, 0.14f, 0.03f) : glm::vec3(0.0f));
        }
        world_shader_.setFloat("u_MetallicFactor", 0.05f);
        world_shader_.setFloat("u_RoughnessFactor", 0.88f);
        world_shader_.setMat4("u_Model", M);
        glDrawElements(GL_TRIANGLES, 36, GL_UNSIGNED_INT, nullptr);
    }
    glBindVertexArray(0);
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    glDisable(GL_CLIP_DISTANCE0);

    // Paso 3: Fuego y Humo Volumétrico animado en GLSL
    renderVolumetricHazards(V, P, camera.position(), obstacles, simTimeSec);

    // Paso 4: Visualizadores Matemáticos y Espaciales (Frustum, Normales, Tangentes, Clipping, BVH, NavGraph, Esqueleto 27H, Gizmos)
    buildDebugOverlays(camera, aspect, assets, bvh, nav, agents, animators, obstacles, debugFlags, lastPick, selectedObstacleIdx, gizmoMode);
    if (!debug_lines_.empty() || !gizmo_lines_.empty()) {
        debug_shader_.use();
        debug_shader_.setMat4("u_ViewProj", P * V);
        glBindVertexArray(line_vao_);
        glBindBuffer(GL_ARRAY_BUFFER, line_vbo_);
        glLineWidth(1.0f); // Estricto OpenGL 3.3 Core Profile (evita GL_INVALID_VALUE por grosores > 1.0 deprecados)

        if (!debug_lines_.empty()) {
            glBufferData(GL_ARRAY_BUFFER,
                         static_cast<GLsizeiptr>(debug_lines_.size() * sizeof(DebugLineVertex)),
                         debug_lines_.data(),
                         GL_STREAM_DRAW);
            glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(debug_lines_.size()));
        }
        if (!gizmo_lines_.empty()) {
            // Dibujar Gizmo TRS sobre geometría para manipulación interactiva sin quedar oculto dentro del escombro
            glDisable(GL_DEPTH_TEST);
            glBufferData(GL_ARRAY_BUFFER,
                         static_cast<GLsizeiptr>(gizmo_lines_.size() * sizeof(DebugLineVertex)),
                         gizmo_lines_.data(),
                         GL_STREAM_DRAW);
            glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(gizmo_lines_.size()));
            glEnable(GL_DEPTH_TEST);
        }
        glBindVertexArray(0);
    }
}

bool RendererGL::saveFramebufferPNG(int width, int height, const std::string& outputPath) {
    if (width <= 0 || height <= 0) return false;
    std::vector<uint8_t> raw(static_cast<size_t>(width) * static_cast<size_t>(height) * 4u);
    std::vector<uint8_t> flipped(raw.size());
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadBuffer(GL_BACK);
    glReadPixels(0, 0, width, height, GL_RGBA, GL_UNSIGNED_BYTE, raw.data());

    const size_t rowBytes = static_cast<size_t>(width) * 4u;
    for (int y = 0; y < height; ++y) {
        std::copy_n(raw.data() + static_cast<size_t>(height - 1 - y) * rowBytes,
                    rowBytes,
                    flipped.data() + static_cast<size_t>(y) * rowBytes);
    }
    return stbi_write_png(outputPath.c_str(), width, height, 4, flipped.data(), static_cast<int>(rowBytes)) != 0;
}

} // namespace unt
