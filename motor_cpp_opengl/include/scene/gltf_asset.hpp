#pragma once

#include "core/types.hpp"
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace unt {

struct Vertex3D {
    glm::vec3 position = glm::vec3(0.0f);
    glm::vec3 normal   = glm::vec3(0.0f, 1.0f, 0.0f);
    glm::vec2 uv       = glm::vec2(0.0f);
    glm::vec4 tangent  = glm::vec4(1.0f, 0.0f, 0.0f, 1.0f); // xyz = tangente, w = handedness (+1/-1)
    glm::ivec4 joints  = glm::ivec4(0);
    glm::vec4 weights  = glm::vec4(1.0f, 0.0f, 0.0f, 0.0f);
};

struct TextureCPU {
    std::string          name;
    int                  width    = 0;
    int                  height   = 0;
    int                  channels = 4;
    bool                 is_srgb  = true;
    std::vector<uint8_t> pixels;
    uint32_t             gl_id    = 0;
};

struct MaterialPBR {
    std::string name             = "DefaultMat";
    glm::vec4   base_color_factor= glm::vec4(1.0f);
    float       metallic_factor  = 0.0f;
    float       roughness_factor = 0.8f;
    float       normal_scale     = 1.0f;
    bool        double_sided     = true;
    int         base_color_tex   = -1;
    int         normal_tex       = -1;
    int         metal_rough_tex  = -1;
};

struct MeshPrimitive {
    std::string           name;
    int                   material_index = -1;
    std::vector<Vertex3D> vertices;
    std::vector<uint32_t> indices;
    glm::vec3             aabb_min       = glm::vec3( 1e30f);
    glm::vec3             aabb_max       = glm::vec3(-1e30f);

    // 9 Morph Targets opcionales (viseme_sil..eyeBlink), tamaño = 9 * vertices.size()
    bool                   has_morph_targets = false;
    std::vector<glm::vec3> morph_pos_deltas;

    // Handles GPU OpenGL 3.3 Core
    uint32_t vao              = 0;
    uint32_t vbo              = 0;
    uint32_t ebo              = 0;
    uint32_t instance_vbo     = 0; // Usado por pupitre_universitario (glDrawElementsInstanced)
    uint32_t morph_tbo_buf    = 0; // GL_TEXTURE_BUFFER con deltas RGB32F en GPU
    uint32_t morph_tbo_tex    = 0;
};

struct MeshAsset {
    std::string                name;
    std::vector<MeshPrimitive> primitives;
    std::vector<std::string>   morph_target_names;
};

struct SceneNode {
    int              index        = 0;
    std::string      name;
    int              parent_index = -1;
    std::vector<int> children;
    int              mesh_index   = -1;
    int              skin_index   = -1;

    glm::vec3        translation  = glm::vec3(0.0f);
    glm::quat        rotation     = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
    glm::vec3        scale        = glm::vec3(1.0f);
    bool             has_matrix   = false;
    glm::mat4        local_matrix = glm::mat4(1.0f);
    glm::mat4        world_matrix = glm::mat4(1.0f);

    glm::vec3        world_aabb_min = glm::vec3(0.0f);
    glm::vec3        world_aabb_max = glm::vec3(0.0f);
};

struct SkinData {
    std::string            name;
    std::vector<int>       joint_node_indices;
    std::vector<glm::mat4> inverse_bind_matrices;
};

enum class AnimTargetPath : int {
    Translation = 0,
    Rotation    = 1,
    Scale       = 2
};

struct AnimChannel {
    int                   target_node = -1;
    AnimTargetPath        path        = AnimTargetPath::Translation;
    std::vector<float>    times;
    std::vector<glm::vec4> values;    // vec3 en xyz para T/S; quat (x,y,z,w) para Rotation
};

struct AnimationClip {
    std::string              name;
    float                    duration = 1.0f;
    std::vector<AnimChannel> channels;
};

struct ModelGLTF {
    std::string                 source_path;
    std::vector<TextureCPU>     textures;
    std::vector<MaterialPBR>    materials;
    std::vector<MeshAsset>      meshes;
    std::vector<SceneNode>      nodes;
    std::vector<int>            root_nodes;
    std::vector<SkinData>       skins;
    std::vector<AnimationClip>  animations;
    size_t                      total_triangles = 0;
    size_t                      total_vertices  = 0;
    glm::vec3                   local_aabb_min  = glm::vec3(-0.5f, 0.0f, -0.5f);
    glm::vec3                   local_aabb_max  = glm::vec3( 0.5f, 1.0f,  0.5f);

    void recomputeWorldTransforms();
};

struct DeskInstance {
    int       floor           = 1;
    int       classroom_index = 1;
    glm::vec3 position        = glm::vec3(0.0f);
    float     yaw_deg         = 0.0f;
    glm::mat4 model_matrix    = glm::mat4(1.0f);
    glm::mat4 inv_model       = glm::mat4(1.0f);
};

struct ClosedObstacleAABB {
    std::string name;
    int         floor    = 1;
    glm::vec3   aabb_min = glm::vec3(0.0f);
    glm::vec3   aabb_max = glm::vec3(0.0f);
};

struct AvatarSpawnSpec {
    std::string name;
    int         floor    = 1;
    std::string zone;
    std::string glb_rel_path;
    glm::vec3   position = glm::vec3(0.0f);
    float       yaw_deg  = 0.0f;
};

struct CampusWorldAssets {
    ModelGLTF                       campus_model;
    ModelGLTF                       desk_prop_model;
    std::vector<ModelGLTF>          avatar_models;      // 5 integrantes: Omar, Abdias, Daniel, Eduardo, Jhordan
    std::vector<ModelGLTF>          imported_props;     // Modelos externos .obj/.fbx/.glb importados en vivo (Assimp)
    std::vector<DeskInstance>       desk_instances;     // 204 pupitres con mat4_col_major
    std::vector<ClosedObstacleAABB> closed_obstacles;
    std::vector<AvatarSpawnSpec>    avatar_spawns;

    std::vector<glm::vec3>          route_stair_lado_b;
    std::vector<glm::vec3>          route_stair_central;
    std::vector<glm::vec3>          route_stair_lado_a;

    bool loadAll(const std::string& workspaceRoot, bool loadTextures = true, std::string* errOut = nullptr);
    int  importExternalProp(const std::string& path, std::string* errOut = nullptr);
    static bool loadGLB(const std::string& path, ModelGLTF& outModel, bool decodeImages = true, std::string* errOut = nullptr);
    static bool loadExternalMeshAssimp(const std::string& path, ModelGLTF& outModel, std::string* errOut = nullptr);
    static void computeTangents(MeshPrimitive& prim);
};

} // namespace unt
