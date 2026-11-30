#pragma once

#include "core/types.hpp"
#include "scene/gltf_asset.hpp"
#include <array>
#include <vector>

namespace unt {

struct NodeSRT {
    glm::vec3 translation = glm::vec3(0.0f);
    glm::quat rotation    = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
    glm::vec3 scale       = glm::vec3(1.0f);
};

class AvatarAnimator {
public:
    void bindModel(const ModelGLTF* model);

    // Cambia suavemente entre 01_Idle, 02_Walk, 03_Turn y 04_React con crossfade real
    void requestClip(AnimClipId clip, float crossfadeDurationSec = 0.22f);
    AnimClipId currentClip() const { return current_clip_; }

    void update(float dt, float speedFactor = 1.0f);

    // Velocidad de avance para la que está hecho el clip 02_Walk a ritmo 1.0 (m/s), medida al cargar
    // con la velocidad del pie apoyado. Sirve para ajustar el ritmo del paso a la velocidad real (sin patinar).
    float walkNaturalSpeedMps() const { return walk_natural_speed_mps_; }
    bool  walkClipWasReversed() const { return walk_reversed_; }

    // Matrices finales M_joint = GlobalJointTransform * InverseBindMatrix (27 huesos)
    const std::vector<glm::mat4>& jointMatrices() const { return joint_matrices_; }

    // Posición local de la cabeza (para cámara de seguimiento y fuente OpenAL 3D de voz)
    glm::vec3 headLocalPosition() const { return head_local_pos_; }

    // Extrae los 27 huesos/articulaciones animadas en espacio local del avatar para visualización 3D en vivo
    void extractSkeletonLocalLines(std::vector<std::pair<glm::vec3, glm::vec3>>& outBones,
                                   std::vector<glm::vec3>& outJoints) const;

private:
    const ModelGLTF*       model_         = nullptr;
    AnimClipId             current_clip_  = AnimClipId::Idle;
    AnimClipId             prev_clip_     = AnimClipId::Idle;
    float                  current_time_  = 0.0f;
    float                  prev_time_     = 0.0f;
    float                  blend_alpha_   = 1.0f;
    float                  blend_duration_= 0.22f;

    std::vector<NodeSRT>   base_pose_;
    std::vector<NodeSRT>   pose_a_;
    std::vector<NodeSRT>   pose_b_;
    std::vector<glm::mat4> global_nodes_;
    std::vector<glm::mat4> joint_matrices_;
    int                    head_node_idx_ = -1;
    glm::vec3              head_local_pos_= glm::vec3(0.0f, 1.55f, 0.0f);
    float                  walk_natural_speed_mps_ = 0.0f;
    bool                   walk_reversed_ = false;  // clip de caminar grabado hacia atrás -> se reproduce invertido

    float estimateWalkNaturalSpeed();
    void sampleClipPose(int clipIdx, float timeSec, std::vector<NodeSRT>& outPose) const;
    void computeHierarchyRecursive(int nodeIdx, const glm::mat4& parentMat, const std::vector<NodeSRT>& pose);
};

} // namespace unt
