#include "animation/animator.hpp"

#include <algorithm>
#include <cmath>

namespace unt {

void AvatarAnimator::bindModel(const ModelGLTF* model) {
    model_ = model;
    if (!model_) return;

    const size_t nCount = model_->nodes.size();
    base_pose_.resize(nCount);
    pose_a_.resize(nCount);
    pose_b_.resize(nCount);
    global_nodes_.assign(nCount, glm::mat4(1.0f));

    head_node_idx_ = -1;
    for (size_t i = 0; i < nCount; ++i) {
        base_pose_[i].translation = model_->nodes[i].translation;
        base_pose_[i].rotation    = model_->nodes[i].rotation;
        base_pose_[i].scale       = model_->nodes[i].scale;
        if (model_->nodes[i].name == "head") {
            head_node_idx_ = static_cast<int>(i);
        }
    }

    size_t jCount = (!model_->skins.empty()) ? model_->skins[0].joint_node_indices.size() : 1;
    joint_matrices_.assign(std::max<size_t>(jCount, 1), glm::mat4(1.0f));

    // Medir el paso del clip 02_Walk: velocidad natural y si está grabado hacia atrás
    walk_reversed_ = false;
    const float walkV = estimateWalkNaturalSpeed();
    walk_reversed_          = (walkV < -0.05f);
    walk_natural_speed_mps_ = std::fabs(walkV);

    current_clip_ = AnimClipId::Idle;
    prev_clip_    = AnimClipId::Idle;
    current_time_ = 0.0f;
    prev_time_    = 0.0f;
    blend_alpha_  = 1.0f;
    update(0.0f, 1.0f);
}

// Cinemática directa del clip 02_Walk en 64 muestras. Para cada pie se separa el ciclo en la fase en que va
// hacia atrás (-Z) y la fase en que va hacia adelante; la fase de APOYO es la de menor altura media.
// Velocidad natural = recorrido del pie en el apoyo / duración del apoyo (lo que avanza el cuerpo sin patinar).
// Signo: + si el apoyo va hacia atrás (clip correcto), - si el clip está grabado caminando hacia atrás.
float AvatarAnimator::estimateWalkNaturalSpeed() {
    const int walkIdx = static_cast<int>(AnimClipId::Walk);
    if (!model_ || static_cast<int>(model_->animations.size()) <= walkIdx) return 0.0f;
    int feet[2] = {-1, -1};
    for (size_t i = 0; i < model_->nodes.size(); ++i) {
        if (model_->nodes[i].name == "foot_l") feet[0] = static_cast<int>(i);
        else if (model_->nodes[i].name == "foot_r") feet[1] = static_cast<int>(i);
    }
    if (feet[0] < 0 || feet[1] < 0) return 0.0f;

    const float dur = model_->animations[walkIdx].duration;
    constexpr int kS = 64;
    const float step = dur / static_cast<float>(kS);
    std::vector<NodeSRT> pose;
    std::vector<glm::vec3> pos[2];
    for (int s = 0; s < kS; ++s) {
        sampleClipPose(walkIdx, step * static_cast<float>(s), pose);
        for (int r : model_->root_nodes) computeHierarchyRecursive(r, glm::mat4(1.0f), pose);
        for (int f = 0; f < 2; ++f) pos[f].push_back(glm::vec3(global_nodes_[feet[f]][3]));
    }
    float total = 0.0f;
    for (int f = 0; f < 2; ++f) {
        float dzB = 0.0f, hB = 0.0f, dzF = 0.0f, hF = 0.0f;
        int   nB = 0, nF = 0;
        for (int s = 0; s < kS; ++s) {
            const glm::vec3& a = pos[f][s];
            const glm::vec3& b = pos[f][(s + 1) % kS];
            const float dz = b.z - a.z, hm = 0.5f * (a.y + b.y);
            if (dz < 0.0f) { dzB += dz; hB += hm; ++nB; }
            else if (dz > 0.0f) { dzF += dz; hF += hm; ++nF; }
        }
        if (nB == 0 || nF == 0) return 0.0f;
        const bool stanceIsBackward = (hB / nB) <= (hF / nF);
        total += stanceIsBackward ? (-dzB / (nB * step)) : (-dzF / (nF * step));
    }
    return 0.5f * total;
}

void AvatarAnimator::requestClip(AnimClipId clip, float crossfadeDurationSec) {
    if (clip == current_clip_) return;
    prev_clip_      = current_clip_;
    prev_time_      = current_time_;
    current_clip_   = clip;
    current_time_   = 0.0f;
    blend_duration_ = std::max(0.02f, crossfadeDurationSec);
    blend_alpha_    = 0.0f;
}

void AvatarAnimator::sampleClipPose(int clipIdx, float timeSec, std::vector<NodeSRT>& outPose) const {
    outPose = base_pose_;
    if (!model_ || model_->animations.empty()) return;
    int safeIdx = std::clamp(clipIdx, 0, static_cast<int>(model_->animations.size()) - 1);
    const AnimationClip& clip = model_->animations[safeIdx];
    float t = (clip.duration > 1e-4f) ? std::fmod(std::max(0.0f, timeSec), clip.duration) : 0.0f;
    if (walk_reversed_ && safeIdx == static_cast<int>(AnimClipId::Walk)) t = clip.duration - t;

    for (const auto& ch : clip.channels) {
        if (ch.target_node < 0 || ch.target_node >= static_cast<int>(outPose.size()) || ch.times.empty()) continue;

        glm::vec4 interp = ch.values.front();
        if (ch.times.size() == 1 || t <= ch.times.front()) {
            interp = ch.values.front();
        } else if (t >= ch.times.back()) {
            interp = ch.values.back();
        } else {
            auto it = std::upper_bound(ch.times.begin(), ch.times.end(), t);
            size_t k1 = static_cast<size_t>(it - ch.times.begin());
            size_t k0 = k1 - 1;
            float dtKey = ch.times[k1] - ch.times[k0];
            float u = (dtKey > 1e-6f) ? ((t - ch.times[k0]) / dtKey) : 0.0f;

            if (ch.path == AnimTargetPath::Rotation) {
                glm::quat q0(ch.values[k0].w, ch.values[k0].x, ch.values[k0].y, ch.values[k0].z);
                glm::quat q1(ch.values[k1].w, ch.values[k1].x, ch.values[k1].y, ch.values[k1].z);
                glm::quat qs = glm::normalize(glm::slerp(q0, q1, u));
                interp = glm::vec4(qs.x, qs.y, qs.z, qs.w);
            } else {
                interp = glm::mix(ch.values[k0], ch.values[k1], u);
            }
        }

        if (ch.path == AnimTargetPath::Translation) {
            outPose[ch.target_node].translation = glm::vec3(interp);
        } else if (ch.path == AnimTargetPath::Rotation) {
            outPose[ch.target_node].rotation = glm::normalize(glm::quat(interp.w, interp.x, interp.y, interp.z));
        } else if (ch.path == AnimTargetPath::Scale) {
            outPose[ch.target_node].scale = glm::vec3(interp);
        }
    }
}

void AvatarAnimator::computeHierarchyRecursive(int nodeIdx, const glm::mat4& parentMat, const std::vector<NodeSRT>& pose) {
    const SceneNode& sn = model_->nodes[nodeIdx];
    glm::mat4 localM(1.0f);
    if (sn.has_matrix) {
        localM = sn.local_matrix;
    } else {
        const NodeSRT& srt = pose[nodeIdx];
        localM = glm::translate(glm::mat4(1.0f), srt.translation) *
                 glm::mat4_cast(srt.rotation) *
                 glm::scale(glm::mat4(1.0f), srt.scale);
    }
    global_nodes_[nodeIdx] = parentMat * localM;
    for (int ch : sn.children) {
        computeHierarchyRecursive(ch, global_nodes_[nodeIdx], pose);
    }
}

void AvatarAnimator::update(float dt, float speedFactor) {
    if (!model_ || model_->nodes.empty()) return;

    current_time_ += dt * speedFactor;
    prev_time_    += dt * speedFactor;
    if (blend_alpha_ < 1.0f) {
        blend_alpha_ = std::min(1.0f, blend_alpha_ + dt / blend_duration_);
    }

    sampleClipPose(static_cast<int>(current_clip_), current_time_, pose_b_);
    const std::vector<NodeSRT>* finalPose = &pose_b_;

    if (blend_alpha_ < 0.999f) {
        sampleClipPose(static_cast<int>(prev_clip_), prev_time_, pose_a_);
        for (size_t i = 0; i < pose_b_.size(); ++i) {
            pose_b_[i].translation = glm::mix(pose_a_[i].translation, pose_b_[i].translation, blend_alpha_);
            pose_b_[i].rotation    = glm::normalize(glm::slerp(pose_a_[i].rotation, pose_b_[i].rotation, blend_alpha_));
            pose_b_[i].scale       = glm::mix(pose_a_[i].scale, pose_b_[i].scale, blend_alpha_);
        }
    }

    for (int r : model_->root_nodes) {
        computeHierarchyRecursive(r, glm::mat4(1.0f), *finalPose);
    }

    if (head_node_idx_ >= 0 && head_node_idx_ < static_cast<int>(global_nodes_.size())) {
        head_local_pos_ = glm::vec3(global_nodes_[head_node_idx_][3]);
    }

    if (!model_->skins.empty()) {
        // Encontrar el nodo malla asociado a skin 0 para aplicar inverse(globalMeshMat) conforme a glTF 2.0
        glm::mat4 invMeshGlobal(1.0f);
        for (const auto& n : model_->nodes) {
            if (n.skin_index == 0) {
                invMeshGlobal = glm::inverse(global_nodes_[n.index]);
                break;
            }
        }
        const SkinData& skin = model_->skins[0];
        const size_t jCount = std::min<size_t>(skin.joint_node_indices.size(), kMaxSkinJoints);
        joint_matrices_.resize(jCount);
        for (size_t j = 0; j < jCount; ++j) {
            int jNode = skin.joint_node_indices[j];
            joint_matrices_[j] = invMeshGlobal * global_nodes_[jNode] * skin.inverse_bind_matrices[j];
        }
    }
}

void AvatarAnimator::extractSkeletonLocalLines(std::vector<std::pair<glm::vec3, glm::vec3>>& outBones,
                                               std::vector<glm::vec3>& outJoints) const {
    outBones.clear();
    outJoints.clear();
    if (!model_ || model_->skins.empty() || global_nodes_.size() != model_->nodes.size()) return;

    const SkinData& skin = model_->skins[0];
    std::vector<bool> isJoint(model_->nodes.size(), false);
    for (int jNode : skin.joint_node_indices) {
        if (jNode >= 0 && jNode < static_cast<int>(model_->nodes.size())) {
            isJoint[jNode] = true;
            outJoints.emplace_back(global_nodes_[jNode][3]);
        }
    }
    for (int jNode : skin.joint_node_indices) {
        if (jNode < 0 || jNode >= static_cast<int>(model_->nodes.size())) continue;
        int pNode = model_->nodes[jNode].parent_index;
        if (pNode >= 0 && pNode < static_cast<int>(model_->nodes.size()) && isJoint[pNode]) {
            outBones.emplace_back(glm::vec3(global_nodes_[pNode][3]), glm::vec3(global_nodes_[jNode][3]));
        }
    }
}

} // namespace unt
