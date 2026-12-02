#include "scene/gltf_asset.hpp"
#include "core/config_env.hpp"

#include "cgltf.h"
#ifdef UNT_HAS_ASSIMP
#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>
#include <assimp/scene.h>
#endif
#include <glm/gtc/type_ptr.hpp>
#include <nlohmann/json.hpp>
#include <stb/stb_image.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <unordered_set>

namespace fs = std::filesystem;

namespace unt {

// Los visemas generados para algunos rostros escaneados abren un lado de la boca bastante más que el otro
// (medido: Omar ×1.2-1.6, Abdías ×1.5-2.0, Eduardo ×0.7), lo que se ve como "boca chueca". Para cada visema se
// mide la apertura de cada lado (percentil 90 del desplazamiento, a lo largo del eje lateral de la boca obtenido por
// PCA) y el lado que se abre de más se reduce hasta igualar al otro, con transición suave en el centro.
// No requiere emparejar vértices espejo (las caras escaneadas no son simétricas).
static void equalizeVisemeSides(ModelGLTF& model) {
    if (model.meshes.empty() || model.meshes[0].primitives.empty()) return;
    MeshPrimitive& face = model.meshes[0].primitives[0];
    const size_t vc = face.vertices.size();
    if (!face.has_morph_targets || vc == 0 || face.morph_pos_deltas.size() < static_cast<size_t>(kNumMorphTargets) * vc) return;

    // Zona de labios (viseme_AA > 3 mm), su centro y su eje lateral (PCA en el plano XZ)
    glm::vec3 c(0.0f);
    size_t n = 0;
    for (size_t v = 0; v < vc; ++v) {
        if (glm::length(face.morph_pos_deltas[vc + v]) > 0.003f) { c += face.vertices[v].position; ++n; }
    }
    if (n < 20) return;
    c /= static_cast<float>(n);
    float sxx = 0.0f, sxz = 0.0f, szz = 0.0f;
    for (size_t v = 0; v < vc; ++v) {
        if (glm::length(face.morph_pos_deltas[vc + v]) <= 0.003f) continue;
        const glm::vec3 d = face.vertices[v].position - c;
        sxx += d.x * d.x; sxz += d.x * d.z; szz += d.z * d.z;
    }
    const float ang = 0.5f * std::atan2(2.0f * sxz, sxx - szz);
    const glm::vec3 lat(std::cos(ang), 0.0f, std::sin(ang));

    auto p90 = [](std::vector<float>& vals) {
        if (vals.empty()) return 0.0f;
        const size_t k = static_cast<size_t>(0.9f * static_cast<float>(vals.size() - 1));
        std::nth_element(vals.begin(), vals.begin() + static_cast<long>(k), vals.end());
        return vals[k];
    };
    for (int t = 1; t <= 7; ++t) { // 8 visemas sil..PP; el parpadeo (8) no se toca
        const size_t base = static_cast<size_t>(t) * vc;
        std::vector<float> left, right;
        for (size_t v = 0; v < vc; ++v) {
            const float m = glm::length(face.morph_pos_deltas[base + v]);
            if (m < 1e-4f) continue;
            const float s = glm::dot(face.vertices[v].position - c, lat);
            if (std::fabs(s) < 0.004f) continue;
            (s < 0.0f ? left : right).push_back(m);
        }
        const float pl = p90(left), pr = p90(right);
        if (pl < 1e-4f || pr < 1e-4f) continue;
        const float r = pl / pr;
        if (std::fabs(r - 1.0f) < 0.08f) continue; // ya está pareja
        // El lado que se abre de más se reduce hasta igualar al otro (el que se abre de menos no se exagera)
        const float gL = std::clamp(std::min(1.0f, 1.0f / r), 0.5f, 1.0f);
        const float gR = std::clamp(std::min(1.0f, r), 0.5f, 1.0f);
        for (size_t v = 0; v < vc; ++v) {
            glm::vec3& d = face.morph_pos_deltas[base + v];
            if (glm::length(d) < 1e-6f) continue;
            const float s = glm::dot(face.vertices[v].position - c, lat);
            const float w = glm::smoothstep(-0.008f, 0.008f, s); // 0 = lado izquierdo, 1 = derecho
            d *= glm::mix(gL, gR, w);
        }
    }
}

static void evalNodeHierarchyRecursive(ModelGLTF& m, int idx, const glm::mat4& parentMat) {
    SceneNode& n = m.nodes[idx];
    glm::mat4 localM(1.0f);
    if (n.has_matrix) {
        localM = n.local_matrix;
    } else {
        localM = glm::translate(glm::mat4(1.0f), n.translation) *
                 glm::mat4_cast(n.rotation) *
                 glm::scale(glm::mat4(1.0f), n.scale);
        n.local_matrix = localM;
    }
    n.world_matrix = parentMat * localM;

    if (n.mesh_index >= 0 && n.mesh_index < static_cast<int>(m.meshes.size())) {
        glm::vec3 bmin( 1e30f), bmax(-1e30f);
        for (const auto& prim : m.meshes[n.mesh_index].primitives) {
            const glm::vec3 corners[8] = {
                {prim.aabb_min.x, prim.aabb_min.y, prim.aabb_min.z},
                {prim.aabb_max.x, prim.aabb_min.y, prim.aabb_min.z},
                {prim.aabb_min.x, prim.aabb_max.y, prim.aabb_min.z},
                {prim.aabb_max.x, prim.aabb_max.y, prim.aabb_min.z},
                {prim.aabb_min.x, prim.aabb_min.y, prim.aabb_max.z},
                {prim.aabb_max.x, prim.aabb_min.y, prim.aabb_max.z},
                {prim.aabb_min.x, prim.aabb_max.y, prim.aabb_max.z},
                {prim.aabb_max.x, prim.aabb_max.y, prim.aabb_max.z}
            };
            for (const auto& c : corners) {
                glm::vec3 wc = glm::vec3(n.world_matrix * glm::vec4(c, 1.0f));
                bmin = glm::min(bmin, wc);
                bmax = glm::max(bmax, wc);
            }
        }
        n.world_aabb_min = bmin;
        n.world_aabb_max = bmax;
    }
    for (int ch : n.children) {
        evalNodeHierarchyRecursive(m, ch, n.world_matrix);
    }
}

void ModelGLTF::recomputeWorldTransforms() {
    for (int r : root_nodes) {
        evalNodeHierarchyRecursive(*this, r, glm::mat4(1.0f));
    }
    glm::vec3 gmin( 1e30f), gmax(-1e30f);
    bool anyMesh = false;
    for (const auto& n : nodes) {
        if (n.mesh_index >= 0 && n.mesh_index < static_cast<int>(meshes.size()) && !meshes[n.mesh_index].primitives.empty()) {
            gmin = glm::min(gmin, n.world_aabb_min);
            gmax = glm::max(gmax, n.world_aabb_max);
            anyMesh = true;
        }
    }
    if (anyMesh && gmin.x <= gmax.x) {
        local_aabb_min = gmin;
        local_aabb_max = gmax;
    }
}

void CampusWorldAssets::computeTangents(MeshPrimitive& prim) {
    const size_t vCount = prim.vertices.size();
    if (vCount == 0 || prim.indices.size() < 3) return;

    std::vector<glm::vec3> tan1(vCount, glm::vec3(0.0f));
    std::vector<glm::vec3> tan2(vCount, glm::vec3(0.0f));

    for (size_t i = 0; i + 2 < prim.indices.size(); i += 3) {
        uint32_t i0 = prim.indices[i + 0];
        uint32_t i1 = prim.indices[i + 1];
        uint32_t i2 = prim.indices[i + 2];
        if (i0 >= vCount || i1 >= vCount || i2 >= vCount) continue;

        const glm::vec3& p0 = prim.vertices[i0].position;
        const glm::vec3& p1 = prim.vertices[i1].position;
        const glm::vec3& p2 = prim.vertices[i2].position;

        const glm::vec2& w0 = prim.vertices[i0].uv;
        const glm::vec2& w1 = prim.vertices[i1].uv;
        const glm::vec2& w2 = prim.vertices[i2].uv;

        glm::vec3 e1 = p1 - p0;
        glm::vec3 e2 = p2 - p0;
        glm::vec2 d1 = w1 - w0;
        glm::vec2 d2 = w2 - w0;

        float denom = d1.x * d2.y - d2.x * d1.y;
        if (std::fabs(denom) > 1e-8f) {
            float r = 1.0f / denom;
            glm::vec3 sdir = (e1 * d2.y - e2 * d1.y) * r;
            glm::vec3 tdir = (e2 * d1.x - e1 * d2.x) * r;
            tan1[i0] += sdir; tan1[i1] += sdir; tan1[i2] += sdir;
            tan2[i0] += tdir; tan2[i1] += tdir; tan2[i2] += tdir;
        }
    }

    for (size_t v = 0; v < vCount; ++v) {
        const glm::vec3& n = prim.vertices[v].normal;
        const glm::vec3& t = tan1[v];
        glm::vec3 orthoT = t - n * glm::dot(n, t);
        float len = glm::length(orthoT);
        if (len > 1e-6f) {
            orthoT /= len;
            float handed = (glm::dot(glm::cross(n, t), tan2[v]) < 0.0f) ? -1.0f : 1.0f;
            prim.vertices[v].tangent = glm::vec4(orthoT, handed);
        } else {
            // Base ortonormal de respaldo cuando UV es degenerado
            glm::vec3 up = (std::fabs(n.y) < 0.99f) ? glm::vec3(0.0f, 1.0f, 0.0f) : glm::vec3(1.0f, 0.0f, 0.0f);
            glm::vec3 fallbackT = glm::normalize(glm::cross(up, n));
            prim.vertices[v].tangent = glm::vec4(fallbackT, 1.0f);
        }
    }
}

bool CampusWorldAssets::loadGLB(const std::string& path, ModelGLTF& outModel, bool decodeImages, std::string* errOut) {
    outModel = ModelGLTF{};
    outModel.source_path = path;

    cgltf_options options = {};
    cgltf_data* data = nullptr;
    cgltf_result res = cgltf_parse_file(&options, path.c_str(), &data);
    if (res != cgltf_result_success || !data) {
        if (errOut) *errOut = "cgltf_parse_file fallo en: " + path;
        return false;
    }
    res = cgltf_load_buffers(&options, data, path.c_str());
    if (res != cgltf_result_success) {
        cgltf_free(data);
        if (errOut) *errOut = "cgltf_load_buffers fallo en: " + path;
        return false;
    }

    auto imageIndexOf = [&](const cgltf_texture* tex) -> int {
        if (!tex || !tex->image) return -1;
        return static_cast<int>(tex->image - data->images);
    };

    // Marcar qué imágenes son sRGB (baseColor) vs lineales (normal / metallicRoughness)
    std::unordered_set<int> srgbImages;
    for (cgltf_size i = 0; i < data->materials_count; ++i) {
        const cgltf_material& gm = data->materials[i];
        if (gm.has_pbr_metallic_roughness) {
            int bcImg = imageIndexOf(gm.pbr_metallic_roughness.base_color_texture.texture);
            if (bcImg >= 0) srgbImages.insert(bcImg);
        }
    }

    // 1. Imágenes embebidas / externas
    stbi_set_flip_vertically_on_load(0); // glTF 2.0 UV (0,0) = esquina superior izquierda
    outModel.textures.resize(data->images_count);
    for (cgltf_size i = 0; i < data->images_count; ++i) {
        const cgltf_image& img = data->images[i];
        TextureCPU& dst = outModel.textures[i];
        dst.name = img.name ? img.name : ("tex_" + std::to_string(i));
        dst.is_srgb = (srgbImages.count(static_cast<int>(i)) > 0);
        if (!decodeImages) continue;

        if (img.buffer_view && img.buffer_view->buffer && img.buffer_view->buffer->data) {
            const uint8_t* bytes = static_cast<const uint8_t*>(img.buffer_view->buffer->data) + img.buffer_view->offset;
            int w = 0, h = 0, ch = 0;
            uint8_t* decoded = stbi_load_from_memory(bytes, static_cast<int>(img.buffer_view->size), &w, &h, &ch, 4);
            if (decoded) {
                dst.width = w;
                dst.height = h;
                dst.channels = 4;
                dst.pixels.assign(decoded, decoded + static_cast<size_t>(w) * static_cast<size_t>(h) * 4u);
                stbi_image_free(decoded);
            }
        } else if (img.uri) {
            fs::path imgPath = fs::u8path(path).parent_path() / fs::u8path(img.uri);
            std::string imgPathUtf8 = ConfigLoader::pathToUtf8(imgPath.generic_string());
            int w = 0, h = 0, ch = 0;
            uint8_t* decoded = stbi_load(imgPathUtf8.c_str(), &w, &h, &ch, 4);
            if (decoded) {
                dst.width = w;
                dst.height = h;
                dst.channels = 4;
                dst.pixels.assign(decoded, decoded + static_cast<size_t>(w) * static_cast<size_t>(h) * 4u);
                stbi_image_free(decoded);
            }
        }
    }

    // 2. Materiales PBR
    outModel.materials.resize(data->materials_count);
    for (cgltf_size i = 0; i < data->materials_count; ++i) {
        const cgltf_material& gm = data->materials[i];
        MaterialPBR& mat = outModel.materials[i];
        mat.name = gm.name ? gm.name : ("mat_" + std::to_string(i));
        mat.double_sided = (gm.double_sided != 0);
        if (gm.has_pbr_metallic_roughness) {
            const auto& pbr = gm.pbr_metallic_roughness;
            mat.base_color_factor = glm::make_vec4(pbr.base_color_factor);
            mat.metallic_factor   = pbr.metallic_factor;
            mat.roughness_factor  = pbr.roughness_factor;
            mat.base_color_tex    = imageIndexOf(pbr.base_color_texture.texture);
            mat.metal_rough_tex   = imageIndexOf(pbr.metallic_roughness_texture.texture);
        }
        if (gm.normal_texture.texture) {
            mat.normal_tex   = imageIndexOf(gm.normal_texture.texture);
            mat.normal_scale = (gm.normal_texture.scale > 0.0f) ? gm.normal_texture.scale : 1.0f;
        }
    }

    // 3. Mallas, primitivas, atributos de skinning y los 9 Morph Targets reales
    outModel.meshes.resize(data->meshes_count);
    for (cgltf_size mi = 0; mi < data->meshes_count; ++mi) {
        const cgltf_mesh& gm = data->meshes[mi];
        MeshAsset& dstMesh = outModel.meshes[mi];
        dstMesh.name = gm.name ? gm.name : ("mesh_" + std::to_string(mi));
        for (cgltf_size ti = 0; ti < gm.target_names_count; ++ti) {
            dstMesh.morph_target_names.push_back(gm.target_names[ti] ? gm.target_names[ti] : "");
        }

        dstMesh.primitives.resize(gm.primitives_count);
        for (cgltf_size pi = 0; pi < gm.primitives_count; ++pi) {
            const cgltf_primitive& gp = gm.primitives[pi];
            MeshPrimitive& prim = dstMesh.primitives[pi];
            prim.name = dstMesh.name + "_prim" + std::to_string(pi);
            if (gp.material) {
                prim.material_index = static_cast<int>(gp.material - data->materials);
            }

            const cgltf_accessor* posAcc = nullptr;
            const cgltf_accessor* nrmAcc = nullptr;
            const cgltf_accessor* uvAcc  = nullptr;
            const cgltf_accessor* tanAcc = nullptr;
            const cgltf_accessor* jntAcc = nullptr;
            const cgltf_accessor* wgtAcc = nullptr;

            for (cgltf_size ai = 0; ai < gp.attributes_count; ++ai) {
                const cgltf_attribute& attr = gp.attributes[ai];
                if (attr.type == cgltf_attribute_type_position) posAcc = attr.data;
                else if (attr.type == cgltf_attribute_type_normal && attr.index == 0) nrmAcc = attr.data;
                else if (attr.type == cgltf_attribute_type_texcoord && attr.index == 0) uvAcc = attr.data;
                else if (attr.type == cgltf_attribute_type_tangent && attr.index == 0) tanAcc = attr.data;
                else if (attr.type == cgltf_attribute_type_joints && attr.index == 0) jntAcc = attr.data;
                else if (attr.type == cgltf_attribute_type_weights && attr.index == 0) wgtAcc = attr.data;
            }
            if (!posAcc) continue;

            const size_t vCount = posAcc->count;
            prim.vertices.resize(vCount);
            prim.aabb_min = glm::vec3( 1e30f);
            prim.aabb_max = glm::vec3(-1e30f);

            for (size_t v = 0; v < vCount; ++v) {
                Vertex3D& vert = prim.vertices[v];
                float tmp[4] = {0.0f, 0.0f, 0.0f, 1.0f};
                cgltf_accessor_read_float(posAcc, v, tmp, 3);
                vert.position = glm::vec3(tmp[0], tmp[1], tmp[2]);
                prim.aabb_min = glm::min(prim.aabb_min, vert.position);
                prim.aabb_max = glm::max(prim.aabb_max, vert.position);

                if (nrmAcc) {
                    cgltf_accessor_read_float(nrmAcc, v, tmp, 3);
                    float nl = std::sqrt(tmp[0]*tmp[0] + tmp[1]*tmp[1] + tmp[2]*tmp[2]);
                    vert.normal = (nl > 1e-6f) ? glm::vec3(tmp[0]/nl, tmp[1]/nl, tmp[2]/nl) : glm::vec3(0.0f, 1.0f, 0.0f);
                }
                if (uvAcc) {
                    cgltf_accessor_read_float(uvAcc, v, tmp, 2);
                    vert.uv = glm::vec2(tmp[0], tmp[1]);
                }
                if (tanAcc) {
                    cgltf_accessor_read_float(tanAcc, v, tmp, 4);
                    vert.tangent = glm::vec4(tmp[0], tmp[1], tmp[2], tmp[3]);
                }
                if (jntAcc) {
                    cgltf_uint jtmp[4] = {0, 0, 0, 0};
                    cgltf_accessor_read_uint(jntAcc, v, jtmp, 4);
                    vert.joints = glm::ivec4(jtmp[0], jtmp[1], jtmp[2], jtmp[3]);
                }
                if (wgtAcc) {
                    cgltf_accessor_read_float(wgtAcc, v, tmp, 4);
                    vert.weights = glm::vec4(tmp[0], tmp[1], tmp[2], tmp[3]);
                }
            }

            if (gp.indices) {
                prim.indices.resize(gp.indices->count);
                for (size_t idx = 0; idx < gp.indices->count; ++idx) {
                    prim.indices[idx] = static_cast<uint32_t>(cgltf_accessor_read_index(gp.indices, idx));
                }
            } else {
                prim.indices.resize(vCount);
                for (size_t idx = 0; idx < vCount; ++idx) prim.indices[idx] = static_cast<uint32_t>(idx);
            }

            if (!tanAcc) {
                computeTangents(prim);
            }

            // Morph targets (9 canales: viseme_sil..eyeBlink)
            if (gp.targets_count > 0) {
                const size_t numT = std::min<size_t>(gp.targets_count, kNumMorphTargets);
                prim.has_morph_targets = true;
                prim.morph_pos_deltas.assign(static_cast<size_t>(kNumMorphTargets) * vCount, glm::vec3(0.0f));
                for (size_t t = 0; t < numT; ++t) {
                    const cgltf_morph_target& mt = gp.targets[t];
                    for (cgltf_size ai = 0; ai < mt.attributes_count; ++ai) {
                        if (mt.attributes[ai].type == cgltf_attribute_type_position && mt.attributes[ai].data) {
                            const cgltf_accessor* dAcc = mt.attributes[ai].data;
                            const size_t cnt = std::min<size_t>(dAcc->count, vCount);
                            // cgltf_accessor_read_float() devuelve 0 sin escribir nada si el accessor es
                            // "sparse" (así exporta Blender los visemas de la cara: solo guarda los vértices
                            // que se mueven). cgltf_accessor_unpack_floats() sí aplica los valores sparse.
                            // Se reserva el accessor completo: la pasada sparse escribe por índice sin acotar.
                            std::vector<float> unpacked(static_cast<size_t>(dAcc->count) * 3, 0.0f);
                            cgltf_accessor_unpack_floats(dAcc, unpacked.data(), unpacked.size());
                            for (size_t v = 0; v < cnt; ++v) {
                                prim.morph_pos_deltas[t * vCount + v] =
                                    glm::vec3(unpacked[v * 3 + 0], unpacked[v * 3 + 1], unpacked[v * 3 + 2]);
                            }
                        }
                    }
                }
            }

            outModel.total_vertices += prim.vertices.size();
            outModel.total_triangles += prim.indices.size() / 3;
        }
    }

    // 4. Jerarquía de nodos
    outModel.nodes.resize(data->nodes_count);
    for (cgltf_size ni = 0; ni < data->nodes_count; ++ni) {
        const cgltf_node& gn = data->nodes[ni];
        SceneNode& sn = outModel.nodes[ni];
        sn.index = static_cast<int>(ni);
        sn.name = gn.name ? gn.name : ("node_" + std::to_string(ni));
        if (gn.parent) sn.parent_index = static_cast<int>(gn.parent - data->nodes);
        if (gn.mesh) sn.mesh_index = static_cast<int>(gn.mesh - data->meshes);
        if (gn.skin) sn.skin_index = static_cast<int>(gn.skin - data->skins);

        for (cgltf_size ci = 0; ci < gn.children_count; ++ci) {
            sn.children.push_back(static_cast<int>(gn.children[ci] - data->nodes));
        }
        if (gn.has_matrix) {
            sn.has_matrix = true;
            sn.local_matrix = glm::make_mat4(gn.matrix);
        } else {
            if (gn.has_translation) sn.translation = glm::make_vec3(gn.translation);
            if (gn.has_rotation)    sn.rotation = glm::quat(gn.rotation[3], gn.rotation[0], gn.rotation[1], gn.rotation[2]);
            if (gn.has_scale)       sn.scale = glm::make_vec3(gn.scale);
        }
    }

    if (data->scene) {
        for (cgltf_size i = 0; i < data->scene->nodes_count; ++i) {
            outModel.root_nodes.push_back(static_cast<int>(data->scene->nodes[i] - data->nodes));
        }
    } else {
        for (int i = 0; i < static_cast<int>(outModel.nodes.size()); ++i) {
            if (outModel.nodes[i].parent_index < 0) outModel.root_nodes.push_back(i);
        }
    }

    // 5. Skins (27 articulaciones + inverseBindMatrices)
    outModel.skins.resize(data->skins_count);
    for (cgltf_size si = 0; si < data->skins_count; ++si) {
        const cgltf_skin& gs = data->skins[si];
        SkinData& sk = outModel.skins[si];
        sk.name = gs.name ? gs.name : ("skin_" + std::to_string(si));
        sk.joint_node_indices.resize(gs.joints_count);
        sk.inverse_bind_matrices.assign(gs.joints_count, glm::mat4(1.0f));
        for (cgltf_size j = 0; j < gs.joints_count; ++j) {
            sk.joint_node_indices[j] = static_cast<int>(gs.joints[j] - data->nodes);
            if (gs.inverse_bind_matrices) {
                float m16[16];
                cgltf_accessor_read_float(gs.inverse_bind_matrices, j, m16, 16);
                sk.inverse_bind_matrices[j] = glm::make_mat4(m16);
            }
        }
    }

    // 6. Clips de animación esquelética (01_Idle, 02_Walk, 03_Turn, 04_React)
    outModel.animations.resize(data->animations_count);
    for (cgltf_size ai = 0; ai < data->animations_count; ++ai) {
        const cgltf_animation& ga = data->animations[ai];
        AnimationClip& clip = outModel.animations[ai];
        clip.name = ga.name ? ga.name : ("anim_" + std::to_string(ai));
        float maxT = 0.0f;

        for (cgltf_size ci = 0; ci < ga.channels_count; ++ci) {
            const cgltf_animation_channel& gc = ga.channels[ci];
            if (!gc.target_node || !gc.sampler || !gc.sampler->input || !gc.sampler->output) continue;
            if (gc.target_path != cgltf_animation_path_type_translation &&
                gc.target_path != cgltf_animation_path_type_rotation &&
                gc.target_path != cgltf_animation_path_type_scale) {
                continue;
            }
            AnimChannel ch;
            ch.target_node = static_cast<int>(gc.target_node - data->nodes);
            if (gc.target_path == cgltf_animation_path_type_translation) ch.path = AnimTargetPath::Translation;
            else if (gc.target_path == cgltf_animation_path_type_rotation) ch.path = AnimTargetPath::Rotation;
            else ch.path = AnimTargetPath::Scale;

            const size_t kCount = gc.sampler->input->count;
            ch.times.resize(kCount);
            ch.values.resize(kCount);
            for (size_t k = 0; k < kCount; ++k) {
                float t = 0.0f;
                cgltf_accessor_read_float(gc.sampler->input, k, &t, 1);
                ch.times[k] = t;
                maxT = std::max(maxT, t);

                float v[4] = {0.0f, 0.0f, 0.0f, 1.0f};
                size_t numComp = (ch.path == AnimTargetPath::Rotation) ? 4 : 3;
                cgltf_accessor_read_float(gc.sampler->output, k, v, numComp);
                ch.values[k] = glm::vec4(v[0], v[1], v[2], v[3]);
            }
            clip.channels.push_back(std::move(ch));
        }
        clip.duration = (maxT > 0.001f) ? maxT : 1.0f;
    }

    outModel.recomputeWorldTransforms();
    cgltf_free(data);
    return true;
}

bool CampusWorldAssets::loadAll(const std::string& workspaceRoot, bool loadTextures, std::string* errOut) {
    ConfigLoader::ensureUtf8Locale();
    fs::path ws = fs::u8path(workspaceRoot);
    fs::path layoutPath = ws / "escenarios_finales" / "campus_conectado" / "layout_instancias_y_colisiones.json";
    std::error_code ec;
    if (!fs::exists(layoutPath, ec)) {
        if (errOut) *errOut = "No existe layout JSON: " + ConfigLoader::pathToUtf8(layoutPath.generic_string());
        return false;
    }

    nlohmann::json j;
    {
        std::ifstream in(layoutPath);
        in >> j;
    }

    // 1. Escenario principal conectado (campus_3_pisos.glb)
    std::string campusRel = j.value("connected_campus_glb", "escenarios_finales/campus_conectado/campus_3_pisos.glb");
    if (!loadGLB(ConfigLoader::pathToUtf8((ws / fs::u8path(campusRel)).generic_string()), campus_model, loadTextures, errOut)) {
        return false;
    }

    // 2. Obstáculos cerrados no ingresables (Oficina administrativa Piso 2 y roperos)
    closed_obstacles.clear();
    if (j.contains("closed_obstacles_no_entry")) {
        for (const auto& ob : j["closed_obstacles_no_entry"]) {
            ClosedObstacleAABB box;
            box.name  = ob.value("name", "ObstaculoCerrado");
            box.floor = ob.value("floor", 2);
            auto bmin = ob["gltf_yup_aabb_min"];
            auto bmax = ob["gltf_yup_aabb_max"];
            box.aabb_min = glm::vec3(bmin[0].get<float>(), bmin[1].get<float>(), bmin[2].get<float>());
            box.aabb_max = glm::vec3(bmax[0].get<float>(), bmax[1].get<float>(), bmax[2].get<float>());
            closed_obstacles.push_back(box);
        }
    }

    // 3. Rutas reales de las 3 escaleras
    auto parseVecList = [&](const char* key, std::vector<glm::vec3>& dst) {
        dst.clear();
        if (!j.contains(key)) return;
        for (const auto& pt : j[key]) {
            dst.emplace_back(pt[0].get<float>(), pt[1].get<float>(), pt[2].get<float>());
        }
    };
    parseVecList("evacuation_route_3_to_1_lado_b_gltf_yup", route_stair_lado_b);
    parseVecList("evacuation_route_central_stair_gltf_yup", route_stair_central);
    parseVecList("evacuation_route_lado_a_west_stair_gltf_yup", route_stair_lado_a);

    // 4. Prop instanciado: 204 pupitres universitarios con matrices column-major reales
    std::string propRel = j["instanced_prop"].value("prop_glb", "props_finales/pupitre_universitario/pupitre_universitario.glb");
    if (!loadGLB(ConfigLoader::pathToUtf8((ws / fs::u8path(propRel)).generic_string()), desk_prop_model, loadTextures, errOut)) {
        return false;
    }
    desk_instances.clear();
    for (const auto& inst : j["instanced_prop"]["instances"]) {
        DeskInstance d;
        d.floor           = inst.value("floor", 1);
        d.classroom_index = inst.value("classroom_index", 1);
        d.yaw_deg         = inst.value("yaw_deg_gltf", 0.0f);
        auto xyz          = inst["gltf_yup_xyz"];
        d.position        = glm::vec3(xyz[0].get<float>(), xyz[1].get<float>(), xyz[2].get<float>());
        float m16[16];
        const auto& matArr = inst["mat4_col_major"];
        for (int k = 0; k < 16; ++k) m16[k] = matArr[k].get<float>();
        d.model_matrix = glm::make_mat4(m16);
        d.inv_model    = glm::inverse(d.model_matrix);
        desk_instances.push_back(d);
    }

    // 5. Los 5 avatares digitalizados del equipo (>20 huesos, 4 clips, 9 morph targets c/u)
    avatar_spawns.clear();
    avatar_models.clear();
    for (const auto& sp : j["recommended_avatar_spawns"]) {
        AvatarSpawnSpec spec;
        spec.name         = sp.value("name", "Avatar");
        spec.floor        = sp.value("floor", 1);
        spec.zone         = sp.value("zone", "Pasillo");
        spec.glb_rel_path = sp.value("glb", "");
        spec.yaw_deg      = sp.value("yaw_deg_bl", 0.0f);
        auto xyz          = sp["gltf_yup_xyz"];
        spec.position     = glm::vec3(xyz[0].get<float>(), xyz[1].get<float>(), xyz[2].get<float>());

        ModelGLTF avModel;
        if (!loadGLB(ConfigLoader::pathToUtf8((ws / fs::u8path(spec.glb_rel_path)).generic_string()), avModel, loadTextures, errOut)) {
            return false;
        }
        equalizeVisemeSides(avModel); // boca pareja en ambos lados al hablar
        avatar_spawns.push_back(spec);
        avatar_models.push_back(std::move(avModel));
    }

    return true;
}

bool CampusWorldAssets::loadExternalMeshAssimp(const std::string& path, ModelGLTF& outModel, std::string* errOut) {
    ConfigLoader::ensureUtf8Locale();
    outModel = ModelGLTF{};
    outModel.source_path = path;

    std::error_code ec;
    fs::path fp = fs::u8path(path);
    if (!fs::exists(fp, ec) || !fs::is_regular_file(fp, ec)) {
        if (errOut) *errOut = "Archivo externo no encontrado: " + path;
        return false;
    }

    std::string ext = fp.extension().generic_string();
    for (char& c : ext) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    if (ext == ".glb" || ext == ".gltf") {
        if (!loadGLB(ConfigLoader::pathToUtf8(fp.generic_string()), outModel, true, errOut)) return false;
        outModel.recomputeWorldTransforms();
        return true;
    }

    auto normalizeOutOfScaleMesh = [](MeshAsset& ma) {
        glm::vec3 bmin( 1e30f), bmax(-1e30f);
        for (const auto& pr : ma.primitives) {
            if (!pr.vertices.empty()) {
                bmin = glm::min(bmin, pr.aabb_min);
                bmax = glm::max(bmax, pr.aabb_max);
            }
        }
        if (bmin.x > bmax.x) return;
        glm::vec3 extVec = bmax - bmin;
        float maxExt = std::max({extVec.x, extVec.y, extVec.z});
        glm::vec3 center = 0.5f * (bmin + bmax);
        const bool needsScale   = (maxExt > 8.0f || (maxExt > 1e-5f && maxExt < 0.08f));
        const bool needsRecenter= needsScale || (std::fabs(bmin.y) > 2.5f) || (glm::length(glm::vec2(center.x, center.z)) > 4.0f);
        if (!needsScale && !needsRecenter) return;

        const float s = needsScale ? (1.80f / std::max(maxExt, 1e-5f)) : 1.0f;
        for (auto& pr : ma.primitives) {
            pr.aabb_min = glm::vec3( 1e30f);
            pr.aabb_max = glm::vec3(-1e30f);
            for (auto& v : pr.vertices) {
                v.position.x = (v.position.x - center.x) * s;
                v.position.z = (v.position.z - center.z) * s;
                v.position.y = (v.position.y - bmin.y)   * s;
                pr.aabb_min = glm::min(pr.aabb_min, v.position);
                pr.aabb_max = glm::max(pr.aabb_max, v.position);
            }
        }
    };

#ifdef UNT_HAS_ASSIMP
    {
        std::ifstream binIn(fp, std::ios::binary);
        if (binIn.is_open()) {
            std::vector<uint8_t> rawBytes((std::istreambuf_iterator<char>(binIn)), std::istreambuf_iterator<char>());
            if (!rawBytes.empty()) {
                Assimp::Importer importer;
                const unsigned int flags =
                    aiProcess_Triangulate |
                    aiProcess_GenSmoothNormals |
                    aiProcess_CalcTangentSpace |
                    aiProcess_JoinIdenticalVertices;
                std::string hint = (!ext.empty() && ext[0] == '.') ? ext.substr(1) : ext;
                const aiScene* scene = importer.ReadFileFromMemory(rawBytes.data(), rawBytes.size(), flags, hint.c_str());
                if (scene && scene->mNumMeshes > 0 && !(scene->mFlags & AI_SCENE_FLAGS_INCOMPLETE)) {
                    MaterialPBR defMat;
                    defMat.name              = "AssimpImportedSafetyMat";
                    defMat.base_color_factor = glm::vec4(0.92f, 0.44f, 0.12f, 1.0f);
                    defMat.roughness_factor  = 0.62f;
                    defMat.metallic_factor   = 0.08f;
                    outModel.materials.push_back(defMat);

                    MeshAsset dstMesh;
                    dstMesh.name = fp.stem().generic_string();

                    auto aiMatToGlm = [](const aiMatrix4x4& m) -> glm::mat4 {
                        return glm::mat4(
                            m.a1, m.b1, m.c1, m.d1,
                            m.a2, m.b2, m.c2, m.d2,
                            m.a3, m.b3, m.c3, m.d3,
                            m.a4, m.b4, m.c4, m.d4);
                    };

                    auto appendTransformedAiMesh = [&](unsigned int mi, const glm::mat4& worldM) {
                        if (mi >= scene->mNumMeshes) return;
                        const aiMesh* am = scene->mMeshes[mi];
                        if (!am || am->mNumVertices == 0 || am->mNumFaces == 0) return;
                        MeshPrimitive prim;
                        prim.name = dstMesh.name + "_sub" + std::to_string(dstMesh.primitives.size());
                        prim.material_index = 0;
                        prim.vertices.resize(am->mNumVertices);
                        prim.aabb_min = glm::vec3( 1e30f);
                        prim.aabb_max = glm::vec3(-1e30f);

                        glm::mat3 linM(worldM);
                        float detLin = glm::determinant(linM);
                        glm::mat3 nrmM = (std::fabs(detLin) > 1e-10f) ? glm::transpose(glm::inverse(linM)) : glm::mat3(1.0f);

                        for (unsigned int v = 0; v < am->mNumVertices; ++v) {
                            Vertex3D& dv = prim.vertices[v];
                            glm::vec3 rawP(am->mVertices[v].x, am->mVertices[v].y, am->mVertices[v].z);
                            dv.position   = glm::vec3(worldM * glm::vec4(rawP, 1.0f));
                            prim.aabb_min = glm::min(prim.aabb_min, dv.position);
                            prim.aabb_max = glm::max(prim.aabb_max, dv.position);
                            if (am->HasNormals()) {
                                glm::vec3 n = nrmM * glm::vec3(am->mNormals[v].x, am->mNormals[v].y, am->mNormals[v].z);
                                float nl = glm::length(n);
                                dv.normal = (nl > 1e-6f) ? (n / nl) : glm::vec3(0.0f, 1.0f, 0.0f);
                            }
                            if (am->HasTextureCoords(0)) {
                                dv.uv = glm::vec2(am->mTextureCoords[0][v].x, am->mTextureCoords[0][v].y);
                            }
                            if (am->HasTangentsAndBitangents()) {
                                glm::vec3 t = nrmM * glm::vec3(am->mTangents[v].x, am->mTangents[v].y, am->mTangents[v].z);
                                float tl = glm::length(t);
                                dv.tangent = glm::vec4((tl > 1e-6f) ? (t / tl) : glm::vec3(1.0f, 0.0f, 0.0f), 1.0f);
                            }
                        }
                        for (unsigned int f = 0; f < am->mNumFaces; ++f) {
                            const aiFace& face = am->mFaces[f];
                            if (face.mNumIndices == 3) {
                                if (detLin < 0.0f) {
                                    prim.indices.push_back(face.mIndices[0]);
                                    prim.indices.push_back(face.mIndices[2]);
                                    prim.indices.push_back(face.mIndices[1]);
                                } else {
                                    prim.indices.push_back(face.mIndices[0]);
                                    prim.indices.push_back(face.mIndices[1]);
                                    prim.indices.push_back(face.mIndices[2]);
                                }
                            }
                        }
                        if (!am->HasTangentsAndBitangents()) {
                            computeTangents(prim);
                        }
                        if (!prim.indices.empty()) {
                            outModel.total_vertices  += prim.vertices.size();
                            outModel.total_triangles += prim.indices.size() / 3;
                            dstMesh.primitives.push_back(std::move(prim));
                        }
                    };

                    // Recorrer jerarquía completa de aiNode acumulando transformaciones padre->hijo (esencial en .FBX multi-nodo)
                    auto traverseAiNodes = [&](auto& self, const aiNode* node, const glm::mat4& parentM) -> void {
                        if (!node) return;
                        glm::mat4 curM = parentM * aiMatToGlm(node->mTransformation);
                        for (unsigned int k = 0; k < node->mNumMeshes; ++k) {
                            appendTransformedAiMesh(node->mMeshes[k], curM);
                        }
                        for (unsigned int c = 0; c < node->mNumChildren; ++c) {
                            self(self, node->mChildren[c], curM);
                        }
                    };

                    if (scene->mRootNode) {
                        traverseAiNodes(traverseAiNodes, scene->mRootNode, glm::mat4(1.0f));
                    }
                    if (dstMesh.primitives.empty()) {
                        for (unsigned int mi = 0; mi < scene->mNumMeshes; ++mi) {
                            appendTransformedAiMesh(mi, glm::mat4(1.0f));
                        }
                    }

                    if (!dstMesh.primitives.empty()) {
                        normalizeOutOfScaleMesh(dstMesh);
                        outModel.meshes.push_back(std::move(dstMesh));
                        SceneNode rootN;
                        rootN.index      = 0;
                        rootN.name       = fp.stem().generic_string();
                        rootN.mesh_index = 0;
                        outModel.nodes.push_back(rootN);
                        outModel.root_nodes.push_back(0);
                        outModel.recomputeWorldTransforms();
                        return true;
                    }
                }
            }
        }
    }
#endif

    // Respaldo limpio nativo Wavefront .OBJ (triangulación fan de polígonos v/vt/vn)
    if (ext == ".obj") {
        std::ifstream in(fp);
        if (!in.is_open()) {
            if (errOut) *errOut = "No se pudo abrir archivo OBJ: " + path;
            return false;
        }
        std::vector<glm::vec3> posList;
        std::vector<glm::vec2> uvList;
        std::vector<glm::vec3> nrmList;
        MeshPrimitive prim;
        prim.name = fp.stem().generic_string() + "_obj";
        prim.material_index = 0;
        prim.aabb_min = glm::vec3( 1e30f);
        prim.aabb_max = glm::vec3(-1e30f);

        std::string line;
        while (std::getline(in, line)) {
            if (line.empty() || line[0] == '#') continue;
            std::istringstream iss(line);
            std::string tag;
            iss >> tag;
            if (tag == "v") {
                glm::vec3 p(0.0f); iss >> p.x >> p.y >> p.z;
                posList.push_back(p);
            } else if (tag == "vt") {
                glm::vec2 uv(0.0f); iss >> uv.x >> uv.y;
                uvList.push_back(uv);
            } else if (tag == "vn") {
                glm::vec3 n(0.0f, 1.0f, 0.0f); iss >> n.x >> n.y >> n.z;
                nrmList.push_back(n);
            } else if (tag == "f") {
                std::vector<uint32_t> faceVerts;
                std::string tok;
                while (iss >> tok) {
                    int vi = 0, ti = 0, ni = 0;
                    size_t s1 = tok.find('/');
                    if (s1 == std::string::npos) {
                        vi = std::stoi(tok);
                    } else {
                        vi = std::stoi(tok.substr(0, s1));
                        size_t s2 = tok.find('/', s1 + 1);
                        if (s2 == std::string::npos) {
                            if (s1 + 1 < tok.size()) ti = std::stoi(tok.substr(s1 + 1));
                        } else {
                            if (s2 > s1 + 1) ti = std::stoi(tok.substr(s1 + 1, s2 - s1 - 1));
                            if (s2 + 1 < tok.size()) ni = std::stoi(tok.substr(s2 + 1));
                        }
                    }
                    if (vi < 0) vi = static_cast<int>(posList.size()) + 1 + vi;
                    if (ti < 0) ti = static_cast<int>(uvList.size()) + 1 + ti;
                    if (ni < 0) ni = static_cast<int>(nrmList.size()) + 1 + ni;
                    if (vi <= 0 || vi > static_cast<int>(posList.size())) continue;

                    Vertex3D vx;
                    vx.position = posList[vi - 1];
                    prim.aabb_min = glm::min(prim.aabb_min, vx.position);
                    prim.aabb_max = glm::max(prim.aabb_max, vx.position);
                    if (ti > 0 && ti <= static_cast<int>(uvList.size())) vx.uv = uvList[ti - 1];
                    if (ni > 0 && ni <= static_cast<int>(nrmList.size())) vx.normal = glm::normalize(nrmList[ni - 1]);
                    uint32_t newIdx = static_cast<uint32_t>(prim.vertices.size());
                    prim.vertices.push_back(vx);
                    faceVerts.push_back(newIdx);
                }
                for (size_t k = 1; k + 1 < faceVerts.size(); ++k) {
                    prim.indices.push_back(faceVerts[0]);
                    prim.indices.push_back(faceVerts[k]);
                    prim.indices.push_back(faceVerts[k + 1]);
                }
            }
        }

        if (!prim.indices.empty()) {
            computeTangents(prim);
            MaterialPBR defMat;
            defMat.name              = "OBJImportedSafetyMat";
            defMat.base_color_factor = glm::vec4(0.92f, 0.44f, 0.12f, 1.0f);
            defMat.roughness_factor  = 0.62f;
            outModel.materials.push_back(defMat);

            MeshAsset ma;
            ma.name = fp.stem().generic_string();
            outModel.total_vertices  = prim.vertices.size();
            outModel.total_triangles = prim.indices.size() / 3;
            ma.primitives.push_back(std::move(prim));
            normalizeOutOfScaleMesh(ma);
            outModel.meshes.push_back(std::move(ma));

            SceneNode rn;
            rn.index = 0; rn.name = fp.stem().generic_string(); rn.mesh_index = 0;
            outModel.nodes.push_back(rn);
            outModel.root_nodes.push_back(0);
            outModel.recomputeWorldTransforms();
            return true;
        }
    }

    if (errOut) *errOut = "Formato no soportado o malla vacía en: " + path;
    return false;
}

int CampusWorldAssets::importExternalProp(const std::string& path, std::string* errOut) {
    ModelGLTF m;
    if (!loadExternalMeshAssimp(path, m, errOut)) {
        return -1;
    }
    imported_props.push_back(std::move(m));
    return static_cast<int>(imported_props.size()) - 1;
}

} // namespace unt
