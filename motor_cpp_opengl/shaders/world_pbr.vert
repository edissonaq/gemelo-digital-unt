#version 330 core

layout(location = 0) in vec3  a_Pos;
layout(location = 1) in vec3  a_Normal;
layout(location = 2) in vec2  a_UV;
layout(location = 3) in vec4  a_Tangent;
layout(location = 4) in ivec4 a_Joints;
layout(location = 5) in vec4  a_Weights;
layout(location = 6) in vec4  a_InstCol0;
layout(location = 7) in vec4  a_InstCol1;
layout(location = 8) in vec4  a_InstCol2;
layout(location = 9) in vec4  a_InstCol3;

uniform mat4 u_Model;
uniform mat4 u_View;
uniform mat4 u_Proj;
uniform mat4 u_LightSpaceMat;

uniform bool u_UseInstancing;
uniform bool u_UseSkinning;
uniform mat4 u_JointMatrices[64];

uniform bool          u_UseMorphTargets;
uniform samplerBuffer u_MorphBuffer;
uniform int           u_VertexCount;
uniform float         u_MorphWeights[9];

uniform bool u_EnableUserClip;
uniform vec4 u_UserClipPlane;

out vec3 v_WorldPos;
out vec2 v_UV;
out mat3 v_TBN;
out vec4 v_LightSpacePos;
out float v_UserClipDist;
out vec4 v_ClipCoords;

void main() {
    vec3 localPos = a_Pos;
    vec3 localNrm = a_Normal;
    vec3 localTan = a_Tangent.xyz;

    // 1. Deformación facial / labial en GPU (>=6 visemas + parpadeo sobre los 9 morph targets reales)
    if (u_UseMorphTargets && u_VertexCount > 0) {
        for (int k = 0; k < 9; ++k) {
            float w = u_MorphWeights[k];
            if (abs(w) > 0.0005) {
                vec3 delta = texelFetch(u_MorphBuffer, k * u_VertexCount + gl_VertexID).xyz;
                localPos += w * delta;
            }
        }
    }

    // 2. Linear Blend Skinning (LBS) en GPU para las 27 articulaciones óseas
    if (u_UseSkinning) {
        float wSum = a_Weights.x + a_Weights.y + a_Weights.z + a_Weights.w;
        vec4 w = (wSum > 0.0001) ? (a_Weights / wSum) : vec4(1.0, 0.0, 0.0, 0.0);
        mat4 skinMat =
            w.x * u_JointMatrices[clamp(a_Joints.x, 0, 63)] +
            w.y * u_JointMatrices[clamp(a_Joints.y, 0, 63)] +
            w.z * u_JointMatrices[clamp(a_Joints.z, 0, 63)] +
            w.w * u_JointMatrices[clamp(a_Joints.w, 0, 63)];
        localPos = (skinMat * vec4(localPos, 1.0)).xyz;
        mat3 skinRot = mat3(skinMat);
        localNrm = normalize(skinRot * localNrm);
        localTan = normalize(skinRot * localTan);
    }

    // 3. Selección entre modelo único o matriz por instancia GPU (204 pupitres)
    mat4 M = u_UseInstancing ? mat4(a_InstCol0, a_InstCol1, a_InstCol2, a_InstCol3) : u_Model;
    vec4 worldPos4 = M * vec4(localPos, 1.0);
    v_WorldPos = worldPos4.xyz;
    v_UV = a_UV;

    // 4. Construcción ortonormal del marco TBN (Gram-Schmidt) para Normal Mapping exacto
    mat3 normalMat = transpose(inverse(mat3(M)));
    vec3 N = normalize(normalMat * localNrm);
    vec3 T = normalize(normalMat * localTan);
    T = normalize(T - dot(T, N) * N);
    vec3 B = cross(N, T) * a_Tangent.w;
    v_TBN = mat3(T, B, N);

    v_LightSpacePos = u_LightSpaceMat * worldPos4;
    v_UserClipDist = dot(u_UserClipPlane, worldPos4);
    if (u_EnableUserClip) {
        gl_ClipDistance[0] = v_UserClipDist;
    } else {
        gl_ClipDistance[0] = 1.0;
    }

    vec4 clipPos = u_Proj * u_View * worldPos4;
    v_ClipCoords = clipPos;
    gl_Position = clipPos;
}
