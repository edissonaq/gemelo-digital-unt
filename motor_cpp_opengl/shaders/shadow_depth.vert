#version 330 core

layout(location = 0) in vec3  a_Pos;
layout(location = 4) in ivec4 a_Joints;
layout(location = 5) in vec4  a_Weights;
layout(location = 6) in vec4  a_InstCol0;
layout(location = 7) in vec4  a_InstCol1;
layout(location = 8) in vec4  a_InstCol2;
layout(location = 9) in vec4  a_InstCol3;

uniform mat4 u_Model;
uniform mat4 u_LightSpaceMat;
uniform bool u_UseInstancing;
uniform bool u_UseSkinning;
uniform mat4 u_JointMatrices[64];

void main() {
    vec3 localPos = a_Pos;
    if (u_UseSkinning) {
        float wSum = a_Weights.x + a_Weights.y + a_Weights.z + a_Weights.w;
        vec4 w = (wSum > 0.0001) ? (a_Weights / wSum) : vec4(1.0, 0.0, 0.0, 0.0);
        mat4 skinMat =
            w.x * u_JointMatrices[clamp(a_Joints.x, 0, 63)] +
            w.y * u_JointMatrices[clamp(a_Joints.y, 0, 63)] +
            w.z * u_JointMatrices[clamp(a_Joints.z, 0, 63)] +
            w.w * u_JointMatrices[clamp(a_Joints.w, 0, 63)];
        localPos = (skinMat * vec4(localPos, 1.0)).xyz;
    }
    mat4 M = u_UseInstancing ? mat4(a_InstCol0, a_InstCol1, a_InstCol2, a_InstCol3) : u_Model;
    gl_Position = u_LightSpaceMat * M * vec4(localPos, 1.0);
}
