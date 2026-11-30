#version 330 core

layout(location = 0) in vec2 a_QuadPos; // [-1, 1]^2

uniform mat4  u_View;
uniform mat4  u_Proj;
uniform vec3  u_CenterWorld;
uniform vec2  u_BillboardSize;

out vec2 v_UV;

void main() {
    // Billboard esférico alineado a los ejes X/Y de la cámara
    vec3 camRight = vec3(u_View[0][0], u_View[1][0], u_View[2][0]);
    vec3 camUp    = vec3(0.0, 1.0, 0.0);
    vec3 worldPos = u_CenterWorld
                  + camRight * (a_QuadPos.x * u_BillboardSize.x * 0.5)
                  + camUp    * ((a_QuadPos.y * 0.5 + 0.5) * u_BillboardSize.y);
    v_UV = a_QuadPos * 0.5 + 0.5;
    gl_Position = u_Proj * u_View * vec4(worldPos, 1.0);
}
