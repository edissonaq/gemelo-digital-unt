#version 330 core

in vec2 v_UV;
out vec4 FragColor;

uniform float u_Time;
uniform float u_Seed;
uniform bool  u_IsSmokeLayer;

float hash21(vec2 p) {
    p = fract(p * vec2(123.34, 456.21));
    p += dot(p, p + 45.32);
    return fract(p.x * p.y);
}

float noise2D(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    return mix(mix(hash21(i + vec2(0.0, 0.0)), hash21(i + vec2(1.0, 0.0)), u.x),
               mix(hash21(i + vec2(0.0, 1.0)), hash21(i + vec2(1.0, 1.0)), u.x), u.y);
}

float fbm(vec2 p) {
    float v = 0.0;
    float amp = 0.5;
    for (int i = 0; i < 4; ++i) {
        v += amp * noise2D(p);
        p *= 2.03;
        amp *= 0.5;
    }
    return v;
}

void main() {
    vec2 uv = v_UV;
    float dx = abs(uv.x - 0.5) * 2.0;

    if (!u_IsSmokeLayer) {
        // Lenguas de fuego animadas mediante FBM ascendente en GLSL (con caída radial suave a 0 en bordes del quad)
        vec2 q = vec2(uv.x * 3.4 + u_Seed, uv.y * 2.8 - u_Time * 3.1);
        float n = fbm(q) * 0.85 + 0.25 * noise2D(q * 2.7 - vec2(0.0, u_Time * 4.5));
        float shape = (1.0 - uv.y) * (1.0 - pow(max(dx, 0.0001), 1.45));
        float borderFade = smoothstep(1.0, 0.65, dx) * smoothstep(1.0, 0.76, uv.y) * smoothstep(0.0, 0.12, uv.y);
        float intensity = clamp(shape * 1.55 + (n - 0.45) * 0.82 * borderFade, 0.0, 1.0);
        float alpha = smoothstep(0.18, 0.55, intensity) * borderFade;
        if (alpha < 0.015) discard;
        vec3 colCore  = vec3(1.0, 0.96, 0.68);
        vec3 colMid   = vec3(1.0, 0.45, 0.06);
        vec3 colOuter = vec3(0.55, 0.06, 0.01);
        vec3 fireCol = mix(colOuter, colMid, smoothstep(0.2, 0.6, intensity));
        fireCol = mix(fireCol, colCore, smoothstep(0.62, 0.92, intensity));
        FragColor = vec4(fireCol, alpha * 0.92);
    } else {
        // Columna de humo denso ascendente libre de bordes rectangulares
        vec2 q = vec2(uv.x * 2.4 + u_Seed * 1.7 + sin(u_Time * 0.8 + uv.y * 3.0) * 0.18,
                      uv.y * 2.2 - u_Time * 0.95);
        float n = fbm(q);
        float radial = 1.0 - smoothstep(0.12, 0.92, length(vec2((uv.x - 0.5) * 2.0, (uv.y - 0.50) * 1.90)));
        float edgeMask = smoothstep(1.0, 0.72, dx) * smoothstep(1.0, 0.78, uv.y) * smoothstep(0.0, 0.10, uv.y);
        float alpha = clamp(radial * n * 1.35 * edgeMask, 0.0, 0.70);
        if (alpha < 0.015) discard;
        vec3 smokeCol = mix(vec3(0.09, 0.09, 0.10), vec3(0.28, 0.26, 0.25), n);
        FragColor = vec4(smokeCol, alpha);
    }
}
