#version 330 core

in vec3 v_WorldPos;
in vec2 v_UV;
in mat3 v_TBN;
in vec4 v_LightSpacePos;
in float v_UserClipDist;
in vec4 v_ClipCoords;

out vec4 FragColor;

// Material PBR / Blinn-Phong
uniform sampler2D u_BaseColorTex;
uniform sampler2D u_NormalTex;
uniform sampler2D u_MetalRoughTex;
uniform sampler2D u_ShadowMap;

uniform vec4  u_BaseColorFactor;
uniform float u_MetallicFactor;
uniform float u_RoughnessFactor;
uniform float u_NormalScale;
uniform bool  u_HasNormalMap;
uniform bool  u_HasMetalRoughMap;
uniform vec3  u_TintHighlight;

// Cámara y entorno
uniform vec3  u_CamPos;
uniform vec3  u_AmbientSky;
uniform vec3  u_AmbientGround;
uniform float u_GlobalFogDensity;
uniform vec3  u_GlobalFogColor;
uniform bool  u_HighlightClipZone;

// Luz direccional + sombras
uniform vec3  u_SunDir;
uniform vec3  u_SunColor;
uniform float u_SunIntensity;
uniform bool  u_ShadowsEnabled;
uniform float u_ShadowBias;

// Luces puntuales (emergencia / fuego) con atenuación física
struct PointLightGL {
    vec3  pos;
    vec3  color;
    float intensity;
    float kc;
    float kl;
    float kq;
};
uniform int          u_NumPointLights;
uniform PointLightGL u_PointLights[16];

// Luces focales (spotlights de emergencia / linterna de brigadista)
struct SpotLightGL {
    vec3  pos;
    vec3  dir;
    vec3  color;
    float intensity;
    float innerCos;
    float outerCos;
    float kc;
    float kl;
    float kq;
};
uniform int         u_NumSpotLights;
uniform SpotLightGL u_SpotLights[8];

// Esferas volumétricas de humo/fuego (pérdida óptica real por ley de Beer-Lambert)
uniform int   u_NumSmokeZones;
uniform vec4  u_SmokeZonePosRad[8]; // xyz = centro, w = radio
uniform float u_SmokeZoneExt[8];    // coeficiente de extinción

float computeShadowFactor(vec4 lightSpacePos, vec3 N, vec3 L) {
    if (!u_ShadowsEnabled) return 0.0;
    vec3 projCoords = lightSpacePos.xyz / max(lightSpacePos.w, 0.0001);
    projCoords = projCoords * 0.5 + 0.5;
    if (projCoords.z > 1.0 || projCoords.x < 0.0 || projCoords.x > 1.0 || projCoords.y < 0.0 || projCoords.y > 1.0) {
        return 0.0;
    }
    float slopeBias = max(u_ShadowBias * (1.0 - dot(N, L)), u_ShadowBias * 0.35);
    float currentDepth = projCoords.z;
    vec2 texelSize = 1.0 / vec2(textureSize(u_ShadowMap, 0));
    float shadow = 0.0;
    for (int x = -1; x <= 1; ++x) {
        for (int y = -1; y <= 1; ++y) {
            float pcfDepth = texture(u_ShadowMap, projCoords.xy + vec2(x, y) * texelSize).r;
            shadow += (currentDepth - slopeBias > pcfDepth) ? 1.0 : 0.0;
        }
    }
    return shadow / 9.0;
}

vec3 evalBlinnPhongPBR(vec3 L, vec3 V, vec3 N, vec3 radiance, vec3 diffuseAlbedo, vec3 F0, float shininess, float specStrength) {
    float NdotL = max(dot(N, L), 0.0);
    if (NdotL <= 0.0) return vec3(0.0);
    vec3 H = normalize(L + V);
    float NdotH = max(dot(N, H), 0.0);
    float VdotH = max(dot(V, H), 0.0);
    vec3 F = F0 + (1.0 - F0) * pow(1.0 - VdotH, 5.0);
    // Normalización energética de Blinn-Phong
    float specNorm = (shininess + 8.0) / 25.1327412;
    vec3 spec = F * pow(NdotH, shininess) * specNorm * specStrength;
    vec3 diff = diffuseAlbedo * (1.0 - F * 0.5) / 3.14159265;
    return (diff + spec) * radiance * NdotL;
}

float segmentSphereOpticalDepth(vec3 rayStart, vec3 rayEnd, vec3 center, float radius, float sigmaExt) {
    vec3 d = rayEnd - rayStart;
    float segLen = length(d);
    if (segLen < 0.001 || radius <= 0.01) return 0.0;
    vec3 dir = d / segLen;
    vec3 oc = rayStart - center;
    float b = dot(oc, dir);
    float c = dot(oc, oc) - radius * radius;
    float disc = b * b - c;
    if (disc <= 0.0) return 0.0;
    float s = sqrt(disc);
    float t0 = max(0.0, -b - s);
    float t1 = min(segLen, -b + s);
    if (t1 <= t0) return 0.0;
    return (t1 - t0) * sigmaExt;
}

vec3 acesToneMap(vec3 x) {
    const float a = 2.51;
    const float b = 0.03;
    const float c = 2.43;
    const float d = 0.59;
    const float e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
}

void main() {
    vec4 baseSample = texture(u_BaseColorTex, v_UV);
    vec3 baseLinear = pow(max(baseSample.rgb, vec3(0.0)), vec3(2.2)) * u_BaseColorFactor.rgb;

    float roughness = u_RoughnessFactor;
    float metallic  = u_MetallicFactor;
    if (u_HasMetalRoughMap) {
        vec4 mr = texture(u_MetalRoughTex, v_UV);
        roughness = clamp(mr.g * u_RoughnessFactor, 0.05, 1.0);
        metallic  = clamp(mr.b * u_MetallicFactor, 0.0, 1.0);
    } else {
        roughness = clamp(roughness, 0.05, 1.0);
        metallic  = clamp(metallic, 0.0, 1.0);
    }

    vec3 N = normalize(v_TBN[2]);
    if (u_HasNormalMap) {
        vec3 nTex = texture(u_NormalTex, v_UV).xyz * 2.0 - 1.0;
        nTex.xy *= u_NormalScale;
        N = normalize(v_TBN * normalize(nTex));
    }
    if (!gl_FrontFacing) {
        N = -N;
    }

    vec3 V = normalize(u_CamPos - v_WorldPos);
    vec3 diffuseAlbedo = baseLinear * (1.0 - metallic * 0.88);
    vec3 F0 = mix(vec3(0.04), baseLinear, metallic);
    float shininess = mix(240.0, 8.0, roughness * roughness);
    float specStrength = mix(1.15, 0.22, roughness);

    // 1. Iluminación ambiental hemisférica + reflexión arquitectónica para superficies metálicas (barandas/roperos)
    float hemiMix = N.y * 0.5 + 0.5;
    vec3 hemiLight = mix(u_AmbientGround, u_AmbientSky, hemiMix);
    vec3 R = reflect(-V, N);
    float envElev = clamp(R.y * 0.5 + 0.5, 0.0, 1.0);
    vec3 envColor = mix(u_AmbientGround * 0.9, u_AmbientSky * 1.35, smoothstep(0.32, 0.78, envElev));
    vec3 color = diffuseAlbedo * hemiLight + F0 * envColor * metallic * (1.0 - roughness * 0.55);

    // 2. Luz direccional solar + PCF Shadow Mapping
    if (u_SunIntensity > 0.001) {
        vec3 Lsun = normalize(-u_SunDir);
        float shadow = computeShadowFactor(v_LightSpacePos, N, Lsun);
        vec3 sunRad = u_SunColor * u_SunIntensity * (1.0 - shadow * 0.78);
        color += evalBlinnPhongPBR(Lsun, V, N, sunRad, diffuseAlbedo, F0, shininess, specStrength);
    }

    // 3. Luces puntuales con atenuación cuadrática física
    for (int i = 0; i < u_NumPointLights; ++i) {
        vec3 toL = u_PointLights[i].pos - v_WorldPos;
        float dist = length(toL);
        vec3 L = toL / max(dist, 0.0001);
        float atten = 1.0 / (u_PointLights[i].kc + u_PointLights[i].kl * dist + u_PointLights[i].kq * dist * dist);
        vec3 rad = u_PointLights[i].color * (u_PointLights[i].intensity * atten);
        color += evalBlinnPhongPBR(L, V, N, rad, diffuseAlbedo, F0, shininess, specStrength);
    }

    // 4. Luces focales (spotlights) con cono suave interior/exterior + atenuación física
    for (int i = 0; i < u_NumSpotLights; ++i) {
        vec3 toL = u_SpotLights[i].pos - v_WorldPos;
        float dist = length(toL);
        vec3 L = toL / max(dist, 0.0001);
        float theta = dot(L, normalize(-u_SpotLights[i].dir));
        float eps = max(u_SpotLights[i].innerCos - u_SpotLights[i].outerCos, 0.001);
        float cone = clamp((theta - u_SpotLights[i].outerCos) / eps, 0.0, 1.0);
        if (cone > 0.001) {
            float atten = 1.0 / (u_SpotLights[i].kc + u_SpotLights[i].kl * dist + u_SpotLights[i].kq * dist * dist);
            vec3 rad = u_SpotLights[i].color * (u_SpotLights[i].intensity * cone * atten);
            color += evalBlinnPhongPBR(L, V, N, rad, diffuseAlbedo, F0, shininess, specStrength);
        }
    }

    // Resaltado de objeto seleccionado / estado de clipping para sustentación
    color += u_TintHighlight;
    if (u_HighlightClipZone) {
        vec3 ndc = v_ClipCoords.xyz / max(abs(v_ClipCoords.w), 0.0001);
        float border = max(max(abs(ndc.x), abs(ndc.y)), abs(ndc.z));
        if (border > 0.90) {
            color = mix(color, vec3(1.0, 0.15, 0.65), 0.65);
        }
        if (abs(v_UserClipDist) < 0.18) {
            color = mix(color, vec3(0.0, 1.0, 0.95), 0.80);
        }
    }

    // 5. Humo volumétrico localizado (Beer-Lambert) + niebla atmosférica global
    float viewDist = length(v_WorldPos - u_CamPos);
    float smokeTau = 0.0;
    for (int i = 0; i < u_NumSmokeZones; ++i) {
        smokeTau += segmentSphereOpticalDepth(u_CamPos, v_WorldPos, u_SmokeZonePosRad[i].xyz, u_SmokeZonePosRad[i].w * 1.85, u_SmokeZoneExt[i]);
    }
    if (smokeTau > 0.001) {
        float smokeTrans = exp(-smokeTau);
        vec3 smokeCol = vec3(0.16, 0.15, 0.15);
        color = mix(smokeCol, color, smokeTrans);
    }

    float fogFactor = exp(-pow(viewDist * u_GlobalFogDensity, 2.0));
    color = mix(u_GlobalFogColor, color, clamp(fogFactor, 0.0, 1.0));

    // Tone mapping ACES + corrección gamma sRGB
    vec3 mapped = acesToneMap(color * 0.96);
    mapped = pow(mapped, vec3(1.0 / 2.2));
    FragColor = vec4(mapped, 1.0);
}
