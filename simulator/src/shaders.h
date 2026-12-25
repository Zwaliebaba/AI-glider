// HLSL source, compiled when the program starts.
#pragma once

inline constexpr char kShaders[] = R"(
cbuffer Frame : register(b0) {
    row_major float4x4 view_projection;
    float4 eye;       // w: tangent of half the vertical field of view
    float4 right;     // w: aspect ratio
    float4 up;        // w: seconds
    float4 forward;
};
cbuffer Object : register(b1) {
    row_major float4x4 model;
    uint material;
};
Texture2D<float> font : register(t0);
SamplerState point_sampler : register(s0);

static const float3 sun = normalize(float3(0.45, 0.75, -0.40));
static const float3 haze = float3(0.70, 0.80, 0.90);

float hash(float2 p) {
    p = frac(p * float2(0.1031, 0.1030));
    p += dot(p, p.yx + 33.33);
    return frac((p.x + p.y) * p.x);
}
float noise(float2 p) {
    float2 i = floor(p), f = frac(p);
    f = f * f * (3 - 2 * f);
    return lerp(lerp(hash(i), hash(i + float2(1, 0)), f.x),
                lerp(hash(i + float2(0, 1)), hash(i + float2(1, 1)), f.x), f.y);
}

struct MeshVertex {
    float4 position : SV_Position;
    float3 world : WORLD;
    float3 normal : NORMAL;
    float4 color : COLOR;
};

MeshVertex mesh_vertex(float3 position : POSITION, float3 normal : NORMAL, float4 color : COLOR) {
    MeshVertex o;
    float4 world = mul(float4(position, 1), model);
    if (material == 2) {  // flatten onto the grass along the sunlight
        world.xyz -= sun * (world.y / sun.y);
        world.y = 0.01;
    }
    o.world = world.xyz;
    o.position = mul(world, view_projection);
    o.normal = mul(float4(normal, 0), model).xyz;
    o.color = color;
    return o;
}

float3 grass(float3 world) {
    float2 p = world.xz;
    float width = length(fwidth(p));
    float detail = saturate(1 - width * 1.5);
    float3 color = lerp(float3(0.20, 0.36, 0.12), float3(0.33, 0.45, 0.17), noise(p * 0.02));
    // Farm fields in different greens.
    float2 field = floor((p + 40 * noise(p * 0.004)) / float2(90, 140));
    color = lerp(color, float3(0.42, 0.44, 0.18) * (0.7 + 0.5 * hash(field + 7)), 0.55 * hash(field));
    color *= 1 + detail * 0.35 * (noise(p * 3.0) - 0.5);
    color *= 1 + 0.25 * (noise(p * 0.35) - 0.5);
    // Mown strip with stripes, and a landing circle of 5 m around the pilot.
    float edge = max(width, 0.05);
    float strip = saturate((9 - abs(p.x)) / edge) * saturate((70 - abs(p.y - 20)) / edge);
    float stripes = 0.92 + 0.16 * step(0.5, frac(p.x / 6));
    color = lerp(color, float3(0.38, 0.55, 0.22) * stripes, strip);
    float ring = saturate((0.12 + width - abs(length(p) - 5)) / edge);
    return lerp(color, float3(0.92, 0.92, 0.88), ring * 0.8);
}

float4 mesh_pixel(MeshVertex i) : SV_Target {
    float3 to_eye = eye.xyz - i.world;
    float3 color;
    if (material == 0) {
        float3 n = normalize(i.normal);
        if (dot(n, to_eye) < 0) n = -n;
        color = i.color.rgb * i.color.rgb * (0.38 + 0.25 * n.y + 0.85 * saturate(dot(n, sun)));
    } else {
        color = grass(i.world);
        color *= color * 1.7 + 0.35;
        if (material == 2) color *= 0.45;
    }
    float fog = 1 - exp(-length(to_eye) / 1400);
    color = lerp(color, haze * haze, fog);
    return float4(sqrt(saturate(color)), 1);
}

struct SkyVertex {
    float4 position : SV_Position;
    float3 ray : RAY;
};
SkyVertex sky_vertex(uint id : SV_VertexID) {
    float2 p = float2(id == 1 ? 3 : -1, id == 2 ? 3 : -1);
    SkyVertex o;
    o.position = float4(p, 0, 1);  // depth 0 is infinitely far away
    o.ray = forward.xyz + right.xyz * p.x * eye.w * right.w + up.xyz * p.y * eye.w;
    return o;
}
float4 sky_pixel(SkyVertex i) : SV_Target {
    float3 ray = normalize(i.ray);
    float height = saturate(ray.y);
    float3 color = lerp(haze, float3(0.25, 0.48, 0.80), pow(height, 0.55));
    if (ray.y > 0.01) {
        float2 p = ray.xz / (ray.y + 0.12) * 1.6 + up.w * 0.004;
        float cloud = noise(p) * 0.5 + noise(p * 2.1) * 0.28 + noise(p * 4.3) * 0.15 + noise(p * 9) * 0.07;
        color = lerp(color, float3(1, 1, 1), smoothstep(0.52, 0.80, cloud) * saturate(ray.y * 5) * 0.85);
    }
    color += pow(saturate(dot(ray, sun)), 600) + 0.12 * pow(saturate(dot(ray, sun)), 12);
    return float4(saturate(color), 1);
}

struct HudVertex {
    float4 position : SV_Position;
    float2 uv : TEXCOORD;
    float4 color : COLOR;
};
HudVertex hud_vertex(float2 position : POSITION, float2 uv : TEXCOORD, float4 color : COLOR) {
    HudVertex o;
    o.position = float4(position, 0, 1);
    o.uv = uv;
    o.color = color;
    return o;
}
float4 hud_pixel(HudVertex i) : SV_Target {
    return float4(i.color.rgb, i.color.a * font.Sample(point_sampler, i.uv));
}
)";
