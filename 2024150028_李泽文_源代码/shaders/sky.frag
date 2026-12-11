#version 330 core
// 程序化大气天穹着色器：模拟瑞利/米氏散射渐变、太阳光晕及随时间流动的多层积云。
in vec2 vNdc;
uniform vec3 uForward;
uniform vec3 uRight;
uniform vec3 uUp;
uniform vec3 uSun;
uniform vec2 uRayScale;
uniform float uEvening;
uniform float uTime;
out vec4 color;

float hash(vec2 p) {
    return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453123);
}

float noise(vec2 p) {
    vec2 i = floor(p), f = fract(p);
    vec2 w = f * f * (3.0 - 2.0 * f);
    return mix(mix(hash(i), hash(i + vec2(1.0, 0.0)), w.x),
               mix(hash(i + vec2(0.0, 1.0)), hash(i + vec2(1.0, 1.0)), w.x), w.y);
}

void main() {
    vec3 ray = normalize(uForward + uRight * vNdc.x * uRayScale.x + uUp * vNdc.y * uRayScale.y);
    float raise = max(ray.y, 0.0);

    // 天顶到地平线的大气散射渐变，与主场景远景空气透视雾无缝衔接。
    vec3 low  = mix(vec3(0.76, 0.83, 0.82), vec3(0.33, 0.43, 0.58), uEvening);
    vec3 mid  = mix(vec3(0.54, 0.74, 0.83), vec3(0.19, 0.30, 0.50), uEvening);
    vec3 high = mix(vec3(0.32, 0.58, 0.74), vec3(0.09, 0.16, 0.34), uEvening);
    vec3 sky = mix(low, mid, smoothstep(0.0, 0.28, raise));
    sky = mix(sky, high, smoothstep(0.22, 0.78, raise));

    // 蓝调地平线微弱暮光红晕 + 晨光太阳米氏前向散射晕。
    float lamp = max(dot(ray, uSun), 0.0);
    vec3 duskGlow = vec3(0.34, 0.20, 0.24) * pow(lamp, 3.0) * (1.0 - smoothstep(0.0, 0.35, raise)) * uEvening;
    sky += duskGlow;
    sky += vec3(0.24, 0.17, 0.09) * pow(lamp, 6.0) * (1.0 - uEvening * 0.65);
    sky += vec3(0.48, 0.37, 0.19) * smoothstep(0.99945, 0.99978, lamp) * (1.0 - uEvening * 0.85);

    // 多八度 FBM 流动云层，随时间缓慢漂移并带太阳侧亮边。
    if (ray.y > 0.012) {
        vec2 drift = vec2(uTime * 0.013, uTime * 0.005);
        vec2 p = ray.xz / (ray.y + 0.22) * vec2(3.05, 4.8) + vec2(3.0, 6.9) + drift;
        float n = noise(p) * 0.52 + noise(p * 2.05 + 1.7 - drift * 0.4) * 0.28
                + noise(p * 4.1 - 2.8) * 0.13 + noise(p * 8.5) * 0.07;
        float clouds = smoothstep(0.47, 0.70, n) * smoothstep(0.012, 0.18, raise)
                     * (1.0 - smoothstep(0.60, 0.92, raise));
        vec3 cloudDay = mix(vec3(0.90, 0.91, 0.88), vec3(1.00, 0.96, 0.87), pow(lamp, 3.0));
        vec3 cloudDusk = mix(vec3(0.36, 0.42, 0.56), vec3(0.68, 0.52, 0.55), pow(lamp, 2.5));
        sky = mix(sky, mix(cloudDay, cloudDusk, uEvening), clouds * 0.65);
    }
    color = vec4(sky, 1.0);
}
