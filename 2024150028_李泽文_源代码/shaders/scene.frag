#version 330 core
// 主场景片元着色器：Cook-Torrance PBR 微表面光照、旋转 Vogel 盘软阴影、
// 抗平铺草地多尺度混合、多层水波平面反射、蓝调夜景灯光与 ACES 电影级色调映射。
in vec3 vWorld;
in vec3 vNormal;
in vec2 vUv;

uniform sampler2D uAlbedo;
uniform sampler2D uShadow;
uniform sampler2D uMirror;
uniform mat4 uLightProjection;
uniform vec3 uTint;
uniform vec4 uMaterial;  // 粗糙度、金属度、自发光强度、不透明度
uniform int uSurface;    // 0=实体 1=透明玻璃 2=镜面水体 3=标牌贴花
uniform int uToon;       // Imported anime character only; campus retains its PBR pipeline.
uniform vec2 uTiling;
uniform vec2 uViewport;
uniform vec3 uEye;
uniform vec3 uSun;
uniform float uEvening;
uniform float uGallery;
uniform vec3 uGalleryPosition;
uniform vec3 uLobbyLightPosition;
uniform float uTime;
uniform float uCutY;
uniform int uQuality;
uniform int uNearDetail;
uniform float uDetail;
uniform int uTerrainBlend; // 1=草地/坪地开启世界坐标多尺度抗平铺混合
uniform float uWindowGlow; // >0 时在蓝调模式下生成建筑夜间暖光窗格
uniform int uUsePbr;       // 1=Cook-Torrance PBR+ACES，0=经典 Blinn-Phong 对比模式
uniform int uUseShadow;    // 1=开启 16-tap Vogel 软阴影，0=关闭实时阴影对比
uniform int uUseMirror;    // 1=开启平面反射 FBO，0=关闭平面反射对比
out vec4 color;

const float PI = 3.14159265359;

// 屏幕空间交错梯度噪声，用于逐像素随机旋转软阴影采样盘，消除规则条带。
float interleavedGradientNoise(vec2 pixel) {
    return fract(52.9829189 * fract(dot(pixel, vec2(0.06711056, 0.00583715))));
}

float hash21(vec2 p) {
    return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453123);
}

float valueNoise(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    return mix(mix(hash21(i), hash21(i + vec2(1.0, 0.0)), u.x),
               mix(hash21(i + vec2(0.0, 1.0)), hash21(i + vec2(1.0, 1.0)), u.x), u.y);
}

float hash31(vec3 p) {
    return fract(sin(dot(p, vec3(127.1, 311.7, 74.7))) * 43758.5453123);
}

// ACES Filmic 色调映射（Narkowicz 拟合曲线），在高光处保留色彩层次而不过曝发白。
vec3 acesToneMap(vec3 x) {
    return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);
}

// GGX 微表面法线分布函数。
float distributionGGX(float ndh, float roughness) {
    float a = roughness * roughness;
    float a2 = a * a;
    float denom = ndh * ndh * (a2 - 1.0) + 1.0;
    return a2 / max(PI * denom * denom, 0.0001);
}

// Schlick-GGX 几何遮蔽项（Smith 可分离近似）。
float geometrySchlickGGX(float ndv, float roughness) {
    float r = roughness + 1.0;
    float k = (r * r) / 8.0;
    return ndv / max(ndv * (1.0 - k) + k, 0.0001);
}

float geometrySmith(float ndv, float ndl, float roughness) {
    return geometrySchlickGGX(ndv, roughness) * geometrySchlickGGX(ndl, roughness);
}

// Schlick 菲涅尔反射近似。
vec3 fresnelSchlick(float cosTheta, vec3 f0) {
    return f0 + (1.0 - f0) * pow(clamp(1.0 - cosTheta, 0.0, 1.0), 5.0);
}

// 预计算恒定的 Vogel 盘；每片元只旋转一次，保留原16/6点采样位置。
const vec2 VOGEL_DISK[16] = vec2[16](
    vec2(0.1767766953, 0.0000000000),
    vec2(-0.2257721880, 0.2068258183),
    vec2(0.0345580522, -0.3937711785),
    vec2(0.2845712195, 0.3711727644),
    vec2(-0.5222231871, -0.0923739293),
    vec2(0.4946953920, -0.3146847139),
    vec2(-0.1654659281, 0.6155250008),
    vec2(-0.3155614668, -0.6075944047),
    vec2(0.6846421610, 0.2500302208),
    vec2(-0.7122560869, 0.2940089567),
    vec2(0.3433545007, -0.7337286193),
    vec2(0.2537302385, 0.8089319910),
    vec2(-0.7647458905, -0.4431858785),
    vec2(0.8971339843, -0.1972323865),
    vec2(-0.5475069078, 0.7787722298),
    vec2(-0.1264867689, -0.9760896974)
);

// 旋转 Vogel 螺旋盘 PCF 软阴影，配合法线偏移抑制自遮挡痤疮与悬浮漏光。
float shadowFactor(vec3 n, float normalLight, out float contact) {
    contact = 0.0;
    float normalOffset = 0.022 + 0.055 * (1.0 - normalLight);
    vec4 lightClip = uLightProjection * vec4(vWorld + n * normalOffset, 1.0);
    vec3 p = lightClip.xyz / lightClip.w * 0.5 + 0.5;
    if (p.z <= 0.0 || p.z >= 1.0 || any(lessThanEqual(p.xy, vec2(0.0))) ||
        any(greaterThanEqual(p.xy, vec2(1.0)))) return 1.0;

    vec2 texel = 1.0 / vec2(textureSize(uShadow, 0));
    float bias = max(0.00012, 0.00055 * (1.0 - normalLight));
    float receiver = p.z - bias;
    float blocker = texture(uShadow, p.xy).r;
    float center = float(receiver <= blocker);
    float visibility = center;

    if (uQuality > 0) {
        int taps = uQuality == 1 ? 6 : 16;
        float spread = uQuality == 1 ? 1.55 : 2.05;
        float rot = interleavedGradientNoise(gl_FragCoord.xy) * 6.2831853;
        float cs=cos(rot), sn=sin(rot);
        mat2 rotateDisk=mat2(cs,sn,-sn,cs);
        float radiusScale=sqrt(16.0/float(taps));
        float sum = 0.0;
        for (int i = 0; i < taps; ++i) {
            vec2 offset = rotateDisk * VOGEL_DISK[i] * radiusScale * spread * texel;
            sum += float(receiver <= texture(uShadow, p.xy + offset).r);
        }
        visibility = sum / float(taps);
    }

    float edge = min(min(p.x, 1.0 - p.x), min(p.y, 1.0 - p.y));
    float coverage = smoothstep(0.0, 0.065, edge);
    // 近景接触处轻微压低环境光，增强建筑落地感与阶梯/窗洞层次。
    if (uQuality > 0 && uNearDetail == 1)
        contact = (1.0 - center) * (1.0 - smoothstep(0.0006, 0.0052, p.z - blocker)) * coverage;
    return mix(1.0, visibility, coverage);
}

// 近景程序化微法线扰动，提升石材、砖墙与路面的近距离质感。
vec3 materialNormal(vec3 n, float distanceToEye) {
    float pixelSize = max(length(dFdx(vWorld)), length(dFdy(vWorld)));
    float detailFade = (1.0 - smoothstep(0.025, 0.095, pixelSize)) *
                       (1.0 - smoothstep(11.0, uQuality == 2 ? 40.0 : 26.0, distanceToEye));
    if (detailFade <= 0.0) return n;
    vec3 grain = vec3(sin(dot(vWorld, vec3(17.3, 13.9, 5.1))),
                      sin(dot(vWorld, vec3(6.1, 23.7, 10.3))),
                      sin(dot(vWorld, vec3(12.1, 6.1, 20.9))));
    return normalize(n + (grain - n * dot(grain, n)) * uDetail * detailFade);
}

// 展廊展项灯、图书馆门厅灯与全校蓝调路灯照明。
vec3 smallLights(vec3 n) {
    vec3 gap = uGalleryPosition - vWorld;
    float gap2 = dot(gap, gap);
    float galFace = max(dot(n, gap * inversesqrt(max(gap2, 1e-4))), 0.0);
    vec3 gallery = vec3(1.05, 0.64, 0.28) * uGallery * exp(-0.14 * gap2) * max(0.16, clamp(gap.y + 0.35, 0.0, 1.0)) * (0.15 + 0.85 * galFace);
    vec3 lobbyDelta = uLobbyLightPosition - vWorld;
    float lob2 = dot(lobbyDelta, lobbyDelta);
    float lobFace = max(dot(n, lobbyDelta * inversesqrt(max(lob2, 1e-4))), 0.0);
    vec3 lobby = vec3(1.0, 0.87, 0.66) * 0.72 * exp(-0.085 * lob2) * clamp(lobbyDelta.y, 0.12, 1.0) * (0.15 + 0.85 * lobFace);
    if (uEvening < 0.001) return gallery + lobby;

    // 覆盖天人广场、图书馆、档案馆、文山湖、白石路、召南桥、致艺楼、桑田广场、致理楼与南区宿舍的 14 组暖光路灯。
    const vec3 lamps[14] = vec3[14](
        vec3(-4.6, 2.2, -12.8),  // 汇典楼前广场
        vec3( 2.6, 2.3,   4.5),  // 天人广场南侧
        vec3(-2.6, 2.6,  -2.3),  // 天人广场圆池旁
        vec3( 7.6, 2.8, -31.0),  // 档案馆前
        vec3(-23.0, 2.5,  8.5),  // 上文山湖东岸
        vec3(-34.0, 2.6, -4.5),  // 立德门广场
        vec3( 27.4, 3.2, 29.3),  // 召南桥北口
        vec3( 36.8, 3.4, 34.7),  // 召南桥南侧交叉口
        vec3( 45.5, 3.1, 31.8),  // 致艺楼前庭
        vec3( 37.9, 2.6, 43.7),  // 桑田广场
        vec3( 52.8, 3.2, 44.0),  // 致理楼中庭
        vec3( 56.5, 2.8, 21.5),  // 南区餐厅与宿舍入口
        vec3( 32.0, 3.2, 54.5),  // 致信楼/致远门步廊
        vec3( 42.5, 2.9, 61.5)   // 致知楼前
    );
    float light = 0.0;
    for (int i = 0; i < 14; ++i) {
        vec3 d = lamps[i] - vWorld;
        float dist2 = dot(d, d);
        float facing = max(dot(n, d * inversesqrt(max(dist2, 1e-4))), 0.0);
        light += 0.88 * exp(-0.048 * dist2) * clamp(d.y * 0.45 + 0.35, 0.10, 1.0) * (0.12 + 0.88 * facing);
    }
    return gallery + lobby + vec3(1.00, 0.67, 0.34) * light * uEvening;
}

// 简化天空反射环境查询，用于 PBR 金属与玻璃的高光环境反射。
vec3 sampleSkyEnv(vec3 dir, vec3 horizon, vec3 zenith) {
    float up = clamp(dir.y, 0.0, 1.0);
    vec3 skyCol = mix(horizon, zenith, smoothstep(0.0, 0.68, up));
    vec3 groundCol = mix(vec3(0.24, 0.27, 0.21), vec3(0.07, 0.10, 0.16), uEvening);
    return mix(groundCol, skyCol, smoothstep(-0.18, 0.08, dir.y));
}

void main() {
    // 平面反射通道裁切水面以下实体；主场景将 uCutY 设在场景之下。
    if (vWorld.y < uCutY) discard;

    vec3 n = normalize(vNormal);
    if ((uSurface == 1 || uToon == 1) && !gl_FrontFacing) n = -n;
    vec3 toEye = uEye - vWorld;
    float distanceToEye = length(toEye);
    vec3 view = toEye / max(distanceToEye, 0.0001);

    float ndlRaw = max(dot(n, uSun), 0.0);
    float contact = 0.0;
    float visibility = (uUseShadow == 1) ? shadowFactor(n, ndlRaw, contact) : 1.0;
    if (uSurface == 0 && uNearDetail == 1 && uQuality > 0 && uDetail > 0.0)
        n = materialNormal(n, distanceToEye);

    float ndl = max(dot(n, uSun), 0.0);
    float ndv = max(dot(n, view), 0.001);

    // 晨光与蓝调双时段主光及大气天穹色板（线性空间）。
    vec3 dayDirect = vec3(1.48, 1.31, 1.04);
    vec3 duskDirect = vec3(0.32, 0.48, 0.88);
    vec3 direct = mix(dayDirect, duskDirect, uEvening);

    vec3 horizonLinear = mix(vec3(0.62, 0.72, 0.71), vec3(0.14, 0.21, 0.36), uEvening);
    vec3 zenithLinear  = mix(vec3(0.16, 0.38, 0.56), vec3(0.03, 0.07, 0.19), uEvening);
    vec3 fogColorSrgb  = mix(vec3(0.76, 0.83, 0.82), vec3(0.33, 0.43, 0.58), uEvening);

    // 1. 水面着色：双层交叉方向波纹 + 边缘夹紧平面反射 + Schlick 菲涅尔 + 太阳闪光 + ACES/雾效一致化。
    if (uSurface == 2) {
        vec2 w1 = vec2(
            sin(vWorld.x * 2.4 + vWorld.z * 3.7 - uTime * 1.55),
            cos(vWorld.x * 3.1 - vWorld.z * 1.9 - uTime * 1.15)
        );
        vec2 w2 = vec2(
            cos(vWorld.x * 5.3 - vWorld.z * 4.6 + uTime * 1.95),
            sin(vWorld.x * 4.4 + vWorld.z * 5.8 - uTime * 1.65)
        );
        vec2 wave = w1 * 0.65 + w2 * 0.35;
        vec3 wn = normalize(vec3(wave.x * 0.042, 1.0, wave.y * 0.042));
        vec3 reflected;
        if (uUseMirror == 1) {
            vec2 refUv = clamp(gl_FragCoord.xy / uViewport + 0.00115 * wave, vec2(0.003), vec2(0.997));
            vec3 reflectedSrgb = texture(uMirror, refUv).rgb;
            reflected = pow(max(reflectedSrgb, vec3(0.0)), vec3(2.2));
        } else {
            reflected = sampleSkyEnv(reflect(-view, wn), horizonLinear, zenithLinear) * 0.85;
        }
        float fresnel = 0.04 + 0.96 * pow(1.0 - clamp(dot(wn, view), 0.0, 1.0), 4.2);

        float depthVar = valueNoise(vWorld.xz * 0.18 + vec2(1.7, -2.3));
        vec3 deepWater = pow(clamp(uTint * (0.95 + 0.22 * depthVar), 0.0, 1.0), vec3(2.2));
        vec3 waterBody = mix(deepWater * 1.18, vec3(0.025, 0.065, 0.115), uEvening);
        waterBody *= (0.72 + 0.28 * visibility);

        vec3 wHv = uSun + view;
        float wHv2 = dot(wHv, wHv);
        vec3 halfVec = (wHv2 > 1e-6) ? wHv * inversesqrt(wHv2) : wn;
        float sparkle = pow(max(dot(wn, halfVec), 1e-6), 140.0) * visibility;
        float reflectBlend = (uUseMirror == 1) ? clamp(0.32 + 0.62 * fresnel, 0.0, 0.92)
                                               : clamp(0.14 + 0.35 * fresnel, 0.0, 0.55);
        vec3 waterLinear = mix(waterBody, reflected, reflectBlend)
                         + direct * sparkle * 0.65;
        vec3 waterMapped = pow(acesToneMap(waterLinear * 0.95), vec3(1.0 / 2.2));
        float aerial = smoothstep(235.0, 580.0, distanceToEye);
        color = vec4(mix(waterMapped, fogColorSrgb, aerial), 1.0);
        return;
    }

    // 2. 基础反照率采样：草地启用世界坐标多尺度抗平铺混合，彻底消除远景规则条纹。
    vec4 texel;
    if (uTerrainBlend == 1) {
        vec2 uvA = vWorld.xz * 0.095;
        vec2 uvB = mat2(0.80, -0.60, 0.60, 0.80) * (vWorld.xz * 0.037) + vec2(3.7, 1.9);
        vec3 tA = texture(uAlbedo, uvA).rgb;
        vec3 tB = texture(uAlbedo, uvB).rgb;
        float blendMask = valueNoise(vWorld.xz * 0.045);
        vec3 grassTex = mix(tA, tB, 0.45 + 0.25 * blendMask);
        float macro = valueNoise(vWorld.xz * 0.018 + vec2(5.2, -3.1)) * 0.65
                    + valueNoise(vWorld.xz * 0.055 - vec2(1.4, 4.7)) * 0.35;
        vec3 toneShift = mix(vec3(0.91, 0.96, 0.88), vec3(1.07, 1.04, 0.94), macro);
        texel = vec4(clamp(grassTex * toneShift, 0.0, 1.0), 1.0);
    } else {
        texel = texture(uAlbedo, vUv * uTiling);
    }

    if (uSurface == 3 && texel.a < 0.25) discard;
    if(uToon==1){
        // 卡通角色增加柔和正视角补光与暖调阴影，避免逆光或桥棚下脸部发暗模糊。
        float sunBand=smoothstep(0.05,0.35,ndl);
        float viewFill=smoothstep(0.05,0.85,ndv);
        float band=clamp(max(sunBand,viewFill*0.72),0.0,1.0);
        vec3 tone=mix(vec3(0.90,0.88,0.92),vec3(1.06,1.04,1.02),band);
        tone*=0.94+0.06*visibility;
        tone*=mix(vec3(1.0),vec3(0.84,0.88,0.98),uEvening);
        vec3 painted=clamp(uTint*texel.rgb*tone,0.0,1.0);
        color=vec4(mix(painted,fogColorSrgb,smoothstep(235.0,580.0,distanceToEye)),1.0);
        return;
    }
    vec3 base = pow(clamp(uTint * texel.rgb, 0.0, 1.0), vec3(2.2));

    float roughness = clamp(uMaterial.x, 0.08, 0.98);
    float metallic  = clamp(uMaterial.y, 0.0, 1.0);
    vec3 hvRaw = view + uSun;
    float hv2 = dot(hvRaw, hvRaw);
    vec3 halfVec = (hv2 > 1e-6) ? hvRaw * inversesqrt(hv2) : n;
    float ndh = max(dot(n, halfVec), 0.0);
    float hdv = max(dot(halfVec, view), 0.0);

    // 3. 薄透明玻璃（入口门扇、中庭栏板，以及低雾度高透亮小巴前挡风玻璃）。
    if (uSurface == 1) {
        vec3 reflDir = reflect(-view, n);
        vec3 envRefl = sampleSkyEnv(reflDir, horizonLinear, zenithLinear);
        float aerialGlass = smoothstep(235.0, 580.0, distanceToEye);
        if (uMaterial.w < 0.15) {
            float fresnel = 0.02 + 0.30 * pow(1.0 - ndv, 4.0);
            float spec = distributionGGX(ndh, 0.08) * geometrySmith(ndv, ndl, 0.08) / max(4.0 * ndv * ndl + 0.001, 0.001);
            vec3 clearLin = mix(vec3(0.42, 0.56, 0.62), envRefl * 1.08, clamp(fresnel * 1.4, 0.0, 0.85))
                          + direct * spec * ndl * visibility * 0.40;
            vec3 clearOut = pow(acesToneMap(clearLin), vec3(1.0 / 2.2));
            color = vec4(mix(clearOut, fogColorSrgb, aerialGlass), clamp(uMaterial.w + fresnel * 0.28, 0.02, 0.22));
            return;
        }
        float fresnel = 0.06 + 0.94 * pow(1.0 - ndv, 4.0);
        vec3 glassTint = mix(vec3(0.14, 0.28, 0.31), vec3(0.08, 0.14, 0.24), uEvening);
        float spec = distributionGGX(ndh, 0.14) * geometrySmith(ndv, ndl, 0.14) / max(4.0 * ndv * ndl + 0.001, 0.001);
        vec3 glassLin = mix(glassTint, envRefl * 1.15, clamp(fresnel * 0.78, 0.0, 0.9))
                      + direct * spec * ndl * visibility * 0.35;
        vec3 glassOut = pow(acesToneMap(glassLin), vec3(1.0 / 2.2));
        color = vec4(mix(glassOut, fogColorSrgb, aerialGlass), clamp(uMaterial.w + fresnel * 0.44, 0.0, 0.95));
        return;
    }

    // 4. 直接光照与环境光照：支持 Cook-Torrance PBR 与经典 Blinn-Phong 实时切换对比。
    vec3 skyAmb = mix(vec3(0.46, 0.56, 0.66), vec3(0.11, 0.17, 0.31), uEvening);
    vec3 gndAmb = mix(vec3(0.29, 0.31, 0.25), vec3(0.05, 0.07, 0.12), uEvening);
    vec3 hemi = mix(gndAmb, skyAmb, n.y * 0.5 + 0.5);
    float ao = 1.0 - contact * (1.0 - smoothstep(12.0, 40.0, distanceToEye)) * (uQuality == 2 ? 0.28 : 0.16);

    vec3 sunContrib;
    vec3 ambientDiff;
    vec3 envSpec;
    if (uUsePbr == 1) {
        vec3 f0 = mix(vec3(0.04), base, metallic);
        float D = distributionGGX(ndh, roughness);
        float G = geometrySmith(ndv, ndl, roughness);
        vec3  F = fresnelSchlick(hdv, f0);
        vec3 specular = (D * G * F) / max(4.0 * ndv * ndl + 0.001, 0.001);
        vec3 kD = (vec3(1.0) - F) * (1.0 - metallic);
        sunContrib = (kD * base / PI + specular) * direct * ndl * visibility * 2.15;
        ambientDiff = kD * base * hemi * ao * 0.92;
        vec3 envF = fresnelSchlick(ndv, f0);
        envSpec = sampleSkyEnv(reflect(-view, n), horizonLinear, zenithLinear)
                * envF * (1.0 - roughness * 0.72) * (0.28 + 0.72 * visibility) * ao;
    } else {
        // 经典 Blinn-Phong 光照模型（无 GGX 能量守恒与环境菲涅尔），用于实时图形学对比演示。
        float shininess = mix(10.0, 72.0, 1.0 - roughness);
        float bpSpec = pow(ndh, shininess) * (0.14 + 0.48 * metallic) * step(0.001, ndl);
        sunContrib = (base * 0.68 * ndl + vec3(bpSpec)) * direct * visibility;
        ambientDiff = base * hemi * 0.74;
        envSpec = vec3(0.0);
    }

    // 5. 蓝调夜间暖色窗格自发光：按规则细密窗格划分并留出窗框暗边，避免大块暗墙出现色块。
    vec3 windowEmit = vec3(0.0);
    if (uEvening > 0.02 && uWindowGlow > 0.0 && abs(n.y) < 0.35 && vWorld.y > 1.05) {
        vec3 grid = vWorld * vec3(1.55, 1.75, 1.55);
        vec3 cell = floor(grid);
        vec3 f = fract(grid);
        float paneMask = step(0.14, f.y) * step(f.y, 0.86)
                       * (abs(n.x) > 0.5 ? step(0.14, f.z) * step(f.z, 0.86)
                                         : step(0.14, f.x) * step(f.x, 0.86));
        float rnd = hash31(cell);
        if (rnd > 0.68 && paneMask > 0.5) {
            float warmth = hash31(cell + vec3(19.3, 7.1, 3.7));
            vec3 roomCol = mix(vec3(1.00, 0.72, 0.34), vec3(1.00, 0.87, 0.62), warmth);
            windowEmit = roomCol * (0.42 + 0.52 * rnd) * uWindowGlow * uEvening;
        }
    }

    vec3 localLights = base * smallLights(n);
    vec3 emissive = base * uMaterial.z * (0.55 + 0.95 * uEvening) + windowEmit;

    vec3 linear = ambientDiff + sunContrib + envSpec + localLights + emissive;
    if (uSurface == 3) {
        // 建筑/校门文字标牌保持高清晰可读性。
        linear = base * (0.62 + ndl * visibility * 0.58 + 0.24 * uEvening) + base * uMaterial.z * 0.35;
    }

    vec3 toneMapped = (uUsePbr == 1) ? acesToneMap(linear * 0.92) : (linear / (linear + vec3(1.0)));
    vec3 mapped = pow(clamp(toneMapped, 0.0, 1.0), vec3(1.0 / 2.2));
    float aerial = smoothstep(235.0, 580.0, distanceToEye);
    color = vec4(mix(mapped, fogColorSrgb, aerial), 1.0);
}
