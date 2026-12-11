#version 330 core
// 主场景顶点着色器：完成模型-视图-投影变换、逆转置法线变换及植被微风摆动。
layout(location=0) in vec3 position;
layout(location=1) in vec3 normal;
layout(location=2) in vec2 uv;

uniform mat4 uModel;
uniform mat4 uViewProjection;
uniform mat4 uLightProjection;
uniform float uTime;
uniform float uWind;

out vec3 vWorld;
out vec3 vNormal;
out vec2 vUv;
out vec4 vLight;

void main() {
    vec4 world = uModel * vec4(position, 1.0);
    // 仅对棕榈叶与树冠施加随高度渐变的轻柔风摆，树干底部保持固定。
    if (uWind > 0.001) {
        float heightWeight = clamp((world.y - 0.85) * 0.32, 0.0, 1.0);
        float phase = uTime * 1.45 + world.x * 0.37 + world.z * 0.29;
        float sway = (sin(phase) + 0.42 * cos(phase * 1.73 + world.y)) * uWind * heightWeight;
        world.x += sway;
        world.z += sway * 0.58;
    }
    vWorld = world.xyz;
    // 建筑构件存在非均匀缩放，使用模型矩阵左上 3x3 的逆转置变换法线以保持正交性。
    vNormal = transpose(inverse(mat3(uModel))) * normal;
    vUv = uv;
    vLight = uLightProjection * world;
    gl_Position = uViewProjection * world;
}
