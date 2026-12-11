#version 330 core
// 二维 HUD 片元着色器：支持灰度文字贴图（mode=1）、彩色校园底图（mode=2）及 SDF 抗锯齿圆角矩形（mode=0）。
in vec2 vUv;
uniform sampler2D uText;
uniform vec4 uColor;
uniform int uDrawText;
uniform vec2 uRectSize;
uniform float uRadius;
out vec4 color;
void main() {
    if (uDrawText == 1) {
        color = vec4(uColor.rgb, texture(uText,vUv).r*uColor.a);
        return;
    }
    if (uDrawText == 2) {
        color = texture(uText,vUv)*uColor;
        return;
    }
    vec2 q = abs((vUv-.5)*uRectSize) - (uRectSize*.5-uRadius);
    float edge = length(max(q,0.0)) + min(max(q.x,q.y),0.0) - uRadius;
    color = vec4(uColor.rgb, uColor.a * (1.0-smoothstep(-.8,.55,edge)));
}
