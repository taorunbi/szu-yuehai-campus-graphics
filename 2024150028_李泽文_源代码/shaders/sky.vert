#version 330 core
out vec2 vNdc;
void main() {
    // 扩展的全屏三角覆盖视口，避免四边形斜边处的插值接缝。
    vec2 p=vec2(gl_VertexID == 1 ? 3.0 : -1.0, gl_VertexID == 2 ? 3.0 : -1.0);
    vNdc=p;
    gl_Position=vec4(p,1.0,1.0);
}
