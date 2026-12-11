#version 330 core
// 阴影深度通道顶点着色器：将物体顶点变换至太阳光源正交裁剪空间以写入深度阴影贴图。
layout(location=0) in vec3 position;
uniform mat4 uModel;
uniform mat4 uLightProjection;

void main() {
    gl_Position = uLightProjection * uModel * vec4(position,1.0);
}
