#version 330 core
layout(location=0) in vec2 position;
layout(location=1) in vec2 uv;
uniform vec2 uViewport;
out vec2 vUv;
void main() {
    vUv=uv;
    gl_Position=vec4(position.x/uViewport.x*2.0-1.0, 1.0-position.y/uViewport.y*2.0, 0.0, 1.0);
}
