// ============================================================================
// math3d.hpp — 三维向量与 4x4 列主序齐次变换矩阵数学库
// 实现平移、缩放、绕三轴旋转、lookAt 观察矩阵、透视投影与正交投影（供主相机与阴影贴图共用）。
// ============================================================================
#pragma once
#include <algorithm>
#include <cmath>

namespace campus {

constexpr float pi = 3.14159265358979323846f;
inline float radians(float degrees) { return degrees * pi / 180.0f; }

struct Vec2 { float x{}, y{}; };
struct Vec3 {
    float x{}, y{}, z{};
    Vec3 operator+(Vec3 v) const { return {x + v.x, y + v.y, z + v.z}; }
    Vec3 operator-(Vec3 v) const { return {x - v.x, y - v.y, z - v.z}; }
    Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
    Vec3 operator/(float s) const { return *this * (1.0f / s); }
};
inline float dot(Vec3 a, Vec3 b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
inline Vec3 cross(Vec3 a, Vec3 b) {
    return {a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x};
}
inline float length(Vec3 v) { return std::sqrt(dot(v,v)); }
inline Vec3 normalize(Vec3 v) { return v / std::max(length(v), 1.0e-8f); }

// 与 GLSL 一致，m[col * 4 + row] 按列存储，矩阵作用于列向量。
struct Mat4 { float m[16]{}; };
inline Mat4 identity() {
    Mat4 a{};
    a.m[0] = a.m[5] = a.m[10] = a.m[15] = 1;
    return a;
}
inline Mat4 operator*(const Mat4& a, const Mat4& b) {
    Mat4 out;
    for (int col = 0; col < 4; ++col)
        for (int row = 0; row < 4; ++row)
            for (int k = 0; k < 4; ++k)
                out.m[col*4 + row] += a.m[k*4 + row] * b.m[col*4 + k];
    return out;
}
inline Mat4 translation(Vec3 t) {
    Mat4 a = identity();
    a.m[12] = t.x; a.m[13] = t.y; a.m[14] = t.z;
    return a;
}
inline Mat4 scaling(Vec3 s) {
    Mat4 a = identity();
    a.m[0] = s.x; a.m[5] = s.y; a.m[10] = s.z;
    return a;
}
inline Mat4 rotationX(float r) {
    Mat4 a = identity();
    a.m[5] = a.m[10] = std::cos(r);
    a.m[6] = std::sin(r); a.m[9] = -a.m[6];
    return a;
}
inline Mat4 rotationY(float r) {
    Mat4 a = identity();
    a.m[0] = a.m[10] = std::cos(r);
    a.m[8] = std::sin(r); a.m[2] = -a.m[8];
    return a;
}
inline Mat4 rotationZ(float r) {
    Mat4 a = identity();
    a.m[0] = a.m[5] = std::cos(r);
    a.m[1] = std::sin(r); a.m[4] = -a.m[1];
    return a;
}
inline Vec3 transformPoint(const Mat4& a, Vec3 p) {
    float w = a.m[3]*p.x + a.m[7]*p.y + a.m[11]*p.z + a.m[15];
    return Vec3{a.m[0]*p.x + a.m[4]*p.y + a.m[8]*p.z + a.m[12],
                a.m[1]*p.x + a.m[5]*p.y + a.m[9]*p.z + a.m[13],
                a.m[2]*p.x + a.m[6]*p.y + a.m[10]*p.z + a.m[14]} / w;
}
inline Mat4 lookAt(Vec3 eye, Vec3 at, Vec3 up) {
    const Vec3 forward = normalize(at - eye);
    const Vec3 right = normalize(cross(forward, up));
    const Vec3 vertical = cross(right, forward);
    Mat4 a = identity();
    a.m[0] = right.x; a.m[4] = right.y; a.m[8] = right.z;
    a.m[1] = vertical.x; a.m[5] = vertical.y; a.m[9] = vertical.z;
    a.m[2] = -forward.x; a.m[6] = -forward.y; a.m[10] = -forward.z;
    a.m[12] = -dot(right, eye); a.m[13] = -dot(vertical, eye); a.m[14] = dot(forward, eye);
    return a;
}
inline Mat4 perspective(float fov, float aspect, float nearPlane, float farPlane) {
    const float t = 1 / std::tan(fov * .5f);
    Mat4 a{};
    a.m[0] = t / aspect; a.m[5] = t;
    a.m[10] = -(farPlane + nearPlane) / (farPlane - nearPlane);
    a.m[11] = -1;
    a.m[14] = -(2 * nearPlane * farPlane) / (farPlane - nearPlane);
    return a;
}
inline Mat4 orthographic(float left, float right, float bottom, float top, float nearPlane, float farPlane) {
    Mat4 a = identity();
    a.m[0] = 2 / (right - left);
    a.m[5] = 2 / (top - bottom);
    a.m[10] = -2 / (farPlane - nearPlane);
    a.m[12] = -(right + left) / (right - left);
    a.m[13] = -(top + bottom) / (top - bottom);
    a.m[14] = -(farPlane + nearPlane) / (farPlane - nearPlane);
    return a;
}

} // namespace campus
