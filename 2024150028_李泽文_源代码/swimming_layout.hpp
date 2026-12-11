#pragma once
#include "math3d.hpp"

namespace campus::plan {

// 与校图地标共用同一套像素坐标。局部 +Z 指向馆名牌正面。
inline constexpr Vec2 northSwim{1252,746};
inline constexpr Vec2 southSwim{1608,1610};
inline constexpr float northSwimYaw=4.f*pi/180.f;
inline constexpr float southSwimYaw=-29.f*pi/180.f;

} // namespace campus::plan
