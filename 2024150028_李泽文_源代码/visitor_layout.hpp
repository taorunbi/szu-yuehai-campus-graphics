#pragma once
#include "math3d.hpp"

#include <array>

namespace campus::plan {

// 锚点取自 2023 年学校校图，楼层标高和步行坡度用于模型演示。
inline constexpr Vec2 softHall{1174,612};
inline constexpr float softHallYaw=.08f;
inline constexpr std::array<float,3> softFloorLevels{{.08f,2.85f,5.62f}};
inline constexpr Vec2 hospital{1596,1480};
inline constexpr float hospitalYaw=1.2f;
inline constexpr Vec2 newBridgeCenter{2047,1357};

// 1号天桥（周南桥）：以南区餐厅东向门前广场为起点，经顺直坡道上高架跨过沧海路与白石路，
// 再沿北侧引桥落地并顺接海边足球场与运动广场北侧步道。
// X、Z 是校图像素，Y 是模型标高。跨白石路与沧海路的高架段保持平整标高 3.18，彻底消除原南侧急弯扭曲与压路。
inline constexpr std::array<Vec3,15> newBridgeMapWalk{{
    {2240,.11f,1688},{2195,.11f,1630},{2155,.11f,1558},{2190,1.65f,1469},
    {2224,3.18f,1380},{2142,3.18f,1368},{1960,3.18f,1343},{1932,2.12f,1330},
    {1898,1.03f,1318},{1860,.11f,1305},{1775,.11f,1340},{1712,.11f,1430},
    {1702,.11f,1555},{1696,.11f,1615},{1692,.11f,1665}
}};

template<typename Project>
constexpr auto makeNewBridgeWalk(Project project) {
    std::array<Vec3,newBridgeMapWalk.size()> result{};
    for (std::size_t i=0;i<result.size();++i) {
        const auto& point=newBridgeMapWalk[i];
        result[i]=project({point.x,point.z},point.y);
    }
    return result;
}

} // namespace campus::plan
