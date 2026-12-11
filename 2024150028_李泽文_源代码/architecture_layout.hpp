#pragma once
#include "campus_plan.hpp"

namespace campus::plan {

// 沧海南区四栋白色宿舍（春笛、夏筝、秋瑟、冬筑）按展开后的南区疏朗比例校正位置。
inline constexpr Vec2 springDorm{2296,1400};
inline constexpr Vec2 summerDorm{2366,1484};
inline constexpr Vec2 autumnDorm{2474,1622};
inline constexpr Vec2 winterDorm{2553,1676};
inline constexpr float southDormYaw=28.f*pi/180.f;

// 致艺楼（L7 洞洞楼）沿白石路西南—东北向展开，西北立面正对白石路与召南桥。
inline constexpr float artBuildingYaw=-128.f*pi/180.f;

// 致理楼 L1（A座）、L2（B座）、L3（C座）按官方矢量图与航拍间距校正后的咬合折角组团位置。
inline constexpr Vec2 scienceL1{2268,2229};
inline constexpr Vec2 scienceL2{2289,2100};
inline constexpr Vec2 scienceL3{2413,2016};
inline constexpr float zhiTengFrontYaw=-36.f*pi/180.f;

// 深圳大学档案馆（印章/二维码大楼）：位于立德路南侧、汇紫楼 C 座西北侧开敞绿地，四周留足草坪退距零穿模。
inline constexpr Vec2 archivesBuilding{1012,1388};
inline constexpr float archivesYaw=194.f*pi/180.f;

} // namespace campus::plan
