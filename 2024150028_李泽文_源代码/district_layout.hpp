#pragma once
#include "campus_plan.hpp"

namespace campus::plan {

// 按深圳大学 2023 年粤海校园图提取入口、楼群和运动场地的示意锚点。
// 和 campus_plan.hpp 共用同一个像素坐标系及世界变换。
inline constexpr Vec2 gateLizhi{716,496};
inline constexpr Vec2 gateLigong{1182,338};
// 按用户标注图校正：田径场外侧，门柱连线与红框长边一致。
inline constexpr Vec2 gateLixin{1713,478};
// 立德门坐落于南海大道入口直段（避开立德路/立言路分叉口），立言门坐落于立言门连道东端（避开白石路车行道），
// 致诚门（面南区校道/海云路）、致恒门（面高新南十道）与致和门（面白石路近深大南站）均独立设于南区外缘，彻底离开校内环路。
inline constexpr Vec2 gateLide{582,1852};
inline constexpr Vec2 gateLiye{718,2955};
inline constexpr Vec2 gateLiyan{1708,2194};
inline constexpr Vec2 gateZhiyuan{1870,2240};
inline constexpr Vec2 gateZhixin{2500,1398};
inline constexpr Vec2 gateZhicheng{2492,2402};
inline constexpr Vec2 gateZhiheng{2372,2808};
inline constexpr Vec2 gateZhihe{1824,2735};

// 用入口外侧的一点确定门牌正面，也可用于布置近景相机。
inline constexpr Vec2 gateLizhiApproach{684,454};
inline constexpr Vec2 gateLigongApproach{1110,214};
// 门柱连线顺着标注框长边，与相邻田径场长边基本平行。
inline constexpr Vec2 gateLixinApproach{1758,455};
inline constexpr Vec2 gateLideApproach{520,1882};
inline constexpr Vec2 gateLiyeApproach{681,2984};
inline constexpr Vec2 gateLiyanApproach{1775,2216};
inline constexpr Vec2 gateZhiyuanApproach{1810,2221};
inline constexpr Vec2 gateZhixinApproach{2565,1342};
inline constexpr Vec2 gateZhichengApproach{2560,2380};
inline constexpr Vec2 gateZhihengApproach{2405,2875};
inline constexpr Vec2 gateZhiheApproach{1755,2742};

inline constexpr Vec2 athleticField{1615,673};
inline constexpr float athleticYaw=5.4f*pi/180.f;
inline constexpr float pitchHalfWidth=3.50f;
inline constexpr float pitchHalfLength=7.65f;
inline constexpr float pitchSurface=.093f;
inline constexpr float goalHalfWidth=.59f;
inline constexpr float goalHeight=.59f;
inline constexpr Vec2 golfPractice{1519,379};
inline constexpr Vec2 humanitiesHall{579,889};
inline constexpr Vec2 educationHall{603,1579};
inline constexpr Vec2 assemblyHall{853,1632};
inline constexpr Vec2 artVillage{1511,982};
inline constexpr Vec2 alumniPlaza{1408,1095};
inline constexpr Vec2 shitouwuPlaza{1525,1775};
inline constexpr Vec2 seasideFootball{1816,1498};
inline constexpr Vec2 lishanDorms{1492,1368};
inline constexpr Vec2 southwestDorms{1091,2790};
inline constexpr Vec2 zhaoXi{1558,2562};
inline constexpr Vec2 zhiZhen{2337,1826};
inline constexpr Vec2 zhiZhi{2248,2431};
inline constexpr Vec2 zhiGong{2337,2560};
inline constexpr Vec2 zhiYuan{2186,2716};
inline constexpr Vec2 zhiTeng{1985,2750};
inline constexpr Vec2 southDining{2179,1711};
// 粤海北区 6 处餐厅统一锚点（连同南区餐厅共 7 处，全部接入地标、3D 悬浮标签与 A* 导航）。
inline constexpr Vec2 tingliDining{765,1390};
inline constexpr Vec2 shiyanDining{1473,1178};
inline constexpr Vec2 lishanDining{1408,1228};
inline constexpr Vec2 litianDining{1503,1294};
inline constexpr Vec2 tingshanDining{1188,2502};
inline constexpr Vec2 kaifengDining{825,2745};

} // namespace campus::plan
