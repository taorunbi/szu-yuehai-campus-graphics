#pragma once
#include "math3d.hpp"
#include "visitor_layout.hpp"

#include <array>

namespace campus::plan {

// 2023 深圳大学校园图的示意像素位置。参考图含透视，下面的相似变换
// 负责统一朝向和缩放，保留地标相对关系和桥路交叉，单位为场景单位。
constexpr Vec2 origin{1218,1773};
constexpr float mapScale=14.5f;
constexpr float compassEast=.927184f, compassSouth=.374607f;
constexpr Vec3 at(Vec2 p,float y=0) {
    const float du=(p.x-origin.x)/mapScale, dv=(p.y-origin.y)/mapScale;
    return {compassEast*du-compassSouth*dv,y,compassSouth*du+compassEast*dv};
}

constexpr Vec2 northLibrary{1050,1543};
inline constexpr Vec3 libraryDoor{0,2.50f,5.48f};
inline constexpr float libraryDoorLeafWidth=1.61f;
// 将汇智楼保持在天人广场东南侧舒展位置，同时与杜鹃山北麓留出开阔绿谷间距。
constexpr Vec2 southLibrary{1362,1868};
constexpr Vec2 tianren=origin;
constexpr Vec2 administration{976,1687};
constexpr Vec2 teaching{1234,1543};
constexpr Vec2 techBuilding{1057,1130};
constexpr Vec2 yuanping{1313,900};
constexpr Vec2 upperLake{988,2151};
constexpr Vec2 lowerLake{800,2530};
constexpr Vec2 dujuanHill{1395,2178};
constexpr Vec2 sportsCourt{1769,1742};
inline constexpr float sportsCourtYaw=-24.f*pi/180.f;
constexpr Vec2 bridgeCenter{1838,2040};
constexpr Vec2 artBuilding{2122,1902};
constexpr Vec2 scienceBuilding{2300,2130};
constexpr Vec2 sangtian{2013,2179};
constexpr Vec2 zhiXin{1999,2392};

// 校地、湖岸和道路同时驱动三维地面与北向导览图。
inline constexpr std::array<Vec2,33> northBoundary={{
    {15,823},{371,634},{827,376},{1168,206},{1557,18},{1625,134},
    {1727,291},{1777,445},{1795,720},{1716,893},{1699,1299},{1898,1352},
    {1922,1628},{1858,1915},{1776,2242},{1733,2462},{1678,2625},{1707,2794},
    {1754,2917},{1546,3050},{1332,3149},{1112,3237},{869,3270},{754,3150},
    {639,2953},{552,2782},{551,2540},{551,2220},{521,2044},{434,1835},
    {302,1594},{142,1303},{15,1010}
}};
// 按最新官方矢量图与航拍比例展开沧海南区东西纵深，东缘衔接岗园路与高新南九道，南缘衔接高新南十道与学府路。
inline constexpr std::array<Vec2,18> southBoundary={{
    {2295,1214},{2565,1345},{2655,1465},{2670,1620},{2605,1865},{2545,2135},
    {2525,2415},{2515,2610},{2475,2775},{2395,2840},{2068,2940},{1817,3029},
    {1776,2783},{1784,2574},{1855,2248},{1916,1991},{2004,1642},{2079,1412}
}};
inline constexpr std::array<Vec2,24> upperShore={{
    {1164,1969},{1186,1980},{1181,2010},{1155,2042},{1145,2090},
    {1113,2128},{1120,2164},{1085,2200},{1072,2233},{1035,2258},{1012,2300},
    {976,2328},{931,2344},{898,2341},{872,2326},{870,2290},{889,2257},{900,2230},
    {908,2175},{948,2125},{989,2079},{1046,2049},{1094,2022},{1138,1988}
}};
inline constexpr std::array<Vec2,16> lowerShore={{
    {830,2367},{858,2386},{869,2427},{866,2468},{847,2509},{833,2561},
    {806,2629},{777,2693},{746,2696},{734,2672},{734,2572},{718,2487},
    {734,2424},{761,2397},{793,2387},{805,2377}
}};
// 白石路两端延伸至远景地平线雾效之外：过科技南一路/岗园路十字路口 {2376,1083} 后按实图向东微弯延展。
inline constexpr std::array<Vec2,17> baishi={{
    {6100,-415},{3050,815},{2660,955},{2376,1083},{2123,1271},{2042,1331},
    {1990,1472},{1951,1660},{1899,1875},{1833,2050},{1791,2220},{1744,2413},
    {1712,2565},{1720,2712},{1751,2863},{1790,2986},{3150,7276}
}};
inline constexpr std::array<Vec2,12> ligongRoad={{
    {1182,338},{1236,420},{1295,535},{1358,654},{1433,796},{1497,911},
    {1624,915},{1699,945},{1694,1110},{1680,1330},{1665,1580},{1642,1968}
}};
inline constexpr std::array<Vec2,10> lideRoad={{
    {682,1820},{686,1748},{729,1652},{812,1538},{909,1403},{982,1314},
    {1122,1277},{1201,1220},{1321,1074},{1478,944}
}};
inline constexpr std::array<Vec2,11> liyanRoad={{
    {682,1820},{730,1910},{745,2140},{806,2272},{891,2386},{960,2530},
    {1006,2660},{998,2737},{933,2821},{824,2902},{718,2955}
}};
inline constexpr std::array<Vec2,10> liyanEast={{
    {1642,1968},{1614,2055},{1578,2195},{1568,2233},{1535,2360},{1485,2500},
    {1425,2605},{1338,2692},{1210,2745},{998,2737}
}};
// 从立言东路（小巴环线）向东分叉形成 T 字路口，直穿立言门接驳白石路。
inline constexpr std::array<Vec2,4> liyanGateRoad={{
    {1578,2195},{1648,2195},{1708,2194},{1792,2219}
}};
inline constexpr std::array<Vec2,14> canghaiRoad={{
    {2500,1398},{2296,1219},{2206,1365},{2088,1550},{2006,1780},
    {1955,2048},{1922,2244},{1879,2584},{1882,2812},{1926,2910},
    {2057,2905},{2257,2825},{2328,2742},{2415,2650}
}};
// 从致新门沿夏筝和秋瑟间的校园道路进入，桥边另有独立人行线。
inline constexpr std::array<Vec2,10> canghaiEast={{
    {2500,1398},{2463,1451},{2444,1505},{2415,1554},{2377,1650},
    {2381,1750},{2437,1880},{2475,1960},{2434,2233},{2417,2420}
}};
inline constexpr std::array<Vec2,2> canghaiEastSouth={{{2417,2420},{2415,2650}}};
// 对照官网矢量图与卫星图补画的北区校道，全部绕开档案馆、汇文楼、斋区及西南宿舍/餐厅，确保零建筑压马路。
inline constexpr std::array<Vec2,9> xueshengWestRoad={{
    {1201,1220},{1272,1236},{1348,1255},{1375,1365},{1392,1485},
    {1445,1562},{1555,1565},{1665,1580},{1642,1968}
}};
inline constexpr std::array<Vec2,9> wenkeLoopRoad={{
    {716,496},{550,620},{410,820},{435,1120},{560,1295},{695,1465},{812,1538},{909,1403},{982,1314}
}};
inline constexpr std::array<Vec2,6> sportsConnectorRoad={{
    {1122,1277},{1185,1140},{1265,1035},{1375,955},{1497,911},{1624,915}
}};
inline constexpr std::array<Vec2,8> southwestLoopRoad={{
    {891,2386},{1030,2388},{1175,2402},{1290,2455},{1278,2575},{1182,2622},{1092,2658},{1006,2660}
}};
// 校园外围城市主干道：南海大道、深南大道、学府路（接高新南十道）、科技南一路、岗园路、高新南九道，
// 互相精准交汇并向外延展至地平线雾效之外，彻底消除断头路。
inline constexpr std::array<Vec2,10> nanhaiRoad={{
    {-1689,-3293},{-53,899},{52,1168},{269,1564},{445,1883},
    {517,2076},{524,2481},{525,2845},{802,3350},{2966,7295}
}};
inline constexpr std::array<Vec2,7> shennanRoad={{
    {-4081,2761},{-38,786},{441,552},{907,298},{1330,80},{1599,-60},{5591,-2137}
}};
inline constexpr std::array<Vec2,9> xuefuRoad={{
    {-3673,3995},{780,3345},{1102,3298},{1410,3185},{1680,3054},
    {1914,3026},{2249,2948},{2535,2865},{5400,1920}
}};
// 科技南一路：北起深南大道（紧贴高尔夫练习场东北角），沿立心门与田径场东侧向南下行后大幅折弯向东南，
// 西侧避让校外地块“阳光粤海”，于白石路 {2376,1083} 与岗园路笔直贯通形成标准十字路口。
inline constexpr std::array<Vec2,8> kejiSouth1stRoad={{
    {1690,-107},{1760,175},{1855,445},{1855,725},
    {1880,805},{1975,845},{2229,903},{2376,1083}
}};
// 岗园路：紧邻沧海南区东北缘与致新门，北接白石路、南接高新南九道。
inline constexpr std::array<Vec2,4> gangyuanRoad={{
    {2376,1083},{2585,1340},{2720,1525},{2835,1705}
}};
// 高新南九道：紧邻沧海南区东/东南缘与致诚门，东北接岗园路并延展至远景，西南交汇学府路/高新南十道后延展至地平线。
inline constexpr std::array<Vec2,7> gaoxinSouth9thRoad={{
    {4950,580},{2835,1705},{2665,2045},{2585,2375},{2555,2630},{2535,2865},{2120,5650}
}};

// 召南桥跨白石路进入南区后形成高架交叉口：
// 北侧引桥自立言路东侧马路以东起坡（walk[0]->walk[1] 仅为平地人行横道，不跨路建小桥），且引桥无顶棚；
// 跨白石路主跨（walk[3]->walk[4]）及南侧下桥折返坡道（walk[4]->[5] 左转下坡 -> [5]->[6] 折返小平台向右 180° 折返 -> [6]->[7] 第二段下坡落地）均带顶棚；
// 落地后向前直行穿过致艺楼连廊下方，右手边紧邻致远门。
inline constexpr std::array<Vec3,10> walk={{
    at({1610,1943},.06f), at({1672,1968},.06f), at({1708,1992},.86f),
    at({1745,2018},2.18f), at({1918,2042},2.18f), at({1954,1934},1.15f),
    at({1990,1944},1.10f), at({1958,2014},.06f), at({1932,2115},.06f),
    at({1908,2225},.06f)
}};

// 召南桥南侧交叉口直行接往致艺楼二层的真实 L 形连廊（y=2.18）：
// [0]->[1]->[2] 出天桥平行于致艺楼南侧露天直行；[2]->[3] 向北 90° 转弯后先露天走几步；
// [3]->[4] 随后穿入致艺楼上部体量下方受建筑遮蔽（带暖木吊顶）。
inline constexpr std::array<Vec3,5> bridgeToArt={{
    at({1918,2042},2.18f), at({2040,2034},2.18f), at({2163,2043},2.18f),
    at({2174,2004},2.18f), at({2191,1946},2.18f)
}};

inline constexpr std::array<Vec3,13> mainWalk={{
    at({727,1844},.066f), at({769,1831},.066f), at({819,1792},.066f), at({865,1765},.066f),
    at({911,1754},.066f), at({951,1767},.066f), at({992,1808},.066f), at({1034,1818},.066f), at({1101,1760},.066f),
    at({1099,1716},.066f), at({1138,1682},.066f), at({1176,1718},.066f), at({1199,1684},.066f)
}};
inline constexpr std::array<Vec3,10> southWalk={{
    at({2070,2205},.066f), at({2075,2239},.066f), at({2121,2282},.066f), at({2151,2334},.066f),
    at({2140,2398},.066f), at({2130,2454},.066f), at({2099,2507},.066f),
    at({2065,2545},.066f), at({2075,2595},.066f), at({2099,2632},.066f)
}};

inline constexpr auto newBridgeWalk=makeNewBridgeWalk(at);
enum class Route { Bridge, MainAxis, SouthStudies, NewBridge };
inline constexpr int routeCount=4;

struct RoutePath {
    const wchar_t* name;
    const wchar_t* stops;
    const Vec3* points;
    std::size_t count;
};
inline constexpr std::array<RoutePath,routeCount> routes={{
    {L"召南桥",L"立言门侧 → 2号天桥（召南天桥） → 致远门侧",walk.data(),walk.size()},
    {L"校园主轴",L"立德门侧 → 时光广场 → 天人广场",mainWalk.data(),mainWalk.size()},
    {L"沧海教学区",L"桑田广场 → 致知楼侧 → 致腾楼北侧",southWalk.data(),southWalk.size()},
    {L"新天桥（周南桥）",L"南区餐厅 → 1号天桥（周南桥） → 运动广场",newBridgeWalk.data(),newBridgeWalk.size()}
}};
inline constexpr const RoutePath& path(Route route) { return routes[static_cast<int>(route)]; }

inline float walkLength(Route route=Route::Bridge) {
    float total=0;
    const auto& line=path(route);
    for(std::size_t i=1;i<line.count;++i) total+=length(line.points[i]-line.points[i-1]);
    return total;
}

struct WalkSample { Vec3 position,direction; };

inline WalkSample follow(float arcLength,Route route=Route::Bridge) {
    arcLength=std::max(0.f,arcLength);
    const auto& line=path(route);
    for(std::size_t i=1;i<line.count;++i) {
        const Vec3 edge=line.points[i]-line.points[i-1];
        const float segmentLength=length(edge);
        if(arcLength<=segmentLength || i==line.count-1)
            return {line.points[i-1]+edge*std::min(1.f,arcLength/segmentLength),edge/segmentLength};
        arcLength-=segmentLength;
    }
    return {line.points[line.count-1],normalize(line.points[line.count-1]-line.points[line.count-2])};
}
inline Vec3 pointOnWalk(float arcLength,Route route=Route::Bridge) { return follow(arcLength,route).position; }

} // namespace campus::plan
