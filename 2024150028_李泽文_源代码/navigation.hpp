#pragma once
#include "tour_locations.hpp"
#include <array>
#include <functional>
#include <initializer_list>
#include <limits>
#include <vector>
#include <queue>
#include <utility>

namespace campus::navigation {
static_assert(landmarks.size()==62,"Update the outdoor approach table when landmarks change.");

// Points are outdoor approach points, not building centers. Length is in scene
// units, using the same map scale as Scene::walkSpeed (not survey metres).
struct Result {
    std::vector<Vec3> points;
    float length=0;
    bool found() const { return !points.empty(); }
};

namespace detail {
struct Segment { Vec3 a,b; int bank; bool bridge=false; };
struct Edge { int to; float cost; bool bridge; };
struct Graph {
    std::vector<Vec3> points;
    std::vector<std::vector<Edge>> edges;
    std::array<int,62> approaches{};
    std::vector<Segment> segments;

    int node(Vec3 p) {
        for (int i=0;i<int(points.size());++i)
            if (length(points[i]-p)<.012f) return i;
        points.push_back(p); edges.emplace_back(); return int(points.size())-1;
    }
    void edge(int a,int b,bool bridge) {
        if(a==b) return;
        const float cost=length(points[a]-points[b]);
        for(const auto& e:edges[a]) if(e.to==b) return;
        edges[a].push_back({b,cost,bridge}); edges[b].push_back({a,cost,bridge});
    }
    template<class Range> void road(const Range& line,int bank) {
        for(std::size_t i=1;i<line.size();++i)
            segments.push_back({plan::at(line[i-1],.11f),plan::at(line[i],.11f),bank,false});
    }
    void road(std::initializer_list<Vec2> line,int bank) {
        std::vector<Vec2> v(line); road(v,bank);
    }
    template<class Range> void walk(const Range& line,int bank,bool bridge=false) {
        for(std::size_t i=1;i<line.size();++i) segments.push_back({line[i-1],line[i],bank,bridge});
    }
};
inline float cross2(Vec3 a,Vec3 b) { return a.x*b.z-a.z*b.x; }
inline float projection(Vec3 p,const Segment& s) {
    Vec3 d=s.b-s.a; d.y=0; Vec3 delta=p-s.a; delta.y=0;
    return std::clamp(dot(delta,d)/std::max(1e-8f,dot(d,d)),0.f,1.f);
}
inline Vec3 on(const Segment& s,float t) { return s.a+(s.b-s.a)*t; }

inline Graph makeGraph() {
    using namespace plan;
    Graph g;
    g.approaches.fill(-1);
    // No Baishi, Shennan, Nanhai or Xuefu motor lanes enter this graph.
    std::vector<Vec2> clearLigong(ligongRoad.begin(),ligongRoad.end());
    clearLigong.insert(clearLigong.end()-2,{1690,1400});
    g.road(clearLigong,0); g.road(liyanRoad,0);
    // The drawn centerlines overlap several simplified building footprints.
    // Keep only their clear sections; longer campus alternatives stay available.
    g.road(std::vector<Vec2>(lideRoad.begin(),lideRoad.end()-1),0);
    g.road(std::vector<Vec2>(liyanEast.begin(),liyanEast.begin()+6),0);
    // 立言东路 T 字分叉通往立言门的校内通道（不跨越白石路车行道）。
    g.road({{1578,2195},{1648,2195},{1708,2194}},0);
    g.road(xueshengWestRoad,0);
    g.road(wenkeLoopRoad,0);
    g.road(sportsConnectorRoad,0);
    g.road(southwestLoopRoad,0);
    // 荔山生活区三座餐厅（荔山、实验、荔天）联络步行道，衔接学生西路与周南桥北端。
    g.road({{1272,1236},{1408,1228},{1473,1178},{1503,1294},{1563,1305}},0);
    // 立德门、致诚门、致恒门各自短入口接驳校内主路。
    g.road({gateLide,{682,1820}},0);
    g.road({{2417,2420},gateZhicheng},1);
    g.road({{2328,2742},gateZhiheng},1);
    g.road({{1865,2710},gateZhihe},1);
    // 南区餐厅东向正门广场直通致新门方向沧海东路的步行连线。
    g.road({{2240,1688},{2318,1668},{2377,1650}},1);
    g.road({{2088,1550},{2146,1558},{2195,1630},{2240,1688}},1);
    g.road({{2500,1398},{2296,1219},{2206,1365},{2088,1550},{2006,1780}},1);
    g.road({{1955,2048},{1922,2244},{1960,2200},{2070,2205},{2121,2282},{2151,2334},
            {2130,2454},{2099,2507},{2015,2530},{1879,2584},{1865,2710},
            {1882,2812},{1926,2910},{2057,2905},{2257,2825},{2328,2742},{2415,2650}},1);
    g.road(canghaiEast,1); g.road(canghaiEastSouth,1);
    std::vector<Vec3> clearMain(mainWalk.begin(),mainWalk.begin()+8);
    for(Vec2 p:{Vec2{1060,1790},{1058,1780},{1074,1766}}) clearMain.push_back(at(p,.11f));
    clearMain.insert(clearMain.end(),mainWalk.begin()+8,mainWalk.end());
    g.walk(clearMain,0); g.walk(southWalk,1);
    g.walk(walk,-1,true); g.walk(newBridgeWalk,-1,true);
    // Existing pedestrian paths from campus_ground.cpp. Endpoints at plazas
    // stop outside their pools/buildings; explicit access links are listed below.
    g.road({{1096,1620},{1138,1682},{1187,1730}},0);
    g.road({{1268,1799},{1307,1818}},0);
    g.road({{1101,1760},{1116,1709},{1235,1676},{1349,1637},{1442,1655}},0);
    g.road({{1107,1875},{1196,1870},{1260,1835},{1290,1749},{1400,1663},{1483,1591}},0);
    g.road({{896,2392},{994,2375},{1070,2400},{1210,2400},{1250,2320},{1435,2298},{1525,2200},{1583,2005},{1610,1943}},0);
    g.road({{1312,1904},{1408,1902},{1492,1930},{1610,1943}},0);
    g.road({{1374,1771},{1474,1742},{1544,1655},{1540,1690},{1660,1690},{1670,1610},{1660,1610}},0);
    g.road({{1982,2140},{2013,2179},{2070,2205},{2121,2282},{2225,2298},{2210,2240},{2220,2190},{2195,2145},{2212,2095}},1);
    // Short, individually authored junctions: no nearest-neighbour straight
    // links between arbitrary roads or landmarks are ever generated.
    g.road({{682,1820},{727,1844}},0);
    g.road({{1478,944},{1497,911}},0);
    g.road({{1610,1943},{1642,1968}},0);
    g.road({{1563,1305},{1600,1295},{1675,1290},{1682,1290}},0);
    g.road({{1995,1758},{2006,1780}},1);
    g.road({{1982,2140},{1932,2115}},1);
    g.road({{1908,2225},{1922,2244}},1);
    g.road({{2070,2205},{2145,2165},{2212,2095}},1);
    g.road({{2099,2632},{2130,2605},{2210,2600},{2325,2650},{2415,2650}},1);
    g.road({{1926,2910},{1960,2835},{1985,2750}},1);
    // Northern gate and sports precinct access, following open peripheral
    // alleys rather than using the surrounding main-road carriageways.
    g.road({gateLizhi,{747,550},{800,700},{800,1000},{850,1175},{982,1314}},0);
    g.road({gateLixin,{1710,550},{1710,800},{1699,945}},0);
    g.road({{1433,796},{1360,830},{1280,835},{1275,795}},0);
    g.road({{1358,654},{1320,650},{1220,680}},0);
    g.road({{982,1314},{1020,1270},{1080,1240}},0);
    g.road({{1295,535},{1310,450}},0);
    g.road({{1497,911},{1420,985},{1335,1025}},0);
    g.road({{1694,1110},{1730,1110},{1730,900},{1705,800}},0);
    g.road({{1642,1968},{1660,1790},{1725,1749}},0);
    g.road({{1692,1665},{1725,1749}},0);
    g.road({{1321,1074},alumniPlaza,{1420,985}},0);
    g.road({{1474,1742},shitouwuPlaza,{1583,2005}},0);
    g.road({{1665,1580},{1660,1500},{1665,1460}},0);
    // Library main stair approach and main-axis/standing plaza junction.
    g.road({{1096,1620},{1107,1641}},0);
    g.road({{1199,1684},{1235,1676}},0);
    g.road({{1483,1591},{1535,1560},{1600,1540},{1655,1555},{1670,1610}},0);
    g.road({{1307,1818},{1312,1904}},0);
    g.road({{1374,1771},{1335,1790},{1307,1818}},0);
    // Outside lake shoreline loops, identical to the rendered shoreline path.
    const auto lake=[&](const auto& shore,Vec2 center) {
        std::vector<Vec2> line;
        for(Vec2 p:shore) line.push_back({center.x+(p.x-center.x)*1.145f,center.y+(p.y-center.y)*1.145f});
        line.push_back(line.front()); g.road(line,0);
    };
    lake(upperShore,upperLake); lake(lowerShore,lowerLake);
    g.road({{806,2272},{850,2250},{880,2230}},0);
    g.road({{891,2386},{896,2392}},0);
    g.road({{806,2272},{820,2345},{834,2350}},0);
    // Build true segment intersections. Overpasses only join when heights
    // match, so a bridge/road crossing does not become a ground-level ramp.
    std::vector<std::vector<float>> cuts(g.segments.size(),std::vector<float>{0,1});
    for(std::size_t i=0;i<g.segments.size();++i) for(std::size_t j=i+1;j<g.segments.size();++j) {
        const auto& a=g.segments[i]; const auto& b=g.segments[j];
        if(a.bank>=0 && b.bank>=0 && a.bank!=b.bank) continue;
        const Vec3 d=a.b-a.a,e=b.b-b.a; const float den=cross2(d,e);
        if(std::abs(den)>1e-6f) {
            const float t=cross2(b.a-a.a,e)/den,u=cross2(b.a-a.a,d)/den;
            if(t>=-1e-5f&&t<=1.00001f&&u>=-1e-5f&&u<=1.00001f && std::abs(on(a,t).y-on(b,u).y)<.13f) {
                cuts[i].push_back(std::clamp(t,0.f,1.f)); cuts[j].push_back(std::clamp(u,0.f,1.f));
            }
        }
        // Collinear endpoint/interior joins, including bridge foot heights.
        for(const auto pair: {std::pair<std::size_t,std::size_t>{i,j},{j,i}})
            for(float end:{0.f,1.f}) {
                const Vec3 p=on(g.segments[pair.first],end);
                const float t=projection(p,g.segments[pair.second]);
                Vec3 delta=on(g.segments[pair.second],t)-p;
                if(delta.x*delta.x+delta.z*delta.z<.0001f && std::abs(delta.y)<.13f) cuts[pair.second].push_back(t);
            }
    }
    // Index-aligned outdoor approach hints. Each is projected onto its own
    // bank's authored edges and splits that edge exactly; no shortcut is added.
    const std::array<Vec2,62> hints={{
        gateLide,{718,2955},gateLizhi,{1182,338},gateLixin,gateLiyan,
        {1107,1641},{1187,1730},{1307,1818},{1080,1240},{1335,1025},
        {1705,800},{1310,450},{800,900},{730,1650},{819,1792},{1420,985},
        {1563,1305},{880,2230},{834,2350},{998,2737},{1485,2500},{1725,1749},
        {1838,2040},gateZhiyuan,{2500,1398},gateZhicheng,gateZhiheng,gateZhihe,
        {2006,1780},{2195,2145},{2013,2179},{2240,1688},{2381,1750},
        {2070,2205},{2151,2334},{2325,2666},{2210,2600},{1960,2835},
        {2463,1451},{2444,1505},{2377,1650},{2380,1715},{2220,2190},
        {2212,2095},{2475,1960},{1435,2298},{1665,1460},{1220,680},
        {2047,1357},{1275,795},{1544,1655},{982,1314},
        {715,1445},{1408,1228},{1503,1294},{1473,1178},{1175,2402},{824,2902},
        alumniPlaza,shitouwuPlaza,{1692,1665}
    }};
    std::array<std::size_t,62> approachSegment{}; std::array<float,62> approachT{};
    for(std::size_t k=0;k<hints.size();++k) {
        float best=std::numeric_limits<float>::infinity();
        const bool isBridge=(landmarks[k].point.x==bridgeCenter.x&&landmarks[k].point.y==bridgeCenter.y)||
                            (landmarks[k].point.x==newBridgeCenter.x&&landmarks[k].point.y==newBridgeCenter.y);
        const int bank=landmarks[k].area==Area::South?1:0;
        const Vec3 hint=at(hints[k],.11f);
        for(std::size_t j=0;j<g.segments.size();++j) {
            const auto& s=g.segments[j];
            if(isBridge ? !s.bridge : s.bank!=bank) continue;
            const float t=projection(hint,s); Vec3 d=on(s,t)-hint; d.y=0;
            const float distance=dot(d,d);
            if(distance<best) {best=distance;approachSegment[k]=j;approachT[k]=t;}
        }
        if(std::isfinite(best)) cuts[approachSegment[k]].push_back(approachT[k]);
    }
    // Ground joins use a common walking elevation; preserve each bridge's
    // original ramp and deck elevation, including both intermediate landings.
    for(std::size_t i=0;i<g.segments.size();++i) {
        auto& line=cuts[i]; std::sort(line.begin(),line.end());
        line.erase(std::unique(line.begin(),line.end(),[](float a,float b){return std::abs(a-b)<1e-5f;}),line.end());
        for(std::size_t j=1;j<line.size();++j) {
            auto a=on(g.segments[i],line[j-1]),b=on(g.segments[i],line[j]);
            if(a.y<.14f) a.y=.11f;
            if(b.y<.14f) b.y=.11f;
            g.edge(g.node(a),g.node(b),g.segments[i].bridge);
        }
    }
    for(std::size_t k=0;k<hints.size();++k) {
        if(approachSegment[k]>=g.segments.size()) { g.approaches[k]=-1; continue; }
        auto p=on(g.segments[approachSegment[k]],approachT[k]); if(p.y<.14f)p.y=.11f;
        g.approaches[k]=g.node(p);
    }
    return g;
}
inline const Graph& graph() { static const Graph graph=makeGraph(); return graph; }
} // namespace detail

// Euclidean-distance A*: admissible because every edge costs its 3D length.
// Static outdoor graph, not a navmesh: it cannot infer doors, crowds or closures.
inline Result findRoute(int from,int to) {
    Result out;
    if(from<0||to<0||from>=int(landmarks.size())||to>=int(landmarks.size())) return out;
    const auto& g=detail::graph(); const int start=g.approaches[from],goal=g.approaches[to];
    if(start<0||goal<0) return out;
    std::vector<float> costs(g.points.size(),std::numeric_limits<float>::infinity());
    std::vector<int> parent(g.points.size(),-1);
    using Item=std::pair<float,int>;
    std::priority_queue<Item,std::vector<Item>,std::greater<Item>> pending;
    costs[start]=0;pending.push({length(g.points[start]-g.points[goal]),start});
    while(!pending.empty()) {
        const auto [estimate,u]=pending.top();pending.pop();
        if(estimate>costs[u]+length(g.points[u]-g.points[goal])+.0001f)continue;
        if(u==goal)break;
        for(const auto& e:g.edges[u]) if(costs[u]+e.cost<costs[e.to]) {
            costs[e.to]=costs[u]+e.cost;parent[e.to]=u;
            pending.push({costs[e.to]+length(g.points[e.to]-g.points[goal]),e.to});
        }
    }
    if(!std::isfinite(costs[goal]))return out;
    out.length=costs[goal];
    for(int u=goal;u>=0;u=parent[u]) {out.points.push_back(g.points[u]);if(u==start)break;}
    std::reverse(out.points.begin(),out.points.end());
    return out;
}
} // namespace campus::navigation


