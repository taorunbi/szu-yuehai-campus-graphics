#include "scene.hpp"
#include "district_layout.hpp"

#include <initializer_list>

namespace campus {
namespace {
using campus::plan::at;

std::vector<Vec3> mapped(std::initializer_list<Vec2> points,float height) {
    std::vector<Vec3> line;
    for(Vec2 p:points) line.push_back(at(p,height));
    return line;
}

template<std::size_t Size>
std::vector<Vec3> mapped(const std::array<Vec2,Size>& points,float height) {
    std::vector<Vec3> line;
    line.reserve(Size);
    for(Vec2 p:points) line.push_back(at(p,height));
    return line;
}

Vec3 across(Vec3 a,Vec3 b) { return normalize({b.z-a.z,0,a.x-b.x}); }

struct Random {
    unsigned state=231041;
    float number(float lo,float hi) {
        state=1664525u*state+1013904223u;
        return lo+(hi-lo)*float(state>>8)/16777216.f;
    }
};

} // namespace

void Scene::buildGround() {
    using namespace plan;
    const int site=group("校地和白石路",root);
    part(site,"周边地面",GroundQuad,Grass,placement({4,-.065f,15},{1200,1,1200}),false);
    polygon(site,"北区校园用地",mapped(northBoundary,.009f),Lawn);
    polygon(site,"南区校园用地",mapped(southBoundary,.012f),Lawn);

    // 道路、路缘和标线沿同一中心线展开，分开高度以免深度冲突。
    const int streets=group("白石路和校园道路",site);
    std::vector<Vec3> road;
    for(Vec2 p:baishi) road.push_back(at(p,.055f));
    strip(streets,"白石路浅色人行边带",road,8.01f,Concrete);
    for(Vec3& p:road) p.y=.067f;
    strip(streets,"白石路机动车面",road,6.86f,Road);
    // 仅在校区主段绘制双黄线与车道虚线，并在科技南一路/岗园路十字路口 {2376,1083} 处留出清爽路口净空。
    const Vec3 crossCenter=at({2376,1083},.077f);
    for(size_t i=2;i+1<road.size();++i) {
        Vec3 a=road[i-1], b=road[i];
        const float segLen=length(b-a);
        if(segLen<.1f) continue;
        const Vec3 dir=(b-a)/segLen;
        if(length(a-Vec3{crossCenter.x,a.y,crossCenter.z})<1.f) a=a+dir*4.9f;
        if(length(b-Vec3{crossCenter.x,b.y,crossCenter.z})<1.f) b=b-dir*4.9f;
        const Vec3 n=across(a,b), delta=b-a;
        Vec3 from=a+Vec3{0,.010f,0},to=b+Vec3{0,.010f,0};
        for(float side : {-1.f,1.f}) {
            const Vec3 offset=n*side*.082f;
            strip(streets,"中央双黄线",{from+offset,to+offset},.039f,RoadMark);
        }
        const int count=std::max(1,int(length(delta)/1.04f));
        for(int j=0;j<count;++j) {
            const float start=(j+.11f)/count,end=(j+.57f)/count;
            for(float side : {-1.f,1.f}) {
                const Vec3 lane=n*side*1.59f;
                strip(streets,"分车道虚线",{from+delta*start+lane,from+delta*end+lane},.041f,CourtLine);
            }
        }
    }
    strip(streets,"立功路",mapped(ligongRoad,.048f),2.75f,Road);
    // 立功门内侧荔园小巴回转广场与小型绿化环岛（供全部 3 辆小巴驶至立功门前平滑 180° 掉头折返）。
    part(streets,"立功门回转广场路缘",Cylinder,Concrete,placement(at({1242,430},.022f),{7.10f,.040f,7.10f}),false);
    part(streets,"立功门小巴回转广场",Cylinder,Road,placement(at({1242,430},.030f),{6.50f,.042f,6.50f}),false);
    part(streets,"回转环岛石砌花坛",Cylinder,Stone,placement(at({1242,430},.11f),{1.36f,.16f,1.36f}));
    part(streets,"回转环岛绿篱灌木",Crown,LeafMid,placement(at({1242,430},.34f),{1.05f,.42f,1.05f}));
    strip(streets,"立言路西侧",mapped(liyanRoad,.047f),2.72f,Road);
    strip(streets,"立言路东侧",mapped(liyanEast,.047f),2.72f,Road);
    strip(streets,"立言门校内连道",mapped(liyanGateRoad,.046f),4.65f,Road);
    // 立言东路（小巴环线）与立言门连道 T 字路口斑马线。
    {
        const Vec3 tj=at({1614,2195},.058f);
        const Vec3 tDir=normalize(at({1708,2194})-at({1578,2195}));
        const Vec3 tAcross{-tDir.z,0,tDir.x};
        for(int s=-3;s<=3;++s)
            beam(streets,"T字路口斑马线",tj+tAcross*(s*.56f)-tDir*.48f,tj+tAcross*(s*.56f)+tDir*.48f,.26f,.016f,CourtLine);
    }
    strip(streets,"立德路",mapped(lideRoad,.046f),2.8f,Road);
    strip(streets,"学生西路",mapped(xueshengWestRoad,.046f),2.55f,Road);
    strip(streets,"文科及听荔环路",mapped(wenkeLoopRoad,.045f),2.55f,Road);
    strip(streets,"汇星元平联络路",mapped(sportsConnectorRoad,.045f),2.45f,Road);
    strip(streets,"西南生活区环路",mapped(southwestLoopRoad,.045f),2.50f,Road);
    strip(streets,"沧海路",mapped(canghaiRoad,.044f),2.65f,Road);
    strip(streets,"沧海东侧路",mapped(canghaiEast,.043f),2.50f,Road);
    strip(streets,"沧海东侧南段",mapped(canghaiEastSouth,.043f),2.50f,Road);
    strip(streets,"深南大道",mapped(shennanRoad,.035f),7.75f,Road);
    strip(streets,"南海大道",mapped(nanhaiRoad,.034f),6.9f,Road);
    strip(streets,"学府路",mapped(xuefuRoad,.033f),5.65f,Road);
    // 校园外围新增三条城市道路（含浅色人行边带）：科技南一路、岗园路、高新南九道。
    // 沥青面标高 0.064 高于白石路人行边带（0.055）而微低于白石路沥青面（0.067），十字路口贯通无边带截断。
    strip(streets,"科技南一路边带",mapped(kejiSouth1stRoad,.031f),6.15f,Concrete);
    strip(streets,"科技南一路",mapped(kejiSouth1stRoad,.064f),5.35f,Road);
    strip(streets,"岗园路边带",mapped(gangyuanRoad,.031f),6.00f,Concrete);
    strip(streets,"岗园路",mapped(gangyuanRoad,.064f),5.20f,Road);
    strip(streets,"高新南九道边带",mapped(gaoxinSouth9thRoad,.031f),6.30f,Concrete);
    strip(streets,"高新南九道",mapped(gaoxinSouth9thRoad,.064f),5.50f,Road);
    // 科技南一路—白石路—岗园路标准十字路口四向斑马线。
    {
        const auto addCrosswalk=[&](Vec2 toward,float offsetDist,int halfCount,float pitch) {
            const Vec3 legDir=normalize(at(toward)-at({2376,1083}));
            const Vec3 legAcross{-legDir.z,0,legDir.x};
            const Vec3 center=at({2376,1083},.078f)+legDir*offsetDist;
            for(int s=-halfCount;s<=halfCount;++s)
                beam(streets,"十字路口斑马线",center+legAcross*(s*pitch)-legDir*.78f,
                     center+legAcross*(s*pitch)+legDir*.78f,.30f,.016f,CourtLine);
        };
        addCrosswalk({2229,903},5.05f,3,.64f);   // 科技南一路北口
        addCrosswalk({2585,1340},5.05f,3,.64f);  // 岗园路南口
        addCrosswalk({2123,1271},4.20f,4,.68f);  // 白石路西口
        addCrosswalk({2660,955},4.20f,4,.68f);   // 白石路东口
    }
    // 校门接驳外围道路的清晰入口车行道（标高 0.029 低于内外车行道、高于校地草坪，零深度冲突零出头）。
    strip(streets,"立德门入口",mapped({{445,1883},{539,1852},{582,1852},{682,1820}},.029f),3.35f,Concrete);
    strip(streets,"立志门入口",mapped({{631,454},{701,468},{747,550}},.029f),2.45f,Concrete);
    strip(streets,"立功门入口",mapped({{1131,178},{1159,258},{1182,338}},.029f),3.10f,Concrete);
    strip(streets,"立心门入口",mapped({{1713,478},{1855,445}},.029f),2.65f,Concrete);
    strip(streets,"立业门入口",mapped({{626,3040},{718,2955}},.029f),2.95f,Concrete);
    strip(streets,"致新门入口",mapped({{2500,1398},{2572,1344}},.029f),2.75f,Concrete);
    strip(streets,"致诚门入口",mapped({{2417,2420},{2492,2402},{2606,2423}},.029f),2.85f,Concrete);
    strip(streets,"致恒门入口",mapped({{2328,2742},{2372,2808},{2400,2904}},.029f),2.85f,Concrete);
    strip(streets,"南端教学区步行连线",mapped({{1985,2750},{2099,2632},{2248,2431}},.038f),1.27f,Paving);

    const int pools=group("上文山湖和下文山湖",site);
    const auto lake=[&](const char* label,const auto& shore,Vec2 center) {
        const int w=group(label,pools);
        std::vector<Vec3> water,greenEdge,trail;
        for(Vec2 p : shore) {
            water.push_back(at(p,waterHeight));
            greenEdge.push_back(at({center.x+(p.x-center.x)*1.045f,
                                    center.y+(p.y-center.y)*1.045f},.048f));
            trail.push_back(at({center.x+(p.x-center.x)*1.145f,
                                center.y+(p.y-center.y)*1.145f},.045f));
        }
        trail.push_back(trail.front());
        polygon(w,"岸边绿地",greenEdge,GardenBorder);
        polygon(w,"水面轮廓",water,Lake);
        strip(w,"沿湖步道",trail,.81f,Paving);
    };
    lake("上文山湖",upperShore,upperLake);
    lake("下文山湖",lowerShore,lowerLake);

    // 文山湖两座校内人行拱桥（上文山湖中部拱桥 + 下文山湖中部拱桥），木石栏杆优雅跨水连接两岸步道。
    {
        const auto addLakeBridge=[&](const char* name,Vec2 pA,Vec2 pB,float width,float archLift) {
            const Vec3 a=at(pA,.07f), b=at(pB,.07f);
            const Vec3 mid=(a+b)*.5f;
            const Vec3 diff=b-a;
            const float span=length(diff);
            const float yaw=std::atan2(diff.x,diff.z);
            const int br=group(name,site,translation(mid)*rotationY(yaw));
            // 两岸石质桥台
            for(float end : {-1.f,1.f})
                box(br,"湖桥石桥台",{0,.14f,end*(span*.5f+.15f)},{width+.45f,.32f,.72f},Stone);
            constexpr int segs=8;
            for(int i=0;i<segs;++i) {
                const float u0=float(i)/segs, u1=float(i+1)/segs, um=(u0+u1)*.5f;
                const float z0=(u0-.5f)*span, z1=(u1-.5f)*span, zm=(um-.5f)*span;
                const float y0=std::sin(u0*pi)*archLift, y1=std::sin(u1*pi)*archLift;
                const float ym=(y0+y1)*.5f;
                const float pitch=-std::atan2(y1-y0,z1-z0);
                const float segLen=std::hypot(z1-z0,y1-y0)+.06f;
                const Mat4 segXf=translation({0,ym,zm})*rotationX(pitch);
                part(br,"拱桥石基梁",Cube,Stone,segXf*translation({0,-.09f,0})*scaling({width,.14f,segLen}));
                part(br,"拱桥木铺面",Cube,CourtWood,segXf*translation({0,.02f,0})*scaling({width-.16f,.08f,segLen}),false);
                for(float sx : {-1.f,1.f}) {
                    const float rx=sx*(width*.5f-.07f);
                    part(br,"拱桥扶手",Cube,CourtWood,segXf*translation({rx,.56f,0})*scaling({.08f,.08f,segLen}),false);
                    part(br,"拱桥下横杆",Cube,Metal,segXf*translation({rx,.32f,0})*scaling({.04f,.04f,segLen}),false);
                    box(br,"拱桥立柱",{rx,y0+.30f,z0},{.07f,.58f,.07f},Stone);
                }
            }
            for(float sx : {-1.f,1.f})
                box(br,"拱桥末柱",{sx*(width*.5f-.07f),.30f,span*.5f},{.07f,.58f,.07f},Stone);
        };
        addLakeBridge("上文山湖拱桥",{932,2124},{1128,2128},1.18f,.62f);
        addLakeBridge("下文山湖拱桥",{706,2485},{858,2511},1.08f,.50f);
    }

    // 跨外围市政主干道 4 座人行天桥（深南大道×2：立功门北侧、深大站/立心门；南海大道×2：立德门西侧、立业门西侧）。
    {
        const auto addStreetOverpass=[&](const char* name,Vec2 centerPx,Vec2 roadDirA,Vec2 roadDirB,float span,float deckY) {
            const Vec3 c=at(centerPx,0.f);
            const Vec3 rDir=normalize(at(roadDirB)-at(roadDirA));
            // 桥跨垂直于主干道方向，局部 +Z 沿桥跨方向
            const Vec3 crossDir{-rDir.z,0.f,rDir.x};
            const float yaw=std::atan2(crossDir.x,crossDir.z);
            const int ov=group(name,site,translation(c)*rotationY(yaw));
            constexpr float w=1.72f;
            // 主跨钢箱梁、防滑桥面与轻盈雨棚顶
            box(ov,"天桥主跨箱梁",{0,deckY-.18f,0},{w+.18f,.34f,span},Concrete);
            box(ov,"天桥步行桥面",{0,deckY+.02f,0},{w-.08f,.06f,span},Paving,false);
            box(ov,"天桥白色雨棚",{0,deckY+2.05f,0},{w+.36f,.10f,span-.6f},BridgeRoof);
            for(float sx : {-1.f,1.f}) {
                box(ov,"天桥玻璃护栏",{sx*(w*.5f-.05f),deckY+.46f,0},{.05f,.78f,span},GlassBlue,false);
                box(ov,"天桥上扶手",{sx*(w*.5f-.05f),deckY+.88f,0},{.07f,.06f,span},Metal,false);
            }
            for(int k=-2;k<=2;++k) {
                const float z=k*(span*.20f);
                for(float sx : {-1.f,1.f})
                    box(ov,"雨棚钢立柱",{sx*(w*.5f-.06f),deckY+1.04f,z},{.08f,2.04f,.08f},Metal);
            }
            // 路外两侧落地桥墩与平行人行道下行楼梯（彻底避开车行道）
            const float pierZ=span*.5f-.35f;
            for(float end : {-1.f,1.f}) {
                const float pz=end*pierZ;
                part(ov,"路外天桥桥墩",Cylinder,Stone,placement({0,(deckY-.32f)*.5f,pz},{.56f,deckY-.32f,.56f}));
                box(ov,"天桥端头平台",{0,deckY-.14f,end*(span*.5f+.55f)},{w+.32f,.28f,1.45f},Concrete);
                // 沿主干道一侧顺直下梯（局部 +X 方向，贴人行道外侧）
                constexpr int steps=9;
                const float stairStartX=w*.5f+.15f, stairLen=4.85f;
                for(int st=0;st<steps;++st) {
                    const float u=(st+.5f)/steps;
                    const float sy=deckY*(1.f-u);
                    const float sx=stairStartX+u*stairLen;
                    box(ov,"天桥阶梯",{sx,sy-.08f,end*(span*.5f+.55f)},{.58f,.14f,1.12f},Stone);
                }
                const float pitch=std::atan2(deckY,stairLen);
                const float diag=std::hypot(deckY,stairLen);
                const Mat4 stXf=translation({stairStartX+stairLen*.5f,deckY*.5f,end*(span*.5f+.55f)})*rotationZ(-pitch);
                part(ov,"天桥梯梁",Cube,Concrete,stXf*translation({0,-.18f,0})*scaling({diag,.22f,1.12f}));
                for(float sz : {-.54f,.54f})
                    part(ov,"天桥梯侧扶手",Cube,Metal,stXf*translation({0,.58f,sz})*scaling({diag,.06f,.06f}),false);
            }
        };
        addStreetOverpass("立功门深南大道人行天桥",{1090,204},{907,298},{1330,80},10.6f,3.85f);
        addStreetOverpass("深大站深南大道人行天桥",{1565,-42},{1330,80},{1599,-60},10.6f,3.85f);
        addStreetOverpass("立德门南海大道人行天桥",{418,1834},{269,1564},{445,1883},9.6f,3.85f);
        addStreetOverpass("立业门南海大道人行天桥",{605,2991},{525,2845},{802,3350},9.6f,3.85f);
    }

    const int alleys=group("天人广场轴线与校园步道",site);
    strip(alleys,"北侧入口轴路",mapped({{1096,1620},{1138,1682},{1187,1730},{1218,1773}},.057f),2.02f,Paving);
    strip(alleys,"通往南馆的步道",mapped({{1223,1778},{1278,1814},{1324,1848},{1362,1878}},.058f),1.76f,Stone);
    strip(alleys,"广场横向步道",mapped({{1005,1747},{1116,1709},{1235,1676},{1349,1637},{1442,1655}},.046f),1.28f,Paving);
    strip(alleys,"广场外侧转向",mapped({{1107,1849},{1196,1825},{1290,1749},{1400,1663},{1483,1591}},.049f),1.32f,Paving);
    strip(alleys,"环山及连桥步道",mapped({{896,2392},{994,2375},{1110,2348},{1223,2281},{1435,2298},
        {1525,2200},{1583,2005},{1610,1943}},.041f),1.21f,Paving);
    strip(alleys,"向东步行联络",mapped({{1312,1904},{1408,1902},{1492,1930},{1610,1943}},.047f),1.48f,Paving);
    strip(alleys,"北区平台联络",mapped({{1374,1771},{1474,1742},{1544,1655},{1639,1597}},.047f),1.15f,Paving);
    strip(alleys,"南区广场步径",mapped({{1982,2140},{2013,2179},{2070,2205},{2225,2298},{2212,2095}},.045f),1.60f,Paving);
    // 南区餐厅东向正门前广场通往致新门方向沧海东路的清晰步道，以及接驳新天桥南坡落地步径。
    strip(alleys,"南区餐厅至致新门步道",mapped({{2240,1688},{2318,1668},{2377,1650}},.046f),1.65f,Paving);
    strip(alleys,"南区餐厅北接新天桥步道",mapped({{2146,1558},{2195,1630},{2240,1688}},.045f),1.55f,Paving);
    strip(alleys,"校园主轴导览步道",{mainWalk.begin(),mainWalk.end()},1.66f,Paving);
    strip(alleys,"沧海教学区导览步道",{southWalk.begin(),southWalk.end()},1.51f,Paving);
    for(int i=0;i<8;++i) {
        const Vec3 p=at({1070.f+i*12.2f,1585.f+i*14.0f},.066f);
        beam(alleys,"草地汀步",p+Vec3{-2.03f,0,-.36f},p+Vec3{2.03f,0,.36f},.12f,.024f,Stone);
    }
    // 圆形装置旁另有小水体，完全避开扩大后的天人广场石质外环与草坪边界。
    polygon(alleys,"天人广场侧池",mapped({{968,1822},{994,1806},{1026,1814},{1042,1832},
        {1050,1852},{1074,1864},{1068,1886},{1030,1888},{1010,1900},{994,1872},{966,1868}},waterHeight),Pond);

    const auto field = [&](int siteNode,Vec3 world,float yaw,float width,float size) {
        const int f=group("海边足球场和草皮条带",siteNode,translation(world)*rotationY(yaw));
        box(f,"球场草皮",{0,.085f,0},{width,.12f,size},CourtGreen,false);
        for(int i=0;i<7;++i)
            box(f,"草皮修剪条纹",{0,.150f,(i-3)*size/7.f},{width,.014f,size/14.f},Lawn,false);
        for(float side : {-1.f,1.f}) {
            box(f,"场地边线",{side*width*.456f,.17f,0},{.052f,.011f,size*.908f},CourtLine,false);
            box(f,"底线",{0,.17f,side*size*.454f},{width*.912f,.011f,.055f},CourtLine,false);
            box(f,"球门横杆",{0,.86f,side*size*.459f},{width*.143f,.056f,.057f},CourtLine);
            for(float foot : {-1.f,1.f})
                box(f,"球门直杆",{foot*width*.069f,.51f,side*size*.459f},{.055f,.67f,.054f},CourtLine);
            box(f,"罚球区短边",{0,.172f,side*size*.337f},{width*.39f,.011f,.042f},CourtLine,false);
            for(float edge : {-1.f,1.f})
                box(f,"罚球区长边",{edge*width*.195f,.172f,side*size*.395f},{.042f,.011f,size*.117f},CourtLine,false);
        }
        box(f,"中线",{0,.172f,0},{width*.913f,.011f,.052f},CourtLine,false);
        part(f,"中圈白线",Ring,CourtLine,translation({0,.182f,0})*rotationX(-pi*.5f)*
             scaling({width*.258f,width*.258f,.08f}),false);
    };
    const int sports=group("运动场馆",root);
    field(sports,at({1816,1498}),radians(-22),8.8f,16.8f);
    const int leisure=group("运动广场",sports,translation(at(sportsCourt))*rotationY(sportsCourtYaw));
    box(leisure,"运动广场浅色平台",{0,.38f,0},{10.42f,.75f,13.14f},Concrete);
    box(leisure,"沿桥侧的平台",{0,.89f,3.85f},{9.99f,.38f,4.67f},Stone);
    for(float x : {-2.41f,2.41f}) {
        box(leisure,"球场浅蓝外围",{x,.79f,-2.17f},{4.21f,.043f,7.45f},CourtBlue,false);
        box(leisure,"球场赤色内区",{x,.815f,-2.17f},{3.60f,.021f,6.77f},CourtRed,false);
        for(float z : {-2.8f,2.8f})
            box(leisure,"场地白色边线",{x,.834f,-2.17f+z},{3.4f,.012f,.037f},CourtLine,false);
        for(float d : {-1.69f,1.69f})
            box(leisure,"场地侧线",{x+d,.834f,-2.17f},{.039f,.012f,5.62f},CourtLine,false);
        box(leisure,"中间横线",{x,.835f,-2.17f},{3.4f,.012f,.035f},CourtLine,false);
    }
    // 体育馆围护拆成外墙和可剖屋盖，屋盖下保留木地板、场线与两侧看台。
    const int arena=group("元平体育馆模型与剖视",sports,translation(at(yuanping))*rotationY(radians(14)));
    box(arena,"体育馆基座",{0,.38f,0},{13.88f,.73f,10.31f},Stone);
    for(float side : {-1.f,1.f}) {
        box(arena,"玻璃山墙",{side*6.40f,1.96f,0},{.27f,2.51f,9.60f},GlassBlue);
        box(arena,"侧向玻璃带",{0,1.73f,side*4.69f},{13.02f,2.23f,.21f},GlassBlue);
        for(int row=0;row<4;++row)
            box(arena,"分层看台",{0,.82f+row*.162f,side*(2.49f+row*.48f)},
                {11.26f,.183f,.49f},row%2==0 ? CourtBlue : Concrete);
    }
    box(arena,"室内木地板",{0,.760f,0},{11.96f,.05f,5.25f},CourtWood,false);
    strip(arena,"馆内球场边线",{{-5.69f,.793f,-2.11f},{5.69f,.793f,-2.11f},
          {5.69f,.793f,2.11f},{-5.69f,.793f,2.11f},{-5.69f,.793f,-2.11f}},.043f,CourtLine);
    box(arena,"馆内中线",{0,.793f,0},{.047f,.010f,4.22f},CourtLine,false);
    part(arena,"馆内中圈",Ring,CourtLine,translation({0,.801f,0})*rotationX(-pi*.5f)*
         scaling({1.55f,1.55f,.08f}),false);
    for(float side : {-1.f,1.f}) {
        box(arena,"馆内端区",{side*5.00f,.794f,0},{1.30f,.014f,1.19f},CourtBlue,false);
        box(arena,"端线与篮板支撑",{side*5.90f,1.33f,0},{.11f,1.17f,.11f},Metal);
        box(arena,"室内篮板",{side*5.77f,1.85f,0},{.086f,.38f,.63f},CourtLine);
    }
    for(int j=0;j<12;++j) {
        const float x=(j-5.5f)*1.15f;
        const float top=3.11f+1.54f*std::cos((j-5.5f)*.143f);
        box(arena,"弧形屋盖分瓣",{x,top,0},{1.19f,.29f,10.06f},GymRoof);
    }
}

void Scene::buildBridge() {
    using namespace plan;
    const int bridge=group("跨白石路召南桥",root);
    constexpr Vec3 canopyHeight{0,2.58f,0};
    const int canopy=group("白色廊桥顶棚与立柱",bridge);

    // 1. 北侧入口人行横道（walk[0]->walk[1] 仅平地铺装过立言路东侧马路，不建跨马路小桥）
    //    及主桥段（walk[1]->walk[4]：北侧引桥 walk[1..3] 无顶棚，跨白石路主跨 walk[3..4] 带连续白色顶棚）。
    const std::vector<Vec3> northCrosswalk{walk[0],walk[1]};
    strip(bridge,"召南桥北口平地人行横道",northCrosswalk,2.35f,Paving,false);
    const std::vector<Vec3> mainSpan(walk.begin()+1,walk.begin()+5);
    strip(bridge,"召南桥主跨桥面",mainSpan,3.14f,Concrete,true);
    std::vector<Vec3> mainRoof{walk[3]+canopyHeight,walk[4]+canopyHeight};
    strip(canopy,"跨白石路主跨白色顶棚",mainRoof,3.31f,BridgeRoof,true);

    // 2. 南侧高架交叉口平台 + 顶棚盖板 + 致艺楼二层真实 L 形露天连廊：
    // [0]->[1]->[2] 出召南桥沿致艺楼南侧平行露天延伸；[2] 处 90° 向北折转；[2]->[3] 露天走几步；
    // [3]->[4] 随后无缝接入致艺楼上部挑出孔洞翼下方受建筑遮蔽的二层走道（带暖木吊顶）。
    const Vec3 junction=walk[4];
    const float bridgeYaw=std::atan2(walk[4].x-walk[3].x,walk[4].z-walk[3].z);
    part(bridge,"南侧高架交叉口平台",Cube,Concrete,
         translation(junction-Vec3{0,.11f,0})*rotationY(bridgeYaw)*scaling({3.45f,.22f,3.45f}));
    part(canopy,"南侧交叉口顶棚盖板",Cube,BridgeRoof,
         translation(junction+canopyHeight-Vec3{0,.05f,0})*rotationY(bridgeYaw)*scaling({3.55f,.14f,3.55f}));
    // 白连廊底板与深灰石材走道均从南侧交叉口平台外缘起铺，彻底消除同高面共面闪烁与直行错觉。
    std::vector<Vec3> openArtSpan(bridgeToArt.begin(),bridgeToArt.begin()+4);
    if(openArtSpan.size()>=2) {
        const Vec3 artDir=normalize(openArtSpan[1]-openArtSpan[0]);
        openArtSpan[0]=openArtSpan[0]+artDir*1.72f;
    }
    strip(bridge,"致艺楼二层露天白连廊底板",openArtSpan,2.75f,Plaster,true);
    std::vector<Vec3> openArtPave=openArtSpan;
    if(openArtPave.size()>=2) {
        const Vec3 artDir=normalize(openArtPave[1]-openArtPave[0]);
        openArtPave[0]=openArtPave[0]+artDir*.15f;
    }
    for(Vec3& p : openArtPave) p.y+=.035f;
    strip(bridge,"致艺楼连廊深灰石材走道",openArtPave,2.38f,Road,false);
    // 90° 转角方形平台补角，使南向转北向折角平顺不露缝。
    const float cornerYaw=std::atan2(bridgeToArt[3].x-bridgeToArt[2].x,bridgeToArt[3].z-bridgeToArt[2].z);
    part(bridge,"致艺楼二层转角补角平台",Cube,Plaster,
         translation(bridgeToArt[2]-Vec3{0,.12f,0})*rotationY(cornerYaw)*scaling({2.82f,.24f,2.82f}));
    part(bridge,"致艺楼二层转角深灰石面",Cube,Road,
         translation(bridgeToArt[2]+Vec3{0,.025f,0})*rotationY(cornerYaw)*scaling({2.44f,.03f,2.44f}),false);

    // 3. 南侧下桥折返坡道（均带连续白色顶棚）：
    //    walk[4] 向左（东北）下第一段坡道 -> walk[5]..walk[6] 规整折返小平台向右（偏东侧）180° 丝滑折返
    //    -> walk[6]..walk[7] 第二段坡道平稳落地于致艺楼连廊北侧 -> walk[7..9] 地面直行，右手边紧邻致远门。
    const std::vector<Vec3> rampLeg1{walk[4],walk[5]};
    const std::vector<Vec3> rampTurn{walk[5],walk[6]};
    const std::vector<Vec3> rampLeg2{walk[6],walk[7]};
    const std::vector<Vec3> groundApproach{walk[7],walk[8],walk[9]};
    strip(bridge,"南侧左转第一段下桥坡道",rampLeg1,1.94f,Concrete,true);
    strip(bridge,"南侧折返第二段下桥坡道",rampLeg2,1.94f,Concrete,true);
    strip(bridge,"下桥后致远门前步道",groundApproach,2.25f,Paving,false);
    // 折返处规整小平台与配套白色顶棚（宽度完整覆盖两段并列坡道，折返过渡丝滑不扭曲）。
    const Vec3 turnMid=(walk[5]+walk[6])*.5f;
    const float turnYaw=std::atan2(walk[6].x-walk[5].x,walk[6].z-walk[5].z);
    const float turnSpan=length(walk[6]-walk[5])+2.05f;
    part(bridge,"南侧折返小平台底板",Cube,Concrete,
         translation(turnMid-Vec3{0,.12f,0})*rotationY(turnYaw)*scaling({2.45f,.24f,turnSpan}));
    part(canopy,"南侧折返小平台顶棚",Cube,BridgeRoof,
         translation(turnMid+canopyHeight-Vec3{0,.05f,0})*rotationY(turnYaw)*scaling({2.68f,.14f,turnSpan+.25f}));
    for (float sx : {-1.10f,1.10f}) {
        for (float sz : {-turnSpan*.46f,turnSpan*.46f}) {
            const Vec3 col=transformPoint(translation(turnMid)*rotationY(turnYaw),{sx,canopyHeight.y*.5f,sz});
            box(canopy,"折返平台顶棚立柱",col,{.10f,canopyHeight.y,.10f},Metal);
        }
    }
    // 折返平台外端与两侧闭合玻璃护栏及立杆（内侧面向两段坡道完全敞开，零阻挡）。
    {
        const Mat4 tm=translation(turnMid)*rotationY(turnYaw);
        const auto addTurnRail=[&](Vec3 p0,Vec3 p1) {
            const Vec3 wa=transformPoint(tm,p0), wb=transformPoint(tm,p1);
            beam(bridge,"折返平台边梁",wa,wb,.12f,.12f,Plaster);
            beam(bridge,"折返平台玻璃护栏",wa+Vec3{0,.32f,0},wb+Vec3{0,.32f,0},.045f,.50f,LobbyGlass);
            beam(bridge,"折返平台金属扶手",wa+Vec3{0,.58f,0},wb+Vec3{0,.58f,0},.072f,.072f,Metal);
            for (float u : {0.f,.5f,1.f}) {
                const Vec3 p=wa+(wb-wa)*u;
                box(bridge,"折返平台栏杆立柱",{p.x,p.y+.28f,p.z},{.06f,.56f,.06f},Metal);
            }
        };
        addTurnRail({1.16f,0,-turnSpan*.48f},{1.16f,0,turnSpan*.48f});
        addTurnRail({-1.16f,0,-turnSpan*.48f},{1.16f,0,-turnSpan*.48f});
        addTurnRail({-1.16f,0,turnSpan*.48f},{1.16f,0,turnSpan*.48f});
    }
    // 两段折返下坡连续顶棚面（与主跨、折返小平台平滑相接）。
    strip(canopy,"第一段下桥坡道顶棚",{walk[4]+canopyHeight,walk[5]+canopyHeight},2.16f,BridgeRoof,true);
    strip(canopy,"第二段下桥坡道顶棚",{walk[6]+canopyHeight,walk[7]+canopyHeight},2.16f,BridgeRoof,true);

    // 统一辅助函数：为一段高架桥面生成主梁、边梁、护栏立柱、可选透明玻璃栏板、扶手及顶棚；
    // 支持按左右侧独立设定起止退让量（trimLeftStart/End, trimRightStart/End），在交叉口与折返平台开口处留出干净缺口零穿模。
    const auto buildBridgeSegment=[&](Vec3 a,Vec3 b,float halfWidth,bool hasCanopy,bool hasBeam,bool hasGlass,
                                      float trimLeftStart=0.f,float trimLeftEnd=0.f,
                                      float trimRightStart=0.f,float trimRightEnd=0.f) {
        const Vec3 delta=b-a, normal=across(a,b);
        const float segLen=std::max(.01f,length(delta));
        const Vec3 dir=delta/segLen;
        if(hasBeam)
            beam(bridge,"桥体主梁",a-Vec3{0,.122f,0},b-Vec3{0,.122f,0},halfWidth*1.86f,.228f,Plaster);
        if(hasCanopy) {
            const Vec3 ceiling=canopyHeight-Vec3{0,.085f,0};
            beam(canopy,"薄顶棚底板",a+ceiling,b+ceiling,halfWidth*2.05f,.13f,BridgeRoof);
        }
        for(float side : {-1.f,1.f}) {
            const Vec3 rim=normal*(halfWidth*side);
            if(hasCanopy) {
                const Vec3 p=a+delta*.45f+rim;
                box(canopy,"廊桥立柱",p+canopyHeight*.5f,{.108f,canopyHeight.y,.108f},Metal);
            }
            // across(a,b) 对应行人左侧（side=+1），右侧为 side=-1。
            const float tStart=side>0.f ? trimLeftStart : trimRightStart;
            const float tEnd=side>0.f ? trimLeftEnd : trimRightEnd;
            if(tStart+tEnd>=segLen-.20f) continue;
            const Vec3 ra=a+dir*tStart+rim, rb=b-dir*tEnd+rim;
            const Vec3 rDelta=rb-ra;
            const Vec3 rise{0,.58f,0};
            beam(bridge,"桥面边梁",ra,rb,.125f,.125f,Plaster);
            if(hasGlass)
                beam(bridge,"召南桥透明玻璃护栏",ra+Vec3{0,.31f,0},rb+Vec3{0,.31f,0},.045f,.50f,LobbyGlass);
            beam(bridge,"扶手横管",ra+rise,rb+rise,.074f,.074f,Metal);
            const int posts=std::max(1,int(length(rDelta)/1.12f));
            for(int j=0;j<=posts;++j) {
                const Vec3 p=ra+rDelta*(float(j)/posts);
                box(bridge,"栏杆立柱",{p.x,p.y+.28f,p.z},{.062f,.56f,.066f},Metal);
            }
        }
    };

    // 北侧引桥（mainSpan[0->1], [1->2]）保持纯金属栏杆且无顶棚；
    // 跨白石路主跨（mainSpan[2->3] = walk[3->4]）带白色顶棚与透明玻璃护栏，并在左侧末端退让 1.72 单位留出向左下桥缺口。
    buildBridgeSegment(mainSpan[0],mainSpan[1],1.44f,false,mainSpan[0].y>.1f || mainSpan[1].y>.1f,false);
    buildBridgeSegment(mainSpan[1],mainSpan[2],1.44f,false,true,false);
    buildBridgeSegment(mainSpan[2],mainSpan[3],1.44f,true,true,true, 0.f,1.72f, 0.f,0.f);

    // 致艺楼二层露天连廊段 [0->1], [1->2], [2->3]：白色薄箱梁、双侧无框玻璃护栏、细黑金属顶扶手与白色圆柱。
    // 第 1 段 [0->1] 左侧（面向下桥坡道）起点退让 1.95 单位，使召南桥交叉口向左下桥缺口完全通畅不穿模。
    for(size_t i=1;i<bridgeToArt.size();++i) {
        const Vec3 a=bridgeToArt[i-1], b=bridgeToArt[i], normal=across(a,b);
        const Vec3 dir=normalize(b-a);
        const bool openSection=(i<=3);
        if(openSection)
            beam(bridge,"致艺楼连廊白色箱梁",a-Vec3{0,.13f,0},b-Vec3{0,.13f,0},2.66f,.24f,Plaster);
        for(float side : {-1.f,1.f}) {
            if(!openSection && side<0.f) continue; // 遮蔽段内侧向致艺楼内院开门厅，外侧保留护栏。
            const float startTrim=(i==1) ? (side>0.f ? 1.98f : .22f) : 0.f;
            const Vec3 ra=a+dir*startTrim, rb=b;
            const Vec3 rim=normal*(1.30f*side);
            beam(bridge,"致艺楼连廊玻璃护栏",ra+rim+Vec3{0,.34f,0},rb+rim+Vec3{0,.34f,0},.05f,.56f,LobbyGlass);
            beam(bridge,"致艺楼连廊细金属扶手",ra+rim+Vec3{0,.64f,0},rb+rim+Vec3{0,.64f,0},.065f,.055f,Metal);
        }
        if(openSection) {
            const Vec3 mid=(a+b)*.5f;
            for(float side : {-1.f,1.f}) {
                const Vec3 p=mid+normal*(.95f*side);
                part(bridge,"致艺楼连廊白色圆柱",Cylinder,Plaster,placement({p.x,(p.y-.16f)*.5f,p.z},{.30f,p.y-.16f,.30f}));
            }
        }
    }
    // 南侧两段折返下桥坡道：均配透明玻璃护栏与顶棚，起止端在交叉口与折返小平台处精确退让，零穿模零横杆阻挡。
    buildBridgeSegment(walk[4],walk[5],.88f,true,true,true, 1.72f,1.22f, 1.72f,1.22f);
    buildBridgeSegment(walk[6],walk[7],.88f,true,true,true, 1.22f,0.f, 1.22f,0.f);

    // 桥墩避开白石路车行道，同时支撑南侧交叉口、致艺楼连廊转角与折返平台。
    const Vec3 pierOffset=across(walk[3],walk[4])*.81f;
    for(const Vec3 footing : {walk[2],walk[3],walk[4]}) {
        for(float side : {-1.f,1.f}) {
            const Vec3 p=footing+pierOffset*side;
            box(bridge,"主跨落地桥墩",{p.x,(p.y-.20f)*.5f,p.z},{.29f,p.y-.20f,.29f},Concrete);
        }
    }
    for(const Vec3 p : {bridgeToArt[1],bridgeToArt[2],walk[5],walk[6],(walk[6]+walk[7])*.5f}) {
        if(p.y>.35f)
            part(bridge,"南侧连廊及坡道圆柱墩",Cylinder,Plaster,placement({p.x,(p.y-.16f)*.5f,p.z},{.32f,p.y-.16f,.32f}));
    }

    const Vec3 name=(walk[3]+walk[4])*.5f+Vec3{0,.28f,0}+across(walk[3],walk[4])*1.49f;
    const float yaw=std::atan2(walk[4].z-walk[3].z,walk[3].x-walk[4].x);
    part(bridge,"桥名牌",GroundQuad,SignBridge,signPose(name,1.70f,.30f,yaw),false);
}

void Scene::buildGarden() {
    using namespace plan;
    const int garden=group("文山湖与荔园绿化",root);
    const int hill=group("杜鹃山多峰山脊程序化地形",garden);
    // 多峰自然山脊高度场（主峰 7.45 + 东北次峰 5.45 + 西南山肩 4.55 + 柔和山脊肌理），
    // 严格坐落于汇智楼以南、上文山湖以东的绿谷内（与汇智楼零穿模），外缘余弦归零闭合适合三维打印。
    const Vec3 hillCenter=at(dujuanHill,.012f);
    constexpr float hillRx=11.4f, hillRz=9.3f, hillYaw=-.18f;
    const float hc=std::cos(hillYaw), hs=std::sin(hillYaw);
    const auto hillLocalHeight=[&](float lx,float lz) -> float {
        const float u=lx/hillRx, v=lz/hillRz;
        const float r2=u*u+v*v;
        if(r2>=1.f) return 0.f;
        const float env=std::pow(.5f*(1.f+std::cos(pi*std::sqrt(r2))),.88f);
        const auto peak=[&](float cx,float cz,float sx,float sz,float h) {
            const float dx=(lx-cx)/sx, dz=(lz-cz)/sz;
            return h*std::exp(-.5f*(dx*dx+dz*dz));
        };
        float h=peak(.4f,.4f,4.9f,4.1f,7.45f)
               +peak(4.2f,1.4f,3.9f,3.6f,5.45f)
               +peak(-4.3f,1.6f,3.8f,3.4f,4.55f)
               +peak(-1.4f,-2.5f,3.4f,2.9f,3.10f);
        h+=.42f*std::sin(lx*.48f+lz*.31f)*std::cos(lx*.24f-lz*.52f);
        return std::max(0.f,h*env);
    };
    const auto hillWorldPos=[&](float lx,float lz,float extraY=0.f) -> Vec3 {
        const float y=hillLocalHeight(lx,lz);
        return {hillCenter.x+lx*hc+lz*hs, hillCenter.y+y+extraY, hillCenter.z-lx*hs+lz*hc};
    };
    {
        constexpr int rings=28, sectors=48;
        const auto sample=[&](int r,int k) -> Vertex {
            const float rho=float(r)/rings;
            const float theta=2*pi*k/sectors;
            const float lx=rho*hillRx*std::cos(theta), lz=rho*hillRz*std::sin(theta);
            const float y=hillLocalHeight(lx,lz);
            constexpr float eps=.14f;
            const float gx=(hillLocalHeight(lx+eps,lz)-hillLocalHeight(lx-eps,lz))/(2.f*eps);
            const float gz=(hillLocalHeight(lx,lz+eps)-hillLocalHeight(lx,lz-eps))/(2.f*eps);
            const Vec3 ln=normalize({-gx,1.f,-gz});
            const Vec3 wp{hillCenter.x+lx*hc+lz*hs, hillCenter.y+y, hillCenter.z-lx*hs+lz*hc};
            const Vec3 wn=normalize({ln.x*hc+ln.z*hs, ln.y, -ln.x*hs+ln.z*hc});
            return {wp,wn,{wp.x/16.f,-wp.z/16.f}};
        };
        Vertices mesh;
        mesh.reserve(rings*sectors*6);
        for(int r=0;r<rings;++r) {
            for(int k=0;k<sectors;++k) {
                const Vertex a=sample(r,k), b=sample(r+1,k), d=sample(r,k+1), e=sample(r+1,k+1);
                if(r>0) { mesh.push_back(a); mesh.push_back(e); mesh.push_back(d); }
                mesh.push_back(a); mesh.push_back(b); mesh.push_back(e);
            }
        }
        addShape(hill,"杜鹃山自然山体",std::move(mesh),Lawn,false);
    }
    Random rng;
    // 棱角分明的裸露山石露头（倾斜多面体岩块簇）：嵌于陡坡与山脊转折处，避免圆润鹅卵石观感。
    const std::array<Vec3,15> rockSpots={{
        {-2.8f,-1.8f,1.25f},{-1.6f,-3.0f,1.10f},{1.2f,-3.4f,1.20f},
        {3.5f,-1.6f,1.35f},{5.2f,.5f,1.18f},{5.4f,2.6f,1.25f},
        {2.4f,3.6f,1.12f},{-.8f,3.6f,1.22f},{-3.6f,3.2f,1.30f},
        {-5.8f,1.4f,1.20f},{-5.4f,-1.2f,1.15f},{1.8f,1.8f,1.08f},
        {-2.2f,1.2f,1.18f},{3.6f,2.5f,1.12f},{-3.8f,-2.8f,1.10f}
    }};
    for(const Vec3& spot : rockSpots) {
        const Vec3 wp=hillWorldPos(spot.x,spot.y,-.18f);
        const float s=spot.z;
        const float yaw=rng.number(0.f,2*pi);
        part(hill,"山坡棱角主岩",Frustum,MountainRock,
             translation(wp)*rotationY(yaw)*rotationX(rng.number(-.28f,.28f))*rotationZ(rng.number(-.26f,.26f))*
             scaling({s*1.55f,s*.95f,s*1.18f}));
        part(hill,"伴生峭壁岩块",Cube,MountainRock,
             translation(wp+Vec3{rng.number(-.55f,.55f),-.12f,rng.number(-.55f,.55f)})*
             rotationY(yaw+.9f)*rotationX(rng.number(-.35f,.35f))*rotationZ(rng.number(-.30f,.30f))*
             scaling({s*1.05f,s*.68f,s*.82f}));
    }
    // 蜿蜒登山石阶步道：自西南山麓沿山脊曲线攀至杜鹃山主峰观景平台。
    constexpr int stepCount=22;
    for(int i=0;i<=stepCount;++i) {
        const float u=float(i)/stepCount;
        const float lx=-8.6f*(1.f-u)+.4f*u+std::sin(u*pi*1.35f)*2.1f;
        const float lz=4.8f*(1.f-u)+.4f*u-std::sin(u*pi*1.1f)*1.7f;
        const float un=std::min(1.f,u+.035f);
        const float lxn=-8.6f*(1.f-un)+.4f*un+std::sin(un*pi*1.35f)*2.1f;
        const float lzn=4.8f*(1.f-un)+.4f*un-std::sin(un*pi*1.1f)*1.7f;
        const Vec3 p=hillWorldPos(lx,lz,.06f), pn=hillWorldPos(lxn,lzn,.06f);
        const float yaw=std::atan2(pn.x-p.x,pn.z-p.z);
        part(hill,"登山石阶",Cube,Stone,placement(p,{1.08f,.14f,.68f},yaw),false);
    }
    // 杜鹃山主峰观景石台与深色木凉亭。
    const Vec3 summit=hillWorldPos(.4f,.4f,.04f);
    part(hill,"山顶石质观景台",Cylinder,Stone,placement(summit,{2.55f,.24f,2.55f}));
    for(int c=0;c<4;++c) {
        const float a=c*pi*.5f+pi*.25f;
        box(hill,"观景亭木柱",summit+Vec3{std::cos(a)*.82f,.78f,std::sin(a)*.82f},{.13f,1.38f,.13f},CourtWood);
    }
    part(hill,"观景亭歇山屋盖",Frustum,Brick,placement(summit+Vec3{0,1.64f,0},{2.55f,.54f,2.55f}));
    // 漫山粉紫色杜鹃花丛（贴坡种植，呼应“杜鹃山”名片）。
    for(int j=0;j<28;++j) {
        const float ang=rng.number(0.f,2*pi);
        const float rad=rng.number(.18f,.84f);
        const float lx=rad*hillRx*std::cos(ang), lz=rad*hillRz*std::sin(ang);
        if(std::hypot(lx-.4f,lz-.4f)<1.95f) continue;
        const Vec3 wp=hillWorldPos(lx,lz,.14f);
        const float w=rng.number(.64f,1.18f);
        part(hill,"杜鹃花灌木丛",Crown,AzaleaPink,placement(wp,{w,w*.56f,w*.95f},rng.number(0.f,2*pi)),false);
    }

    const auto tree=[&](Vec3 ground,float scale,bool palm) {
        const int t=group(palm ? "天人广场棕榈" : "荔园阔叶树",garden,
                          translation(ground)*scaling({scale,scale,scale}));
        if(palm) {
            part(t,"棕榈树干",Frustum,Bark,placement({0,1.8f,0},{.21f,3.59f,.21f}));
            for(int j=0;j<8;++j)
                part(t,"羽状叶片",PalmLeaf,j%3==0 ? LeafLight : LeafMid,
                    translation({0,3.55f,0})*rotationY(j*2*pi/8.f)*rotationX(rng.number(-.12f,.13f))*
                    scaling({1,1,rng.number(.65f,1.08f)}));
            return;
        }
        part(t,"树干",Frustum,Bark,placement({0,1.05f,0},{.28f,2.10f,.28f}));
        for(int j=0;j<4;++j) {
            const float angle=j*2*pi/4+rng.number(-.14f,.14f);
            const float d=rng.number(.40f,.68f),width=rng.number(1.28f,1.69f);
            part(t,"分簇树冠",Crown,j%2 ? LeafMid : LeafDeep,
                 placement({std::sin(angle)*d,rng.number(2.20f,2.73f),std::cos(angle)*d},
                           {width,width*1.01f,width},angle));
        }
        part(t,"树冠顶簇",Crown,LeafLight,placement({-.04f,3.15f,.09f},{1.71f,1.45f,1.64f}));
    };
    // 棕榈列植沿扩大后的天人广场外缘环绕（半径约 10.6~12.6 单位），绝不侵入石板广场或倒影池。
    for(Vec2 p : {Vec2{1088,1695},{1068,1735},{1054,1782},{1072,1842},{1245,1618},
                   {1298,1648},{1335,1688},{1348,1828},{1318,1898},{1235,1920}})
        tree(at(p,.046f),rng.number(.85f,1.10f),true);
    // 手工景观树：已清除白石路及校道侵入点，避开扩大后的天人广场、新增北区校道与听荔餐厅轮廓。
    for(Vec2 p : {Vec2{930,1510},{966,1540},{1170,1585},{1243,1590},{1357,1680},
        {1411,1741},{1490,1801},{1205,1945},{1165,1935},{1099,1925},{1082,1890},
        {952,1945},{899,1975},{850,2037},{855,2113},{881,2160},{847,2228},{858,2280},
        {925,2355},{964,2350},{990,2340},{1077,2314},{1146,2224},{1165,2160},{1213,2042},
        {992,2455},{906,2508},{881,2590},{851,2681},{798,2720},{725,2620},{692,2514},
        {1443,1990},{1528,2001},{1547,1892},{1594,1879},{1607,1750},{1579,1685},
        {1608,1505},{1712,1871},{1797,1921},{2046,1752},{2101,1801},
        {1965,2243},{1995,2243},{2021,2250},{2049,2267},{2103,2338},
        {2095,2280},{2167,2241},{2252,2192},{2275,1980},{2287,1940},{2244,1886},
        {1891,2135},{1688,2310},{1658,2290},{1832,2378},{1662,2355},{1631,2508},
        {1268,1195},{1305,1185},{1364,1138},{1227,1134},{1442,1032},
        {1182,1032},{1090,1020},{965,1050},{930,1104},{979,1200},{1114,1218},
        {740,1330},{825,1340},{841,1420},{1315,1558},{1360,1595}})
        tree(at(p,.029f),rng.number(.83f,1.31f),false);

    // 杜鹃山密植林木（约 72 棵）：按真实多峰高度场精准落根，避开山顶观景亭。
    for(int j=0;j<82;++j) {
        const float u=rng.number(-1.f,1.f), v=rng.number(-1.f,1.f);
        const float r2=u*u+v*v;
        if(r2>=.86f) continue;
        const float lx=u*hillRx, lz=v*hillRz;
        if(std::hypot(lx-.4f,lz-.4f)<2.15f) continue;
        tree(hillWorldPos(lx,lz,-.14f),rng.number(.58f,.98f),false);
    }
    // 道路退距校验：防止林带随机树种到白石路或任何校道沥青路面上。
    const auto farFromRoad=[&](Vec3 wp,const auto& roadPts,float clearance) -> bool {
        for(std::size_t k=1;k<roadPts.size();++k) {
            const Vec3 a=at(roadPts[k-1]), b=at(roadPts[k]);
            const float dx=b.x-a.x, dz=b.z-a.z, l2=dx*dx+dz*dz;
            const float t=l2>1e-5f ? std::clamp(((wp.x-a.x)*dx+(wp.z-a.z)*dz)/l2,0.f,1.f) : 0.f;
            if(std::hypot(wp.x-(a.x+dx*t),wp.z-(a.z+dz*t))<clearance) return false;
        }
        return true;
    };
    const auto clearOfAllRoads=[&](Vec2 mp) -> bool {
        const Vec3 wp=at(mp);
        if(length(wp-at(zhaoXi))<5.8f || length(wp-at({1242,430}))<4.5f) return false;
        return farFromRoad(wp,baishi,4.9f) && farFromRoad(wp,shennanRoad,4.5f) &&
               farFromRoad(wp,nanhaiRoad,4.2f) && farFromRoad(wp,xuefuRoad,3.6f) &&
               farFromRoad(wp,kejiSouth1stRoad,3.5f) && farFromRoad(wp,gangyuanRoad,3.5f) &&
               farFromRoad(wp,gaoxinSouth9thRoad,3.6f) && farFromRoad(wp,liyanGateRoad,2.3f) &&
               farFromRoad(wp,ligongRoad,2.1f) && farFromRoad(wp,lideRoad,2.1f) &&
               farFromRoad(wp,liyanRoad,2.1f) && farFromRoad(wp,liyanEast,2.1f) &&
               farFromRoad(wp,xueshengWestRoad,2.0f) && farFromRoad(wp,wenkeLoopRoad,2.0f) &&
               farFromRoad(wp,sportsConnectorRoad,2.0f) && farFromRoad(wp,southwestLoopRoad,2.0f) &&
               farFromRoad(wp,canghaiRoad,2.1f) && farFromRoad(wp,canghaiEast,2.0f) &&
               farFromRoad(wp,canghaiEastSouth,2.0f);
    };
    // 校图西侧荔枝林和沿边绿带。仅在教学、运动和宿舍片区之间的空地布置树群。
    struct Grove { Vec2 center,reach; int samples; };
    const Grove groves[]={
        {{246,953},{148,148},43},{{285,1198},{102,211},36},{{475,1215},{105,58},20},
        {{881,923},{108,143},27},{{891,3102},{111,93},20},{{1115,3112},{114,85},22},
        {{1365,2859},{93,133},23},{{1580,2689},{58,125},14},{{2372,1575},{22,34},7}
    };
    for(const auto& grove:groves) {
        for(int i=0;i<grove.samples;++i) {
            const float u=rng.number(-1,1),v=rng.number(-1,1);
            if(u*u+v*v>=1) continue;
            const Vec2 mp{grove.center.x+u*grove.reach.x,grove.center.y+v*grove.reach.y};
            if(!clearOfAllRoads(mp)) continue;
            tree(at(mp,.023f),rng.number(.65f,1.21f),false);
        }
    }

    // 三只精细层级黑天鹅：流线躯干 + 双侧叠层羽翼 + 翘尾 + 三段优雅 S 形脖颈 + 橘红喙 + V 形水面尾波。
    for(int& swan : swans) {
        swan=group("文山湖黑天鹅",garden,identity(),true);
        part(swan,"浮在水面的躯干",Ball,Hair,placement({0,.105f,-.02f},{.50f,.24f,.96f}));
        for(float side : {-1.f,1.f}) {
            part(swan,"外侧拱起羽翼",Ball,Hair,
                 translation({side*.215f,.168f,-.06f})*rotationZ(side*-.22f)*rotationY(side*.10f)*scaling({.13f,.21f,.68f}));
            part(swan,"羽翼上沿暗羽",Ball,WindowDark,
                 translation({side*.165f,.212f,-.14f})*rotationZ(side*-.14f)*scaling({.11f,.15f,.48f}));
            // 水面 V 形尾迹涟漪，增强游动动感。
            part(swan,"水面尾迹波纹",GroundQuad,CourtLine,
                 placement({side*.24f,.004f,-.62f},{.032f,1.f,.56f},side*.34f),false);
        }
        part(swan,"上翘尾羽",Frustum,Hair,
             translation({0,.175f,-.46f})*rotationX(-.92f)*scaling({.18f,.30f,.14f}));
        // 三段优雅 S 形曲颈。
        part(swan,"颈部下段",Cylinder,Hair,
             translation({0,.245f,.31f})*rotationX(.38f)*scaling({.098f,.25f,.105f}));
        part(swan,"颈部中段",Cylinder,Hair,
             translation({0,.415f,.355f})*rotationX(-.10f)*scaling({.086f,.23f,.090f}));
        part(swan,"颈部上弯",Cylinder,Hair,
             translation({0,.535f,.355f})*rotationX(.42f)*scaling({.076f,.13f,.080f}));
        part(swan,"头部",Ball,Hair,placement({0,.568f,.392f},{.132f,.128f,.168f}));
        part(swan,"亮橘红喙",Frustum,BarrierRed,
             translation({0,.555f,.495f})*rotationX(pi*.52f)*scaling({.086f,.125f,.068f}));
        part(swan,"喙尖细白带",Frustum,CourtLine,
             translation({0,.548f,.540f})*rotationX(pi*.52f)*scaling({.048f,.032f,.040f}),false);
    }
}

} // namespace campus
