#include "scene.hpp"
#include "district_layout.hpp"

namespace campus {
namespace {
struct ShuttleLoopData {
    std::vector<Vec3> fwd, rev, southFwd, southRev;
    float lenFwd=1.f, lenRev=1.f, lenSouthFwd=1.f, lenSouthRev=1.f, revBaseFrac=0.f;
};
const ShuttleLoopData& shuttleLoops() {
    static const ShuttleLoopData data=[&] {
        ShuttleLoopData out;
        using namespace plan;
        const Vec3 turnApex=at({1242,430},.052f)+normalize(at({1236,420})-at({1295,535}))*1.65f;
        const auto appendLigongTurnaround=[](std::vector<Vec3>& pts) {
            const Vec3 tc=at({1242,430},.052f);
            const Vec3 upDir=normalize(at({1236,420})-at({1295,535}));
            const Vec3 rightDir{-upDir.z,0.f,upDir.x};
            constexpr float R=1.65f;
            pts.push_back(at(ligongRoad[5],.052f));
            pts.push_back(at(ligongRoad[4],.052f));
            pts.push_back(at(ligongRoad[3],.052f));
            pts.push_back(at(ligongRoad[2],.052f));
            pts.push_back(tc-upDir*3.6f);
            pts.push_back(tc-upDir*1.8f+rightDir*(R*.68f));
            constexpr int arcSteps=8;
            for(int k=0;k<=arcSteps;++k) {
                const float ang=pi*float(k)/float(arcSteps);
                pts.push_back(tc+rightDir*(R*std::cos(ang))+upDir*(R*std::sin(ang)));
            }
            pts.push_back(tc-upDir*1.8f-rightDir*(R*.68f));
            pts.push_back(tc-upDir*3.6f);
            pts.push_back(at(ligongRoad[2],.052f));
            pts.push_back(at(ligongRoad[3],.052f));
            pts.push_back(at(ligongRoad[4],.052f));
            pts.push_back(at(ligongRoad[5],.052f));
        };
        for (Vec2 pt : lideRoad) out.fwd.push_back(at(pt,.052f));
        appendLigongTurnaround(out.fwd);
        for (std::size_t i=6;i<ligongRoad.size();++i) out.fwd.push_back(at(ligongRoad[i],.052f));
        for (std::size_t i=1;i<liyanEast.size();++i) out.fwd.push_back(at(liyanEast[i],.052f));
        for (int i=7;i>=0;--i) out.fwd.push_back(at(liyanRoad[i],.052f));

        for (int i=0;i<=7;++i) out.rev.push_back(at(liyanRoad[i],.052f));
        for (int i=int(liyanEast.size())-2;i>=0;--i) out.rev.push_back(at(liyanEast[i],.052f));
        for (int i=int(ligongRoad.size())-2;i>=6;--i) out.rev.push_back(at(ligongRoad[i],.052f));
        appendLigongTurnaround(out.rev);
        for (int i=int(lideRoad.size())-1;i>=0;--i) out.rev.push_back(at(lideRoad[i],.052f));

        const auto computeLen=[](const std::vector<Vec3>& loop) {
            float total=0;
            for (std::size_t i=0;i<loop.size();++i) total+=length(loop[(i+1)%loop.size()]-loop[i]);
            return std::max(1.f,total);
        };
        const auto arcToPoint=[](const std::vector<Vec3>& loop,Vec3 target) {
            float acc=0, bestDist=1e9f, bestArc=0;
            for (std::size_t i=0;i<loop.size();++i) {
                const float d=length(loop[i]-target);
                if(d<bestDist) { bestDist=d; bestArc=acc; }
                acc+=length(loop[(i+1)%loop.size()]-loop[i]);
            }
            return bestArc;
        };
        // 沧海南区环线：致新门 → 南区餐厅 → 致艺楼 → 致远门 → 致和门 → 致腾/致原/致恒门 → 致诚门 → 春笛/夏筝/秋瑟/冬筑 → 致新门
        for (Vec2 pt : canghaiRoad) out.southFwd.push_back(at(pt,.052f));
        out.southFwd.push_back(at(canghaiEastSouth[0],.052f));
        for (int i=int(canghaiEast.size())-2;i>=1;--i) out.southFwd.push_back(at(canghaiEast[i],.052f));
        out.southRev.assign(out.southFwd.rbegin(),out.southFwd.rend());

        out.lenFwd=computeLen(out.fwd);
        out.lenRev=computeLen(out.rev);
        out.lenSouthFwd=computeLen(out.southFwd);
        out.lenSouthRev=computeLen(out.southRev);
        const float fFwd=arcToPoint(out.fwd,turnApex)/out.lenFwd;
        const float fRev=arcToPoint(out.rev,turnApex)/out.lenRev;
        float diff=std::fmod(fRev-fFwd-(1.f/6.f),1.f);
        if(diff<0.f) diff+=1.f;
        out.revBaseFrac=diff;
        return out;
    }();
    return data;
}
void sampleShuttlePose(const std::vector<Vec3>& loop,float loopLen,float arc,Vec3& pos,Vec3& dir) {
    float s=std::fmod(arc,loopLen);
    if(s<0.f) s+=loopLen;
    pos=loop.front(); dir={0,0,1};
    for (std::size_t i=0;i<loop.size();++i) {
        const Vec3 a=loop[i], nextPt=loop[(i+1)%loop.size()];
        const float seg=length(nextPt-a);
        if (s<=seg || i+1==loop.size()) {
            const float u=seg>.001f ? std::clamp(s/seg,0.f,1.f) : 0.f;
            pos=a+(nextPt-a)*u;
            dir=seg>.001f ? (nextPt-a)/seg : Vec3{0,0,1};
            return;
        }
        s-=seg;
    }
}
} // namespace

namespace {
constexpr Vec3 hoopCenter{-2.41f,2.21f,-4.62f};
constexpr Vec3 shotStart{-2.41f,1.24f,-.58f};
constexpr float arcDuration=1.49f;
constexpr Vec2 swanLakeCenter{1012.f,2160.f};

// 将上文山湖岸线向湖心内缩 0.84 倍作为黑天鹅全湖安全游动多边形，覆盖整个东北—西南湖面且不触岸。
const std::array<Vec2,plan::upperShore.size()>& safeUpperLake() {
    static const auto poly=[] {
        std::array<Vec2,plan::upperShore.size()> out{};
        for(std::size_t i=0;i<plan::upperShore.size();++i) {
            const Vec2 p=plan::upperShore[i];
            out[i]={swanLakeCenter.x+(p.x-swanLakeCenter.x)*.84f,
                    swanLakeCenter.y+(p.y-swanLakeCenter.y)*.84f};
        }
        return out;
    }();
    return poly;
}

bool pointInSafeLake(Vec2 p) {
    const auto& poly=safeUpperLake();
    bool inside=false;
    for(std::size_t i=0, j=poly.size()-1; i<poly.size(); j=i++) {
        const Vec2 a=poly[i], b=poly[j];
        if(((a.y>p.y)!=(b.y>p.y)) &&
           (p.x < (b.x-a.x)*(p.y-a.y)/(b.y-a.y+1e-6f)+a.x))
            inside=!inside;
    }
    return inside;
}

// 计算点到安全湖岸多边形最近边的距离与指向湖内的排斥方向。
float distToSafeShore(Vec2 p,Vec2& pushInward) {
    const auto& poly=safeUpperLake();
    float bestSq=1e9f;
    Vec2 nearest=swanLakeCenter;
    for(std::size_t i=0;i<poly.size();++i) {
        const Vec2 a=poly[i], b=poly[(i+1)%poly.size()];
        const float dx=b.x-a.x, dy=b.y-a.y;
        const float len2=dx*dx+dy*dy;
        const float t=len2>1e-5f ? std::clamp(((p.x-a.x)*dx+(p.y-a.y)*dy)/len2,0.f,1.f) : 0.f;
        const Vec2 q{a.x+dx*t, a.y+dy*t};
        const float d2=(p.x-q.x)*(p.x-q.x)+(p.y-q.y)*(p.y-q.y);
        if(d2<bestSq) { bestSq=d2; nearest=q; }
    }
    const float dist=std::sqrt(bestSq);
    if(dist>1e-4f) pushInward={(p.x-nearest.x)/dist, (p.y-nearest.y)/dist};
    else pushInward={0.f,0.f};
    return dist;
}
}

void Scene::buildExhibits() {
    const int pitch=group("田径场足球展项",root,
                          translation(plan::at(plan::athleticField))*rotationY(plan::athleticYaw));
    ball=group("可抛射足球",pitch,identity(),true);
    part(ball,"浅色球体",Ball,CourtLine,scaling({.44f,.44f,.44f}));
    // 六块深色面片让旋转在远处也可见。
    for(Vec3 normal : {Vec3{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}}) {
        const Vec3 size{.119f-.074f*std::abs(normal.x),.119f-.074f*std::abs(normal.y),
                        .119f-.074f*std::abs(normal.z)};
        part(ball,"黑色球面",Ball,WindowDark,placement(normal*.206f,size),false);
    }

    const int court=group("运动广场篮球展项",root,
                         translation(plan::at(plan::sportsCourt))*rotationY(plan::sportsCourtYaw));
    box(court,"篮架立柱",{hoopCenter.x,1.48f,-5.13f},{.12f,1.30f,.12f},Metal);
    beam(court,"篮板横向支架",{hoopCenter.x,2.41f,-5.16f},
         {hoopCenter.x,2.41f,-4.93f},.12f,.10f,Metal);
    box(court,"白色边框与篮板",{hoopCenter.x,2.43f,-4.91f},{.98f,.53f,.059f},CourtLine);
    box(court,"篮板内框",{hoopCenter.x,2.39f,-4.874f},{.36f,.24f,.016f},CourtBlue);
    part(court,"深橙色篮圈",Ring,BarrierRed,translation(hoopCenter)*rotationX(-pi*.5f)*
         scaling({.468f,.468f,.24f}));
    for(int i=0;i<9;++i) {
        const float a=i*2*pi/9;
        const float b=a+pi/9;
        beam(court,"向下收窄的篮网",hoopCenter+Vec3{.215f*std::cos(a),-.013f,.215f*std::sin(a)},
             hoopCenter+Vec3{.146f*std::cos(b),-.31f,.146f*std::sin(b)},.013f,.013f,CourtLine);
    }
    basketball=group("可抛射篮球",court,identity(),true);
    part(basketball,"橙棕色球体",Ball,Basketball,scaling({.267f,.267f,.267f}));
    part(basketball,"篮球深色接缝",Ring,Hair,scaling({.268f,.268f,.024f}),false);
    part(basketball,"篮球另一条接缝",Ring,Hair,rotationY(pi*.5f)*scaling({.268f,.268f,.024f}),false);

    // 六辆深圳大学特色“荔园小巴”校园环线巴士：层级结构（校园根节点 → 巴士车体 → 4 个独立旋转车轮），
    // 沿北区立德路—立功路（北延至立功门回转广场）—立言路环线双向巡游（3 辆顺时针 + 3 辆逆时针），
    // 按方向分组严格 1/3 环长等距并精确错峰立功门折返相位，彻底杜绝挤堆，车轮转速与行驶弧长同步。
    const std::array<Vec3,4> wheelPos{{
        {-.56f,.22f,.82f},{.56f,.22f,.82f},{-.56f,.22f,-.82f},{.56f,.22f,-.82f}
    }};
    for (int b=0;b<int(shuttles.size());++b) {
        const int bus=group("荔园小巴",root,identity(),true);
        shuttles[b]=bus;
        box(bus,"小巴底盘",{0,.30f,0},{1.08f,.22f,2.62f},BaseStone);
        box(bus,"小巴深大紫下车身",{0,.56f,0},{1.12f,.36f,2.66f},Purple);
        box(bus,"金色腰线涂装",{0,.75f,0},{1.14f,.075f,2.68f},GoldAccent,false);
        box(bus,"浅白上车身与车顶",{0,1.08f,-.04f},{1.10f,.58f,2.56f},Plaster);
        box(bus,"全景侧窗与前挡风",{0,1.04f,.04f},{1.13f,.36f,2.44f},GlassBlue,false);
        box(bus,"车顶空调机组",{0,1.43f,-.15f},{.68f,.14f,1.05f},Concrete);
        for (float sx : {-.36f,.36f}) {
            box(bus,"暖光前车灯",{sx,.50f,1.34f},{.18f,.11f,.04f},Light,false);
            box(bus,"红色尾灯",{sx,.52f,-1.34f},{.18f,.10f,.04f},BarrierRed,false);
        }
        for (int i=0;i<4;++i) {
            shuttleWheels[b][i]=group("小巴车轮转轴",bus,translation(wheelPos[i]),true);
            part(shuttleWheels[b][i],"橡胶轮胎",Cylinder,Hair,rotationZ(pi*.5f)*scaling({.44f,.18f,.44f}));
            part(shuttleWheels[b][i],"金属轮毂",Cylinder,Metal,rotationZ(pi*.5f)*scaling({.24f,.20f,.24f}),false);
            box(shuttleWheels[b][i],"轮辐视觉标识",{0,0,0},{.21f,.05f,.34f},GoldAccent,false);
        }
    }

    // 6 座荔园小巴候车亭（北门立功站、元平体育馆站、校医院/运动广场站、朝夕楼/西南站、立德门西门站、致远门南区站）。
    {
        const int stopsGroup=group("荔园小巴候车亭群",root);
        const int mStopTeal=customMaterial(0x1f8a7a,.36f,.15f);
        const auto addShuttleStop=[&](const char* name,Vec2 posPx,Vec2 facePx) {
            const Vec3 p=plan::at(posPx,0.f);
            const Vec3 d=normalize(plan::at(facePx)-p);
            const float yaw=std::atan2(d.x,d.z);
            const int st=group(name,stopsGroup,translation(p)*rotationY(yaw));
            box(st,"候车台石基",{0,.06f,0},{2.10f,.12f,.92f},Stone);
            for(float sx : {-.86f,.86f})
                box(st,"候车亭立柱",{sx,.88f,-.22f},{.08f,1.56f,.08f},Metal);
            box(st,"候车亭背板玻璃",{0,.92f,-.26f},{1.68f,1.10f,.05f},GlassBlue,false);
            box(st,"候车亭雨棚",{0,1.68f,-.04f},{2.25f,.09f,.95f},mStopTeal);
            box(st,"候车亭木长凳",{0,.42f,-.08f},{1.35f,.08f,.32f},CourtWood);
            // 站牌立柱与发光站点标识
            box(st,"小巴站牌杆",{1.16f,.94f,.12f},{.06f,1.76f,.06f},Metal);
            box(st,"小巴站牌板",{1.16f,1.46f,.12f},{.42f,.52f,.05f},mStopTeal);
            box(st,"站牌路线灯条",{1.16f,1.56f,.15f},{.34f,.12f,.02f},Light,false);
        };
        addShuttleStop("立功门北门小巴站",{1260,470},{1236,420});
        addShuttleStop("元平体育馆小巴站",{1460,925},{1497,911});
        addShuttleStop("校医院运动广场小巴站",{1632,1625},{1665,1580});
        addShuttleStop("朝夕楼西南小巴站",{1455,2475},{1485,2500});
        addShuttleStop("立德门西门小巴站",{718,1760},{686,1748});
        addShuttleStop("致远门南区小巴站",{1968,2255},{1922,2244});
    }

    // 校园内往来行人（22 名学生/行人，沿校园广场、湖畔与教学区步道双向步行，带摆臂与迈步动画）。
    {
        const int crowd=group("校园往来行人",root);
        const int mSkin=customMaterial(0xf3cdb2,.68f,0.f);
        const int mHairDark=customMaterial(0x231d19,.78f,0.f);
        const int mHairBrown=customMaterial(0x4b3324,.75f,0.f);
        const int mShoe=customMaterial(0x262930,.72f,0.f);
        const std::array<int,8> tops{{
            customMaterial(0xeef2f7,.76f,0.f), customMaterial(0x5b9bd5,.76f,0.f),
            customMaterial(0xe07a68,.76f,0.f), customMaterial(0x6eb898,.76f,0.f),
            customMaterial(0x9b82c9,.76f,0.f), customMaterial(0x2d3f5e,.76f,0.f),
            customMaterial(0xf2c96b,.76f,0.f), customMaterial(0xd685a2,.76f,0.f)
        }};
        const std::array<int,4> bottoms{{
            customMaterial(0x2b3648,.82f,0.f), customMaterial(0x3f4e63,.82f,0.f),
            customMaterial(0x3a3532,.82f,0.f), customMaterial(0x5e6775,.82f,0.f)
        }};
        const std::array<int,4> bags{{
            customMaterial(0x303642,.80f,0.f), customMaterial(0x8e4a3b,.80f,0.f),
            customMaterial(0x3e6656,.80f,0.f), customMaterial(0xc8a468,.80f,0.f)
        }};
        const std::vector<std::vector<Vec2>> walkerPaths{
            {{1096,1620},{1138,1682},{1187,1730},{1218,1773},{1278,1814},{1362,1878}},
            {{1005,1747},{1116,1709},{1235,1676},{1349,1637},{1442,1655}},
            {{1107,1849},{1196,1825},{1290,1749},{1400,1663},{1483,1591}},
            {{727,1844},{819,1792},{911,1754},{992,1808},{1099,1716}},
            {{1164,1969},{1113,2128},{1035,2258},{931,2344}},
            {{2070,2205},{2121,2282},{2151,2334},{2130,2454},{2065,2545}},
            {{1985,2750},{2099,2632},{2248,2431}},
            {{1220,1215},{1295,1120},{1375,980},{1485,935}},
            {{1420,1545},{1510,1545},{1590,1540}},
            {{1230,490},{1290,595},{1355,705},{1425,815}},
            {{1980,2130},{2050,2150},{2130,2140},{2215,2135}}
        };
        const auto addWalker=[&](const std::vector<Vec2>& pts,float frac,int initDir,int style) {
            std::vector<Vec3> wPath;
            wPath.reserve(pts.size());
            for(Vec2 q : pts) wPath.push_back(plan::at(q,.065f));
            float len=0.f;
            for(size_t i=1;i<wPath.size();++i) len+=length(wPath[i]-wPath[i-1]);
            if(len<1.f) return;
            const int wRoot=group("校园行人",crowd,identity(),true);
            const int mTop=tops[style%tops.size()];
            const int mBot=bottoms[style%bottoms.size()];
            const int mHair=(style%3==0)?mHairBrown:mHairDark;
            const bool skirt=(style%2==1);
            const float hScale=.93f+.11f*float(style%4)/3.f;
            const int body=group("行人躯干",wRoot,scaling({hScale,hScale,hScale}));
            box(body,"上衣",{0,1.15f,0},{.33f,.42f,.19f},mTop);
            if(skirt) part(body,"百褶裙",Frustum,mBot,placement({0,.84f,0},{.36f,.30f,.26f}));
            else box(body,"胯部",{0,.88f,0},{.31f,.15f,.18f},mBot);
            if(style%3!=2) box(body,"双肩背包",{0,1.16f,-.14f},{.24f,.30f,.11f},bags[style%bags.size()]);
            part(body,"颈部",Cylinder,mSkin,placement({0,1.40f,0},{.09f,.08f,.09f}));
            part(body,"头部",Ball,mSkin,placement({0,1.50f,0},{.19f,.22f,.20f}));
            part(body,"发型",Ball,mHair,placement({0,1.53f,-.025f},{.205f,.22f,.205f}),false);
            if(skirt) box(body,"长发背披",{0,1.34f,-.095f},{.17f,.26f,.06f},mHair,false);
            const int lLeg=group("左腿",wRoot,translation({-.095f*hScale,.84f*hScale,0}),true);
            part(lLeg,"左腿段",Cylinder,skirt?mSkin:mBot,placement({0,-.36f*hScale,0},{.105f*hScale,.72f*hScale,.105f*hScale}));
            box(lLeg,"左鞋",{0,-.78f*hScale,.03f*hScale},{.10f*hScale,.09f*hScale,.20f*hScale},mShoe);
            const int rLeg=group("右腿",wRoot,translation({.095f*hScale,.84f*hScale,0}),true);
            part(rLeg,"右腿段",Cylinder,skirt?mSkin:mBot,placement({0,-.36f*hScale,0},{.105f*hScale,.72f*hScale,.105f*hScale}));
            box(rLeg,"右鞋",{0,-.78f*hScale,.03f*hScale},{.10f*hScale,.09f*hScale,.20f*hScale},mShoe);
            const int lArm=group("左臂",wRoot,translation({-.21f*hScale,1.30f*hScale,0}),true);
            part(lArm,"左臂段",Cylinder,mTop,placement({0,-.22f*hScale,0},{.085f*hScale,.44f*hScale,.085f*hScale}));
            const int rArm=group("右臂",wRoot,translation({.21f*hScale,1.30f*hScale,0}),true);
            part(rArm,"右臂段",Cylinder,mTop,placement({0,-.22f*hScale,0},{.085f*hScale,.44f*hScale,.085f*hScale}));
            campusWalkers.push_back({wRoot,lLeg,rLeg,lArm,rArm,std::move(wPath),len,frac*len,1.10f+.35f*float(style%4)/3.f,float(style)*1.1f,initDir});
        };
        for(size_t i=0;i<walkerPaths.size();++i) {
            addWalker(walkerPaths[i],.18f,1,int(i*2));
            addWalker(walkerPaths[i],.76f,-1,int(i*2+1));
        }
    }

    // 科技南一路—白石路—岗园路十字路口 {2376,1083} 四角标准悬臂红绿灯（实时周期切换红/黄/绿灯）。
    {
        const int signals=group("十字路口交通信号灯",root);
        const int mPole=customMaterial(0x4c5660,.40f,.65f);
        const int mBox=customMaterial(0x1e2228,.65f,.20f);
        // EW: 0=Red, 1=Yellow, 2=Green; NS: 3=Red, 4=Yellow, 5=Green
        trafficLightMats[0]=customMaterial(0xff2a2a,.22f,0.f,1.8f);
        trafficLightMats[1]=customMaterial(0xffbe24,.22f,0.f,.08f);
        trafficLightMats[2]=customMaterial(0x22e86b,.22f,0.f,.08f);
        trafficLightMats[3]=customMaterial(0xff2a2a,.22f,0.f,.08f);
        trafficLightMats[4]=customMaterial(0xffbe24,.22f,0.f,.08f);
        trafficLightMats[5]=customMaterial(0x22e86b,.22f,0.f,1.8f);

        const Vec3 crossPos=plan::at({2376,1083},.06f);
        const Vec3 ewDir=normalize(plan::at({2660,955})-plan::at({2123,1271}));
        const Vec3 nsDir=normalize(plan::at({2585,1340})-plan::at({2229,903}));
        const auto addSignalPole=[&](Vec3 cornerOffset,Vec3 armDir,Vec3 faceDir,bool isEW) {
            const float yaw=std::atan2(armDir.x,armDir.z);
            const int pole=group("悬臂信号灯杆",signals,translation(crossPos+cornerOffset)*rotationY(yaw));
            part(pole,"信号灯立杆",Cylinder,mPole,placement({0,1.75f,0},{.14f,3.50f,.14f}));
            box(pole,"悬臂横梁",{0,3.38f,1.35f},{.11f,.11f,2.75f},mPole);
            // 信号灯箱朝向来车方向
            const int head=group("三色信号灯箱",pole,translation({0,3.26f,2.15f})*rotationY(std::atan2(faceDir.x,faceDir.z)-yaw));
            box(head,"灯箱外壳",{0,0,0},{.82f,.30f,.24f},mBox);
            const int baseIdx=isEW?0:3;
            part(head,"红灯",Ball,trafficLightMats[baseIdx+0],placement({-.24f,0,.115f},{.16f,.16f,.06f}),false);
            part(head,"黄灯",Ball,trafficLightMats[baseIdx+1],placement({0,0,.115f},{.16f,.16f,.06f}),false);
            part(head,"绿灯",Ball,trafficLightMats[baseIdx+2],placement({.24f,0,.115f},{.16f,.16f,.06f}),false);
        };
        // 四角灯杆分别控制白石路东西向与科技南一路/岗园路南北向车流
        addSignalPole(ewDir*(-4.4f)+nsDir*(-4.4f), nsDir, ewDir*(-1.f), true);
        addSignalPole(ewDir*(4.4f)+nsDir*(4.4f), nsDir*(-1.f), ewDir, true);
        addSignalPole(ewDir*(4.4f)+nsDir*(-4.4f), ewDir*(-1.f), nsDir*(-1.f), false);
        addSignalPole(ewDir*(-4.4f)+nsDir*(4.4f), ewDir, nsDir, false);
    }

    // 校外城市主干道多车型双向车流（家用轿车、深圳蓝白出租车、SUV、城市公交大巴，遵守十字路口红绿灯）。
    {
        const int traffic=group("校外城市道路车流",root);
        const int mTire=customMaterial(0x1f2328,.90f,0.f);
        const int mRim=customMaterial(0xc8cfd6,.30f,.65f);
        const int mHead=customMaterial(0xfff5d0,.20f,0.f,.70f);
        const int mTail=customMaterial(0xe82525,.25f,0.f,.65f);
        const int mTaxiBlue=customMaterial(0x2884d8,.32f,.18f);
        const int mTaxiRoof=customMaterial(0xf5f8fc,.35f,.05f);
        const int mTaxiSign=customMaterial(0x88f5ff,.20f,0.f,.90f);
        const int mBusGreen=customMaterial(0x2e8b57,.38f,.10f);
        const int mBusWhite=customMaterial(0xf2f5f7,.42f,.06f);
        const std::array<int,6> carPaints{{
            customMaterial(0xf2f4f8,.32f,.22f), customMaterial(0x9aa4b0,.30f,.38f),
            customMaterial(0x264878,.32f,.30f), customMaterial(0x9c2c34,.32f,.26f),
            customMaterial(0x2c323b,.34f,.28f), customMaterial(0x3a645a,.34f,.25f)
        }};
        const Vec3 crossCenter=plan::at({2376,1083},.07f);

        const auto makeRoute=[&](const std::vector<Vec2>& pts,bool reverse,float y) {
            std::vector<Vec3> out;
            out.reserve(pts.size());
            if(!reverse) for(Vec2 q : pts) out.push_back(plan::at(q,y));
            else for(auto it=pts.rbegin();it!=pts.rend();++it) out.push_back(plan::at(*it,y));
            return out;
        };
        const auto computeStopArc=[&](const std::vector<Vec3>& r) -> float {
            float acc=0.f, bestArc=-1.f, bestDist=1e9f;
            for(size_t i=1;i<r.size();++i) {
                const float seg=length(r[i]-r[i-1]);
                const float d=length(Vec3{r[i].x-crossCenter.x,0,r[i].z-crossCenter.z});
                if(d<bestDist) { bestDist=d; bestArc=acc+seg; }
                acc+=seg;
            }
            return bestDist<4.f ? std::max(0.f,bestArc-7.2f) : -1.f;
        };
        // type: 0=Sedan, 1=Taxi, 2=SUV, 3=CityBus
        const auto addVehicle=[&](const std::vector<Vec3>& r,float frac,float speed,float laneOff,int type,int colorIdx,int sigAxis) {
            float len=0.f;
            for(size_t i=1;i<r.size();++i) len+=length(r[i]-r[i-1]);
            if(len<10.f) return;
            const int vRoot=group("城市机动车辆",traffic,identity(),true);
            std::array<int,4> wNodes{};
            std::array<Vec3,4> wPos{};
            if(type==3) {
                // 深圳城市公交大巴
                box(vRoot,"公交底盘",{0,.28f,0},{1.46f,.16f,4.50f},mTire);
                box(vRoot,"公交下车身",{0,.70f,0},{1.48f,.68f,4.55f},mBusGreen);
                box(vRoot,"公交上车身",{0,1.22f,0},{1.46f,.42f,4.48f},mBusWhite);
                box(vRoot,"公交车顶",{0,1.48f,0},{1.42f,.12f,4.42f},mBusWhite);
                box(vRoot,"公交侧窗",{0,1.08f,0},{1.50f,.46f,3.95f},GlassBlue,false);
                box(vRoot,"公交前风挡",{0,1.05f,2.27f},{1.36f,.68f,.06f},GlassBlue,false);
                for(float sx : {-.52f,.52f}) {
                    box(vRoot,"公交前灯",{sx,.50f,2.29f},{.24f,.12f,.04f},mHead,false);
                    box(vRoot,"公交尾灯",{sx,.56f,-2.29f},{.22f,.14f,.04f},mTail,false);
                }
                wPos={{{-.72f,.26f,1.42f},{.72f,.26f,1.42f},{-.72f,.26f,-1.42f},{.72f,.26f,-1.42f}}};
            } else if(type==2) {
                // SUV
                const int mBody=carPaints[colorIdx%carPaints.size()];
                box(vRoot,"SUV底盘",{0,.24f,0},{1.24f,.14f,2.65f},mTire);
                box(vRoot,"SUV下车身",{0,.52f,0},{1.26f,.42f,2.68f},mBody);
                box(vRoot,"SUV座舱",{0,.88f,-.16f},{1.14f,.38f,1.52f},mBody);
                box(vRoot,"SUV车窗",{0,.86f,-.16f},{1.17f,.28f,1.38f},GlassBlue,false);
                box(vRoot,"SUV前风挡",{0,.84f,.62f},{1.08f,.32f,.08f},GlassBlue,false);
                for(float sx : {-.44f,.44f}) {
                    box(vRoot,"SUV前灯",{sx,.52f,1.35f},{.22f,.11f,.04f},mHead,false);
                    box(vRoot,"SUV尾灯",{sx,.54f,-1.35f},{.22f,.11f,.04f},mTail,false);
                }
                wPos={{{-.62f,.22f,.84f},{.62f,.22f,.84f},{-.62f,.22f,-.84f},{.62f,.22f,-.84f}}};
            } else {
                // 家用轿车 / 深圳蓝白出租车
                const int mBody=(type==1)?mTaxiBlue:carPaints[colorIdx%carPaints.size()];
                const int mCab=(type==1)?mTaxiRoof:mBody;
                box(vRoot,"轿车底盘",{0,.21f,0},{1.16f,.12f,2.46f},mTire);
                box(vRoot,"轿车车身",{0,.45f,0},{1.18f,.36f,2.48f},mBody);
                box(vRoot,"轿车座舱",{0,.75f,-.10f},{1.06f,.30f,1.24f},mCab);
                box(vRoot,"轿车车窗",{0,.74f,-.10f},{1.09f,.22f,1.12f},GlassBlue,false);
                if(type==1) box(vRoot,"出租车顶灯",{0,.95f,.05f},{.36f,.10f,.14f},mTaxiSign,false);
                for(float sx : {-.40f,.40f}) {
                    box(vRoot,"轿车前灯",{sx,.46f,1.25f},{.20f,.10f,.04f},mHead,false);
                    box(vRoot,"轿车尾灯",{sx,.48f,-1.25f},{.20f,.10f,.04f},mTail,false);
                }
                wPos={{{-.58f,.20f,.78f},{.58f,.20f,.78f},{-.58f,.20f,-.78f},{.58f,.20f,-.78f}}};
            }
            const float wr=(type==3)?.50f:.38f;
            for(int i=0;i<4;++i) {
                wNodes[i]=group("车轮转轴",vRoot,translation(wPos[i]),true);
                part(wNodes[i],"车轮",Cylinder,mTire,rotationZ(pi*.5f)*scaling({wr,.15f,wr}));
                part(wNodes[i],"轮毂",Cylinder,mRim,rotationZ(pi*.5f)*scaling({wr*.55f,.165f,wr*.55f}),false);
            }
            const float stopA=sigAxis>0?computeStopArc(r):-1.f;
            cityVehicles.push_back({vRoot,wNodes,r,len,frac*len,speed,0.f,laneOff,sigAxis,stopA});
        };

        // 1. 白石路（主城区段，双向行驶，经过召南桥下方与十字路口 {2376,1083}）
        const std::vector<Vec2> baishiClip(plan::baishi.begin()+1,plan::baishi.end()-1);
        const auto baishiWB=makeRoute(baishiClip,false,.072f);
        const auto baishiEB=makeRoute(baishiClip,true,.072f);
        for(int i=0;i<4;++i) {
            addVehicle(baishiWB,float(i)/4.f+.06f,8.8f+.5f*i,1.65f,i%4,i,1);
            addVehicle(baishiEB,float(i)/4.f+.14f,8.5f+.6f*i,1.65f,(i+1)%4,i+2,1);
        }
        // 2. 科技南一路 + 岗园路（南北贯通穿过十字路口 {2376,1083}）
        std::vector<Vec2> kejiGangyuan(plan::kejiSouth1stRoad.begin(),plan::kejiSouth1stRoad.end());
        for(size_t i=1;i<plan::gangyuanRoad.size();++i) kejiGangyuan.push_back(plan::gangyuanRoad[i]);
        const auto nsSB=makeRoute(kejiGangyuan,false,.070f);
        const auto nsNB=makeRoute(kejiGangyuan,true,.070f);
        for(int i=0;i<3;++i) {
            addVehicle(nsSB,float(i)/3.f+.08f,7.8f+.5f*i,1.35f,(i+1)%3,i+1,2);
            addVehicle(nsNB,float(i)/3.f+.22f,7.6f+.5f*i,1.35f,i%4,i+3,2);
        }
        // 3. 深南大道、南海大道、学府路、高新南九道（外围城市主干道双向车流）
        const std::vector<Vec2> shennanClip(plan::shennanRoad.begin()+1,plan::shennanRoad.end()-1);
        const std::vector<Vec2> nanhaiClip(plan::nanhaiRoad.begin()+1,plan::nanhaiRoad.end()-1);
        const std::vector<Vec2> xuefuClip(plan::xuefuRoad.begin()+1,plan::xuefuRoad.end()-1);
        const std::vector<Vec2> gaoxinClip(plan::gaoxinSouth9thRoad.begin()+1,plan::gaoxinSouth9thRoad.end()-1);
        addVehicle(makeRoute(shennanClip,false,.042f),.15f,10.5f,1.85f,0,0,0);
        addVehicle(makeRoute(shennanClip,false,.042f),.65f,10.2f,1.85f,3,1,0);
        addVehicle(makeRoute(shennanClip,true,.042f),.35f,10.8f,1.85f,1,2,0);
        addVehicle(makeRoute(nanhaiClip,false,.042f),.20f,9.6f,1.70f,2,3,0);
        addVehicle(makeRoute(nanhaiClip,false,.042f),.72f,9.8f,1.70f,1,4,0);
        addVehicle(makeRoute(nanhaiClip,true,.042f),.48f,9.5f,1.70f,3,5,0);
        addVehicle(makeRoute(xuefuClip,false,.042f),.25f,8.6f,1.45f,0,2,0);
        addVehicle(makeRoute(xuefuClip,true,.042f),.68f,8.8f,1.45f,2,0,0);
        addVehicle(makeRoute(gaoxinClip,false,.070f),.30f,8.4f,1.40f,1,3,0);
        addVehicle(makeRoute(gaoxinClip,true,.070f),.75f,8.6f,1.40f,0,4,0);
    }
}

void Scene::trigger(Exhibit exhibit) {
    switch(exhibit) {
    case Exhibit::Ring: spin=std::remainder(spin+45.f,360.f); break;
    case Exhibit::Doors: doorRequested=!doorRequested; break;
    case Exhibit::Swans: swanSwimming=!swanSwimming; break;
    case Exhibit::Ball: ballTime=0; break;
    case Exhibit::Gallery: galleryRequested=!galleryRequested; break;
    case Exhibit::Barrier: barrierRequested=!barrierRequested; break;
    case Exhibit::Louvers: louversRequested=!louversRequested; break;
    case Exhibit::GymSection: gymSection=!gymSection; break;
    case Exhibit::Basket: shotTime=0; break;
    default: break;
    }
}

bool Scene::exhibitActive(Exhibit exhibit) const {
    switch(exhibit) {
    case Exhibit::Doors: return doorRequested;
    case Exhibit::Swans: return swanSwimming;
    case Exhibit::Ball: return ballTime>=0 && ballTime<kickDuration;
    case Exhibit::Gallery: return galleryRequested;
    case Exhibit::Barrier: return barrierRequested;
    case Exhibit::Louvers: return louversRequested;
    case Exhibit::GymSection: return gymSection;
    case Exhibit::Basket: return shotTime>=0 && shotTime<shotDuration;
    default: return false;
    }
}

void Scene::updateExhibits(float dt) {
    doorOpen+=(float(doorRequested)-doorOpen)*(1-std::exp(-dt*4.8f));
    galleryLevel+=(float(galleryRequested)-galleryLevel)*(1-std::exp(-dt*5.2f));
    barrierRaised+=(float(barrierRequested)-barrierRaised)*(1-std::exp(-dt*4.2f));
    louverAngle+=(float(louversRequested)-louverAngle)*(1-std::exp(-dt*5.2f));
    if(swanSwimming) {
        // 全湖面自由游动：直接在校图像素坐标系中沿上文山湖内缩安全多边形内漫游，并保持天鹅间柔和排斥。
        float remaining=dt;
        while(remaining>0) {
            const float step=std::min(remaining,.025f);
            remaining-=step;
            for(std::size_t i=0;i<swans.size();++i) {
                Vec2& p=swanPositions[i];
                Vec2 delta{swanTargets[i].x-p.x,swanTargets[i].y-p.y};
                swanTimers[i]-=step;
                if(delta.x*delta.x+delta.y*delta.y<260.f || swanTimers[i]<=0) {
                    swanTargets[i]=swanRandomTarget();
                    swanTimers[i]=std::uniform_real_distribution<float>(8.f,16.f)(swanRandom);
                    delta={swanTargets[i].x-p.x,swanTargets[i].y-p.y};
                }
                const float dLen=std::hypot(delta.x,delta.y);
                Vec2 steer=dLen>1e-4f ? Vec2{delta.x/dLen,delta.y/dLen} : Vec2{0.f,1.f};
                Vec2 shorePush{0.f,0.f};
                const float shoreDist=distToSafeShore(p,shorePush);
                if(shoreDist<24.f) {
                    const float w=std::clamp((24.f-shoreDist)/24.f,0.f,1.f)*1.9f;
                    steer.x+=shorePush.x*w;
                    steer.y+=shorePush.y*w;
                }
                // 天鹅间柔和排斥力，避免三只黑天鹅自由游动时互相穿模重叠。
                for(std::size_t j=0;j<swans.size();++j) {
                    if(j==i) continue;
                    const float rx=p.x-swanPositions[j].x, ry=p.y-swanPositions[j].y;
                    const float d=std::hypot(rx,ry);
                    if(d>.01f && d<44.f) {
                        const float push=(44.f-d)/44.f*2.2f;
                        steer.x+=rx/d*push;
                        steer.y+=ry/d*push;
                    }
                }
                const float desired=std::atan2(steer.x,steer.y);
                const float turn=std::remainder(desired-swanHeadings[i],2*pi);
                swanHeadings[i]+=std::clamp(turn,-1.35f*step,1.35f*step);
                const float speed=23.f+3.0f*float(i);
                const Vec2 next{p.x+std::sin(swanHeadings[i])*speed*step,
                                p.y+std::cos(swanHeadings[i])*speed*step};
                if(pointInSafeLake(next)) {
                    p=next;
                } else {
                    const Vec2 toCenter{swanLakeCenter.x-p.x,swanLakeCenter.y-p.y};
                    const float cLen=std::max(1.f,std::hypot(toCenter.x,toCenter.y));
                    p.x+=toCenter.x/cLen*speed*step*.65f;
                    p.y+=toCenter.y/cLen*speed*step*.65f;
                    swanHeadings[i]=std::atan2(toCenter.x,toCenter.y);
                }
            }
        }
    }
    if(ballTime>=0) ballTime=std::min(ballTime+dt,kickDuration);
    if(shotTime>=0) shotTime=std::min(shotTime+dt,shotDuration);
    // 荔园小巴沿北区环校路行驶，遇到斑马线或道路上的行人时主动礼让停车，防止撞击或阻挡机位。
    const auto& loops=shuttleLoops();
    const auto getLoop=[&](int b,float& safeLoop) -> const std::vector<Vec3>& {
        if(b<3) { safeLoop=loops.lenFwd; return loops.fwd; }
        if(b<6) { safeLoop=loops.lenRev; return loops.rev; }
        if(b==6) { safeLoop=loops.lenSouthFwd; return loops.southFwd; }
        safeLoop=loops.lenSouthRev; return loops.southRev;
    };
    if(!shuttlesReady) {
        for(int b=0;b<int(shuttles.size());++b) {
            float safeLoop=1.f;
            (void)getLoop(b,safeLoop);
            float frac=0.f;
            if(b<3) frac=float(b)/3.f;
            else if(b<6) frac=std::fmod(loops.revBaseFrac+float(b-3)/3.f,1.f);
            else frac=(b==6) ? .15f : .65f;
            shuttleArcs[b]=frac*safeLoop;
            shuttleSpins[b]=0.f;
        }
        shuttlesReady=true;
    }
    constexpr float shuttleSpeed=5.6f;
    shuttleDistance+=shuttleSpeed*dt;
    shuttleWheelSpin=std::remainder(shuttleWheelSpin+shuttleSpeed*dt/.22f,2*pi);
    const Vec3 ped=guidePosition();
    bool anyPedYield=false;
    for(int b=0;b<int(shuttles.size());++b) {
        float safeLoop=1.f;
        const auto& loop=getLoop(b,safeLoop);
        Vec3 busPos, busDir;
        sampleShuttlePose(loop,safeLoop,shuttleArcs[b],busPos,busDir);
        const Vec3 rightLane{-busDir.z*.55f,0.f,busDir.x*.55f};
        const Vec3 center=busPos+rightLane;
        const Vec3 toPed{ped.x-center.x,0.f,ped.z-center.z};
        const float fwdDist=toPed.x*busDir.x+toPed.z*busDir.z;
        const float latDist=std::abs(toPed.x*(-busDir.z)+toPed.z*busDir.x);
        const float vertDist=std::abs(ped.y-busPos.y);
        // 若角色复位/起点恰好与车辆重叠，立即将车辆平滑退回斑马线安全距离外。
        if(vertDist<1.5f && latDist<1.38f && std::abs(fwdDist)<2.8f) {
            shuttleArcs[b]=std::fmod(shuttleArcs[b]-6.5f+safeLoop,safeLoop);
            anyPedYield=true;
            shuttleYieldBusIndex=b;
            shuttleYieldBusPos=center;
            continue;
        }
        // 仅当行人真正踏入机动车道/斑马线走廊内（latDist < 1.38m）才礼让，站在路边人行道不触发停车。
        const bool pedYield=(vertDist<1.5f && latDist<1.38f && fwdDist>-1.0f && fwdDist<6.4f);
        if(pedYield) {
            anyPedYield=true;
            shuttleYieldBusIndex=b;
            shuttleYieldBusPos=center;
        }
        bool yield=pedYield;
        // 同向车距保护，避免前车礼让时后车追尾。
        if(!yield && b<6) {
            const int base=(b>=3) ? 3 : 0;
            for(int k=0;k<3;++k) {
                const int other=base+k;
                if(other==b) continue;
                float gap=std::fmod(shuttleArcs[other]-shuttleArcs[b]+safeLoop,safeLoop);
                if(gap>.1f && gap<5.5f) { yield=true; break; }
            }
        }
        if(!yield && dt>0.f) {
            const float step=shuttleSpeed*dt;
            shuttleArcs[b]=std::fmod(shuttleArcs[b]+step,safeLoop);
            shuttleSpins[b]=std::remainder(shuttleSpins[b]+step/.22f,2*pi);
        }
        if(b==shuttleYieldBusIndex) {
            sampleShuttlePose(loop,safeLoop,shuttleArcs[b],busPos,busDir);
            shuttleYieldBusPos=busPos+Vec3{-busDir.z*.55f,0.f,busDir.x*.55f};
        }
    }
    if(anyPedYield) shuttleYieldTimer=2.8f;
    else if(dt>0.f) shuttleYieldTimer=std::max(0.f,shuttleYieldTimer-dt);

    // 校园内往来行人步行推进
    if(dt>0.f) {
        for(auto& w : campusWalkers) {
            w.dist+=float(w.dir)*w.speed*dt;
            if(w.dist>=w.length) { w.dist=w.length; w.dir=-1; }
            else if(w.dist<=0.f) { w.dist=0.f; w.dir=1; }
            w.phase=std::fmod(w.phase+w.speed*dt*4.2f,2.f*pi);
        }
        // 十字路口 28 秒交通信号周期：0~12s 东西绿 / 12~14s 东西黄 / 14~26s 南北绿 / 26~28s 南北黄
        trafficClock=std::fmod(trafficClock+dt,28.f);
        const bool ewGreen=(trafficClock<12.f);
        const bool nsGreen=(trafficClock>=14.f && trafficClock<26.f);
        for(size_t i=0;i<cityVehicles.size();++i) {
            auto& v=cityVehicles[i];
            bool stop=false;
            if(v.signalAxis==1 && !ewGreen && v.stopArc>=0.f) {
                const float toStop=v.stopArc-v.arc;
                if(toStop>=0.f && toStop<4.2f) stop=true;
            } else if(v.signalAxis==2 && !nsGreen && v.stopArc>=0.f) {
                const float toStop=v.stopArc-v.arc;
                if(toStop>=0.f && toStop<4.2f) stop=true;
            }
            // 同路同向安全车距排队，防止红灯前追尾重叠
            if(!stop) {
                for(size_t j=0;j<cityVehicles.size();++j) {
                    if(i==j || cityVehicles[j].signalAxis!=v.signalAxis || std::abs(cityVehicles[j].length-v.length)>.5f) continue;
                    const float gap=std::fmod(cityVehicles[j].arc-v.arc+v.length,v.length);
                    if(gap>.1f && gap<6.2f) { stop=true; break; }
                }
            }
            if(!stop) {
                const float step=v.speed*dt;
                v.arc=std::fmod(v.arc+step,v.length);
                v.wheelSpin=std::remainder(v.wheelSpin+step/.20f,2.f*pi);
            }
        }
    }
}

void Scene::composeExhibits() {
    for(int i=0;i<2;++i) {
        const float side=i==0 ? -1.f : 1.f;
        nodes[doors[i]].local=translation({side*plan::libraryDoorLeafWidth*(.5f+doorOpen),0,0});
    }
    for(int i=0;i<int(swans.size());++i) {
        const Vec2 p=swanPositions[i];
        const Vec3 at=plan::at(p,waterHeight+.013f);
        const float a=std::sin(swanHeadings[i]),b=std::cos(swanHeadings[i]);
        const Vec3 along=plan::at({p.x+12.f*a,p.y+12.f*b})-plan::at(p);
        nodes[swans[i]].local=translation(at)*rotationY(std::atan2(along.x,along.z));
    }
    const float t=std::max(0.f,ballTime)/kickDuration;
    const float z=-.6f+(plan::pitchHalfLength+.68f)*t;
    const float height=plan::pitchSurface+.22f+7.55f*t*(1-t);
    nodes[ball].local=translation({0,height,z})*rotationX(t*11.f);
    nodes[barrier].local=translation({-2.11f,.795f,1.45f})*rotationZ(radians(83)*barrierRaised);
    for(int i=0;i<int(slats.size());++i)
        nodes[slats[i]].local=translation({i*.625f,0,0})*rotationY(radians(78)*louverAngle);

    // 球在飞行段沿二次曲线通过篮圈，过圈后沿竖直方向落到地面。
    const float flight=std::clamp(shotTime/arcDuration,0.f,1.f);
    const float fall=std::max(0.f,shotTime-arcDuration)/(shotDuration-arcDuration);
    Vec3 shot=shotStart*(1-flight)+hoopCenter*flight;
    shot.y+=5.2f*flight*(1-flight);
    shot.y-=(hoopCenter.y-.970f)*fall*fall;
    nodes[basketball].local=translation(shot)*rotationX(flight*12.6f+fall*2.13f);

    auto& lamp=materials[GalleryLight];
    lamp.tint=Vec3{.22f,.32f,.37f}*(1-galleryLevel)+Vec3{1.f,.74f,.38f}*galleryLevel;
    lamp.emission=3.f*galleryLevel;

    const auto& loops=shuttleLoops();
    const auto getLoop=[&](int b,float& safeLoop) -> const std::vector<Vec3>& {
        if(b<3) { safeLoop=loops.lenFwd; return loops.fwd; }
        if(b<6) { safeLoop=loops.lenRev; return loops.rev; }
        if(b==6) { safeLoop=loops.lenSouthFwd; return loops.southFwd; }
        safeLoop=loops.lenSouthRev; return loops.southRev;
    };
    if(!shuttlesReady) {
        for(int b=0;b<int(shuttles.size());++b) {
            float safeLoop=1.f;
            (void)getLoop(b,safeLoop);
            float frac=0.f;
            if(b<3) frac=float(b)/3.f;
            else if(b<6) frac=std::fmod(loops.revBaseFrac+float(b-3)/3.f,1.f);
            else frac=(b==6) ? .15f : .65f;
            shuttleArcs[b]=frac*safeLoop;
            shuttleSpins[b]=0.f;
        }
        shuttlesReady=true;
    }
    const std::array<Vec3,4> wheelPos{{
        {-.56f,.22f,.82f},{.56f,.22f,.82f},{-.56f,.22f,-.82f},{.56f,.22f,-.82f}
    }};
    for (int b=0;b<int(shuttles.size());++b) {
        float safeLoop=1.f;
        const auto& loop=getLoop(b,safeLoop);
        Vec3 busPos, busDir;
        sampleShuttlePose(loop,safeLoop,shuttleArcs[b],busPos,busDir);
        const float busYaw=std::atan2(busDir.x,busDir.z);
        const Vec3 rightLane{-busDir.z*.55f,0.f,busDir.x*.55f};
        nodes[shuttles[b]].local=translation(busPos+rightLane)*rotationY(busYaw);
        for (int i=0;i<4;++i)
            nodes[shuttleWheels[b][i]].local=translation(wheelPos[i])*rotationX(shuttleSpins[b]);
    }

    // 校门执勤门卫自然微动（左右巡视转头 + 柔和呼吸与周期性礼仪挥手/敬礼）
    for(const auto& gg : gateGuards) {
        const float t=characterTime+gg.phase;
        const float lookYaw=std::sin(t*.65f)*.32f;
        const float lookPitch=std::sin(t*1.1f)*.05f;
        nodes[gg.head].local=translation({0,1.53f,0})*rotationY(lookYaw)*rotationX(lookPitch);
        const float breathe=std::sin(t*1.8f)*.03f;
        nodes[gg.leftArm].local=translation({-.24f,1.33f,0})*rotationX(breathe)*rotationZ(.04f);
        const float greetCycle=std::fmod(t,9.f);
        const float greet=(greetCycle<1.8f)?std::sin(greetCycle/1.8f*pi):0.f;
        nodes[gg.rightArm].local=translation({.24f,1.33f,0})*rotationX(-greet*.75f-breathe)*rotationZ(-.04f-greet*.18f);
    }

    // 校园内往来行人姿态更新
    const auto samplePolyline=[&](const std::vector<Vec3>& pts,float arc,Vec3& outPos,Vec3& outDir) {
        float rem=std::max(0.f,arc);
        for(size_t i=1;i<pts.size();++i) {
            const Vec3 e=pts[i]-pts[i-1];
            const float seg=length(e);
            if(seg<1e-5f) continue;
            if(rem<=seg || i+1==pts.size()) {
                outPos=pts[i-1]+e*std::clamp(rem/seg,0.f,1.f);
                outDir=e/seg;
                return;
            }
            rem-=seg;
        }
        outPos=pts.front(); outDir={0,0,1};
    };
    for(const auto& w : campusWalkers) {
        Vec3 pos, dir;
        samplePolyline(w.path,w.dist,pos,dir);
        if(w.dir<0) dir=dir*(-1.f);
        const float yaw=std::atan2(dir.x,dir.z);
        const float bob=std::abs(std::sin(w.phase))*.028f;
        nodes[w.root].local=translation(pos+Vec3{0,bob,0})*rotationY(yaw);
        const float legSwing=std::sin(w.phase)*.44f;
        const float armSwing=std::sin(w.phase)*.36f;
        const Vec3 ll=Vec3{nodes[w.leftLeg].local.m[12],nodes[w.leftLeg].local.m[13],nodes[w.leftLeg].local.m[14]};
        const Vec3 rl=Vec3{nodes[w.rightLeg].local.m[12],nodes[w.rightLeg].local.m[13],nodes[w.rightLeg].local.m[14]};
        const Vec3 la=Vec3{nodes[w.leftArm].local.m[12],nodes[w.leftArm].local.m[13],nodes[w.leftArm].local.m[14]};
        const Vec3 ra=Vec3{nodes[w.rightArm].local.m[12],nodes[w.rightArm].local.m[13],nodes[w.rightArm].local.m[14]};
        nodes[w.leftLeg].local=translation(ll)*rotationX(legSwing);
        nodes[w.rightLeg].local=translation(rl)*rotationX(-legSwing);
        nodes[w.leftArm].local=translation(la)*rotationX(-armSwing);
        nodes[w.rightArm].local=translation(ra)*rotationX(armSwing);
    }

    // 十字路口红绿灯实时发光切换
    if(trafficLightMats[0]>=0) {
        const bool ewGreen=(trafficClock<12.f);
        const bool ewYellow=(trafficClock>=12.f && trafficClock<14.f);
        const bool nsGreen=(trafficClock>=14.f && trafficClock<26.f);
        const bool nsYellow=(trafficClock>=26.f);
        auto setLamp=[&](int idx,bool on,unsigned onCol,unsigned offCol) {
            const unsigned c=on?onCol:offCol;
            materials[trafficLightMats[idx]].tint=Vec3{float((c>>16)&255)/255.f,float((c>>8)&255)/255.f,float(c&255)/255.f};
            materials[trafficLightMats[idx]].emission=on?2.2f:.04f;
        };
        setLamp(0,!ewGreen&&!ewYellow,0xff2a2a,0x3a1414);
        setLamp(1,ewYellow,0xffc420,0x3a2e12);
        setLamp(2,ewGreen,0x22ee66,0x123a1e);
        setLamp(3,!nsGreen&&!nsYellow,0xff2a2a,0x3a1414);
        setLamp(4,nsYellow,0xffc420,0x3a2e12);
        setLamp(5,nsGreen,0x22ee66,0x123a1e);
    }

    // 校外城市道路车辆位置与车轮旋转更新
    for(const auto& v : cityVehicles) {
        Vec3 pos, dir;
        samplePolyline(v.path,v.arc,pos,dir);
        const float yaw=std::atan2(dir.x,dir.z);
        const Vec3 rightLane{-dir.z*v.laneOffset,0.f,dir.x*v.laneOffset};
        nodes[v.root].local=translation(pos+rightLane)*rotationY(yaw);
        for(int i=0;i<4;++i) {
            const Vec3 wp{nodes[v.wheels[i]].local.m[12],nodes[v.wheels[i]].local.m[13],nodes[v.wheels[i]].local.m[14]};
            nodes[v.wheels[i]].local=translation(wp)*rotationX(v.wheelSpin);
        }
    }
}

Vec2 Scene::swanRandomTarget() {
    std::uniform_real_distribution<float> rx(880.f,1175.f), ry(1985.f,2330.f);
    for(int attempt=0;attempt<64;++attempt) {
        const Vec2 candidate{rx(swanRandom),ry(swanRandom)};
        if(pointInSafeLake(candidate)) return candidate;
    }
    return swanLakeCenter;
}

void Scene::resetSwans() {
    // 初始将三只黑天鹅分别布置在上文山湖的东北、中部与西南水域，展示开阔全湖活动范围。
    const std::array<Vec2,3> starts{{{1105.f,2055.f},{1012.f,2165.f},{932.f,2272.f}}};
    for(std::size_t i=0;i<swans.size();++i) {
        swanPositions[i]=starts[i];
        swanTargets[i]=swanRandomTarget();
        const Vec2 delta{swanTargets[i].x-swanPositions[i].x,swanTargets[i].y-swanPositions[i].y};
        swanHeadings[i]=std::atan2(delta.x,delta.y);
        swanTimers[i]=std::uniform_real_distribution<float>(8.f,16.f)(swanRandom);
    }
}

} // namespace campus
