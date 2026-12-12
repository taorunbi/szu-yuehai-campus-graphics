#include "scene.hpp"
#include "navigation.hpp"
#include <stdexcept>
#include "camera_obstacles.hpp"
#include "district_layout.hpp"

namespace campus {
namespace {
struct ShuttleLoopData {
    std::vector<Vec3> fwd, rev;
    float lenFwd=1.f, lenRev=1.f, revBaseFrac=0.f;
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
        out.lenFwd=computeLen(out.fwd);
        out.lenRev=computeLen(out.rev);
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
    const int pitch=group("海边足球场射门",root,
                          translation(plan::at(plan::seasideFootball))*rotationY(radians(-22)));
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

    // 六辆深圳大学 2024 实景款“荔园小巴”敞开式电动校园观光巴士：
    // 苹果翠绿下车身 + 亮黑弧面车头（含深大红校徽与“深圳大学”字样贴图、锐利双 LED 大灯、前挡风内红底路线牌）
    // + 封闭驾驶舱（两侧“深圳大学荔园小巴”圆形徽标与后视镜）+ 敞开式多排青蓝色座椅客舱、银色立柱与安全护栏、纯白平顶。
    const int mSzuLime=customMaterial(0x30c95e,.38f,.06f);
    const int mGlossBlack=customMaterial(0x14181e,.18f,.25f);
    const int mRoofWhite=customMaterial(0xf3f5f2,.42f,.05f);
    const int mRailSilver=customMaterial(0xc8d0d6,.28f,.72f);
    const int mSeatTeal=customMaterial(0x1b9aa0,.62f,0.f);
    const int mDashDark=customMaterial(0x232830,.78f,.05f);
    const int mRouteRed=customMaterial(0xcc2636,.30f,0.f,.35f);
    const int mClearGlass=[&]{
        Material m;m.tint={.88f,.96f,.98f};m.roughness=.04f;m.metalness=0.f;m.opacity=.06f;m.surface=Glazing;
        const int id=int(materials.size());materials.push_back(m);return id;
    }();
    const auto addDecalMat=[&](const char* texFile,float rough,float emissive=0.f) {
        int texIdx=0;
        auto it=std::find(textures.begin(),textures.end(),std::string(texFile));
        if(it==textures.end()){textures.push_back(texFile);texIdx=int(textures.size())-1;}
        else texIdx=int(it-textures.begin());
        Material m;m.tint={1,1,1};m.roughness=rough;m.metalness=.08f;m.emission=emissive;m.texture=texIdx;m.surface=Matte;
        const int id=int(materials.size());materials.push_back(m);return id;
    };
    const int mShuttleFront=addDecalMat("shuttle-front.tga",.22f);
    const int mShuttleSide=addDecalMat("shuttle-side.tga",.38f);
    const int mShuttleRoute=addDecalMat("shuttle-route.tga",.25f,.22f);
    const int mShuttleDash=addDecalMat("shuttle-dash.tga",.22f,.45f);
    const auto addToonMat=[&](unsigned hex,float rough=.72f) {
        const int id=customMaterial(hex,rough,0.f);
        materials[id].toon=true;
        return id;
    };
    const int mRiderSkin=addToonMat(0xf7d8c0,.62f);
    const int mDriverSuit=addToonMat(0x283e5e,.72f);
    const int mDriverHair=addToonMat(0x222026,.76f);
    const std::array<int,4> mPassTops{{
        addToonMat(0xf4a8c4), addToonMat(0x6eb6f2), addToonMat(0x88d4ab), addToonMat(0xf4cf72)
    }};
    const std::array<int,4> mPassHair{{
        addToonMat(0x523426), addToonMat(0x262430), addToonMat(0x7c4a58), addToonMat(0x3a2c24)
    }};
    const std::array<Vec3,4> wheelPos{{
        {-.57f,.23f,.92f},{.57f,.23f,.92f},{-.57f,.23f,-.90f},{.57f,.23f,-.90f}
    }};
    for (int b=0;b<int(shuttles.size());++b) {
        const int bus=group("荔园小巴",root,identity(),true);
        shuttles[b]=bus;
        // 1. 低地板底盘 + 翠绿前后保险杠/裙边/轮拱与驾驶舱两侧翠绿侧板
        box(bus,"低地板客舱底盘",{0,.27f,0},{1.12f,.10f,2.86f},mDashDark);
        box(bus,"翠绿前保险杠",{0,.39f,1.38f},{1.18f,.24f,.24f},mSzuLime);
        box(bus,"前杠黑色下进气缝",{0,.32f,1.505f},{.62f,.055f,.02f},mGlossBlack,false);
        box(bus,"翠绿尾部下车身",{0,.55f,-1.38f},{1.16f,.52f,.18f},mSzuLime);
        for(float sx:{-1.f,1.f}) {
            box(bus,"翠绿侧裙边",{sx*.555f,.34f,-.02f},{.07f,.18f,2.62f},mSzuLime);
            box(bus,"翠绿前驾驶舱颊板",{sx*.565f,.58f,1.00f},{.07f,.44f,.64f},mSzuLime);
            // 侧颊“深圳大学荔园小巴”圆形标识贴图
            part(bus,"车身荔园小巴圆徽",GroundQuad,mShuttleSide,
                 signPose({sx*.604f,.60f,.98f},.34f,.34f,sx>0?pi*.5f:-pi*.5f),false);
            // 驾驶舱细边镂空侧窗框 + 高透亮侧窗玻璃 + 外后视镜（车内左右视野完全通透）
            box(bus,"驾驶舱侧窗上边框",{sx*.56f,1.45f,1.00f},{.055f,.06f,.56f},mGlossBlack);
            box(bus,"驾驶舱侧窗下窗台",{sx*.56f,.82f,1.00f},{.060f,.055f,.58f},mGlossBlack);
            box(bus,"驾驶舱侧窗B柱",{sx*.56f,1.14f,.74f},{.055f,.62f,.06f},mGlossBlack);
            box(bus,"驾驶舱侧窗玻璃",{sx*.565f,1.14f,1.01f},{.018f,.58f,.48f},mClearGlass,false);
            beam(bus,"外后视镜支臂",{sx*.57f,1.14f,1.28f},{sx*.67f,1.16f,1.34f},.028f,.028f,mGlossBlack);
            box(bus,"外后视镜外壳",{sx*.68f,1.16f,1.34f},{.05f,.14f,.07f},mGlossBlack);
            // A柱内侧银色乘车扶手
            beam(bus,"A柱银色扶手",{sx*.49f,.90f,1.22f},{sx*.49f,1.32f,1.16f},.022f,.022f,mRailSilver);
            // 轮眉罩
            box(bus,"前轮拱饰板",{sx*.55f,.45f,.92f},{.08f,.12f,.52f},mSzuLime);
            box(bus,"后轮拱饰板",{sx*.55f,.45f,-.90f},{.08f,.12f,.52f},mSzuLime);
        }
        // 2. 亮黑弧面车头面罩 + 深大红校徽“深圳大学”前脸贴图 + 双 LED 大灯 + 倾角高透全景前挡风
        box(bus,"亮黑前脸主面罩",{0,.64f,1.43f},{1.10f,.32f,.12f},mGlossBlack);
        part(bus,"车头深圳大学标牌",GroundQuad,mShuttleFront,
             signPose({0,.66f,1.495f},.76f,.27f,0.f),false);
        for(float sx:{-1.f,1.f}) {
            box(bus,"锐利LED前大灯",{sx*.43f,.58f,1.495f},{.20f,.09f,.035f},Light,false);
            box(bus,"LED日行灯带",{sx*.43f,.53f,1.50f},{.18f,.025f,.02f},CourtLine,false);
            box(bus,"红色LED尾灯",{sx*.40f,.62f,-1.48f},{.20f,.09f,.03f},BarrierRed,false);
        }
        // 倾角高透亮全景前挡风与亮黑A柱
        part(bus,"倾角全景前挡风",Cube,mClearGlass,
             translation({0,1.14f,1.34f})*rotationX(radians(-15.f))*scaling({1.06f,.68f,.022f}),false);
        for(float sx:{-1.f,1.f}) {
            part(bus,"前挡风亮黑A柱",Cube,mGlossBlack,
                 translation({sx*.55f,1.14f,1.34f})*rotationX(radians(-15.f))*scaling({.058f,.72f,.07f}));
        }
        box(bus,"前额亮黑顶眉",{0,1.49f,1.25f},{1.14f,.09f,.16f},mGlossBlack);
        // 车内后视镜
        beam(bus,"车内后视镜支架",{0,1.46f,1.22f},{0,1.40f,1.20f},.018f,.018f,mGlossBlack);
        box(bus,"车内后视镜",{0,1.39f,1.19f},{.20f,.055f,.025f},mGlossBlack,false);
        // 驾驶台、发光数字仪表盘、方向盘与双向可见红底中文路线牌（中国大陆标准左舵：+X 为驾驶员左侧）
        box(bus,"驾驶台仪表板",{0,.76f,1.16f},{1.02f,.18f,.34f},mDashDark);
        part(bus,"数字仪表盘",GroundQuad,mShuttleDash,
             signPose({.26f,.90f,1.14f},.30f,.11f,pi),false);
        box(bus,"红底路线牌底座",{-.22f,.91f,1.26f},{.36f,.13f,.022f},mRouteRed,false);
        part(bus,"路线牌外显面",GroundQuad,mShuttleRoute,
             signPose({-.22f,.91f,1.275f},.34f,.12f,0.f),false);
        part(bus,"路线牌内显面",GroundQuad,mShuttleRoute,
             signPose({-.22f,.91f,1.245f},.34f,.12f,pi),false);
        beam(bus,"方向盘立柱",{.26f,.76f,1.14f},{.26f,.90f,1.02f},.034f,.034f,mGlossBlack);
        part(bus,"方向盘",Ring,mGlossBlack,
             translation({.26f,.91f,1.01f})*rotationX(radians(32.f))*scaling({.18f,.18f,.036f}),false);
        // 3. 敞开式客舱：4 排青蓝色靠背座椅 + 银色垂直立柱 + 银色双层安全护栏 + 纯白观光顶棚
        for(float sz:{.38f,-.12f,-.62f,-1.12f}) {
            box(bus,"青蓝色座椅坐垫",{0,.50f,sz},{.98f,.10f,.34f},mSeatTeal);
            box(bus,"青蓝色座椅靠背",{0,.76f,sz-.14f},{.98f,.42f,.075f},mSeatTeal);
            box(bus,"座椅银色背框",{0,.97f,sz-.14f},{1.00f,.035f,.05f},mRailSilver,false);
        }
        // 左舵驾驶位单座 + 专注驾车的深大小巴司机
        box(bus,"司机座椅垫",{.26f,.52f,.88f},{.36f,.10f,.34f},mSeatTeal);
        box(bus,"司机座椅背",{.26f,.78f,.74f},{.36f,.42f,.075f},mSeatTeal);
        {
            const int drv=group("小巴司机",bus,translation({.26f,.57f,.86f}));
            box(drv,"司机躯干",{0,.24f,0},{.26f,.36f,.16f},mDriverSuit);
            part(drv,"司机头部",Ball,mRiderSkin,translation({0,.52f,.02f})*scaling({.18f,.20f,.18f}));
            part(drv,"司机短发",Ball,mDriverHair,translation({0,.56f,-.01f})*scaling({.19f,.17f,.19f}));
            beam(drv,"司机左臂",{-.14f,.34f,.02f},{-.10f,.33f,.16f},.058f,.052f,mDriverSuit);
            beam(drv,"司机右臂",{.14f,.34f,.02f},{.10f,.33f,.16f},.058f,.052f,mDriverSuit);
        }
        // 客舱内 3 位神态自然的乘车学生（空出前排右侧观光席供玩家乘坐，每辆车配色错落）
        const std::array<Vec3,3> riderSeats{{ {.24f,.55f,.36f}, {-.26f,.55f,-.14f}, {.18f,.55f,-.64f} }};
        for(int r=0;r<3;++r) {
            const int mTop=mPassTops[(b+r)%mPassTops.size()];
            const int mHr=mPassHair[(b+r)%mPassHair.size()];
            const int pass=group("乘车学生",bus,translation(riderSeats[r]));
            box(pass,"乘客上身",{0,.23f,0},{.24f,.34f,.15f},mTop);
            part(pass,"乘客头部",Ball,mRiderSkin,translation({0,.49f,.02f})*scaling({.17f,.19f,.17f}));
            part(pass,"乘客发型",Ball,mHr,translation({0,.53f,-.015f})*scaling({.19f,.17f,.19f}));
        }
        // 车顶纯白顶盖与银色边沿装饰条（敞开式观光车无笨重顶置空调）
        box(bus,"纯白观光车顶",{0,1.55f,-.06f},{1.14f,.085f,2.68f},mRoofWhite);
        for(float sx:{-1.f,1.f}) {
            box(bus,"车顶银色饰条",{sx*.575f,1.54f,-.06f},{.035f,.07f,2.66f},mRailSilver,false);
            // 4 对细银色客舱立柱
            for(float pz:{.56f,-.02f,-.60f,-1.24f})
                part(bus,"客舱银色立柱",Cylinder,mRailSilver,placement({sx*.545f,.98f,pz},{.045f,1.08f,.045f}));
            // 客舱两侧水平金属安全护栏（敞开式客舱标志特征）
            beam(bus,"客舱上层扶手栏杆",{sx*.545f,.86f,.56f},{sx*.545f,.86f,-1.24f},.036f,.036f,mRailSilver);
            beam(bus,"客舱下层护栏",{sx*.545f,.62f,.56f},{sx*.545f,.62f,-1.24f},.030f,.030f,mRailSilver);
        }
        // 尾部高透后挡玻璃与顶框
        box(bus,"尾部后挡风玻璃",{0,1.15f,-1.40f},{1.02f,.58f,.022f},mClearGlass,false);
        box(bus,"尾部黑窗框",{0,1.47f,-1.40f},{1.12f,.09f,.09f},mGlossBlack);
        // 4. 四个随弧长同步旋转的紧凑车轮
        for (int i=0;i<4;++i) {
            shuttleWheels[b][i]=group("小巴车轮转轴",bus,translation(wheelPos[i]),true);
            part(shuttleWheels[b][i],"橡胶轮胎",Cylinder,Hair,rotationZ(pi*.5f)*scaling({.46f,.18f,.46f}));
            part(shuttleWheels[b][i],"银色钢轮毂",Cylinder,mRailSilver,rotationZ(pi*.5f)*scaling({.26f,.20f,.26f}),false);
            box(shuttleWheels[b][i],"轮毂中心盖",{0,0,0},{.22f,.06f,.06f},mGlossBlack,false);
        }
    }

    // 校内步行路网与田径场跑道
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
        const auto addWalker=[&](int style,bool runner) {
            const int wRoot=group(runner?"田径场跑者":"校园行人",crowd,identity(),true);
            const int mTop=tops[style%tops.size()];
            const int mBot=bottoms[style%bottoms.size()];
            const int mHair=(style%3==0)?mHairBrown:mHairDark;
            const bool skirt=!runner&&(style%2==1);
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
            campusWalkers.push_back({wRoot,lLeg,rLeg,lArm,rArm,{{},{0,0,1}}});
            auto& w=campusWalkers.back();
            w.phase=style*1.1f;
            w.speed=1.10f+.35f*float(style%4)/3.f;
            if(!runner)return;
            w.runner=true;
            const Mat4 field=translation(plan::at(plan::athleticField))*rotationY(plan::athleticYaw);
            const float radius=4.31f+.18f*(1.f+2.f*style);
            w.path.clear();
            for(float end:{1.f,-1.f})for(int i=0;i<=48;++i){
                const float a=pi*i/48.f;
                w.path.push_back(transformPoint(field,{end*radius*std::cos(a),.09f,end*(5.30f+radius*std::sin(a))}));
            }
            w.path.push_back(w.path.front());
            w.length=0;
            for(size_t i=1;i<w.path.size();++i)w.length+=length(w.path[i]-w.path[i-1]);
            // 4 名操场跑者按内道快、外道慢的差异化配速与错落起跑相位排布，自然拉出梯队绝不并排跑。
            constexpr std::array<float,4> runnerStarts{{.06f,.31f,.58f,.83f}};
            constexpr std::array<float,4> runnerLaps{{14.8f,17.2f,19.8f,22.5f}};
            w.speed=w.length/runnerLaps[style%4];
            w.dist=w.length*runnerStarts[style%4];
            w.lateral=0.f;
        };
        for(int i=0;i<36;++i)addWalker(i,false);
        for(int i=0;i<4;++i)addWalker(i,true);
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
            // Use the real road extensions, retaining a steady density near campus.
            out.front()=out[1]+normalize(out.front()-out[1])*80.f;
            out.back()=out[out.size()-2]+normalize(out.back()-out[out.size()-2])*80.f;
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
        const auto addVehicle=[&](std::vector<Vec3> r,float frac,float speed,float laneOff,int type,int colorIdx,int sigAxis) {
            const auto center=r;
            for(size_t i=0;i<r.size();++i){
                Vec3 dir=normalize(center[std::min(i+1,r.size()-1)]-center[i?i-1:0]);
                r[i]=center[i]+Vec3{-dir.z,0,dir.x}*laneOff;
            }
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
            int route=0;
            for(const auto& lane:trafficRoutes){
                if(length(lane.path.front()-r.front())<.01f && length(lane.path.back()-r.back())<.01f)break;
                ++route;
            }
            if(route==int(trafficRoutes.size()))trafficRoutes.push_back({r,len,stopA,sigAxis});
            cityVehicles.push_back({vRoot,wNodes,frac*len,speed,0.f,route});
        };

        // 1. 白石路（主城区段，双向行驶，经过召南桥下方与十字路口 {2376,1083}）
        const std::vector<Vec2> baishiClip(plan::baishi.begin(),plan::baishi.end());
        const auto baishiWB=makeRoute(baishiClip,false,.072f);
        const auto baishiEB=makeRoute(baishiClip,true,.072f);
        for(int i=0;i<4;++i) {
            addVehicle(baishiWB,float(i)/4.f+.06f,8.8f+.5f*i,1.65f,i%4,i,1);
            addVehicle(baishiEB,float(i)/4.f+.14f,8.5f+.6f*i,1.65f,(i+1)%4,i+2,1);
        }
        // 2. 科技南一路 + 岗园路（南北贯通穿过十字路口 {2376,1083}）
        std::vector<Vec2> kejiGangyuan(plan::kejiSouth1stRoad.begin(),plan::kejiSouth1stRoad.end());
        for(size_t i=1;i<plan::gangyuanRoad.size();++i) kejiGangyuan.push_back(plan::gangyuanRoad[i]);
        kejiGangyuan.insert(kejiGangyuan.begin(),plan::shennanRoad.back());
        kejiGangyuan.push_back(plan::gaoxinSouth9thRoad.front());
        const auto nsSB=makeRoute(kejiGangyuan,false,.070f);
        const auto nsNB=makeRoute(kejiGangyuan,true,.070f);
        for(int i=0;i<3;++i) {
            addVehicle(nsSB,float(i)/3.f+.08f,7.8f+.5f*i,1.35f,(i+1)%3,i+1,2);
            addVehicle(nsNB,float(i)/3.f+.22f,7.6f+.5f*i,1.35f,i%4,i+3,2);
        }
        // 3. 深南大道、南海大道、学府路、高新南九道（外围城市主干道双向车流）
        const std::vector<Vec2> shennanClip(plan::shennanRoad.begin(),plan::shennanRoad.end());
        const std::vector<Vec2> nanhaiClip(plan::nanhaiRoad.begin(),plan::nanhaiRoad.end());
        const std::vector<Vec2> xuefuClip(plan::xuefuRoad.begin(),plan::xuefuRoad.end());
        const std::vector<Vec2> gaoxinClip(plan::gaoxinSouth9thRoad.begin(),plan::gaoxinSouth9thRoad.end());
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

namespace {
float groundDistance2(Vec3 p,Vec3 a,Vec3 b){
    Vec3 d=b-a,v=p-a;
    d.y=v.y=0;
    const Vec3 offset=v-d*std::clamp(dot(v,d)/std::max(1e-8f,dot(d,d)),0.f,1.f);
    return dot(offset,offset);
}
bool pathsNear(Vec3 a,Vec3 b,Vec3 c,Vec3 d,float gap){
    const auto side=[](Vec3 u,Vec3 v,Vec3 p){
        return (v.x-u.x)*(p.z-u.z)-(v.z-u.z)*(p.x-u.x);
    };
    if(side(a,b,c)*side(a,b,d)<0 && side(c,d,a)*side(c,d,b)<0)return true;
    return std::min({groundDistance2(a,c,d),groundDistance2(b,c,d),
                     groundDistance2(c,a,b),groundDistance2(d,a,b)})<gap*gap;
}
}

// Build an independent ground-level pedestrian graph. Keep the navigation
// centerlines available to the guide, including both bridge approaches.
void Scene::prepareTraffic(const CameraObstacles* sharedObstacles) {
    if(!walkPoints.empty())return;
    CameraObstacles ownedObstacles;
    if(!sharedObstacles)ownedObstacles.rebuild(*this);
    const CameraObstacles& obstacles=sharedObstacles?*sharedObstacles:ownedObstacles;
    for(auto& lane:trafficRoutes){
        for(size_t i=1;i<lane.path.size();++i){
            Vec3 lift{0,.94f,0};
            if(obstacles.staticBlocked(lane.path[i-1]+lift,lane.path[i]+lift,.76f)){
                lane.clear=false;
                break;
            }
        }
    }
    for(auto& v:cityVehicles)if(!trafficRoutes[v.route].clear){
        const auto safe=std::find_if(trafficRoutes.begin(),trafficRoutes.end(),[](const auto& r){return r.clear;});
        if(safe==trafficRoutes.end())throw std::runtime_error("No clear city roads");
        v.arc*=safe->length/trafficRoutes[v.route].length;
        v.route=int(safe-trafficRoutes.begin());
    }
    const auto overWater=[](Vec3 p,const auto& shore){
        bool inside=false;
        Vec3 a=plan::at(shore.back());
        for(Vec2 q:shore){
            const Vec3 b=plan::at(q);
            if((a.z>p.z)!=(b.z>p.z) && p.x<a.x+(b.x-a.x)*(p.z-a.z)/(b.z-a.z))inside=!inside;
            a=b;
        }
        return inside;
    };
    struct Corridor { Vec3 a,b; float gap; };
    std::vector<Corridor> reserved;
    std::vector<Vec3> candidates;
    const auto sample=[&](Vec3 a,Vec3 b){
        a.y=b.y=.055f;
        const int steps=std::max(1,int(std::ceil(length(b-a)/1.65f)));
        for(int j=0;j<=steps;++j)candidates.push_back(a+(b-a)*(float(j)/steps));
    };
    const auto road=[&](const auto& line,float width,bool verge=true){
        for(size_t i=1;i<line.size();++i){
            Vec3 a=plan::at(line[i-1]),b=plan::at(line[i]);
            reserved.push_back({a,b,width*.5f+.46f});
            if(!verge)continue;
            const Vec3 d=normalize(b-a);
            for(float side:{-1.f,1.f}){
                Vec3 offset=Vec3{-d.z,0,d.x}*(side*(width*.5f+1.21f));
                sample(a+offset,b+offset);
            }
        }
    };
    using namespace plan;
    road(ligongRoad,2.75f);road(liyanRoad,2.72f);road(liyanEast,2.72f);
    road(liyanGateRoad,4.65f);road(lideRoad,2.8f);road(xueshengWestRoad,2.55f);
    road(wenkeLoopRoad,2.55f);road(sportsConnectorRoad,2.45f);road(southwestLoopRoad,2.5f);
    road(canghaiRoad,2.65f);road(canghaiEast,2.5f);road(canghaiEastSouth,2.5f);
    road(baishi,6.86f,false);road(shennanRoad,7.75f,false);road(nanhaiRoad,6.9f,false);
    road(xuefuRoad,5.65f,false);road(kejiSouth1stRoad,5.35f,false);
    road(gangyuanRoad,5.2f,false);road(gaoxinSouth9thRoad,5.5f,false);
    // Include the lateral lane offset, half-diagonal of the bus, pedestrian right-hand offset (up to 0.68m), and safety margin.
    const auto& loops=shuttleLoops();
    for(const auto* loop:{&loops.fwd,&loops.rev})
        for(size_t i=1;i<loop->size();++i)reserved.push_back({(*loop)[i-1],(*loop)[i],3.20f});
    for(const auto& route:routes){
        reserved.push_back({route.points[0],route.points[0],6.80f});
        const bool bridge=route.points==walk.data()||route.points==newBridgeWalk.data();
        for(size_t i=1;i<route.count;++i)
            reserved.push_back({route.points[i-1],route.points[i],bridge?4.2f:2.7f});
    }
    for(const auto& s:navigation::detail::graph().segments)if(!s.bridge)sample(s.a,s.b);
    const auto outside=[&](Vec3 a,Vec3 b){
        for(const auto& r:reserved)if(pathsNear(a,b,r.a,r.b,r.gap))return false;
        return true;
    };
    for(Vec3 p:candidates){
        if(!outside(p,p)||overWater(p,upperShore)||overWater(p,lowerShore))continue;
        if(std::any_of(walkPoints.begin(),walkPoints.end(),[&](Vec3 q){return length(q-p)<.72f;}))continue;
        walkPoints.push_back(p);
    }
    walkLinks.resize(walkPoints.size());
    for(int i=0;i<int(walkPoints.size());++i)for(int j=0;j<i;++j){
        Vec3 a=walkPoints[i],b=walkPoints[j];
        if(length(b-a)>2.36f||!outside(a,b))continue;
        bool blocked=false;
        for(float h:{.38f,.84f,1.32f,1.53f}){
            Vec3 lift{0,h,0};
            if(obstacles.staticBlocked(a+lift,b+lift,.32f)){blocked=true;break;}
        }
        for(int k=1;!blocked&&k<20;++k){
            Vec3 p=a+(b-a)*(float(k)/20);
            blocked=overWater(p,upperShore)||overWater(p,lowerShore);
        }
        if(!blocked){walkLinks[i].push_back(j);walkLinks[j].push_back(i);}
    }
    placeWalkers();
}

// 仅校验与自定义导览起点/路径的净空；行人之间改为靠右通行与礼让错身，不再因对向来人而整段锁路强制掉头。
bool Scene::walkerSegmentFree(int a,int b,const CampusWalker& self) const {
    Vec3 p=walkPoints[a],q=walkPoints[b];
    if(!customWalk.empty()&&groundDistance2(customWalk.front(),p,q)<36.f)return false;
    for(size_t i=1;i<customWalk.size();++i)
        if(pathsNear(p,q,customWalk[i-1],customWalk[i],2.f))return false;
    (void)self;
    return true;
}

void Scene::placeWalkers(){
    if(walkLinks.empty())return;
    std::vector<std::pair<int,int>> starts;
    for(int i=0;i<int(walkLinks.size());++i)if(walkLinks[i].size()>=2)
        for(int j:walkLinks[i])if(walkLinks[j].size()>=2)starts.emplace_back(i,j);
    std::shuffle(starts.begin(),starts.end(),trafficRandom);
    std::vector<Vec3> placed;
    for(const auto& w:campusWalkers)if(!w.runner&&w.from>=0&&w.length>1e-3f)
        placed.push_back(w.path[0]+(w.path[1]-w.path[0])*std::clamp(w.dist/w.length,0.f,1.f));
    for(auto& w:campusWalkers)if(!w.runner){
        if(w.from>=0&&walkerSegmentFree(w.from,w.to,w))continue;
        bool ok=false;
        while(!starts.empty()){
            const auto [a,b]=starts.back();starts.pop_back();
            if(!walkerSegmentFree(a,b,w))continue;
            const Vec3 pa=walkPoints[a],pb=walkPoints[b];
            const float len=length(pb-pa);
            if(len<1e-3f)continue;
            const Vec3 dir=(pb-pa)/len, right{-dir.z,0.f,dir.x};
            const float d=len*std::uniform_real_distribution<float>(.15f,.85f)(trafficRandom);
            const Vec3 pos=pa+dir*d+right*.52f;
            bool clear=true;
            for(const Vec3& q:placed)if(length(Vec3{pos.x-q.x,0,pos.z-q.z})<2.0f){clear=false;break;}
            if(!clear)continue;
            w.from=a;w.to=b;w.path={pa,pb};w.length=len;w.dist=d;w.lateral=.52f;
            placed.push_back(pos);
            ok=true;
            break;
        }
        if(!ok){w.from=w.to=-1;w.dist=0;w.length=1.f;}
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
        safeLoop=loops.lenRev; return loops.rev;
    };
    if(!shuttlesReady) {
        for(int b=0;b<int(shuttles.size());++b) {
            float safeLoop=1.f;
            (void)getLoop(b,safeLoop);
            float frac=0.f;
            if(b<3) frac=float(b)/3.f;
            else frac=std::fmod(loops.revBaseFrac+float(b-3)/3.f,1.f);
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
        // 若角色复位/起点恰好与车辆重叠，在非暂停状态下将车辆退回安全距离外（且避免与后车重叠）。
        if(dt>0.f && vertDist<1.5f && latDist<1.38f && std::abs(fwdDist)<2.8f) {
            const float candidate=std::fmod(shuttleArcs[b]-6.5f+safeLoop,safeLoop);
            bool backClear=true;
            const int base=(b>=3) ? 3 : 0;
            for(int k=0;k<3;++k) {
                const int other=base+k;
                if(other==b) continue;
                const float d=std::fmod(candidate-shuttleArcs[other]+safeLoop,safeLoop);
                if(d<5.2f || d>safeLoop-5.2f) { backClear=false; break; }
            }
            if(backClear) shuttleArcs[b]=candidate;
            sampleShuttlePose(loop,safeLoop,shuttleArcs[b],busPos,busDir);
            anyPedYield=true;
            shuttleYieldBusIndex=b;
            shuttleYieldBusPos=busPos+Vec3{-busDir.z*.55f,0.f,busDir.x*.55f};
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
        if(!yield) {
            const int base=(b>=3) ? 3 : 0;
            for(int k=0;k<3;++k) {
                const int other=base+k;
                if(other==b) continue;
                float gap=std::fmod(shuttleArcs[other]-shuttleArcs[b]+safeLoop,safeLoop);
                if((gap>0.f || (gap==0.f && other<b)) && gap<5.5f) { yield=true; break; }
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
    if(anyPedYield && dt>0.f) shuttleYieldTimer=2.8f;
    else if(dt>0.f) shuttleYieldTimer=std::max(0.f,shuttleYieldTimer-dt);

    // 校园内往来行人步行推进：靠右通行 + 迎面错身礼让 + 同向/交叉防碰撞，绝不因碰面而原路返回。
    if(dt>0.f) {
        const std::size_t nWalk=campusWalkers.size();
        std::vector<Vec3> wPos(nWalk), wDir(nWalk);
        std::vector<bool> wActive(nWalk,false);
        for(std::size_t i=0;i<nWalk;++i) {
            const auto& w=campusWalkers[i];
            if(!w.runner && (w.from<0 || w.to<0 || w.to>=int(walkLinks.size()) || w.length<1e-3f)) continue;
            if(w.runner) continue;
            const Vec3 dir=(w.path[1]-w.path[0])/w.length;
            const Vec3 right{-dir.z,0.f,dir.x};
            wPos[i]=w.path[0]+dir*std::clamp(w.dist,0.f,w.length)+right*w.lateral;
            wDir[i]=dir;
            wActive[i]=true;
        }
        for(std::size_t i=0;i<nWalk;++i) {
            auto& w=campusWalkers[i];
            if(!w.runner && !wActive[i]) continue;
            float speedScale=1.f;
            if(!w.runner) {
                float targetLat=.54f;
                const Vec3 myPos=wPos[i], myDir=wDir[i];
                for(std::size_t j=0;j<nWalk;++j) {
                    if(i==j || !wActive[j]) continue;
                    const Vec3 d{wPos[j].x-myPos.x,0.f,wPos[j].z-myPos.z};
                    const float dist2=d.x*d.x+d.z*d.z;
                    if(dist2>9.0f) continue;
                    const float dist=std::sqrt(std::max(dist2,1e-6f));
                    const float fwd=d.x*myDir.x+d.z*myDir.z;
                    const float sameDir=myDir.x*wDir[j].x+myDir.z*wDir[j].z;
                    if(fwd>-.20f) {
                        if(sameDir<-.15f) {
                            // 迎面来人：双方迅速向各自右侧平滑错身至 0.72m（间距 1.44m），保持行进绝不互相停死或掉头。
                            targetLat=std::max(targetLat,.72f);
                            const float latSep=std::abs(d.x*(-myDir.z)+d.z*myDir.x);
                            if(dist<1.25f && latSep<1.02f && i>j) speedScale=std::min(speedScale,.25f);
                        } else if(sameDir>.35f) {
                            // 同向前方有行人：保持礼貌跟行间距，不追尾穿模。
                            const float latSep=std::abs(d.x*(-myDir.z)+d.z*myDir.x);
                            if(latSep<1.05f) {
                                if(dist<1.30f) speedScale=0.f;
                                else if(dist<1.90f) speedScale=std::min(speedScale,.45f);
                            }
                        } else {
                            // 路口交叉相遇：严格按序号不对称礼让（i>j 礼让先到者），从数学上杜绝互相礼让死锁。
                            if(dist<1.55f && i>j && fwd>.15f) speedScale=0.f;
                        }
                    }
                }
                const float nextLat=w.lateral+(targetLat-w.lateral)*(1.f-std::exp(-dt*9.0f));
                const float candStep=w.speed*speedScale*dt;
                // 刚性防穿模屏障：任何时刻都不允许向他人靠近至 1.12m 以内；等待时自动切自然站姿，绝不原地踏步。
                const Vec3 candRight{-myDir.z,0.f,myDir.x};
                const Vec3 candPos=w.path[0]+myDir*std::min(w.dist+candStep,w.length)+candRight*nextLat;
                bool tooClose=false;
                for(std::size_t j=0;j<nWalk;++j) {
                    if(i==j || !wActive[j]) continue;
                    const float dx0=wPos[j].x-myPos.x, dz0=wPos[j].z-myPos.z;
                    const float dx1=wPos[j].x-candPos.x, dz1=wPos[j].z-candPos.z;
                    const float d0=dx0*dx0+dz0*dz0, d1=dx1*dx1+dz1*dz1;
                    if(d1<1.12f*1.12f && d1<d0) { tooClose=true; break; }
                }
                if(tooClose) {
                    speedScale=0.f;
                    // 若短暂僵持超过 0.5s，主动平滑再向右外扩让出通道，从容错开而不穿模。
                    if(w.yieldTimer>.50f) w.lateral=std::min(.80f,w.lateral+dt*.45f);
                } else {
                    w.lateral=nextLat;
                }
                if(speedScale<.08f) {
                    w.yielding=true;
                    w.yieldTimer+=dt;
                } else {
                    w.yielding=false;
                    w.yieldTimer=0.f;
                }
            }
            const float step=w.speed*speedScale*dt;
            w.dist+=step;
            if(w.runner) {
                w.dist=std::fmod(w.dist,w.length);
            } else while(w.dist>=w.length && w.length>1e-3f){
                int next=-1;
                float best=-10.f;
                const Vec3 heading=normalize(w.path[1]-w.path[0]);
                for(int j:walkLinks[w.to]){
                    if(j==w.from || !walkerSegmentFree(w.to,j,w)) continue;
                    const Vec3 nextDir=normalize(walkPoints[j]-w.path[1]);
                    const Vec3 nextRight{-nextDir.z,0.f,nextDir.x};
                    const Vec3 turnPos=w.path[1]+nextRight*w.lateral;
                    bool turnClear=true;
                    for(std::size_t k=0;k<nWalk;++k) {
                        if(k==i || !wActive[k]) continue;
                        const float dx=wPos[k].x-turnPos.x, dz=wPos[k].z-turnPos.z;
                        if(dx*dx+dz*dz<1.12f*1.12f) { turnClear=false; break; }
                    }
                    if(!turnClear) continue;
                    float score=dot(heading,nextDir)+
                                std::uniform_real_distribution<float>(0.f,1.25f)(trafficRandom);
                    if(score>best){best=score;next=j;}
                }
                if(next<0) {
                    // 路口所有前向分支均被占用时自然站立礼让（切静立站姿，绝不原地踏步）；仅真断头节点才折返。
                    if(walkLinks[w.to].size()>1) {
                        w.dist=w.length-.01f;
                        w.yielding=true;
                        w.yieldTimer+=dt;
                        break;
                    }
                    next=w.from;
                }
                w.dist-=w.length;
                w.from=w.to; w.to=next;
                w.path[0]=w.path[1];
                w.path[1]=walkPoints[next];
                w.length=length(w.path[1]-w.path[0]);
                w.yielding=false;
                w.yieldTimer=0.f;
            }
            if(!w.runner && w.from>=0 && w.to>=0 && w.length>1e-3f) {
                const Vec3 nd=(w.path[1]-w.path[0])/w.length;
                const Vec3 nr{-nd.z,0.f,nd.x};
                wPos[i]=w.path[0]+nd*std::clamp(w.dist,0.f,w.length)+nr*w.lateral;
                wDir[i]=nd;
            }
            w.phase=std::fmod(w.phase+step*(w.runner?3.3f:4.2f),2.f*pi);
        }
        // 十字路口 28 秒交通信号周期：0~12s 东西绿 / 12~14s 东西黄 / 14~26s 南北绿 / 26~28s 南北黄
        trafficClock=std::fmod(trafficClock+dt,28.f);
        const bool ewGreen=(trafficClock<12.f);
        const bool nsGreen=(trafficClock>=14.f && trafficClock<26.f);
        for(size_t i=0;i<cityVehicles.size();++i) {
            auto& v=cityVehicles[i];
            const auto& lane=trafficRoutes[v.route];
            const bool red=(lane.signalAxis==1&&!ewGreen)||(lane.signalAxis==2&&!nsGreen);
            const float toStop=lane.stopArc-v.arc;
            bool stop=red && toStop>=0.f && toStop<4.2f;
            // 同路同向安全车距排队，防止红灯前追尾重叠
            if(!stop) {
                for(size_t j=0;j<cityVehicles.size();++j) {
                    if(i==j || cityVehicles[j].route!=v.route) continue;
                    const float gap=cityVehicles[j].arc-v.arc;
                    if((gap>0.f || (gap==0.f && j<i)) && gap<6.2f) { stop=true; break; }
                }
            }
            if(!stop) {
                const float step=v.speed*dt;
                v.arc+=step;
                if(v.arc>=lane.length){
                    // Randomize the next trip off campus. Prefer less busy roads,
                    // with extra capacity on the two main traffic axes.
                    int next=-1;
                    float best=1e6f;
                    for(int k=0;k<int(trafficRoutes.size());++k){
                        const auto& candidate=trafficRoutes[k];
                        if(!candidate.clear||k==v.route)continue;
                        float load=std::uniform_real_distribution<float>(0.f,1.5f)(trafficRandom);
                        for(const auto& other:cityVehicles)if(other.route==k){
                            if(other.arc<8.f){load=1e9f;break;}
                            load+=1.f;
                        }
                        load/=candidate.signalAxis==1?4.f:candidate.signalAxis==2?3.f:1.5f;
                        if(load<best){best=load;next=k;}
                    }
                    if(next<0){v.arc=lane.length;continue;}
                    v.arc=std::min(v.arc-lane.length,std::max(0.f,trafficRoutes[next].length-.1f));
                    v.route=next;
                    v.speed=std::uniform_real_distribution<float>(7.7f,10.8f)(trafficRandom);
                }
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
    const float z=-.6f+(16.8f*.459f+.74f)*t;
    const float height=.18f+.22f+7.55f*t*(1-t);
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
        safeLoop=loops.lenRev; return loops.rev;
    };
    if(!shuttlesReady) {
        for(int b=0;b<int(shuttles.size());++b) {
            float safeLoop=1.f;
            (void)getLoop(b,safeLoop);
            float frac=0.f;
            if(b<3) frac=float(b)/3.f;
            else frac=std::fmod(loops.revBaseFrac+float(b-3)/3.f,1.f);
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
    const bool riggedCrowd=people.size()>8;
    for(const auto& w : campusWalkers) {
        if(!w.runner && (w.from<0 || w.to<0)) {
            nodes[w.root].local=translation({0,-350.f,0});
            continue;
        }
        Vec3 pos, dir;
        samplePolyline(w.path,w.dist,pos,dir);
        const Vec3 right{-dir.z,0.f,dir.x};
        const float lat=w.runner ? 0.f : w.lateral;
        const float yaw=std::atan2(dir.x,dir.z);
        const float bob=riggedCrowd ? 0.f : std::abs(std::sin(w.phase))*(w.runner?.075f:.028f);
        nodes[w.root].local=translation(pos+right*lat+Vec3{0,bob,0})*rotationY(yaw)*rotationX((!riggedCrowd && w.runner)?.12f:0.f);
        if(riggedCrowd && !w.runner && w.walkAnchor>=0 && w.idleAnchor>=0) {
            // 礼让暂停时瞬切自然站姿，行进时切回步行骨骼，彻底杜绝原地踏步。
            nodes[w.walkAnchor].local=w.yielding ? scaling({0.f,0.f,0.f}) : w.normPose;
            nodes[w.idleAnchor].local=w.yielding ? w.normPose : scaling({0.f,0.f,0.f});
        }
        if(!riggedCrowd) {
            const float legSwing=std::sin(w.phase)*(w.runner?.84f:.44f);
            const float armSwing=std::sin(w.phase)*(w.runner?.72f:.36f);
            const Vec3 ll=Vec3{nodes[w.leftLeg].local.m[12],nodes[w.leftLeg].local.m[13],nodes[w.leftLeg].local.m[14]};
            const Vec3 rl=Vec3{nodes[w.rightLeg].local.m[12],nodes[w.rightLeg].local.m[13],nodes[w.rightLeg].local.m[14]};
            const Vec3 la=Vec3{nodes[w.leftArm].local.m[12],nodes[w.leftArm].local.m[13],nodes[w.leftArm].local.m[14]};
            const Vec3 ra=Vec3{nodes[w.rightArm].local.m[12],nodes[w.rightArm].local.m[13],nodes[w.rightArm].local.m[14]};
            nodes[w.leftLeg].local=translation(ll)*rotationX(legSwing);
            nodes[w.rightLeg].local=translation(rl)*rotationX(-legSwing);
            nodes[w.leftArm].local=translation(la)*rotationX(-armSwing);
            nodes[w.rightArm].local=translation(ra)*rotationX(armSwing);
        }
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
        samplePolyline(trafficRoutes[v.route].path,v.arc,pos,dir);
        const float yaw=std::atan2(dir.x,dir.z);
        nodes[v.root].local=translation(pos)*rotationY(yaw);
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

Vec3 Scene::shuttlePosition(int index) const {
    const int b=std::clamp(index,0,int(shuttles.size())-1);
    const Mat4& m=nodes[shuttles[b]].local;
    return {m.m[12],m.m[13],m.m[14]};
}

Vec3 Scene::shuttleDirection(int index) const {
    const int b=std::clamp(index,0,int(shuttles.size())-1);
    const Mat4& m=nodes[shuttles[b]].local;
    return normalize({m.m[8],0.f,m.m[10]});
}

} // namespace campus
