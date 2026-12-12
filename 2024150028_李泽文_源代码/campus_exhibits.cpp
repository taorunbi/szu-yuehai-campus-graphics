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
            w.speed=w.length/18.f;
            w.dist=w.length*(.07f+.25f*style);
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
    // Include the lateral lane offset, half-diagonal of the bus and a pedestrian margin.
    const auto& loops=shuttleLoops();
    for(const auto* loop:{&loops.fwd,&loops.rev})
        for(size_t i=1;i<loop->size();++i)reserved.push_back({(*loop)[i-1],(*loop)[i],2.49f});
    for(const auto& route:routes){
        reserved.push_back({route.points[0],route.points[0],6.f});
        const bool bridge=route.points==walk.data()||route.points==newBridgeWalk.data();
        for(size_t i=1;i<route.count;++i)
            reserved.push_back({route.points[i-1],route.points[i],bridge?3.5f:2.f});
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

// Reserve entire segments, so two pedestrians cannot enter the same narrow
// section from opposite ends or cross between animation frames.
bool Scene::walkerSegmentFree(int a,int b,const CampusWalker& self) const {
    Vec3 p=walkPoints[a],q=walkPoints[b];
    if(!customWalk.empty()&&groundDistance2(customWalk.front(),p,q)<36.f)return false;
    for(size_t i=1;i<customWalk.size();++i)
        if(pathsNear(p,q,customWalk[i-1],customWalk[i],2.f))return false;
    for(const auto& w:campusWalkers)
        if(&w!=&self && w.from>=0 && pathsNear(p,q,w.path[0],w.path[1],.96f))return false;
    return true;
}

void Scene::placeWalkers(){
    std::vector<std::pair<int,int>> starts;
    for(int i=0;i<int(walkLinks.size());++i)if(walkLinks[i].size()>=2)
        for(int j:walkLinks[i])if(walkLinks[j].size()>=2)starts.emplace_back(i,j);
    std::shuffle(starts.begin(),starts.end(),trafficRandom);
    for(auto& w:campusWalkers)if(!w.runner){
        if(w.from>=0&&walkerSegmentFree(w.from,w.to,w))continue;
        while(!starts.empty()&&!walkerSegmentFree(starts.back().first,starts.back().second,w))starts.pop_back();
        if(starts.empty())throw std::runtime_error("Insufficient clear pedestrian paths");
        const auto [a,b]=starts.back();starts.pop_back();
        w.from=a;w.to=b;
        w.path={walkPoints[a],walkPoints[b]};
        w.length=length(w.path[1]-w.path[0]);
        w.dist=w.length*std::uniform_real_distribution<float>(.1f,.9f)(trafficRandom);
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
        if(!yield) {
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
            w.dist+=w.speed*dt;
            if(w.runner)w.dist=std::fmod(w.dist,w.length);
            else while(w.dist>=w.length && w.length>1e-3f){
                w.dist-=w.length;
                int next=w.from;
                float best=-10.f;
                const Vec3 heading=normalize(w.path[1]-w.path[0]);
                for(int j:walkLinks[w.to]){
                    if(j==w.from||!walkerSegmentFree(w.to,j,w))continue;
                    float score=dot(heading,normalize(walkPoints[j]-w.path[1]))+
                                std::uniform_real_distribution<float>(0.f,1.25f)(trafficRandom);
                    if(score>best){best=score;next=j;}
                }
                w.from=w.to; w.to=next;
                w.path[0]=w.path[1];
                w.path[1]=walkPoints[next];
                w.length=length(w.path[1]-w.path[0]);
            }
            w.phase=std::fmod(w.phase+w.speed*dt*(w.runner?3.3f:4.2f),2.f*pi);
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
                    if(gap>.1f && gap<6.2f) { stop=true; break; }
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
    for(const auto& w : campusWalkers) {
        Vec3 pos, dir;
        samplePolyline(w.path,w.dist,pos,dir);
        const float yaw=std::atan2(dir.x,dir.z);
        const float bob=std::abs(std::sin(w.phase))*(w.runner?.075f:.028f);
        nodes[w.root].local=translation(pos+Vec3{0,bob,0})*rotationY(yaw)*rotationX(w.runner?.12f:0.f);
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

} // namespace campus
