#include "scene.hpp"
#include "district_layout.hpp"

namespace campus {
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

    const int court=group("南区运动广场篮球展项",root,
                         translation(plan::at(plan::sportsCourt))*rotationY(radians(-9)));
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
    // 荔园小巴沿北区环校路匀速行驶，车轮旋转角由弧长除以轮半径（0.22）计算。
    constexpr float shuttleSpeed=5.6f;
    shuttleDistance+=shuttleSpeed*dt;
    shuttleWheelSpin=std::remainder(shuttleWheelSpin+shuttleSpeed*dt/.22f,2*pi);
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

    // 荔园小巴闭环校道：全部 6 辆小巴（3 辆顺时针主环 + 3 辆逆时针主环）均沿立功路向北驶至立功门内侧回转广场（{1242,430}），
    // 统一按右侧通行规范逆时针平滑绕环岛 180° 掉头折返；按方向分组严格 1/3 环长等距，并精确错峰半个发车间隔进出立功门环岛。
    const Vec3 turnApex=plan::at({1242,430},.052f)+normalize(plan::at({1236,420})-plan::at({1295,535}))*1.65f;
    const auto appendLigongTurnaround=[](std::vector<Vec3>& pts) {
        using namespace plan;
        const Vec3 tc=at({1242,430},.052f);
        const Vec3 upDir=normalize(at({1236,420})-at({1295,535}));
        const Vec3 rightDir{-upDir.z,0.f,upDir.x};
        constexpr float R=1.65f;
        // 向北上立功路至立功门回转广场
        pts.push_back(at(ligongRoad[5],.052f));
        pts.push_back(at(ligongRoad[4],.052f));
        pts.push_back(at(ligongRoad[3],.052f));
        pts.push_back(at(ligongRoad[2],.052f));
        pts.push_back(tc-upDir*3.6f);
        pts.push_back(tc-upDir*1.8f+rightDir*(R*.68f));
        // 逆时针 180° 平滑圆弧掉头（右侧车道偏置 +0.55 → 实际绕岛半径 2.20，平稳贴合广场且零碰花坛）
        constexpr int arcSteps=8;
        for(int k=0;k<=arcSteps;++k) {
            const float ang=pi*float(k)/float(arcSteps);
            pts.push_back(tc+rightDir*(R*std::cos(ang))+upDir*(R*std::sin(ang)));
        }
        pts.push_back(tc-upDir*1.8f-rightDir*(R*.68f));
        pts.push_back(tc-upDir*3.6f);
        // 沿立功路西侧车道向南折返至元平/立德路交汇处
        pts.push_back(at(ligongRoad[2],.052f));
        pts.push_back(at(ligongRoad[3],.052f));
        pts.push_back(at(ligongRoad[4],.052f));
        pts.push_back(at(ligongRoad[5],.052f));
    };
    static const std::vector<Vec3> shuttleLoopFwd=[&] {
        using namespace plan;
        std::vector<Vec3> pts;
        for (Vec2 p : lideRoad) pts.push_back(at(p,.052f));
        appendLigongTurnaround(pts);
        for (std::size_t i=6;i<ligongRoad.size();++i) pts.push_back(at(ligongRoad[i],.052f));
        for (std::size_t i=1;i<liyanEast.size();++i) pts.push_back(at(liyanEast[i],.052f));
        for (int i=7;i>=0;--i) pts.push_back(at(liyanRoad[i],.052f));
        return pts;
    }();
    static const std::vector<Vec3> shuttleLoopRev=[&] {
        using namespace plan;
        std::vector<Vec3> pts;
        for (int i=0;i<=7;++i) pts.push_back(at(liyanRoad[i],.052f));
        for (int i=int(liyanEast.size())-2;i>=0;--i) pts.push_back(at(liyanEast[i],.052f));
        for (int i=int(ligongRoad.size())-2;i>=6;--i) pts.push_back(at(ligongRoad[i],.052f));
        appendLigongTurnaround(pts);
        for (int i=int(lideRoad.size())-1;i>=0;--i) pts.push_back(at(lideRoad[i],.052f));
        return pts;
    }();
    const auto computeLen=[](const std::vector<Vec3>& loop) {
        float total=0;
        for (std::size_t i=0;i<loop.size();++i)
            total+=length(loop[(i+1)%loop.size()]-loop[i]);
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
    static const float loopLenFwd=computeLen(shuttleLoopFwd);
    static const float loopLenRev=computeLen(shuttleLoopRev);
    // 精确计算双向到达立功门折返顶点的归一化相位差，使逆时针组严格比顺时针组错开 1/6 环长（半个发车间隔），
    // 确保顺/逆向小巴在立功门环岛及全线交替错峰运行、永不漂移、永不扎堆。
    static const float revBaseFrac=[&] {
        const float fFwd=arcToPoint(shuttleLoopFwd,turnApex)/loopLenFwd;
        const float fRev=arcToPoint(shuttleLoopRev,turnApex)/loopLenRev;
        float diff=std::fmod(fRev-fFwd-(1.f/6.f),1.f);
        if(diff<0.f) diff+=1.f;
        return diff;
    }();
    const std::array<Vec3,4> wheelPos{{
        {-.56f,.22f,.82f},{.56f,.22f,.82f},{-.56f,.22f,-.82f},{.56f,.22f,-.82f}
    }};
    const float lap=shuttleDistance/loopLenFwd;
    // 6 辆荔园小巴分两组：0..2 号顺时针等距间隔 1/3 环长，3..5 号逆时针等距间隔 1/3 环长且与顺时针错峰 1/6 环长。
    for (int b=0;b<int(shuttles.size());++b) {
        const bool isRev=(b>=3);
        const int slot=b%3;
        const auto& loop=isRev ? shuttleLoopRev : shuttleLoopFwd;
        const float safeLoop=isRev ? loopLenRev : loopLenFwd;
        const float frac=std::fmod(lap+(isRev ? revBaseFrac : 0.f)+float(slot)/3.f,1.f);
        float s=frac*safeLoop;
        Vec3 busPos=loop.front(), busDir{0,0,1};
        for (std::size_t i=0;i<loop.size();++i) {
            const Vec3 a=loop[i], nextPt=loop[(i+1)%loop.size()];
            const float seg=length(nextPt-a);
            if (s<=seg || i+1==loop.size()) {
                const float u=seg>.001f ? std::clamp(s/seg,0.f,1.f) : 0.f;
                busPos=a+(nextPt-a)*u;
                busDir=seg>.001f ? (nextPt-a)/seg : Vec3{0,0,1};
                break;
            }
            s-=seg;
        }
        const float busYaw=std::atan2(busDir.x,busDir.z);
        const Vec3 rightLane{-busDir.z*.55f,0.f,busDir.x*.55f};
        nodes[shuttles[b]].local=translation(busPos+rightLane)*rotationY(busYaw);
        for (int i=0;i<4;++i)
            nodes[shuttleWheels[b][i]].local=translation(wheelPos[i])*rotationX(shuttleWheelSpin);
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
