#include "scene.hpp"
#include "district_layout.hpp"
#include "architecture_layout.hpp"

namespace campus {
namespace {

float facing(Vec2 from,Vec2 to) {
    const Vec3 direction=plan::at(to)-plan::at(from);
    return std::atan2(direction.x,direction.z);
}

std::vector<Vec3> trackOutline(float radius,float straight,float level) {
    constexpr int sections=32;
    std::vector<Vec3> edge;
    edge.reserve(2*(sections+1));
    for (float end : {1.f,-1.f}) {
        for (int i=0;i<=sections;++i) {
            const float angle=pi*i/sections;
            edge.push_back({end*radius*std::cos(angle),level,end*(straight+radius*std::sin(angle))});
        }
    }
    return edge;
}

} // namespace

void Scene::addGateGuard(int parent,Vec3 pos,float yaw,float phaseSeed) {
    const int g=group("校门执勤门卫",parent,translation(pos)*rotationY(yaw));
    const int mNavy=customMaterial(0x1b2b48,.74f,.06f);
    const int mShirt=customMaterial(0x7ca7d9,.72f,.02f);
    const int mShoe=customMaterial(0x181a1f,.45f,.10f);
    const int mSkin=customMaterial(0xf2cbb0,.68f,0.f);
    const int mHair=customMaterial(0x231d19,.78f,0.f);
    const int mGold=customMaterial(0xe8c266,.26f,.72f);
    const int mEye=customMaterial(0x1a1817,.25f,0.f);
    // 双脚与西装执勤长裤（微站姿自然挺拔）
    for(float sx : {-.105f,.105f}) {
        box(g,"门卫皮鞋",{sx,.055f,.035f},{.11f,.10f,.23f},mShoe);
        part(g,"门卫小腿",Cylinder,mNavy,placement({sx,.28f,0},{.115f,.40f,.12f}));
        part(g,"门卫大腿",Cylinder,mNavy,placement({sx,.66f,0},{.14f,.40f,.145f}));
    }
    // 胯部、腰带与金扣
    box(g,"门卫胯部",{0,.87f,0},{.34f,.15f,.20f},mNavy);
    box(g,"门卫腰带",{0,.95f,0},{.355f,.055f,.215f},mShoe);
    box(g,"腰带金扣",{0,.95f,.112f},{.07f,.05f,.02f},mGold,false);
    // 浅蓝保安制服上衣、深蓝领带、肩章与胸徽
    box(g,"门卫上身制服",{0,1.18f,0},{.37f,.42f,.21f},mShirt);
    box(g,"制服立领",{0,1.39f,0},{.18f,.06f,.16f},mShirt);
    box(g,"深蓝领带",{0,1.21f,.112f},{.055f,.26f,.022f},mNavy,false);
    box(g,"胸前执勤徽章",{.10f,1.26f,.114f},{.065f,.075f,.018f},mGold,false);
    box(g,"上衣左口袋",{-.10f,1.22f,.110f},{.09f,.09f,.015f},mNavy,false);
    for(float sx : {-.20f,.20f})
        box(g,"制服肩章",{sx,1.385f,0},{.11f,.035f,.09f},mNavy,false);
    // 颈部与可转动的栩栩如生头部（五官、发型、大檐保安帽与帽徽）
    part(g,"门卫颈部",Cylinder,mSkin,placement({0,1.43f,0},{.105f,.09f,.105f}));
    const int headNode=group("门卫头部转轴",g,translation({0,1.53f,0}),true);
    part(headNode,"门卫头型",Ball,mSkin,placement({0,0,0},{.205f,.235f,.215f}));
    part(headNode,"门卫后脑短发",Ball,mHair,placement({0,.02f,-.025f},{.212f,.215f,.205f}),false);
    box(headNode,"门卫左眉",{-.045f,.038f,.102f},{.038f,.012f,.015f},mHair,false);
    box(headNode,"门卫右眉",{.045f,.038f,.102f},{.038f,.012f,.015f},mHair,false);
    part(headNode,"门卫左眼",Ball,mEye,placement({-.042f,.015f,.102f},{.022f,.020f,.016f}),false);
    part(headNode,"门卫右眼",Ball,mEye,placement({.042f,.015f,.102f},{.022f,.020f,.016f}),false);
    box(headNode,"门卫鼻梁",{0,-.008f,.108f},{.022f,.038f,.022f},mSkin,false);
    // 深蓝大檐执勤帽 + 亮黑帽檐 + 金色帽徽
    part(headNode,"保安帽筒",Cylinder,mNavy,placement({0,.10f,0},{.22f,.085f,.225f}));
    part(headNode,"保安帽顶",Cylinder,mNavy,placement({0,.15f,.01f},{.265f,.045f,.275f}));
    box(headNode,"金色帽带",{0,.085f,.01f},{.225f,.022f,.23f},mGold,false);
    box(headNode,"黑色帽檐",{0,.068f,.135f},{.20f,.018f,.10f},mShoe,false);
    box(headNode,"金色帽徽",{0,.132f,.122f},{.042f,.046f,.02f},mGold,false);
    // 可微动左右手臂
    const int lArm=group("门卫左臂转轴",g,translation({-.24f,1.33f,0}),true);
    part(lArm,"左上臂",Cylinder,mShirt,placement({0,-.13f,0},{.105f,.26f,.105f}));
    part(lArm,"左前臂",Cylinder,mShirt,placement({0,-.34f,.02f},{.092f,.22f,.092f}));
    part(lArm,"左手掌",Ball,mSkin,placement({0,-.47f,.03f},{.082f,.09f,.075f}));
    const int rArm=group("门卫右臂转轴",g,translation({.24f,1.33f,0}),true);
    part(rArm,"右上臂",Cylinder,mShirt,placement({0,-.13f,0},{.105f,.26f,.105f}));
    part(rArm,"右前臂",Cylinder,mShirt,placement({0,-.34f,.02f},{.092f,.22f,.092f}));
    part(rArm,"右手掌",Ball,mSkin,placement({0,-.47f,.03f},{.082f,.09f,.075f}));
    gateGuards.push_back({headNode,lArm,rArm,phaseSeed});
}

void Scene::buildDistricts() {
    using namespace plan;
    const int north=group("北区运动场与教学生活区",root);
    const int south=group("沧海教学生活区",root);
    const auto landmark=[&](int parent,const char* name,Vec2 anchor,float yaw=0.f) {
        return group(name,parent,translation(at(anchor))*rotationY(yaw));
    };

    // 跑道由两段直道和等半径的半圆拼接。球门及场线与动画共用同一局部坐标。
    const int field=landmark(north,"北区田径运动场",athleticField,athleticYaw);
    constexpr float straight=5.30f, innerRadius=4.31f, laneWidth=.18f;
    constexpr int lanes=8;
    constexpr float outerRadius=innerRadius+lanes*laneWidth;
    polygon(field,"田径场环形步道",trackOutline(6.44f,straight,.065f),Concrete);
    polygon(field,"红色塑胶跑道",trackOutline(outerRadius,straight,.078f),CourtRed);
    polygon(field,"跑道内侧草地",trackOutline(innerRadius,straight,.084f),Lawn);
    box(field,"足球场草坪",{0,pitchSurface-.018f,0},{2*pitchHalfWidth,.036f,2*pitchHalfLength},CourtGreen,false);

    for (int lane=0;lane<=lanes;++lane) {
        auto boundary=trackOutline(innerRadius+lane*laneWidth,straight,.087f);
        boundary.push_back(boundary.front());
        strip(field,"跑道道次线",boundary,.019f,CourtLine);
    }
    for (int lane=0;lane<lanes;++lane) {
        const float radius=innerRadius+(lane+.5f)*laneWidth;
        box(field,"各道错位起跑线",{-radius,.089f,-2.f+lane*.26f},{laneWidth,.006f,.032f},CourtLine,false);
    }
    box(field,"终点线",{innerRadius+lanes*laneWidth*.5f,.089f,3.82f},
        {lanes*laneWidth,.006f,.041f},CourtLine,false);

    constexpr float lineY=pitchSurface+.005f, halfLineWidth=.016f;
    const auto fieldLine=[&](const std::vector<Vec3>& points) {
        strip(field,"足球场白线",points,2*halfLineWidth,CourtLine);
    };
    constexpr float side=pitchHalfWidth-halfLineWidth;
    constexpr float end=pitchHalfLength-halfLineWidth;
    fieldLine({{-side,lineY,-end},{side,lineY,-end},{side,lineY,end},{-side,lineY,end},{-side,lineY,-end}});
    fieldLine({{-side,lineY,0},{side,lineY,0}});

    std::vector<Vec3> centerCircle;
    for (int i=0;i<=48;++i) {
        const float angle=2*pi*i/48;
        centerCircle.push_back({1.12f*std::cos(angle),lineY,1.12f*std::sin(angle)});
    }
    fieldLine(centerCircle);
    part(field,"中圈开球点",Cylinder,CourtLine,placement({0,lineY,0},{.08f,.008f,.08f}),false);

    constexpr float post=.038f, goalDepth=.46f;
    for (float outward : {-1.f,1.f}) {
        const float baseline=outward*end;
        fieldLine({{-1.82f,lineY,baseline},{-1.82f,lineY,baseline-outward*2.33f},
                   {1.82f,lineY,baseline-outward*2.33f},{1.82f,lineY,baseline}});
        fieldLine({{-.91f,lineY,baseline},{-.91f,lineY,baseline-outward*.86f},
                   {.91f,lineY,baseline-outward*.86f},{.91f,lineY,baseline}});
        part(field,"点球点",Cylinder,CourtLine,
             placement({0,lineY,baseline-outward*1.62f},{.065f,.008f,.065f}),false);
        const int goal=group("足球球门",field,
            translation({0,pitchSurface,outward*pitchHalfLength})*rotationY(outward<0 ? pi : 0.f));
        constexpr float postX=goalHalfWidth+post*.5f;
        for (float x : {-postX,postX}) {
            box(goal,"白色球门立柱",{x,(goalHeight+post)*.5f,0},{post,goalHeight+post,post},CourtLine);
            beam(goal,"球网侧撑",{x,goalHeight,post},{x,.035f,goalDepth},.027f,.027f,Metal);
            box(goal,"固定球网的侧梁",{x,.025f,goalDepth*.5f},{post,.027f,goalDepth},Metal);
        }
        box(goal,"白色球门横梁",{0,goalHeight+post*.5f,0},{2*goalHalfWidth+2*post,post,post},CourtLine);
        for (int strand=0;strand<=10;++strand) {
            const float x=postX*(strand/5.f-1.f);
            beam(goal,"门网纵线",{x,goalHeight,.022f},{x,.03f,goalDepth},.008f,.008f,Concrete);
        }
        for (int strand=1;strand<=6;++strand) {
            const float fraction=strand/6.f;
            box(goal,"门网横线",{0,.03f+(goalHeight-.03f)*fraction,goalDepth-(goalDepth-.022f)*fraction},
                {2*postX,.009f,.009f},Concrete,false);
        }
    }

    for (float bank : {-1.f,1.f}) {
        const int seats=group(bank<0 ? "西侧有顶看台" : "东侧露天看台",field);
        for (float section : {-3.69f,0.f,3.69f}) {
            for (int tier=0;tier<5;++tier) {
                const float rise=.19f+.20f*tier, x=bank*(5.94f+.29f*tier);
                box(seats,"逐级抬高的看台",{x,.055f+rise*.5f,section},{.30f,rise,3.26f},Concrete);
                box(seats,"连续座凳",{x,.092f+rise,section},{.18f,.063f,3.01f},bank<0 ? CourtBlue : RoofStone,false);
            }
        }
        for (float aisle : {-1.84f,1.84f}) {
            for (int step=0;step<10;++step) {
                const float height=.14f+step*.103f;
                box(seats,"看台梯道",{bank*(5.87f+.147f*step),.055f+height*.5f,aisle},
                    {.155f,height,.43f},Stone,false);
            }
        }
        for (float z : {-5.42f,-2.7f,0.f,2.7f,5.42f})
            box(seats,"外侧护栏柱",{bank*7.22f,1.22f,z},{.046f,.40f,.046f},Metal);
        box(seats,"外侧护栏横杆",{bank*7.22f,1.40f,0},{.052f,.051f,10.88f},Metal);
    }
    for (float z : {-4.90f,-1.66f,1.66f,4.90f})
        box(field,"西看台雨棚钢柱",{-7.34f,1.44f,z},{.13f,2.84f,.14f},Metal);
    box(field,"西看台挑檐",{-6.83f,2.91f,0},{2.59f,.16f,10.75f},RoofStone);
    box(field,"西看台挑檐前缘",{-5.53f,2.85f,0},{.09f,.15f,10.79f},Metal);
    for (float x : {-6.80f,6.80f}) {
        for (float z : {-7.55f,7.55f}) {
            const int mast=group("田径场高杆照明",field,translation({x,0,z})*rotationY(std::atan2(-x,-z)));
            part(mast,"钢灯杆",Frustum,Metal,placement({0,1.92f,0},{.18f,3.79f,.18f}));
            box(mast,"灯具横托",{0,3.81f,0},{.82f,.09f,.19f},Metal);
            for (float lightX : {-.27f,0.f,.27f})
                box(mast,"投光灯镜面",{lightX,3.86f,.12f},{.18f,.16f,.08f},Light,false);
        }
    }

    const int golf=landmark(north,"高尔夫球练习场",golfPractice);
    std::vector<Vec3> fairway;
    for (Vec2 point : {Vec2{1396,244},{1505,210},{1609,229},{1675,258},{1696,321},
                       {1667,397},{1619,443},{1554,472},{1499,517},{1453,587},
                       {1392,572},{1352,493},{1337,400},{1350,317}}) {
        fairway.push_back(at(point,.057f)-at(golfPractice));
    }
    polygon(golf,"不规则练习场草坪",fairway,CourtGreen);
    for (Vec2 spot : {Vec2{1445,493},{1538,394},{1632,305}}) {
        const Vec3 center=at(spot,.068f)-at(golfPractice);
        part(golf,"近旗剪草区",Cylinder,Lawn,placement(center,{2.85f,.020f,1.82f},radians(20)),false);
        box(golf,"练习旗杆",center+Vec3{0,.36f,0},{.024f,.69f,.024f},Stone);
        box(golf,"练习旗",center+Vec3{.12f,.63f,0},{.24f,.16f,.021f},GoldAccent,false);
    }
    for (Vec2 spot : {Vec2{1514,487},{1616,352}}) {
        const Vec3 center=at(spot,.070f)-at(golfPractice);
        part(golf,"沙坑",Cylinder,PoolRim,placement(center,{2.32f,.019f,1.17f},radians(-12)),false);
    }
    for (int i=0;i<11;++i) {
        const float curve=float(i)-6;
        const Vec2 bay{1327.f+1.11f*curve*curve,258.f+16.f*i};
        const Vec2 towardGrass{bay.x+42,bay.y-5.f*curve};
        const int tee=group("沿草场西侧的练习位",golf,
            translation(at(bay)-at(golfPractice))*rotationY(facing(bay,towardGrass)));
        box(tee,"击球台",{0,.065f,0},{1.16f,.12f,1.66f},Concrete);
        box(tee,"练习垫",{0,.134f,.17f},{.69f,.025f,.77f},CourtGreen,false);
        box(tee,"练习位立柱",{-.49f,.51f,-.65f},{.082f,.92f,.081f},Metal);
        box(tee,"薄板雨棚",{0,1.03f,-.38f},{1.16f,.13f,1.16f},RoofStone);
    }

    // 连续条窗、窗梃、屋面收边把较远的楼体简化为可从多个方位识别的外立面。
    const auto wing=[&](int parent,const char* name,Vec3 place,float degrees,float width,float depth,
                        int floors,float floorHeight,Paint wall,Paint glass) {
        const int volume=group(name,parent,translation(place)*rotationY(radians(degrees)));
        const float height=floors*floorHeight;
        box(volume,"入口台基",{0,.119f,0},{width+.26f,.22f,depth+.24f},Concrete);
        box(volume,"主楼墙体",{0,.21f+height*.5f,0},{width,height,depth},wall);
        for (int floor=0;floor<floors;++floor) {
            const float level=.21f+(floor+.60f)*floorHeight;
            for (float exterior : {-1.f,1.f}) {
                box(volume,"长立面连续窗带",{0,level,exterior*(depth*.5f+.015f)},
                    {width*.89f,.52f*floorHeight,.045f},glass,false);
                box(volume,"端部连续窗带",{exterior*(width*.5f+.015f),level,0},
                    {.045f,.52f*floorHeight,depth*.66f},glass,false);
            }
            if (wall==Brick)
                box(volume,"宿舍外廊楼板",{0,level-.28f*floorHeight,depth*.5f+.10f},
                    {width+.05f,.077f,.33f},Brick,false);
        }
        const int bays=std::max(2,int(width/.99f));
        for (int bay=1;bay<bays;++bay) {
            const float x=width*.89f*(float(bay)/bays-.5f);
            for (float exterior : {-1.f,1.f})
                box(volume,"贯通楼层的窗梃",{x,.21f+height*.5f,exterior*(depth*.5f+.045f)},
                    {.079f,height-.13f,.065f},wall,false);
        }
        box(volume,"连续屋面收边",{0,.29f+height,0},{width+.19f,.17f,depth+.18f},RoofStone);
        box(volume,"灰色屋顶设备间",{width*.29f,.50f+height,-depth*.19f},
            {width*.24f,.29f,depth*.36f},Concrete);
        return volume;
    };

    const int humanities=landmark(north,"汇文楼 文科楼",humanitiesHall);
    struct Block {
        const char* name;
        Vec2 anchor;
        float yaw,width,depth;
        int floors;
    };
    constexpr Block humanitiesWings[]={
        {"汇文楼 H1",{677,811},-32.f,8.40f,1.74f,4}, {"汇文楼 H2",{660,850},-31.f,10.5f,2.42f,5},
        {"汇文楼 H3",{640,927},-33.f,9.30f,2.55f,4}, {"汇文楼 H4",{527,952},13.f,4.17f,2.55f,4},
        {"汇文楼 H5",{452,996},12.f,8.40f,2.82f,4}, {"汇文楼 H6",{488,867},10.f,9.42f,3.10f,5}
    };
    for (const Block& block : humanitiesWings)
        wing(humanities,block.name,at(block.anchor)-at(humanitiesHall),
            block.yaw,block.width,block.depth,block.floors,.69f,Plaster,WindowDark);
    wing(humanities,"汇文楼转角北翼",at({528,788})-at(humanitiesHall),10.f,5.26f,2.80f,4,.69f,Plaster,WindowDark);
    wing(humanities,"汇文楼东翼连廊",at({716,893})-at(humanitiesHall),-9.f,2.05f,5.88f,3,.69f,Plaster,WindowDark);
    for (Vec2 courtyard : {Vec2{565,887},{621,972}}) {
        const Vec3 place=at(courtyard,.055f)-at(humanitiesHall);
        box(humanities,"井院草坪",{place.x,.053f,place.z},{4.64f,.032f,2.69f},Lawn,false);
        for (float x : {-1.1f,1.1f})
            part(humanities,"庭院灌木",Crown,LeafLight,placement(place+Vec3{x,.25f,0},{.89f,.63f,.76f}));
    }

    const int education=landmark(north,"汇德楼 教育学部",educationHall);
    wing(education,"汇德楼 A 座",at({542,1490})-at(educationHall),6.f,5.45f,6.41f,5,.76f,Plaster,WindowDark);
    wing(education,"汇德楼 B 座",at({627,1679})-at(educationHall),7.f,5.78f,7.62f,6,.76f,Plaster,WindowDark);
    wing(education,"师范学院北部体块",at({608,1440})-at(educationHall),8.f,5.38f,3.16f,4,.73f,Concrete,WindowDark);
    const int lecture=wing(education,"国际会议厅",at({638,1566})-at(educationHall),
                           9.f,4.71f,3.85f,2,1.08f,Stone,GlassBlue);
    box(lecture,"会议厅入口挑檐",{0,1.12f,2.24f},{3.88f,.17f,1.05f},Plaster);
    for (float x : {-1.65f,1.65f})
        box(lecture,"会议厅入口细柱",{x,.56f,2.63f},{.12f,1.12f,.13f},Metal);

    const int auditorium=landmark(north,"演会中心",assemblyHall,radians(-54));
    const auto octagon=[](float y,float w,float d,float corner) {
        return std::vector<Vec3>{{-w+corner,y,-d},{w-corner,y,-d},{w,y,-d+corner},{w,y,d-corner},
            {w-corner,y,d},{-w+corner,y,d},{-w,y,d-corner},{-w,y,-d+corner}};
    };
    polygon(auditorium,"演会中心入口铺地",octagon(.066f,4.68f,3.85f,1.19f),Paving);
    for (int floor=0;floor<2;++floor) {
        const float level=.67f+floor*.94f;
        const auto footprint=octagon(level,4.10f,3.33f,1.05f);
        for (size_t i=0;i<footprint.size();++i) {
            const Vec3 start=footprint[i],finish=footprint[(i+1)%footprint.size()];
            beam(auditorium,"切角玻璃外墙",start,finish,.14f,.90f,GlassBlue);
            beam(auditorium,"转角浅石腰线",start+Vec3{0,.43f,0},finish+Vec3{0,.43f,0},.28f,.14f,Stone);
        }
    }
    polygon(auditorium,"切角顶板",octagon(2.16f,4.29f,3.54f,1.08f),RoofStone,true);
    box(auditorium,"演会厅高跨屋盖",{0,2.38f,-.21f},{5.65f,.42f,4.38f},Plaster);
    box(auditorium,"演会入口雨棚",{0,1.15f,3.59f},{3.64f,.16f,1.22f},Stone);
    for (float x : {-1.47f,1.47f})
        box(auditorium,"演会入口廊柱",{x,.60f,4.08f},{.15f,1.10f,.15f},Concrete);

    const int arts=landmark(north,"艺术邨",artVillage);
    wing(arts,"艺术邨南侧工作室",at({1454,990})-at(artVillage),18.f,3.81f,2.76f,2,.74f,Stone,WindowDark);
    wing(arts,"艺术邨展廊",at({1503,971})-at(artVillage),23.f,4.69f,3.12f,2,.83f,Plaster,GlassBlue);
    wing(arts,"艺术邨北侧工作室",at({1558,948})-at(artVillage),-45.f,3.59f,2.68f,2,.75f,Concrete,WindowDark);
    box(arts,"院内展示平台",{.75f,.067f,.73f},{3.65f,.104f,1.75f},Paving,false);

    // 新增听荔餐厅（立德路西侧、演会中心北侧、汇德楼东南侧，对应官方粤海校园地图）。
    const int tingli=landmark(north,"听荔餐厅",tingliDining,radians(26));
    wing(tingli,"听荔餐厅主楼",{0,0,0},0.f,6.40f,4.10f,3,.88f,Stone,GlassBlue);
    box(tingli,"听荔餐厅入口石坪",{0,.11f,2.35f},{6.65f,.18f,1.65f},Paving,false);
    box(tingli,"听荔餐厅入口雨棚",{0,1.28f,2.30f},{6.20f,.16f,1.15f},Plaster);
    box(tingli,"听荔餐厅暖金檐条",{0,1.29f,2.90f},{6.24f,.10f,.08f},GoldAccent);
    for (float x : {-2.50f,0.f,2.50f})
        box(tingli,"听荔餐厅入口立柱",{x,.68f,2.75f},{.14f,1.18f,.14f},Metal);

    const int lishan=landmark(north,"荔山斋区",lishanDorms);
    constexpr Block lishanBlocks[]={
        {"聚翰斋",{1620,1003},-14.f,2.15f,4.75f,6}, {"紫薇斋",{1589,1088},17.f,6.25f,2.35f,8},
        {"红豆斋",{1553,1179},17.f,4.70f,3.10f,9}, {"银桦斋",{1612,1376},-2.f,3.95f,3.10f,8},
        {"红榴斋",{1268,1352},-33.f,2.20f,2.28f,5}, {"山茶斋",{1312,1316},16.f,2.30f,2.28f,5},
        {"海桐斋",{1292,1405},17.f,2.42f,2.68f,6}, {"桃李斋",{1322,1468},14.f,2.56f,2.50f,6},
        {"米兰斋",{1432,1352},14.f,2.20f,2.26f,5}, {"凌霄斋",{1455,1425},13.f,2.75f,2.50f,7},
        {"雨鹃斋",{1465,1484},20.f,4.55f,3.55f,9}, {"蓬莱宿舍",{1532,1414},17.f,4.25f,3.12f,8}
    };
    for (const Block& block : lishanBlocks)
        wing(lishan,block.name,at(block.anchor)-at(lishanDorms),
            block.yaw,block.width,block.depth,block.floors,.61f,Brick,WindowDark);
    wing(lishan,"实验餐厅",at(shiyanDining)-at(lishanDorms),-46.f,4.75f,3.20f,2,.84f,Stone,GlassBlue);
    wing(lishan,"荔山餐厅",at(lishanDining)-at(lishanDorms),24.f,4.80f,4.05f,2,.92f,Stone,GlassBlue);
    wing(lishan,"荔天餐厅",at(litianDining)-at(lishanDorms),13.f,5.85f,4.50f,2,.96f,Stone,GlassBlue);

    const int southwest=landmark(north,"西南学生宿舍组团",southwestDorms);
    // 沿文山湖与立言路之间的台地展开宿舍楼，所有楼栋与立言路/西南环路均保持安全退距、零压路。
    constexpr Block southwestBlocks[]={
        {"粤海门宿舍",{1134,2315},-47.f,5.25f,5.05f,6}, {"四海楼",{1022,2488},-45.f,3.75f,3.40f,5},
        {"云鹤楼",{1418,2419},-48.f,4.65f,4.35f,8}, {"云鹏楼",{1382,2482},-43.f,4.50f,3.25f,8},
        {"海志楼",{1338,2578},-48.f,4.20f,3.00f,6}, {"紫藤轩",{1042,2568},12.f,3.28f,2.88f,7},
        {"云杉轩",{1122,2582},10.f,3.90f,2.88f,8}, {"芸香阁",{1152,2688},14.f,3.15f,2.52f,6},
        {"乔木阁",{1235,2678},13.f,3.38f,2.72f,7}, {"丁香阁",{1078,2788},10.f,3.00f,2.88f,7},
        {"文杏阁",{1145,2815},10.f,3.82f,3.32f,8}, {"乔林阁",{1285,2805},12.f,5.00f,3.52f,9},
        {"紫檀轩",{1058,2878},12.f,3.64f,3.15f,7}, {"海棠阁",{1182,2878},12.f,4.62f,3.42f,9},
        {"疏影阁",{1212,2945},12.f,3.72f,3.30f,9}, {"杜衡阁",{828,2988},16.f,3.96f,3.05f,8},
        {"韵竹阁",{875,3079},17.f,4.45f,3.15f,9}, {"辛夷阁",{912,3008},15.f,3.50f,2.96f,8},
        {"丹枫轩",{985,2958},14.f,4.16f,3.66f,8}, {"木犀轩",{996,3054},14.f,4.95f,3.76f,8},
        {"苏铁轩",{1095,3002},14.f,3.78f,3.22f,8}
    };
    for (const Block& block : southwestBlocks)
        wing(southwest,block.name,at(block.anchor)-at(southwestDorms),
            block.yaw,block.width,block.depth,block.floors,.64f,Brick,WindowDark);
    wing(southwest,"听山餐厅",at(tingshanDining)-at(southwestDorms),-46.f,5.20f,4.55f,2,.94f,Stone,GlassBlue);
    wing(southwest,"凯风餐厅",at(kaifengDining)-at(southwestDorms),23.f,6.10f,4.30f,2,.94f,Stone,GlassBlue);

    const int services=landmark(north,"朝夕楼",zhaoXi,radians(12));
    wing(services,"综合服务楼主体",{0,0,0},0.f,5.85f,3.46f,3,.81f,Brick,WindowDark);
    box(services,"连通步道的入口露台",{0,.14f,1.98f},{5.96f,.22f,1.74f},Paving,false);
    box(services,"服务大厅入口玻璃",{.18f,.67f,1.754f},{2.16f,1.02f,.072f},GlassBlue,false);
    box(services,"服务大厅遮阳板",{.18f,1.24f,2.05f},{3.16f,.145f,1.01f},Plaster);

    // 南区餐厅：长轴与白石路约成 45° 角，正门朝东（yaw=101°）面向致新门，门前设开敞石材小广场并经步道直通致新门。
    const int dining=landmark(south,"南校区餐厅",southDining,radians(101.f));
    wing(dining,"餐厅主楼",{0,0,0},0.f,9.10f,4.45f,3,1.02f,Stone,GlassBlue);
    box(dining,"正门前开敞小广场",{0,.085f,4.45f},{9.80f,.14f,4.75f},Paving,false);
    for (int st=0;st<3;++st) {
        const float h=.07f*(3-st);
        box(dining,"正门迎宾宽阶",{0,.10f+h*.5f,2.45f+st*.24f},{6.40f,h,.26f},Stone,false);
    }
    box(dining,"连续东向入口雨棚",{0,1.42f,2.62f},{9.25f,.18f,1.45f},Plaster);
    box(dining,"入口雨棚暖金檐线",{0,1.43f,3.37f},{9.30f,.12f,.095f},GoldAccent);
    box(dining,"入口檐下暖光灯带",{0,1.31f,2.95f},{8.20f,.05f,.12f},Light,false);
    for (float x : {-3.90f,-1.95f,0.f,1.95f,3.90f})
        box(dining,"餐厅入口排柱",{x,.78f,3.15f},{.14f,1.32f,.14f},Metal);
    for (float side : {-1.f,1.f}) {
        box(dining,"门前广场石质花池",{side*4.55f,.24f,5.85f},{1.25f,.34f,1.55f},Stone);
        part(dining,"门前花池灌木",Crown,LeafMid,placement({side*4.55f,.62f,5.85f},{.85f,.58f,.95f}));
    }

    const int truth=landmark(south,"致真楼",zhiZhen,radians(-48));
    wing(truth,"致真楼高部",{.19f,0,-.41f},0.f,4.40f,4.96f,7,.77f,Plaster,GlassBlue);
    wing(truth,"致真楼低部",{-1.30f,0,2.45f},0.f,5.62f,3.02f,2,.81f,Concrete,WindowDark);
    box(truth,"致真楼入口深檐",{-1.3f,1.29f,4.20f},{3.43f,.16f,1.18f},Plaster);

    const int knowledge=landmark(south,"致知楼",zhiZhi,radians(12));
    wing(knowledge,"致知楼北侧长楼",{1.20f,0,-1.49f},0.f,7.57f,2.16f,4,.75f,Plaster,WindowDark);
    wing(knowledge,"致知楼南侧长楼",{-.32f,0,1.41f},0.f,7.64f,2.14f,5,.77f,Concrete,GlassBlue);
    box(knowledge,"双楼空中连廊",{2.14f,1.78f,0},{1.05f,.89f,1.09f},GlassBlue);
    box(knowledge,"连廊顶板",{2.14f,2.22f,0},{1.13f,.13f,1.13f},Plaster);

    const int engineering=landmark(south,"致工楼",zhiGong,radians(9));
    wing(engineering,"致工楼折角长翼",{1.14f,0,.56f},0.f,3.23f,6.58f,5,.86f,Plaster,WindowDark);
    wing(engineering,"致工楼外伸短翼",{-1.25f,0,-2.01f},0.f,3.64f,3.12f,4,.84f,Concrete,GlassBlue);
    box(engineering,"折角院前平台",{-.68f,.13f,1.18f},{2.72f,.20f,3.16f},Paving,false);
    for (float x : {-.92f,.28f})
        box(engineering,"首层深色雨棚下柱",{x,.56f,-.22f},{.18f,1.06f,.18f},Metal);
    box(engineering,"折角入口雨棚",{-.28f,1.13f,-.22f},{1.93f,.15f,1.13f},Stone);

    const int original=landmark(south,"致原楼",zhiYuan,radians(12));
    wing(original,"致原楼上翼",{-.38f,0,-2.01f},0.f,7.38f,2.21f,4,.76f,Plaster,WindowDark);
    wing(original,"致原楼连接翼",{2.26f,0,.15f},0.f,2.10f,3.90f,4,.76f,Plaster,WindowDark);
    wing(original,"致原楼下翼",{.22f,0,2.05f},0.f,6.58f,2.38f,4,.81f,Concrete,GlassBlue);
    box(original,"向西开敞的小庭院",{-.82f,.051f,.07f},{4.48f,.052f,2.26f},Lawn,false);

    // 航拍可见弧形街角围合、数层通高的南西向门洞以及可步行的屋顶平台。
    const int courtyard=landmark(south,"致腾楼",zhiTeng,zhiTengFrontYaw);
    wing(courtyard,"致腾楼西侧庭院长翼",{-3.09f,0,-.27f},0.f,2.23f,10.64f,8,.602f,Stone,WindowDark);
    wing(courtyard,"致腾楼东侧庭院长翼",{3.09f,0,-.27f},0.f,2.23f,10.64f,8,.602f,Stone,WindowDark);
    wing(courtyard,"致腾楼北侧围合翼",{0,0,-5.39f},0.f,8.15f,1.95f,8,.602f,Stone,WindowDark);
    const auto curve=[](float x) { return 4.92f+1.23f*(1-x*x/(4.18f*4.18f)); };
    const auto curvedBand=[&](const char* name,float x0,float x1,float y,float height,float depth,Paint material) {
        constexpr int segments=12;
        for (int i=0;i<segments;++i) {
            const float from=x0+(x1-x0)*i/segments,to=x0+(x1-x0)*(i+1)/segments;
            const float overlap=to>from ? .008f : -.008f;
            beam(courtyard,name,{from-overlap,y,curve(from)},{to+overlap,y,curve(to)},depth,height,material);
        }
    };
    curvedBand("街角连续弧形台基",-4.19f,4.19f,.46f,.91f,.95f,Concrete);
    curvedBand("致腾楼弧形入口横梁",-4.19f,4.19f,4.63f,.81f,.66f,Stone);
    curvedBand("大洞口上方通长窗带",-4.05f,4.05f,4.61f,.18f,.693f,WindowPale);
    curvedBand("弧形檐口与扶栏",-4.20f,4.20f,5.081f,.21f,.69f,Plaster);
    box(courtyard,"街角楼宇名牌底板",{0,4.87f,6.485f},{1.99f,.254f,.057f},BaseStone);
    part(courtyard,"致腾楼楼宇标识",GroundQuad,SignZhiTeng,signPose({0,4.87f,6.519f},1.88f,.236f),false);
    for (float edge : {-1.f,1.f}) {
        curvedBand("门洞侧翼墙",edge*2.07f,edge*4.18f,2.58f,3.36f,.83f,Stone);
        const float x=edge*2.09f;
        box(courtyard,"门洞凹入深色侧壁",{x,2.55f,4.79f},{.17f,3.04f,1.74f},Metal);
        for (int story=0;story<6;++story) {
            for (float bay : {2.59f,3.15f,3.63f}) {
                const float wx=edge*(bay+.08f*(story%2));
                const float y=1.30f+story*.493f;
                part(courtyard,"折面窄窗",Cube,WindowDark,
                    placement({wx,y,curve(wx)+.454f},{.25f,.132f,.036f},std::atan(wx*.141f)),false);
            }
        }
    }
    const int rainCourt=group("致腾楼雨庭",courtyard);
    box(rainCourt,"内凹的通高玻璃界面",{0,2.69f,3.36f},{4.20f,3.43f,.18f},GlassBlue);
    for (float x : {-1.89f,-1.26f,-.63f,0.f,.63f,1.26f,1.89f})
        box(rainCourt,"玻璃深框竖梃",{x,2.69f,3.48f},{.061f,3.39f,.059f},Metal,false);
    for (float y : {1.22f,1.85f,2.65f,3.45f,4.17f})
        box(rainCourt,"玻璃横框",{0,y,3.49f},{4.12f,.057f,.057f},Metal,false);
    box(rainCourt,"入口内庭平台",{0,.93f,4.61f},{4.11f,.15f,2.66f},Paving);
    for (int step=0;step<6;++step) {
        const float height=.15f+step*.143f;
        box(rainCourt,"弧形入口台阶",{0,height*.5f,6.59f-step*.225f},{2.39f,height,.23f},Stone);
    }
    for (float x : {-1.61f,1.61f}) {
        box(rainCourt,"下沉式门庭绿带",{x,1.018f,4.98f},{.61f,.10f,2.11f},Lawn,false);
        for (float z : {4.27f,4.98f,5.69f})
            part(rainCourt,"门庭低植被",Crown,LeafMid,placement({x,1.16f,z},{.52f,.26f,.46f}));
    }

    box(courtyard,"围合中庭草地",{0,.065f,-1.04f},{3.94f,.089f,8.31f},Lawn,false);
    box(courtyard,"中庭两层通道地面",{0,.105f,-.45f},{.82f,.028f,6.57f},Paving,false);
    for (float roofSide : {-1.f,1.f}) {
        box(courtyard,"屋顶外侧步道",{roofSide*3.06f,5.20f,-.29f},{1.92f,.12f,10.35f},Paving);
        box(courtyard,"屋顶内缘花槽",{roofSide*2.43f,5.32f,-.31f},{.52f,.118f,9.77f},Lawn,false);
        box(courtyard,"庭院侧屋顶矮栏",{roofSide*2.19f,5.32f,-.31f},{.054f,.25f,9.92f},Metal);
        for (float z : {-3.95f,-1.77f,.59f,2.78f})
            part(courtyard,"屋顶平台小型植被",Crown,LeafLight,
                placement({roofSide*2.42f,5.47f,z},{.39f,.24f,.41f}));
    }
    box(courtyard,"屋顶平台后部环廊",{0,5.19f,-5.39f},{8.09f,.13f,1.56f},Paving);
    box(courtyard,"门洞屋顶观景平台",{0,5.10f,4.97f},{5.92f,.14f,1.07f},Paving);

    // 10 座校门分级精雕（严格保持已校准的门位与朝向）：
    // - 4 座主门（立德门、立功门、立业门、致远门）：大跨悬挑钢石门楼、玻璃门卫岗亭、人行安全柱、暖金灯带与花池景石；
    // - 6 座侧门（立志门、立心门、立言门、致新门、致诚门、致恒门）：保持敞开式无门梁形态，精修多层雕塑翼墙、玻璃岗亭、铭牌灯带与花坛。
    const auto gate=[&](int parent,const char* name,Vec2 anchor,Vec2 approach,float opening) {
        const int entry=landmark(parent,name,anchor,facing(anchor,approach));
        box(entry,"门区花岗岩铺装",{0,.034f,0},{opening+3.8f,.032f,3.15f},Paving,false);
        box(entry,"门区中央车道分隔线",{0,.052f,0},{opening-.4f,.008f,2.65f},Stone,false);
        return entry;
    };
    const auto plaque=[&](int entry,Paint sign,Vec3 center,float width,float height) {
        part(entry,"校门字牌",GroundQuad,sign,signPose(center,width,height),false);
    };
    const auto guardHouse=[&](int entry,float x,float z,float w,float d,Paint baseWall) {
        box(entry,"岗亭基座",{x,.10f,z},{w+.24f,.20f,d+.24f},BaseStone);
        box(entry,"岗亭下裙墙",{x,.44f,z},{w,.52f,d},baseWall);
        box(entry,"岗亭全景玻璃窗",{x,.94f,z},{w-.06f,.54f,d-.06f},GlassBlue);
        box(entry,"岗亭窗框立柱",{x-w*.48f,.94f,z+d*.48f},{.06f,.56f,.06f},Metal);
        box(entry,"岗亭窗框立柱",{x+w*.48f,.94f,z+d*.48f},{.06f,.56f,.06f},Metal);
        box(entry,"岗亭轻薄挑檐屋盖",{x,1.28f,z+.08f},{w+.52f,.14f,d+.56f},Plaster);
        box(entry,"岗亭檐口深色收边",{x,1.36f,z+.08f},{w+.56f,.05f,d+.60f},Metal);
    };
    const auto planterBox=[&](int entry,float x,float z,float w,float d) {
        box(entry,"校门石质花池",{x,.18f,z},{w,.32f,d},Stone);
        box(entry,"花池深色压顶",{x,.35f,z},{w+.08f,.05f,d+.08f},BaseStone,false);
        part(entry,"修剪灌木球",Crown,LeafMid,placement({x,.52f,z},{w*.62f,.36f,d*.62f}));
        part(entry,"点缀浅绿灌木",Crown,LeafLight,placement({x+w*.22f,.48f,z},{w*.35f,.28f,d*.42f}));
    };
    // 敞开式无顶门梁侧门：保留实景无过街横梁特征，通过多层雕塑墙、玻璃岗亭、防撞柱、暖金灯带与花坛呈现精致感。
    const auto refinedSideGate=[&](int parent,const char* name,Vec2 anchor,Vec2 approach,Paint sign,
                                   float opening,float height,Paint wall,Paint trim,Paint accent) {
        const int entry=gate(parent,name,anchor,approach,opening);
        const float inner=opening*.5f;
        // 左侧主门牌景墙（阶梯基座 + 双层错落立面 + 金属收边压顶 + 深大紫/暖金校名灯箱 + 洗墙暖光灯带）。
        const float lx=-inner-.96f;
        box(entry,"门牌阶梯基座",{lx,.13f,0},{1.98f,.26f,1.26f},BaseStone);
        box(entry,"主景墙厚墙体",{lx,height*.50f+.04f,-.04f},{1.78f,height,.74f},wall);
        box(entry,"景墙前凸石框",{lx,height*.52f,.32f},{1.58f,height*.72f,.10f},trim);
        box(entry,"景墙装饰竖肋",{lx-.82f,height*.52f,.35f},{.12f,height*.84f,.14f},accent);
        box(entry,"景墙金属压顶",{lx,height+.05f,-.02f},{1.92f,.12f,.86f},trim);
        box(entry,"景墙暖金檐线",{lx,height-.04f,.38f},{1.84f,.055f,.06f},GoldAccent,false);
        box(entry,"校门字牌深紫背板",{lx,height*.60f,.382f},{1.40f,.42f,.04f},Purple);
        plaque(entry,sign,{lx,height*.60f,.410f},1.34f,.36f);
        box(entry,"字牌上方暖光灯条",{lx,height*.85f,.41f},{1.32f,.04f,.06f},Light,false);
        // 景墙外后侧配精致玻璃门卫岗亭与门前花坛，并配置 1 名执勤门卫。
        guardHouse(entry,lx-.22f,-1.18f,1.28f,1.12f,wall);
        addGateGuard(entry,{lx+.62f,.05f,.58f},radians(14.f),float(gateGuards.size())*1.3f);
        planterBox(entry,lx-1.35f,.32f,.85f,1.15f);
        // 右侧对称呼应雕塑门柱 + 顶部柱灯 + 人行安全柱 + 花坛。
        const float rx=inner+.42f;
        box(entry,"右侧门柱台座",{rx,.13f,0},{.82f,.26f,.88f},BaseStone);
        box(entry,"右侧门柱主柱",{rx,height*.44f+.04f,0},{.62f,height*.82f,.64f},wall);
        box(entry,"右侧门柱竖饰条",{rx,.44f*height+.04f,.33f},{.10f,height*.74f,.05f},GoldAccent,false);
        box(entry,"右侧门柱双层柱帽",{rx,height*.86f,0},{.74f,.12f,.76f},trim);
        box(entry,"门柱顶暖光灯匣",{rx,height*.96f,0},{.42f,.10f,.42f},Light,false);
        planterBox(entry,rx+.92f,.25f,.88f,1.15f);
        // 车行与人行分流不锈钢安全柱。
        for (float bx : {-inner+.35f, inner-.35f}) {
            part(entry,"不锈钢防撞柱",Cylinder,Metal,placement({bx,.34f,.65f},{.10f,.64f,.10f}));
            part(entry,"防撞柱顶反光环",Cylinder,GoldAccent,placement({bx,.62f,.65f},{.11f,.05f,.11f}),false);
        }
    };

    // 1. 立德门（正门）：宏大双层悬挑钢石门楼 + 深大紫/暖金檐线 + 两侧玻璃岗亭 + 花坛景石 + 交互模型道闸(F)。
    const int lide=gate(north,"立德门",gateLide,gateLideApproach,5.60f);
    for (float side : {-1.f,1.f}) {
        const float x=side*3.22f;
        box(lide,"主门厚石基座",{x,.22f,0},{1.12f,.42f,1.88f},BaseStone);
        box(lide,"主门雕塑石翼墙",{x,1.42f,0},{.86f,2.52f,1.56f},Stone);
        box(lide,"翼墙深大紫竖向嵌条",{x-side*.44f,1.42f,.36f},{.06f,2.24f,.18f},Purple,false);
        box(lide,"翼墙暖金竖饰线",{x,1.42f,.79f},{.12f,2.30f,.05f},GoldAccent,false);
        box(lide,"人行通道钢副柱",{side*4.68f,1.42f,0},{.26f,2.52f,.36f},Metal);
        planterBox(lide,side*4.55f,1.05f,1.35f,.95f);
    }
    box(lide,"主门下层深挑檐",{0,2.82f,0},{10.2f,.34f,1.85f},Concrete);
    box(lide,"主门上层悬挑盖顶",{0,3.16f,0},{10.7f,.32f,2.15f},Plaster);
    box(lide,"悬挑檐暖金腰线",{0,2.99f,.95f},{10.5f,.075f,.07f},GoldAccent,false);
    box(lide,"檐下暖光洗墙灯带",{0,2.63f,.62f},{7.8f,.055f,.12f},Light,false);
    for (int r=-4;r<=4;++r)
        box(lide,"檐下装饰格栅肋",{r*.72f,2.64f,0},{.07f,.06f,1.55f},Metal,false);
    box(lide,"立德门深紫校名匾底",{0,3.04f,1.09f},{2.68f,.56f,.08f},Purple);
    box(lide,"立德门金色边框",{0,3.04f,1.11f},{2.74f,.60f,.04f},GoldAccent,false);
    plaque(lide,SignGateLide,{0,3.04f,1.142f},2.48f,.48f);
    guardHouse(lide,3.95f,-1.35f,1.65f,1.32f,Stone);
    addGateGuard(lide,{3.05f,.05f,1.18f},radians(-16.f),.4f);
    addGateGuard(lide,{-3.05f,.05f,1.18f},radians(18.f),2.1f);
    // 独立的教学模型道闸绕底座上的铰点转动，红白条分段便于观察运动（F 键完全兼容）。
    box(lide,"模型道闸底座",{-2.11f,.40f,1.45f},{.39f,.78f,.43f},Metal);
    barrier=group("立德门模型道闸铰点",lide,identity(),true);
    box(barrier,"白色栏杆",{1.19f,0,0},{2.45f,.14f,.099f},CourtLine);
    for(int i=0;i<5;++i)
        box(barrier,"道闸红色识别带",{.21f+i*.46f,0,.052f},{.215f,.147f,.010f},BarrierRed,false);

    // 2. 立功门（北门主门）：现代斜撑钢石门楼 + 双层飞檐 + 玻璃岗亭 + 对称花池。
    const int ligong=gate(north,"立功门",gateLigong,gateLigongApproach,4.50f);
    for (float side : {-1.f,1.f}) {
        const float x=side*2.62f;
        box(ligong,"门楼梯形石柱脚",{x,.22f,0},{.92f,.44f,1.25f},BaseStone);
        part(ligong,"斜向收分钢石门柱",Cube,Metal,translation({x,1.48f,0})*
            rotationZ(side*.10f)*scaling({.38f,2.58f,.82f}));
        box(ligong,"外侧辅助石柱",{side*3.85f,1.45f,0},{.32f,2.50f,.52f},Stone);
        planterBox(ligong,side*3.80f,.95f,1.15f,.88f);
    }
    box(ligong,"钢构主门楣",{0,2.80f,0},{8.45f,.32f,1.28f},Plaster);
    box(ligong,"门楣悬挑金属翼顶",{0,3.04f,0},{8.95f,.16f,1.52f},Metal);
    box(ligong,"门楣暖金装饰条",{0,2.94f,.66f},{8.60f,.06f,.06f},GoldAccent,false);
    box(ligong,"檐下暖光灯带",{0,2.62f,.42f},{5.40f,.05f,.10f},Light,false);
    box(ligong,"立功门校名背板",{0,2.82f,.665f},{1.92f,.40f,.06f},Purple);
    plaque(ligong,SignGateLigong,{0,2.82f,.702f},1.76f,.32f);
    guardHouse(ligong,-3.25f,-1.18f,1.48f,1.22f,Plaster);
    addGateGuard(ligong,{-2.28f,.05f,1.02f},radians(18.f),1.1f);
    addGateGuard(ligong,{2.28f,.05f,1.02f},radians(-15.f),3.2f);

    // 3. 立业门（小西门主门）：深大红砖与浅石典雅门楼 + 叠檐顶盖 + 玻璃岗亭 + 暖光灯箱。
    const int liye=gate(north,"立业门",gateLiye,gateLiyeApproach,3.60f);
    for (float side : {-1.f,1.f}) {
        const float x=side*2.15f;
        box(liye,"红砖门墩基座",{x,.20f,0},{.88f,.38f,1.02f},BaseStone);
        box(liye,"暗红砖雕塑门墩",{x,1.32f,0},{.72f,2.24f,.86f},Brick);
        box(liye,"浅石门柱饰帽",{x,2.46f,0},{.82f,.16f,.96f},Stone);
        box(liye,"外侧人行门副柱",{side*3.22f,1.30f,0},{.34f,2.20f,.46f},Brick);
        planterBox(liye,side*3.15f,.86f,.98f,.82f);
    }
    box(liye,"门廊主顶梁",{0,2.66f,0},{7.05f,.30f,1.22f},Stone);
    box(liye,"门廊叠层斜收屋顶",{0,2.88f,0},{7.45f,.14f,1.42f},BaseStone);
    box(liye,"门楣暖金嵌线",{0,2.78f,.62f},{7.10f,.055f,.05f},GoldAccent,false);
    box(liye,"檐下暖光灯带",{0,2.50f,.38f},{4.20f,.05f,.10f},Light,false);
    box(liye,"立业门校名牌底",{0,2.67f,.632f},{1.68f,.36f,.06f},Purple);
    plaque(liye,SignGateLiye,{0,2.67f,.668f},1.52f,.28f);
    guardHouse(liye,2.68f,-1.08f,1.38f,1.15f,Brick);
    addGateGuard(liye,{1.88f,.05f,.98f},radians(-14.f),0.8f);
    addGateGuard(liye,{-1.88f,.05f,.98f},radians(16.f),2.7f);

    // 4. 致远门（沧海南区 1 号主门，按实景照片 100% 精修）：
    //    大跨深炭灰钢构格栅玻璃雨棚 + 多组成对细长深灰钢柱 + 极简纯白落地窗方盒岗亭（中央岛 + 侧边人行口）
    //    + 两侧浅灰石柱深色竖向铁艺围栏 + 白石路边红紫草花花境 + 门前草坪深大荔枝红/紫底座“致远门”独立景碑。
    const int zhiyuan=gate(south,"致远门",gateZhiyuan,gateZhiyuanApproach,7.20f);
    // 1) 大跨平直深灰钢构格栅玻璃雨棚（y=3.02，雨棚外沿保持干净深灰钢梁不挂牌，完全贴合实拍）。
    constexpr float zyW=11.80f, zyD=4.40f, zyY=3.02f;
    for (float sz : {-zyD*.5f, zyD*.5f})
        box(zhiyuan,"雨棚深灰钢主边梁",{0,zyY,sz},{zyW+.16f,.22f,.18f},Metal);
    for (float sx : {-zyW*.5f, zyW*.5f})
        box(zhiyuan,"雨棚深灰钢端梁",{sx,zyY,0},{.18f,.22f,zyD},Metal);
    // 纵向与横向细密钢构网格梁。
    for (int i=-5;i<=5;++i)
        box(zhiyuan,"雨棚钢格栅纵肋",{i*(zyW/10.f),zyY-.02f,0},{.075f,.15f,zyD-.12f},Metal,false);
    for (int j=-1;j<=1;++j)
        box(zhiyuan,"雨棚钢格栅横梁",{0,zyY-.02f,j*(zyD*.28f)},{zyW-.12f,.15f,.075f},Metal,false);
    // 格栅间通透玻璃采光顶面与暗藏暖光夜灯条。
    box(zhiyuan,"雨棚通透玻璃采光顶",{0,zyY+.11f,0},{zyW-.12f,.035f,zyD-.12f},LobbyGlass,false);
    box(zhiyuan,"雨棚内侧暖光灯带",{0,zyY-.12f,.55f},{8.20f,.04f,.08f},Light,false);

    // 2) 多组成对细长深灰钢柱（支撑在中央车道岛与外侧人行岗亭两侧，还原实景轻盈感）。
    for (float cx : {-4.45f, -.52f, .52f, 4.45f}) {
        for (float cz : {-1.35f, 1.35f}) {
            part(zhiyuan,"钢柱石质小柱脚",Cube,BaseStone,placement({cx,.12f,cz},{.26f,.24f,.26f}));
            part(zhiyuan,"细长深灰圆形钢柱",Cylinder,Metal,placement({cx,zyY*.5f,cz},{.12f,zyY-.08f,.12f}));
        }
    }

    // 3) 极简纯白方盒 + 黑框大落地玻璃门卫岗亭（中央分隔岛 + 左侧人行入口）。
    const auto zhiyuanBooth=[&](float bx,float bz,float bw,float bd) {
        box(zhiyuan,"岗亭花岗岩台基",{bx,.08f,bz},{bw+.32f,.16f,bd+.32f},Stone);
        box(zhiyuan,"纯白极简方盒顶与侧壁",{bx,1.98f,bz},{bw,.18f,bd},Plaster);
        box(zhiyuan,"纯白门卫实体背墙",{bx,1.02f,bz-bd*.46f},{bw,1.88f,.14f},Plaster);
        for (float s : {-1.f,1.f})
            box(zhiyuan,"纯白方盒转角墙",{bx+s*(bw*.46f),1.02f,bz},{.14f,1.88f,bd},Plaster);
        box(zhiyuan,"黑框通高落地玻璃",{bx,1.02f,bz+.06f},{bw-.24f,1.68f,bd-.22f},GlassBlue);
        box(zhiyuan,"落地玻璃深色外框",{bx,1.02f,bz+bd*.45f},{bw-.20f,1.74f,.05f},WindowDark,false);
    };
    box(zhiyuan,"中央车道分隔岛",{0,.08f,0},{1.55f,.14f,4.10f},Stone,false);
    zhiyuanBooth(0.f, -.25f, 1.32f, 1.72f);
    zhiyuanBooth(-5.25f, -.25f, 1.48f, 1.72f);
    addGateGuard(zhiyuan,{.92f,.05f,1.52f},radians(-12.f),0.5f);
    addGateGuard(zhiyuan,{-4.35f,.05f,1.38f},radians(15.f),2.4f);
    // 双向车行道道闸机与人行不锈钢隔离栏。
    for (float side : {-1.f,1.f}) {
        box(zhiyuan,"车道道闸机箱",{side*1.02f,.42f,1.25f},{.26f,.76f,.30f},Metal);
        box(zhiyuan,"车道道闸横杆",{side*2.15f,.68f,1.25f},{2.10f,.07f,.06f},CourtLine,false);
        box(zhiyuan,"人行通道隔离栏",{side*4.65f,.45f,1.85f},{1.85f,.06f,.06f},Metal);
        for (float bx : {side*3.85f, side*4.65f, side*5.45f})
            part(zhiyuan,"隔离栏立杆",Cylinder,Metal,placement({bx,.26f,1.85f},{.05f,.48f,.05f}));
    }

    // 4) 两侧延伸浅灰方石柱 + 竖向铁艺围栏与白石路边红紫草花花境（呼应实拍红紫朱蕉/花灌木）。
    for (float side : {-1.f,1.f}) {
        for (int p=0;p<2;++p) {
            const float px=side*(6.35f+p*2.15f);
            box(zhiyuan,"校门围墙浅灰石柱",{px,.78f,.10f},{.38f,1.52f,.38f},Stone);
            box(zhiyuan,"围墙石柱柱帽",{px,1.58f,.10f},{.46f,.10f,.46f},BaseStone);
        }
        const float fx=side*7.42f;
        box(zhiyuan,"围墙矮石基",{fx,.20f,.10f},{1.85f,.36f,.22f},Stone);
        box(zhiyuan,"铁艺围栏上下横杆",{fx,1.32f,.10f},{1.85f,.05f,.06f},Metal);
        box(zhiyuan,"铁艺围栏下横杆",{fx,.46f,.10f},{1.85f,.05f,.06f},Metal);
        for (int b=-4;b<=4;++b)
            box(zhiyuan,"铁艺竖杆",{fx+b*.20f,.90f,.10f},{.035f,.88f,.035f},Metal,false);
        // 白石路门前绚丽红紫/翠绿混合花境花池。
        box(zhiyuan,"门前花境石沿",{side*6.80f,.14f,1.45f},{3.20f,.24f,1.35f},Stone);
        box(zhiyuan,"门前花境绿篱草床",{side*6.80f,.28f,1.45f},{2.95f,.08f,1.10f},Lawn,false);
        for (int k=-2;k<=2;++k) {
            const float kx=side*6.80f+k*.55f;
            part(zhiyuan,"门前红紫花灌木",Crown,(k%2==0) ? AzaleaPink : LeafMid,
                 placement({kx,.52f,1.45f+(k%2)*.18f},{.58f,.44f,.54f}),false);
        }
    }

    // 5) 门前草坪侧独立深大荔枝红/紫底座“致远门”铭牌景碑（贴合深大实景广场景碑）。
    const int monument=group("致远门深大景碑",zhiyuan,translation({-3.65f,0,2.38f})*rotationY(radians(12.f)));
    box(monument,"景碑深灰石基座",{0,.10f,0},{2.38f,.20f,.68f},BaseStone);
    box(monument,"深大荔枝紫景碑碑体",{0,.62f,0},{2.16f,.88f,.40f},Purple);
    box(monument,"景碑暖金底饰线",{0,.24f,.21f},{2.18f,.06f,.04f},GoldAccent,false);
    box(monument,"景碑顶部浅白压条",{0,1.08f,0},{2.22f,.06f,.44f},Plaster);
    box(monument,"景碑洗墙暖光灯",{0,.98f,.22f},{1.85f,.04f,.05f},Light,false);
    plaque(monument,SignGateZhiyuan,{0,.64f,.212f},1.92f,.42f);

    // 5. 立言门（白石路北岸、致远门正对面，按实景照片精雕敞开式双车道门区）：
    //    无过街门梁，设宽大花岗岩门坪 + 门前斑马线 + 中央绿化分隔岛（含白色落地窗岗亭与双向道闸）
    //    + 两侧不锈钢防撞柱、花境绿篱与深色石材“立言门”发光景墙。
    {
        const int liyan=gate(north,"立言门",gateLiyan,gateLiyanApproach,6.60f);
        // 门前接白石路斑马线标线。
        for (int s=-4;s<=4;++s)
            box(liyan,"门前斑马线",{s*.68f,.055f,1.55f},{.32f,.012f,.92f},CourtLine,false);
        // 中央绿化分隔岛 + 白色极简玻璃中心岗亭 + 双向自动道闸。
        box(liyan,"中央分隔岛石台",{0,.09f,-.25f},{1.46f,.16f,3.65f},Stone);
        box(liyan,"中央绿篱花坛",{0,.22f,.92f},{1.12f,.16f,1.05f},Lawn,false);
        for (float hz : {.68f, 1.12f})
            part(liyan,"分隔岛修剪绿篱",Crown,LeafMid,placement({0,.46f,hz},{.82f,.38f,.48f}));
        box(liyan,"中央白色岗亭基座",{0,.18f,-.75f},{1.24f,.12f,1.42f},BaseStone);
        box(liyan,"中央白色岗亭下墙",{0,.56f,-.75f},{1.12f,.68f,1.30f},Plaster);
        box(liyan,"中央岗亭通透玻璃",{0,1.22f,-.75f},{1.06f,.72f,1.24f},GlassBlue);
        box(liyan,"中央岗亭黑框立柱",{-.52f,1.22f,-.12f},{.05f,.74f,.05f},Metal);
        box(liyan,"中央岗亭黑框立柱",{.52f,1.22f,-.12f},{.05f,.74f,.05f},Metal);
        box(liyan,"中央岗亭轻挑檐顶",{0,1.66f,-.72f},{1.56f,.15f,1.76f},Plaster);
        box(liyan,"中央岗亭檐边饰线",{0,1.74f,-.72f},{1.60f,.05f,1.80f},Metal);
        box(liyan,"岗亭檐下暖光灯",{0,1.56f,-.12f},{.96f,.04f,.08f},Light,false);
        addGateGuard(liyan,{.88f,.05f,.78f},radians(-18.f),1.6f);
        addGateGuard(liyan,{-.88f,.05f,.78f},radians(18.f),3.8f);
        for (float side : {-1.f,1.f}) {
            box(liyan,"立言门道闸机箱",{side*.92f,.40f,.28f},{.24f,.72f,.28f},Metal);
            box(liyan,"立言门道闸横杆",{side*1.92f,.66f,.28f},{1.88f,.075f,.06f},GoldAccent,false);
            // 车行与人行通道分流防撞柱列。
            for (float bz : {-1.05f, -.25f, .55f}) {
                part(liyan,"不锈钢防撞柱",Cylinder,Metal,placement({side*3.15f,.34f,bz},{.10f,.62f,.10f}));
                part(liyan,"防撞柱顶金环",Cylinder,GoldAccent,placement({side*3.15f,.61f,bz},{.11f,.045f,.11f}),false);
            }
            // 两侧石沿花境绿篱与红紫点缀灌木。
            box(liyan,"侧边花境石沿",{side*4.85f,.16f,.95f},{2.10f,.28f,1.25f},Stone);
            box(liyan,"侧边花境草床",{side*4.85f,.31f,.95f},{1.88f,.06f,1.02f},Lawn,false);
            for (int k=-1;k<=1;++k)
                part(liyan,"立言门花境灌木",Crown,(k==0) ? AzaleaPink : LeafMid,
                     placement({side*4.85f+k*.58f,.54f,.95f},{.62f,.42f,.56f}));
        }
        // 右侧标志性深色质感石材“立言门”发光景墙（呼应实拍大树下醒目石景墙）。
        const float wx=4.65f;
        box(liyan,"景墙深灰石台座",{wx,.14f,-.45f},{2.75f,.26f,1.15f},BaseStone);
        box(liyan,"深色质感石景墙主墙",{wx,1.08f,-.45f},{2.52f,1.68f,.66f},BaseStone);
        box(liyan,"景墙浅石阶梯收边",{wx,1.94f,-.45f},{2.68f,.12f,.78f},Stone);
        box(liyan,"景墙暖金水平饰线",{wx,1.82f,-.08f},{2.54f,.055f,.05f},GoldAccent,false);
        box(liyan,"立言门深紫铭牌底",{wx,1.18f,-.095f},{1.82f,.48f,.05f},Purple);
        plaque(liyan,SignGateLiyan,{wx,1.18f,-.062f},1.72f,.41f);
        box(liyan,"景墙洗墙暖光灯带",{wx,1.52f,-.06f},{1.78f,.045f,.06f},Light,false);
        // 左侧对称呼应低矮雕塑石柱与柱顶暖灯。
        const float lx=-4.55f;
        box(liyan,"左侧门柱石台",{lx,.14f,-.45f},{1.12f,.26f,1.02f},BaseStone);
        box(liyan,"左侧雕塑石墩",{lx,.94f,-.45f},{.88f,1.38f,.78f},Stone);
        box(liyan,"左侧石墩深紫竖条",{lx,.94f,-.05f},{.14f,1.18f,.05f},Purple,false);
        box(liyan,"左侧石墩压顶",{lx,1.66f,-.45f},{1.02f,.12f,.90f},BaseStone);
        box(liyan,"左侧石墩顶暖灯",{lx,1.76f,-.45f},{.50f,.10f,.46f},Light,false);
    }

    // 6~10. 其余 5 座侧门/次门：严格保持敞开式无顶门梁，精致雕琢双侧翼墙/门柱、玻璃岗亭、铭牌灯带与花坛。
    refinedSideGate(north,"立志门",gateLizhi,gateLizhiApproach,SignGateLizhi,2.55f,1.45f,Stone,BaseStone,Brass);
    refinedSideGate(north,"立心门",gateLixin,gateLixinApproach,SignGateLixin,2.68f,1.55f,Plaster,Metal,Purple);
    refinedSideGate(south,"致新门",gateZhixin,gateZhixinApproach,SignGateZhixin,3.18f,1.48f,Brick,Plaster,GoldAccent);
    refinedSideGate(south,"致诚门",gateZhicheng,gateZhichengApproach,SignGateZhicheng,3.14f,1.50f,Concrete,Stone,Brass);
    refinedSideGate(south,"致恒门",gateZhiheng,gateZhihengApproach,SignGateZhiheng,2.98f,1.52f,Concrete,BaseStone,Metal);
    refinedSideGate(south,"致和门",gateZhihe,gateZhiheApproach,SignGateZhihe,3.04f,1.50f,Stone,BaseStone,Purple);

    // 校友广场（2020 年落成，内庭院式白色现代回廊与展厅/咖啡交流空间）：元平体育馆南侧、艺术邨西侧。
    {
        const int alumni=group("校友广场",north,translation(at(alumniPlaza))*rotationY(radians(18.f)));
        box(alumni,"校友广场石质基座",{0,.14f,0},{5.60f,.28f,4.70f},Paving);
        box(alumni,"中庭下沉景坪",{0,.29f,0},{2.60f,.04f,2.10f},Lawn,false);
        // 东西两侧白墙玻璃主翼（展厅与咖啡交流空间）
        for(float sx : {-1.f,1.f}) {
            box(alumni,"校友广场侧翼主体",{sx*2.02f,1.22f,0},{1.18f,1.88f,4.10f},Plaster);
            box(alumni,"侧翼落地玻璃窗",{sx*1.42f,1.12f,0},{.08f,1.42f,2.85f},GlassBlue);
            box(alumni,"侧翼外立面景窗",{sx*2.62f,1.28f,0},{.06f,1.02f,2.50f},GlassBlue,false);
            box(alumni,"侧翼白色挑檐",{sx*2.02f,2.24f,0},{1.46f,.16f,4.45f},Plaster);
            box(alumni,"檐下暖光灯带",{sx*1.52f,2.14f,0},{.08f,.05f,3.60f},Light,false);
        }
        // 南北连廊与柱列形成完整内庭院回廊
        for(float sz : {-1.f,1.f}) {
            box(alumni,"南北连廊顶板",{0,2.24f,sz*1.85f},{3.20f,.16f,.78f},Plaster);
            for(float cx : {-1.05f,0.f,1.05f})
                box(alumni,"回廊立柱",{cx,1.22f,sz*1.62f},{.14f,1.88f,.14f},Stone);
        }
        // 中庭景观树与木质交流长凳
        part(alumni,"中庭树干",Cylinder,Bark,placement({-.45f,.75f,.22f},{.14f,.95f,.14f}));
        part(alumni,"中庭树冠",Crown,LeafMid,placement({-.45f,1.52f,.22f},{1.08f,.85f,1.02f}));
        box(alumni,"中庭木质坐凳",{.55f,.46f,-.30f},{1.10f,.10f,.38f},CourtWood);
        box(alumni,"中庭景石小品",{.55f,.42f,.52f},{.58f,.32f,.44f},Stone);
    }

    // 石头坞广场（汇智楼东侧、校医院西南侧）：阶梯石座、花岗岩景石群、镜面浅水池与木钢廊架。
    {
        const int stw=group("石头坞广场",north,translation(at(shitouwuPlaza))*rotationY(radians(-24.f)));
        box(stw,"石头坞下层石坪",{0,.11f,0},{6.80f,.22f,5.40f},Paving);
        box(stw,"石头坞上层石台",{0,.28f,-.45f},{4.80f,.16f,3.40f},Stone);
        // 标志性花岗岩巨石景群（呼应“石头坞”地名意象）
        box(stw,"主景石",{-.95f,.78f,-.65f},{1.18f,.92f,.88f},MountainRock);
        box(stw,"配石一",{-1.62f,.56f,-.18f},{.68f,.52f,.62f},BaseStone);
        box(stw,"配石二",{-.22f,.52f,-1.18f},{.74f,.46f,.58f},Stone);
        // 静水浅池
        box(stw,"水池石沿",{1.18f,.34f,-.35f},{1.86f,.14f,1.62f},BaseStone);
        box(stw,"广场浅水镜面",{1.18f,.39f,-.35f},{1.62f,.05f,1.38f},Pond,false);
        // 现代木钢格栅遮阳廊架
        for(float px : {-2.25f,2.25f}) {
            for(float pz : {-1.85f,-.95f})
                box(stw,"廊架钢柱",{px,1.26f,pz},{.12f,1.90f,.12f},Metal);
        }
        box(stw,"廊架主横梁",{0,2.22f,-1.40f},{4.85f,.14f,1.15f},Metal);
        for(int k=-5;k<=5;++k)
            box(stw,"廊架木格栅",{k*.42f,2.26f,-1.40f},{.10f,.08f,1.25f},CourtWood,false);
        // 阶梯看台坐凳与矮柱暖灯
        for(int row=0;row<2;++row)
            box(stw,"石质阶梯坐凳",{0,.40f+row*.20f,1.35f+row*.52f},{4.20f,.18f,.44f},Stone);
        for(float lx : {-2.65f,2.65f}) {
            box(stw,"庭院灯柱",{lx,.58f,1.85f},{.12f,.72f,.12f},BaseStone);
            box(stw,"庭院暖灯头",{lx,.98f,1.85f},{.16f,.14f,.16f},Light,false);
        }
    }
}

} // namespace campus
