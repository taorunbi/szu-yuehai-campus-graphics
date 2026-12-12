#include "scene.hpp"
#include "visitor_layout.hpp"

namespace campus {
namespace {

constexpr Vec3 rallyTable{-.04f,0,.40f};
constexpr std::array<Vec3,2> rallyContacts{{{-1.79f,1.073f,.685f},{1.71f,1.073f,.115f}}};
constexpr float rallyHitInterval=1.20f;
constexpr float tableBallDiameter=.046f;
constexpr float racketContactGap=.031f;
constexpr Vec3 tennisCourt{0,0,.17f};
constexpr std::array<Vec3,2> tennisContacts{{{-4.01f,1.24f,.47f},{4.01f,.984f,-.13f}}};
constexpr float tennisHitInterval=1.56f;
constexpr float tennisPlayerScale=.86f;
constexpr float tennisBallDiameter=.074f;
constexpr float tennisGripOffset=.223f;

Vec3 ankle(int leg) {
    const float side=leg==0 ? -1.f : 1.f;
    return {side*.177f,.105f,side*.123f};
}

Vec3 localPoint(const Mat4& pose,Vec3 point) {
    const Vec3 offset=point-Vec3{pose.m[12],pose.m[13],pose.m[14]};
    return {dot(offset,{pose.m[0],pose.m[1],pose.m[2]}),
            dot(offset,{pose.m[4],pose.m[5],pose.m[6]}),
            dot(offset,{pose.m[8],pose.m[9],pose.m[10]})};
}

// 两段定长骨骼沿屈伸平面求中间关节。腿使用前方膝盖，持拍手使用外侧肘部。
Vec3 bentJoint(Vec3 start,Vec3 end,float first,float second,Vec3 bendToward) {
    const Vec3 axis=normalize(end-start);
    const float reach=std::clamp(length(end-start),.035f,first+second-.0001f);
    const float along=(first*first-second*second+reach*reach)/(2*reach);
    const float bend=std::sqrt(std::max(0.f,first*first-along*along));
    const Vec3 normal=normalize(bendToward-axis*dot(bendToward,axis));
    return start+axis*along+normal*bend;
}

Mat4 limbPose(Vec3 from,Vec3 to) {
    const Vec3 axis=to-from;
    const float horizontal=std::sqrt(axis.x*axis.x+axis.z*axis.z);
    return translation(from)*rotationY(std::atan2(axis.x,axis.z))*
        rotationX(-std::atan2(axis.y,horizontal))*scaling({1,1,length(axis)});
}

Vec3 rallyBall(float matchTime,bool tennisMatch) {
    const auto& contacts=tennisMatch ? tennisContacts : rallyContacts;
    const float hitInterval=tennisMatch ? tennisHitInterval : rallyHitInterval;
    const int sender=matchTime<hitInterval ? 0 : 1;
    const Vec3 from=contacts[sender],to=contacts[1-sender];
    const float fraction=(matchTime-sender*hitInterval)/hitInterval;
    Vec3 point=from+(to-from)*fraction;
    constexpr float bounceFraction=.71f;
    const float bounceY=tennisMatch ? .032f+tennisBallDiameter*.5f : .811f+tableBallDiameter*.5f;
    const bool beforeBounce=fraction<bounceFraction;
    const float duration=beforeBounce ? bounceFraction : 1-bounceFraction;
    const float within=(fraction-(beforeBounce ? 0.f : bounceFraction))/duration;
    const float start=beforeBounce ? from.y : bounceY,finish=beforeBounce ? bounceY : to.y;
    const float seconds=duration*hitInterval;
    const float arc=tennisMatch ? 2.90f : 1.90f;
    point.y=start+(finish-start)*within+arc*seconds*seconds*within*(1-within);
    return point;
}

} // namespace

void Scene::buildCampusVisits() {
    using namespace plan;
    const int hall=group("至柔馆",root,translation(at(softHall))*rotationY(softHallYaw));
    const int shell=groupLayer("至柔馆外观",hall,4);
    box(shell,"浅灰石基", {0,.15f,0}, {13.75f,.29f,7.68f}, Stone);
    for (float side : {-1.f,1.f}) {
        const int wing=group("矩形对称场馆翼",shell,translation({side*3.54f,0,0}));
        box(wing,"银灰墙体",{0,3.34f,0},{6.20f,6.46f,7.19f},Plaster);
        box(wing,"仿石面层",{0,1.26f,3.58f},{6.18f,2.38f,.16f},Concrete);
        for (float y : {2.76f,4.72f}) {
            box(wing,"退进的带形外窗",{0,y,3.64f},{5.51f,.78f,.13f},WindowDark);
            for (int bay=-3;bay<=3;++bay) {
                box(wing,"反光玻璃扇",{bay*.78f,y,3.72f},{.69f,.64f,.052f},GlassBlue);
                box(wing,"窄竖窗扇",{side*3.12f,y,bay*.87f},{.10f,.70f,.61f},GlassBlue);
            }
            box(wing,"横向浅灰窗套",{0,y+.48f,3.67f},{5.91f,.14f,.28f},Stone);
        }
        box(wing,"屋顶场地基层",{0,6.62f,0},{6.23f,.14f,7.24f},Concrete);
        box(wing,"屋顶球场红色缓冲带",{0,6.70f,0},{5.93f,.027f,7.0f},CourtRed);
        box(wing,"屋顶蓝色比赛区",{0,6.723f,0},{3.44f,.018f,5.24f},CourtBlue,false);
        for (float edge : {-1.f,1.f}) {
            box(wing,"屋顶外檐",{edge*3.10f,6.70f,0},{.11f,.27f,7.24f},Plaster);
            box(wing,"屋顶外檐",{0,6.70f,edge*3.60f},{6.27f,.27f,.11f},Plaster);
            box(wing,"顶场边线",{edge*1.72f,6.735f,0},{.027f,.016f,5.25f},CourtLine,false);
            box(wing,"顶场底线",{0,6.735f,edge*2.61f},{3.47f,.016f,.027f},CourtLine,false);
        }
        box(wing,"顶场中线",{0,6.735f,0},{3.47f,.016f,.026f},CourtLine,false);
    }
    box(shell,"中央浅灰交通体",{0,3.40f,-.08f},{1.86f,6.76f,7.23f},Stone);
    box(shell,"竖向楼梯玻璃",{0,3.41f,3.56f},{1.47f,4.80f,.14f},GlassBlue);
    box(shell,"入口平台",{0,.16f,4.04f},{6.1f,.28f,1.96f},Paving);
    box(shell,"入口挑檐",{0,2.12f,3.95f},{3.98f,.16f,1.62f},Plaster);
    box(shell,"入口双扇门",{0,1.00f,3.71f},{1.86f,1.70f,.11f},WindowDark);
    box(shell,"入口匾底",{0,2.35f,3.75f},{2.78f,.58f,.13f},WindowDark);
    part(shell,"至柔馆馆牌",GroundQuad,SignSoftHall,signPose({0,2.35f,3.824f},2.69f,.52f),false);

    auto floorRoom=[&](const char* name,int floor,int floorPaint,int wallPaint) {
        const int room=groupLayer(name,hall,floor,translation({0,softFloorLevels[floor-1],0}));
        box(room,"楼层剖面底板",{0,-.13f,0},{10.78f,.24f,7.09f},Stone);
        box(room,"场馆铺面",{0,-.014f,0},{10.64f,.035f,6.95f},floorPaint);
        box(room,"完整背墙",{0,1.13f,-3.46f},{10.7f,2.26f,.14f},wallPaint);
        box(room,"左侧剖面墙",{-5.29f,1.13f,-.65f},{.14f,2.26f,5.61f},wallPaint);
        box(room,"切面封边",{-5.29f,1.13f,2.19f},{.18f,2.26f,.12f},Stone);
        box(room,"背墙顶边",{0,2.29f,-3.46f},{10.72f,.10f,.19f},Stone);
        box(room,"前缘剖面线",{0,-.08f,3.54f},{10.75f,.092f,.044f},BaseStone);
        return room;
    };

    const int dance=floorRoom("一层舞蹈室",1,CourtWood,Plaster);
    const int mirrors=group("把杆与镜墙",dance);
    box(mirrors,"整排镜框",{-.95f,1.13f,-3.365f},{7.51f,1.70f,.072f},BaseStone);
    for (int pane=0;pane<5;++pane) {
        const float x=-3.93f+pane*1.49f;
        box(mirrors,"浅银镜面",{x,1.13f,-3.319f},{1.448f,1.59f,.025f},GlassBlue,false);
        box(mirrors,"镜边亮条",{x-.65f,1.13f,-3.300f},{.026f,1.51f,.009f},WindowPale,false);
    }
    beam(mirrors,"舞蹈把杆",{ -4.49f,.96f,-2.99f},{2.63f,.96f,-2.99f},.075f,.079f,Copper);
    beam(mirrors,"低把杆",{ -4.49f,.68f,-2.99f},{2.63f,.68f,-2.99f},.058f,.060f,Copper);
    for (float x : {-4.05f,-1.65f,.75f,2.30f}) {
        box(mirrors,"金属把杆支腿",{x,.48f,-3.05f},{.06f,.97f,.063f},Metal);
        box(mirrors,"把杆支座",{x,.047f,-3.05f},{.21f,.093f,.28f},WindowDark);
    }
    box(dance,"靠墙换鞋长凳",{3.86f,.41f,-2.87f},{2.22f,.23f,.50f},CourtWood);
    for (float x : {3.18f,4.56f}) box(dance,"长凳脚",{x,.20f,-2.87f},{.13f,.40f,.45f},Metal);
    box(dance,"垫上练习区",{3.56f,.020f,.57f},{1.07f,.032f,2.10f},Purple,false);
    box(dance,"备用练习垫",{4.60f,.022f,.57f},{.88f,.036f,2.10f},CourtBlue,false);
    box(dance,"排练定位线",{-1.00f,.009f,1.95f},{4.40f,.010f,.043f},PaleCloth,false);

    softActors[0]=group("舞蹈演示动作",dance,identity(),true);
    const int dancer=group("舞者身体",softActors[0]);
    part(dancer,"排练上衣",Frustum,Purple,placement({0,1.03f,0},{.48f,.57f,.33f}));
    part(dancer,"头部",Ball,Skin,placement({0,1.56f,0},{.26f,.31f,.26f}));
    part(dancer,"发髻",Ball,Hair,placement({0,1.71f,-.05f},{.24f,.21f,.25f}));
    beam(dancer,"左臂",{-.16f,1.25f,0},{-.70f,1.55f,.04f},.092f,.088f,Purple);
    beam(dancer,"左小臂",{-.69f,1.55f,.04f},{-.92f,1.79f,.24f},.064f,.069f,Skin);
    beam(dancer,"右臂",{.16f,1.25f,0},{.68f,1.43f,.04f},.092f,.088f,Purple);
    beam(dancer,"右小臂",{.67f,1.43f,.04f},{.90f,1.51f,.26f},.064f,.069f,Skin);
    beam(dancer,"支撑腿",{-.10f,.81f,0},{-.20f,.083f,.03f},.12f,.13f,WindowDark);
    beam(dancer,"伸展腿",{.10f,.81f,0},{.48f,.26f,-.20f},.12f,.13f,WindowDark);
    box(dancer,"舞鞋",{-.20f,.048f,.11f},{.13f,.097f,.24f},PaleCloth);
    box(dancer,"伸展脚尖",{.48f,.24f,-.19f},{.13f,.091f,.20f},PaleCloth);

    const int tableRoom=floorRoom("二层乒乓球馆",2,CourtRed,Stone);
    const auto table=[&](const char* name,Vec3 offset,float scale) {
        const int model=group(name,tableRoom,translation(offset)*scaling({scale,1,scale}));
        box(model,"蓝色比赛台面",{0,.766f,0},{3.15f,.090f,1.72f},CourtBlue);
        for (float side : {-1.f,1.f}) {
            box(model,"桌面长边白线",{0,.814f,side*.819f},{3.12f,.013f,.027f},CourtLine,false);
            box(model,"桌面短边白线",{side*1.535f,.814f,0},{.030f,.013f,1.66f},CourtLine,false);
            box(model,"网柱",{0,.902f,side*.881f},{.061f,.216f,.057f},Metal);
            for (float z : {-.60f,.60f}) box(model,"桌脚",{side*1.14f,.37f,z},{.077f,.75f,.077f},Metal);
        }
        box(model,"双打分边线",{0,.817f,0},{3.10f,.009f,.022f},CourtLine,false);
        box(model,"深色织网",{0,.889f,0},{.034f,.122f,1.73f},WindowDark);
        box(model,"球网上缘",{0,.957f,0},{.038f,.022f,1.76f},CourtLine,false);
    };
    table("中央互动球台",rallyTable,1);
    table("后侧蓝色球台",{-2.66f,0,-1.88f},.76f);
    table("后侧练习球台",{2.61f,0,-1.88f},.76f);
    box(tableRoom,"训练区隔板",{3.63f,.38f,1.82f},{2.41f,.74f,.058f},CourtBlue);
    box(tableRoom,"隔板细边",{3.63f,.765f,1.82f},{2.44f,.028f,.073f},PaleCloth);
    box(tableRoom,"球拍收纳台",{4.64f,.38f,-.36f},{.91f,.75f,.73f},CourtWood);
    part(tableRoom,"红色球拍",Cylinder,BarrierRed,placement({4.50f,.791f,-.37f},{.29f,.025f,.31f}),false);
    box(tableRoom,"球拍木柄",{4.50f,.793f,-.57f},{.082f,.031f,.20f},CourtWood,false);
    // 两个场馆共用人物网格。拍面、鞋步和击球范围按场地设置。
    const auto buildRacketPlayers=[&](int room,bool tennisMatch) {
        auto& players=tennisMatch ? tennisPlayers : tablePlayers;
        auto& torsos=tennisMatch ? tennisTorsos : tableTorsos;
        auto& shoulders=tennisMatch ? tennisShoulders : tableShoulders;
        auto& forearms=tennisMatch ? tennisForearms : tableForearms;
        auto& rackets=tennisMatch ? tennisRackets : tableRackets;
        auto& legs=tennisMatch ? tennisLegs : tableLegs;
        auto& thighs=tennisMatch ? tennisThighs : tableThighs;
        auto& shins=tennisMatch ? tennisShins : tableShins;
        const std::array<const char*,2> names=tennisMatch
            ? std::array<const char*,2>{"红衣网球运动员","蓝衣网球运动员"}
            : std::array<const char*,2>{"红衣乒乓球运动员","蓝衣乒乓球运动员"};
        for (int i=0;i<2;++i) {
            const Paint jersey=i==0 ? BarrierRed : CourtBlue;
            const int player=group(names[i],room,identity(),true);
            players[i]=player;
            const int torso=group("可转动的上身",player,identity(),true);
            torsos[i]=torso;
            part(torso,"运动短裤腰胯",Ball,WindowDark,placement({0,.013f,-.015f},{.294f,.201f,.220f}));
            part(torso,"收腰运动球衣",Ball,jersey,placement({0,.250f,.004f},{.386f,.475f,.236f}));
            part(torso,"肩宽球衣肩部",Ball,jersey,placement({0,.398f,.005f},{.431f,.188f,.217f}));
            part(torso,"球衣侧襟",Ball,jersey,placement({0,.107f,.013f},{.302f,.167f,.210f}));
            box(torso,"胸前队服细色带",{0,.359f,.112f},{.285f,.038f,.014f},PaleCloth,false);
            part(torso,"圆领和衣口",Cylinder,PaleCloth,placement({0,.457f,.027f},{.136f,.038f,.128f}));
            part(torso,"颈部",Cylinder,Skin,placement({0,.495f,.027f},{.081f,.105f,.089f}));
            part(torso,"下巴和面部",Ball,Skin,placement({0,.611f,.042f},{.177f,.226f,.166f}));
            part(torso,"短发",Ball,Hair,placement({0,.680f,.017f},{.185f,.122f,.181f},i==0 ? -.14f : .23f));
            part(torso,"后枕短发",Ball,Hair,placement({0,.609f,-.022f},{.171f,.164f,.087f}));
            for (float side : {-1.f,1.f}) {
                part(torso,"耳廓",Ball,Skin,placement({side*.088f,.603f,.031f},{.032f,.048f,.032f}));
                part(torso,"注视来球的眼睛",Ball,Hair,placement({side*.036f,.626f,.116f},{.021f,.014f,.019f}),false);
            }
            part(torso,"鼻梁",Ball,Skin,placement({0,.606f,.127f},{.037f,.050f,.030f}));
            box(torso,"嘴部细线",{0,.573f,.112f},{.038f,.008f,.013f},Brick,false);

            const int freeArm=group("平衡用的另一只手臂",torso);
            part(freeArm,"另一侧袖口",Ball,jersey,limbPose({-.174f,.400f,.019f},{-.267f,.326f,.036f})*
                 placement({0,0,.47f},{.120f,.114f,1.18f}));
            part(freeArm,"放松的上臂",Ball,Skin,limbPose({-.247f,.349f,.028f},{-.315f,.213f,.102f})*
                 placement({0,0,.52f},{.087f,.091f,1.13f}));
            part(freeArm,"朝前的平衡前臂",Ball,Skin,limbPose({-.314f,.216f,.102f},{-.210f,.248f,.283f})*
                 placement({0,0,.50f},{.067f,.076f,1.08f}));
            part(freeArm,"自然张开的手掌",Ball,Skin,placement({-.208f,.248f,.301f},{.065f,.042f,.086f}));

            const int shoulder=group("持拍肩部",player,identity(),true);
            shoulders[i]=shoulder;
            part(shoulder,"持拍侧短袖",Ball,jersey,placement({0,0,.219f},{.121f,.117f,.57f}));
            part(shoulder,"持拍上臂",Ball,Skin,placement({0,0,.622f},{.091f,.099f,.83f}));
            const int elbow=group(tennisMatch ? "网球持拍肘部" : "持拍肘部",player,identity(),true);
            forearms[i]=elbow;
            part(elbow,"持拍前臂",Ball,Skin,placement({0,0,.47f},{.072f,.078f,1.13f}));
            part(elbow,"吸汗护腕",Cylinder,PaleCloth,translation({0,0,.888f})*
                 rotationX(pi*.5f)*scaling({.075f,.17f,.073f}),false);

            const int racket=group(tennisMatch ? "持拍手与网球拍" : "持拍手与球拍",player,identity(),true);
            rackets[i]=racket;
            if (tennisMatch) {
                part(racket,"椭圆网球拍拍框",Ring,i==0 ? BarrierRed : GoldAccent,scaling({.30f,.368f,.48f}));
                for (int strand=-5;strand<=5;++strand) {
                    const float offset=strand*.078f;
                    const float crossSpan=std::sqrt(.47f*.47f-offset*offset);
                    box(racket,"拍面竖弦",{offset*.30f,0,0},{.004f,2*crossSpan*.368f,.0044f},PaleCloth,false);
                    box(racket,"拍面横弦",{0,offset*.368f,0},{2*crossSpan*.30f,.004f,.0044f},PaleCloth,false);
                }
                for (float side : {-1.f,1.f})
                    beam(racket,"网球拍三角拍喉",{side*.071f,-.153f,0},{0,-.201f,0},.019f,.019f,Metal);
                box(racket,"缠有吸汗带的网球拍柄",{0,-.230f,0},{.033f,.101f,.027f},WindowDark);
            } else {
                part(racket,"球拍木质芯板",Cylinder,CourtWood,rotationX(pi*.5f)*scaling({.164f,.014f,.174f}));
                part(racket,"朝向对手的红色拍面",Cylinder,BarrierRed,translation({0,0,.007f})*
                     rotationX(pi*.5f)*scaling({.158f,.004f,.168f}),false);
                part(racket,"背面深色胶皮",Cylinder,Hair,translation({0,0,-.007f})*
                     rotationX(pi*.5f)*scaling({.158f,.004f,.168f}),false);
                box(racket,"球拍木柄",{0,-.116f,0},{.033f,.113f,.026f},CourtWood);
            }
            const float grip=tennisMatch ? tennisGripOffset : .146f;
            part(racket,"握住拍柄的手掌",Ball,Skin,placement({0,-grip,.003f},{.068f,.073f,.058f}));
            part(racket,"捏在柄侧的拇指",Ball,Skin,placement({.028f,.027f-grip,.022f},{.025f,.058f,.027f}));

            const int stance=group("双脚站立和屈膝",player,identity(),true);
            legs[i]=stance;
            for (int leg=0;leg<2;++leg) {
                const int thigh=group("短裤与大腿",stance,identity(),true);
                thighs[i][leg]=thigh;
                part(thigh,"大腿轮廓",Ball,Skin,placement({0,0,.63f},{.117f,.123f,.81f}));
                part(thigh,"运动短裤裤腿",Ball,WindowDark,placement({0,0,.244f},{.151f,.151f,.64f}));
                part(thigh,"裤管侧面色线",Ball,jersey,placement({leg==0 ? -.064f : .064f,0,.245f},{.022f,.084f,.50f}),false);
                const int shin=group(tennisMatch ? "网球屈膝小腿" : "屈膝小腿",stance,identity(),true);
                shins[i][leg]=shin;
                part(shin,"小腿和膝盖",Ball,Skin,placement({0,0,.381f},{.092f,.100f,1.00f}));
                part(shin,"白色运动袜",Cylinder,PaleCloth,translation({0,0,.848f})*
                     rotationX(pi*.5f)*scaling({.085f,.309f,.084f}));
                const Vec3 foot=ankle(leg);
                const int shoe=tennisMatch ? group("网球移动步点",stance,identity(),true) : stance;
                if (tennisMatch) tennisFeet[i][leg]=shoe;
                box(shoe,"踩地鞋底",{foot.x,.026f,foot.z+.058f},{.117f,.037f,.242f},BaseStone);
                part(shoe,"运动鞋面",Ball,PaleCloth,placement({foot.x,.069f,foot.z+.053f},{.119f,.105f,.229f}));
                box(shoe,"运动鞋侧色条",{foot.x-.044f,.063f,foot.z+.056f},{.035f,.025f,.139f},jersey,false);
            }
        }
    };
    buildRacketPlayers(tableRoom,false);
    softActors[1]=group("乒乓球往返演示",tableRoom,identity(),true);
    part(softActors[1],"白色乒乓球",Ball,CourtLine,scaling({tableBallDiameter,tableBallDiameter,tableBallDiameter}));

    const int tennis=floorRoom("三层网球馆",3,CourtGreen,Plaster);
    box(tennis,"蓝色网球场区",{0,.015f,.17f},{9.37f,.028f,5.03f},CourtBlue);
    for (float edge : {-1.f,1.f}) {
        box(tennis,"网球底线",{edge*4.65f,.032f,.17f},{.047f,.016f,4.93f},CourtLine,false);
        box(tennis,"双打边线",{0,.032f,.17f+edge*2.45f},{9.34f,.016f,.047f},CourtLine,false);
        box(tennis,"单打边线",{0,.032f,.17f+edge*1.91f},{9.34f,.016f,.035f},CourtLine,false);
        box(tennis,"发球线",{edge*2.11f,.032f,.17f},{.038f,.016f,3.84f},CourtLine,false);
        box(tennis,"圆标线网柱",{0,.376f,.17f+edge*2.58f},{.112f,.75f,.115f},Metal);
    }
    box(tennis,"中发球线",{0,.032f,.17f},{4.24f,.016f,.036f},CourtLine,false);
    for (int strand=-21;strand<=21;++strand)
        box(tennis,"球网竖线",{0,.383f,.17f+strand*.12f},{.014f,.61f,.014f},WindowDark,false);
    for (int row=0;row<6;++row)
        box(tennis,"球网横线",{0,.095f+row*.107f,.17f},{.017f,.014f,5.09f},WindowDark,false);
    box(tennis,"白色网带",{0,.701f,.17f},{.038f,.051f,5.14f},CourtLine,false);
    box(tennis,"球车",{3.82f,.32f,-2.89f},{.75f,.61f,.38f},Metal);
    for (float x : {3.63f,3.84f,4.02f})
        part(tennis,"备用网球",Ball,GoldAccent,placement({x,.662f,-2.89f},
             {tennisBallDiameter,tennisBallDiameter,tennisBallDiameter}),false);
    buildRacketPlayers(tennis,true);
    softActors[2]=group("网球过网演示",tennis,identity(),true);
    part(softActors[2],"高亮网球",Ball,GoldAccent,scaling({tennisBallDiameter,tennisBallDiameter,tennisBallDiameter}));

    const int clinic=group("深圳大学校医院",root,translation(at(hospital))*rotationY(hospitalYaw));
    box(clinic,"石质入口基座",{0,.12f,0},{5.95f,.23f,4.08f},Stone);
    box(clinic,"浅色门诊楼",{-.02f,1.47f,-.12f},{5.63f,2.75f,3.61f},Plaster);
    box(clinic,"平屋面包边",{-.02f,2.91f,-.12f},{5.78f,.20f,3.77f},Stone);
    box(clinic,"楼梯体量",{-2.36f,1.75f,-.91f},{1.28f,3.22f,1.89f},Concrete);
    for (float x : {-1.82f,-.92f,.94f,1.83f}) {
        box(clinic,"二楼窗框",{x,2.24f,1.71f},{.69f,.66f,.09f},WindowDark);
        box(clinic,"二楼玻璃",{x,2.24f,1.764f},{.59f,.56f,.032f},GlassBlue);
    }
    for (float x : {-1.75f,1.75f})
        box(clinic,"一楼门诊采光窗",{x,.89f,1.76f},{.93f,.77f,.12f},WindowDark);
    box(clinic,"门诊双玻璃门",{0,.81f,1.76f},{1.55f,1.36f,.14f},GlassBlue);
    box(clinic,"门诊雨棚",{0,1.68f,2.11f},{2.46f,.14f,1.14f},Plaster);
    box(clinic,"入口平台",{0,.15f,2.53f},{3.57f,.22f,1.13f},Paving);
    box(clinic,"医院牌底",{0,1.98f,1.786f},{1.75f,.35f,.086f},WindowDark);
    part(clinic,"校医院标牌",GroundQuad,SignHospital,signPose({0,1.98f,1.834f},1.67f,.32f),false);
    box(clinic,"院方红色识别横道",{2.17f,2.23f,1.80f},{.36f,.102f,.034f},BarrierRed,false);
    box(clinic,"院方红色识别竖道",{2.17f,2.23f,1.80f},{.102f,.36f,.034f},BarrierRed,false);
    // 校医院西侧净空区停放一辆精致小型急救救护车（含红十字标识、红蓝警灯、前后车灯与四轮）。
    {
        const int amb=group("校医院急救救护车",clinic,translation({-3.95f,0,.78f})*rotationY(radians(8.f)));
        const int ambWhite=customMaterial(0xf7f9fc,.38f,.08f);
        const int ambRed=customMaterial(0xd92b2b,.42f,.05f,.10f);
        const int ambBlue=customMaterial(0x1e66f5,.25f,.10f,.55f);
        const int ambSirenRed=customMaterial(0xff3030,.25f,.10f,.65f);
        const int ambTire=customMaterial(0x23272c,.90f,0.f);
        const int ambRim=customMaterial(0xd0d6dc,.30f,.65f);
        const int ambHead=customMaterial(0xfff5d4,.20f,0.f,.55f);
        box(amb,"救护车底盘",{0,.27f,0},{1.16f,.14f,2.52f},ambTire);
        box(amb,"救护车医疗厢体",{0,.78f,-.28f},{1.14f,.92f,1.76f},ambWhite);
        box(amb,"救护车车头驾驶舱",{0,.68f,.84f},{1.10f,.72f,.68f},ambWhite);
        box(amb,"救护车发动机盖",{0,.50f,1.16f},{1.06f,.36f,.26f},ambWhite);
        box(amb,"救护车前挡风玻璃",{0,.82f,.98f},{1.00f,.38f,.12f},GlassBlue,false);
        for(float sx : {-1.f,1.f}) {
            box(amb,"救护车侧窗",{sx*.56f,.82f,.76f},{.05f,.34f,.46f},GlassBlue,false);
            box(amb,"救护车医疗窗",{sx*.56f,.92f,-.26f},{.05f,.26f,.76f},GlassBlue,false);
            box(amb,"救护车车身红带",{sx*.578f,.58f,-.22f},{.02f,.11f,1.88f},ambRed,false);
            box(amb,"救护车红十字横",{sx*.582f,.92f,-.82f},{.02f,.08f,.26f},ambRed,false);
            box(amb,"救护车红十字竖",{sx*.582f,.92f,-.82f},{.02f,.26f,.08f},ambRed,false);
            box(amb,"救护车前照灯",{sx*.38f,.48f,1.29f},{.20f,.11f,.04f},ambHead,false);
            box(amb,"救护车尾灯",{sx*.40f,.52f,-1.17f},{.18f,.12f,.04f},ambSirenRed,false);
        }
        box(amb,"救护车顶红十字横",{0,1.255f,-.30f},{.38f,.02f,.12f},ambRed,false);
        box(amb,"救护车顶红十字竖",{0,1.255f,-.30f},{.12f,.02f,.38f},ambRed,false);
        box(amb,"车顶警灯底座",{0,1.28f,.56f},{.62f,.06f,.18f},ambTire,false);
        box(amb,"车顶红色警灯",{-.18f,1.34f,.56f},{.22f,.09f,.14f},ambSirenRed,false);
        box(amb,"车顶蓝色警灯",{.18f,1.34f,.56f},{.22f,.09f,.14f},ambBlue,false);
        for(float sx : {-.56f,.56f}) {
            for(float sz : {-.72f,.82f}) {
                part(amb,"救护车轮胎",Cylinder,ambTire,translation({sx,.21f,sz})*rotationZ(pi*.5f)*scaling({.40f,.15f,.40f}));
                part(amb,"救护车轮毂",Cylinder,ambRim,translation({sx+(sx>0?.06f:-.06f),.21f,sz})*rotationZ(pi*.5f)*scaling({.22f,.04f,.22f}),false);
            }
        }
    }

    const int bridge=group("新天桥 · 周南桥",root);
    const std::vector<Vec3> deck(newBridgeWalk.begin(),newBridgeWalk.end());
    // [2]=南侧顺直坡道落地口，[4]=南侧高架桥头平台（沧海路东侧绿带），[5..6]=跨沧海路与白石路主跨，[9]=北侧落地口。
    // 将南坡段与主跨/北坡段分两条 strip 绘制并汇交于桥头方形平台，消除 90° 转角处斜向斜接三角重叠。
    constexpr std::size_t firstRamp=2, cornerIdx=4, lastRamp=9;
    strip(bridge,"南区接驳地面步道与顺直坡道底板",{deck.begin(),deck.begin()+cornerIdx+1},2.36f,Stone,true);
    strip(bridge,"跨路主跨与北区引桥底板",{deck.begin()+cornerIdx,deck.end()},2.36f,Stone,true);
    const int elevated=group("跨白石路与沧海路梁段与双侧护栏",bridge);
    std::vector<Vec3> southWearing(deck.begin()+firstRamp,deck.begin()+cornerIdx+1);
    for (Vec3& p:southWearing) p.y+=.021f;
    strip(elevated,"南坡沥青面层",southWearing,2.04f,Road);
    std::vector<Vec3> mainWearing(deck.begin()+cornerIdx,deck.begin()+lastRamp+1);
    for (Vec3& p:mainWearing) p.y+=.021f;
    strip(elevated,"主跨及北坡沥青面层",mainWearing,2.04f,Road);
    std::vector<Vec3> edges;
    for (std::size_t i=firstRamp;i<=lastRamp;++i) {
        const Vec3 a=deck[i]-deck[i-1], b=deck[i+1]-deck[i];
        const Vec3 n0=normalize({a.z,0,-a.x}), n1=normalize({b.z,0,-b.x});
        const Vec3 bisector=normalize(n0+n1);
        edges.push_back(bisector*(1.06f/std::max(.65f,dot(n0,bisector))));
    }
    for (std::size_t i=firstRamp+1;i<=lastRamp;++i) {
        const Vec3 a=deck[i-1], b=deck[i];
        beam(elevated,"连续桥面下缘主梁",a-Vec3{0,.18f,0},b-Vec3{0,.18f,0},2.09f,.31f,Concrete);
        const Vec3 segDir=normalize(b-a);
        const Vec3 segN=normalize({b.z-a.z,0,a.x-b.x})*1.06f;
        for (float side : {-1.f,1.f}) {
            Vec3 la=(i==cornerIdx+1 || i==cornerIdx) ? (a+segN*side) : (a+edges[i-1-firstRamp]*side);
            Vec3 lb=(i==cornerIdx || i==cornerIdx+1) ? (b+segN*side) : (b+edges[i-firstRamp]*side);
            // 桥头方形转角平台开口处退让护栏，确保南坡道与主跨、折返楼梯之间通道畅通无横杆阻挡。
            if (i==cornerIdx) lb=lb-segDir*1.32f;
            if (i==cornerIdx+1) la=la+segDir*1.32f;
            const Vec3 upper{0,.75f,0}, lower{0,.44f,0};
            beam(elevated,"桥侧上扶手",la+upper,lb+upper,.062f,.059f,WindowDark);
            beam(elevated,"桥侧下横栏",la+lower,lb+lower,.036f,.043f,Metal);
            const int bays=std::max(1,int(std::ceil(length(lb-la)/.71f)));
            for (int bay=0;bay<bays;++bay) {
                const Vec3 foot=la+(lb-la)*(float(bay)/bays);
                box(elevated,"桥侧立杆",foot+Vec3{0,.365f,0},{.046f,.73f,.046f},Metal);
            }
            if (i==lastRamp) box(elevated,"桥侧末杆",lb+Vec3{0,.365f,0},{.046f,.73f,.046f},Metal);
        }
    }
    // 桥墩严格避开白石路与沧海路车行道：设于南侧顺直坡道中段[3]、南侧高架桥头平台[4]、白石/沧海中间绿带、及北侧引桥[7]。
    const Vec3 medianPier=at({2102,1362},3.18f);
    for (const Vec3 p : {deck[3],deck[4],medianPier,deck[7]}) {
        part(elevated,"路外引桥圆柱墩",Cylinder,Stone,placement({p.x,(p.y-.24f)*.5f,p.z},{.54f,p.y-.24f,.54f}));
        // The downhill edge of a horizontal cap would protrude through the north ramp.
        if(length(p-deck[7])<.001f){
            const Vec3 halfSpan=normalize(deck[8]-deck[6])*.36f;
            const Vec3 center=p-Vec3{0,.32f,0};
            beam(elevated,"北坡桥墩承托盖梁",center-halfSpan,center+halfSpan,1.55f,.24f,Concrete);
        }else box(elevated,"桥墩承托盖梁",{p.x,p.y-.27f,p.z},{1.55f,.24f,.72f},Concrete);
    }
    // 南侧高架桥头平台（[4] 沧海路东侧）增设规整广场补角与双跑折返步行楼梯：
    // 朝北东侧开敞绿地延伸（rotationY(southHeadYaw + pi/2)），完全避开春笛宿舍与沧海路。
    const float southHeadYaw=std::atan2(deck[4].x-deck[5].x,deck[4].z-deck[5].z);
    const int southStair=group("周南桥南侧规整折返楼梯",bridge,translation(deck[4])*rotationY(southHeadYaw+pi*.5f));
    box(southStair,"桥头转角承接平台",{0,-.12f,0},{2.75f,.24f,2.75f},Concrete);
    box(southStair,"桥头平台深灰面层",{0,.022f,0},{2.38f,.025f,2.38f},Road,false);
    // 上跑楼梯：自桥头平台北东缘（z=+1.35, y=0）平顺下至中间休息平台（z=+4.15, y=-1.55）。
    for (int st=0;st<8;++st) {
        const float u=(st+.5f)/8.f;
        box(southStair,"上跑石阶",{-.62f,-1.55f*u-.06f,1.35f+2.80f*u},{1.14f,.14f,.38f},Stone);
    }
    beam(southStair,"上跑楼梯斜梁",{-.62f,-.18f,1.35f},{-.62f,-1.68f,4.15f},1.12f,.22f,Concrete);
    beam(southStair,"上跑扶手外侧",{-1.18f,.68f,1.35f},{-1.18f,-.82f,4.15f},.06f,.06f,WindowDark);
    beam(southStair,"上跑扶手内侧",{-.06f,.68f,1.35f},{-.06f,-.82f,4.15f},.06f,.06f,WindowDark);
    // 中间休息平台（y = -1.55 -> 世界高度 1.63）与支撑圆柱。
    box(southStair,"楼梯折返休息平台",{0,-1.65f,4.72f},{2.48f,.22f,1.25f},Concrete);
    part(southStair,"休息平台支撑柱",Cylinder,Stone,placement({-.82f,-2.40f,4.72f},{.34f,1.50f,.34f}));
    part(southStair,"休息平台支撑柱",Cylinder,Stone,placement({.82f,-2.40f,4.72f},{.34f,1.50f,.34f}));
    beam(southStair,"休息平台端头扶手",{-1.18f,-.84f,5.30f},{1.18f,-.84f,5.30f},.06f,.06f,WindowDark);
    // 下跑楼梯：折返下至地面（y=-3.07 -> 世界高度 0.11）并接驳地面铺装。
    for (int st=0;st<8;++st) {
        const float u=(st+.5f)/8.f;
        box(southStair,"下跑石阶",{.62f,-1.55f-1.52f*u-.06f,4.15f-2.80f*u},{1.14f,.14f,.38f},Stone);
    }
    beam(southStair,"下跑楼梯斜梁",{.62f,-1.68f,4.15f},{.62f,-3.14f,1.35f},1.12f,.22f,Concrete);
    beam(southStair,"下跑扶手外侧",{1.18f,-.82f,4.15f},{1.18f,-2.32f,1.35f},.06f,.06f,WindowDark);
    beam(southStair,"下跑扶手内侧",{.06f,-.82f,4.15f},{.06f,-2.32f,1.35f},.06f,.06f,WindowDark);
    box(southStair,"楼梯底部落地石坪",{.62f,-3.12f,.55f},{1.85f,.10f,1.65f},Paving,false);

    const Vec3 span=deck[6]-deck[5];
    const Vec3 spanSide=normalize({span.z,0,-span.x});
    for (float side : {-1.f,1.f}) {
        const Vec3 a=deck[5]+spanSide*(.86f*side), b=deck[6]+spanSide*(.86f*side);
        beam(elevated,"跨中钢箱梁下弦",a-Vec3{0,.52f,0},b-Vec3{0,.52f,0},.13f,.16f,Metal);
        for (int bay=0;bay<8;++bay) {
            const float y0=bay%2==0 ? .24f : .51f;
            const float y1=bay%2==0 ? .51f : .24f;
            const Vec3 p=a+span*(bay/8.f)-Vec3{0,y0,0};
            const Vec3 q=a+span*((bay+1)/8.f)-Vec3{0,y1,0};
            beam(elevated,"跨中钢桁腹斜杆",p,q,.098f,.109f,Metal);
        }
    }
    const Vec3 center=(deck[5]+deck[6])*.5f;
    const Vec3 across=normalize(edges[5-firstRamp]);
    const Vec3 sign=center+across*1.13f+Vec3{0,.58f,0};
    const float signYaw=std::atan2(across.x,across.z);
    part(elevated,"周南桥标牌底",Cube,WindowDark,placement(sign,{1.66f,.35f,.056f},signYaw),false);
    part(elevated,"新天桥标牌",GroundQuad,SignNewBridge,
         signPose(sign+across*.031f,1.61f,.31f,signYaw),false);
}

void Scene::composeSoftSports() {
    // 停止播放时由场景保留当前时间，因此姿势停留在当前帧。
    const float beat=softClock*2.2f;
    nodes[softActors[0]].local=
        translation({-1.15f+.64f*std::sin(beat),.04f*(1-std::cos(2*beat)),.50f+.38f*std::sin(beat*.5f)}) *
        rotationY(beat*.63f)*rotationZ(.16f*std::sin(beat));

    for (bool tennisMatch : {false,true}) {
        const auto& players=tennisMatch ? tennisPlayers : tablePlayers;
        const auto& torsos=tennisMatch ? tennisTorsos : tableTorsos;
        const auto& shoulders=tennisMatch ? tennisShoulders : tableShoulders;
        const auto& forearms=tennisMatch ? tennisForearms : tableForearms;
        const auto& rackets=tennisMatch ? tennisRackets : tableRackets;
        const auto& thighs=tennisMatch ? tennisThighs : tableThighs;
        const auto& shins=tennisMatch ? tennisShins : tableShins;
        const auto& contacts=tennisMatch ? tennisContacts : rallyContacts;
        const Vec3 center=tennisMatch ? tennisCourt : rallyTable;
        const float hitInterval=tennisMatch ? tennisHitInterval : rallyHitInterval;
        const float fullRally=2*hitInterval;
        const float matchTime=std::fmod(softClock,fullRally);
        const float stepBeat=2*pi*matchTime/fullRally;
        const float figureScale=tennisMatch ? tennisPlayerScale : 1.f;
        const float gripLength=tennisMatch ? tennisGripOffset : .146f;
        const float impactGap=tennisMatch ? .04f/figureScale : racketContactGap;
        nodes[softActors[tennisMatch ? 2 : 1]].local=translation(rallyBall(matchTime,tennisMatch));
        for (int i=0;i<2;++i) {
            const float side=i==0 ? -1.f : 1.f;
            const float hitTime=std::remainder(matchTime-i*hitInterval,fullRally);
            const float timing=std::exp(-(tennisMatch ? 10.f : 14.f)*hitTime*hitTime);
            const float sweep=std::sin((tennisMatch ? 4.55f : 5.f)*hitTime)*timing;
            const float loadedTime=hitTime+.15f;
            const float load=std::exp(-20.f*loadedTime*loadedTime);
            const float lateralTravel=tennisMatch ? .19f : .070f;
            const float endPosition=tennisMatch ? 4.40f : 2.26f;
            const Vec3 position{center.x+side*(endPosition-.065f*timing),0,
                center.z-side*.49f+lateralTravel*std::sin(stepBeat+side)};
            const Mat4 player=translation(position)*rotationY(-side*pi*.5f);
            nodes[players[i]].local=player*scaling({figureScale,figureScale,figureScale});
            const float reachUp=tennisMatch && i==0 ? .037f*timing : 0.f;
            const Vec3 hips{-.041f*sweep,.786f-.091f*load+reachUp,-.031f-.041f*load};
            const float torsoTurn=tennisMatch ? .64f : .38f;
            const Mat4 torso=translation(hips)*rotationY(-torsoTurn*sweep)*rotationX(.21f+.13f*load);
            nodes[torsos[i]].local=torso;

            const float racketSweep=tennisMatch ? .64f : .44f;
            const float swingRoll=tennisMatch ? .58f : .37f;
            const float swingHeight=tennisMatch ? .23f : .169f;
            const Mat4 racketAxes=rotationY(-racketSweep*sweep)*rotationX(.23f*sweep)*rotationZ(.09f+swingRoll*sweep);
            const Vec3 contact=localPoint(player,contacts[i])/figureScale;
            Vec3 racketCenter=contact+Vec3{-.29f*sweep,swingHeight*sweep+.079f*(1-timing),.199f*sweep-.218f*(1-timing)}
                -transformPoint(racketAxes,{0,0,impactGap});
            const Vec3 gripOffset=transformPoint(racketAxes,{0,-gripLength,0});
            const Vec3 shoulder=transformPoint(torso,{.198f,.417f,.017f});
            Vec3 wrist=racketCenter+gripOffset;
            constexpr float upperArm=.286f,forearm=.255f;
            const Vec3 reach=wrist-shoulder;
            const float reachLength=length(reach);
            if (reachLength>upperArm+forearm-.007f) {
                wrist=shoulder+reach*((upperArm+forearm-.007f)/reachLength);
                racketCenter=wrist-gripOffset;
            }
            const Vec3 elbow=bentJoint(shoulder,wrist,upperArm,forearm,{1,-.51f,-.23f});
            nodes[shoulders[i]].local=limbPose(shoulder,elbow);
            nodes[forearms[i]].local=limbPose(elbow,wrist);
            nodes[rackets[i]].local=translation(racketCenter)*racketAxes;

            for (int leg=0;leg<2;++leg) {
                const float stanceSide=leg==0 ? -1.f : 1.f;
                const Vec3 hip=hips+Vec3{stanceSide*.092f,-.027f,0};
                const Vec3 planted=ankle(leg);
                Vec3 foot=planted;
                if (tennisMatch) {
                    const float step=2*stepBeat+leg*pi-side*.53f;
                    const float lift=.073f*std::max(0.f,std::sin(step))*(1-.75f*timing);
                    foot=planted+Vec3{.102f*std::cos(step),lift,.047f*std::sin(step)};
                    nodes[tennisFeet[i][leg]].local=translation(foot-planted);
                }
                const Vec3 knee=bentJoint(hip,foot,.379f,.387f,{stanceSide*.23f,0,1});
                nodes[thighs[i][leg]].local=limbPose(hip,knee);
                nodes[shins[i][leg]].local=limbPose(knee,foot);
            }
        }
    }
}

} // namespace campus
