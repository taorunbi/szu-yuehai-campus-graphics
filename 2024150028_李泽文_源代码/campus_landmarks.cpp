#include "scene.hpp"
#include "architecture_layout.hpp"

namespace campus {
namespace {

float towards(Vec3 a,Vec3 b) { return std::atan2(b.x-a.x,b.z-a.z); }

} // namespace

void Scene::buildLibraryLobby(int library) {
    // 依据北馆二层平面图，正门左侧为流通咨询厅，右侧为电子阅览室。
    // 中空位置单独留洞，侧部楼梯落向下层。
    const int lobby=group("汇典楼二层入口、咨询与阅览",library);
    box(lobby,"大厅入口石地",{0,1.48f,3.59f},{8.16f,.16f,3.94f},Stone);
    box(lobby,"过中庭后的大厅地面",{0,1.48f,-2.14f},{8.16f,.16f,2.36f},Stone);
    box(lobby,"流通咨询侧地坪",{-2.555f,1.48f,.33f},{3.05f,.16f,2.58f},Stone);
    box(lobby,"电子阅览侧地坪",{2.67f,1.48f,.33f},{2.82f,.16f,2.58f},Stone);
    box(lobby,"门口踏条",{0,1.525f,5.46f},{3.31f,.077f,.23f},Paving);
    box(lobby,"中庭下层铺地",{.12f,.245f,.32f},{2.46f,.13f,2.74f},Paving);
    for(int step=0;step<8;++step) {
        const float top=1.55f-.15f*step;
        box(lobby,"中空侧楼梯",{.78f,(top+.28f)*.5f,1.48f-.295f*step},{.66f,top-.28f,.32f},Stone);
    }
    beam(lobby,"楼梯斜扶手",{.39f,2.13f,1.67f},{.39f,1.08f,-.79f},.052f,.057f,Metal);
    beam(lobby,"中庭正侧扶栏",{-1.04f,2.02f,1.62f},{.37f,2.02f,1.62f},.055f,.072f,Metal);
    beam(lobby,"中庭西侧扶栏",{-1.04f,2.02f,1.62f},{-1.04f,2.02f,-.96f},.053f,.072f,Metal);
    box(lobby,"中空前侧钢化玻璃",{-.335f,1.813f,1.62f},{1.39f,.40f,.036f},LobbyGlass,false);
    for(float z : {-.94f,.32f,1.60f})
        box(lobby,"中庭扶栏立柱",{-1.04f,1.804f,z},{.052f,.49f,.061f},Metal);

    const int information=group("流通与咨询厅",lobby);
    part(information,"圆形咨询台木饰面",Cylinder,CourtWood,placement({-1.77f,1.94f,.62f},{1.78f,.75f,1.46f}));
    part(information,"环形咨询台白色台沿",Cylinder,Plaster,placement({-1.77f,2.316f,.62f},{1.86f,.09f,1.53f}));
    for(float x : {-2.24f,-1.39f}) {
        box(information,"服务台终端立座",{x,2.413f,.60f},{.22f,.15f,.19f},Metal);
        box(information,"服务台终端",{x,2.555f,.60f},{.32f,.21f,.040f},WindowDark);
    }
    box(information,"咨询厅导视底板",{-1.34f,3.125f,1.23f},{1.31f,.29f,.10f},BaseStone);
    part(information,"咨询厅导视牌",GroundQuad,SignCirculation,signPose({-1.34f,3.125f,1.288f},1.28f,.24f),false);
    for(float x : {-1.90f,-1.38f}) {
        box(information,"闸机机身",{x,1.83f,3.42f},{.20f,.53f,.47f},Metal);
        box(information,"读卡面",{x,2.096f,3.52f},{.152f,.028f,.156f},WindowDark);
        box(information,"读卡指示灯",{x,2.114f,3.58f},{.073f,.012f,.026f},CourtGreen,false);
    }

    const int reading=group("电子阅览室",lobby);
    box(reading,"电子阅览室导视底板",{1.39f,3.125f,1.13f},{1.35f,.29f,.10f},BaseStone);
    part(reading,"电子阅览室导视",GroundQuad,SignElectronic,signPose({1.39f,3.125f,1.188f},1.30f,.24f),false);
    for(float z : {1.43f,.04f,-1.39f}) {
        box(reading,"电子阅览桌",{2.76f,2.08f,z},{2.10f,.105f,.49f},CourtWood);
        for(float x : {1.78f,3.74f})
            box(reading,"桌腿",{x,1.81f,z},{.075f,.49f,.38f},Metal);
        for(float x : {2.22f,3.22f}) {
            box(reading,"显示器底座",{x,2.17f,z},{.21f,.081f,.16f},Metal);
            box(reading,"显示器外壳",{x,2.334f,z-.055f},{.39f,.24f,.056f},WindowDark);
            box(reading,"浅蓝显示界面",{x,2.334f,z-.020f},{.33f,.181f,.009f},WindowPale,false);
            box(reading,"阅览座面",{x,1.871f,z+.43f},{.31f,.072f,.33f},Purple);
            box(reading,"阅览椅背",{x,2.046f,z+.58f},{.31f,.33f,.079f},Purple);
        }
    }
    for(float z : {-2.25f,-.65f,1.02f,2.65f,4.07f})
        for(float x : {-2.04f,0.f,2.04f})
            box(lobby,"门厅条形灯",{x,3.477f,z},{.97f,.046f,.24f},Light,false);
    box(lobby,"后厅木色墙裙",{0,1.908f,-3.30f},{7.97f,.68f,.12f},CourtWood);
    box(lobby,"后厅浅暖墙面",{0,2.85f,-3.30f},{7.97f,1.25f,.12f},Plaster);
}

void Scene::buildNorth() {
    using namespace plan;
    const int north=group("粤海校区北区",root);
    const Vec3 oldPos=at(northLibrary);
    const float axis=towards(oldPos,at(tianren));
    const Mat4 libraryPose=translation(oldPos)*rotationY(axis);
    const int library=group("汇典楼 北馆",north,libraryPose);
    lobbyLightPos=transformPoint(libraryPose,{0,3.35f,1.73f});
    const int publicFloor=group("架空入口和连桥",library);
    box(publicFloor,"浅石台基",{0,.14f,-.20f},{16.8f,.24f,9.6f},Stone);
    box(publicFloor,"二层入口平台",{0,1.34f,3.10f},{16.44f,.28f,6.26f},Concrete);
    box(publicFloor,"架空层内墙",{0,.73f,-.25f},{13.9f,1.19f,6.55f},WindowDark);
    for(float x : {-7.f,-4.5f,-2.f,2.f,4.5f,7.f})
        box(publicFloor,"浅色架空柱",{x,.78f,3.9f},{.46f,1.38f,.48f},Stone);
    for(int i=0;i<8;++i) {
        const float step=.14f+.155f*i;
        box(publicFloor,"二层主楼梯",{0,step*.5f,8.30f-i*.34f},{6.85f,step,.37f},Stone);
    }
    box(publicFloor,"中央入口门楣",{0,3.56f,5.16f},{8.05f,.21f,.78f},Concrete);
    // 数字展项安装在架空入口平台上，成对门扇只沿门框局部 X 轴滑移。
    const int doorway=group("北馆数字滑门",library,translation(libraryDoor));
    box(doorway,"连续滑门上轨",{0,1.005f,0},{6.84f,.105f,.20f},Metal);
    box(doorway,"连续滑门下轨",{0,-.956f,0},{6.84f,.055f,.19f},Metal);
    for(int i=0;i<2;++i) {
        const float side=i==0 ? -1.f : 1.f;
        box(doorway,"外侧门框",{side*3.37f,.023f,0},{.105f,1.95f,.20f},Metal);
        box(doorway,"固定侧玻璃",{side*2.46f,.024f,-.13f},{1.66f,1.89f,.042f},LobbyGlass,false);
        box(doorway,"侧玻璃窄框",{side*1.66f,.024f,-.13f},{.063f,1.92f,.14f},Metal);
        doors[i]=group("可滑行门扇",doorway,identity(),true);
        for(float edge : {-1.f,1.f}) {
            box(doors[i],"门扇纵框",{edge*.779f,.025f,0},{.052f,1.91f,.092f},Metal);
            box(doors[i],"门扇横框",{0,.026f+edge*.935f,0},{libraryDoorLeafWidth,.056f,.092f},Metal);
        }
        box(doors[i],"可透视玻璃门扇",{0,.026f,0},{1.51f,1.82f,.050f},LobbyGlass,false);
        box(doors[i],"门扇防撞腰带",{0,-.022f,.031f},{1.54f,.057f,.015f},Concrete,false);
        box(doors[i],"门扇竖把手",{-side*.59f,.06f,.09f},{.055f,.32f,.047f},Brass);
    }
    for(float side : {-1.f,1.f}) {
        for(int i=0;i<9;++i)
            box(publicFloor,"侧阶",{side*(7.95f-.34f*i),.07f+i*.071f,5.1f},{.40f,.15f+i*.141f,1.23f},Concrete);
        box(publicFloor,"悬空廊桥",{side*9.43f,1.37f,2.71f},{3.00f,.20f,1.57f},Concrete);
        box(publicFloor,"廊桥栏板",{side*9.43f,1.76f,3.47f},{3.02f,.43f,.064f},Plaster);
    }

    // 拆分上部与二层两翼，中央保留从入口到二层大厅的真实开敞空间。
    const int volume=group("白色方盒与竖向窗带",library);
    box(volume,"三楼以上开窗主体",{0,4.983f,0},{15.77f,2.905f,9.20f},WindowDark);
    for(float side : {-1.f,1.f}) {
        box(volume,"二层门厅侧翼",{side*5.98f,2.543f,0},{3.81f,1.975f,9.20f},WindowDark);
        box(volume,"门厅与立面间侧墙",{side*3.93f,2.54f,4.87f},{.27f,1.99f,1.31f},Plaster);
    }
    box(volume,"临内廊的二层背墙",{0,2.543f,-3.96f},{8.15f,1.975f,1.28f},WindowDark);
    buildLibraryLobby(library);
    for(float side : {-1.f,1.f}) {
        const float z=side*4.655f;
        for(int i=0;i<14;++i) {
            const float x=(i-6.5f)*1.18f;
            const bool aboveDoor=side>0 && std::abs(x)<3.77f;
            box(volume,"高起白墙竖肋",{x,aboveDoor ? 4.995f : 4.043f,z},
                {.71f,aboveDoor ? 2.99f : 4.90f,.31f},Plaster);
        }
        for(int row=0;row<4;++row) {
            const float y=2.35f+row*1.11f;
            if(side>0 && y<3.53f) {
                for(float edge : {-1.f,1.f})
                    box(volume,"二层两翼窗间横带",{edge*5.98f,y,z},{3.73f,.078f,.15f},Concrete,false);
            } else box(volume,"窗间横带",{0,y,z},{15.70f,.078f,.15f},Concrete,false);
        }
        for(int j=0;j<9;++j)
            box(volume,"侧立面竖肋",{side*7.92f,4.05f,(j-4)*1.11f},{.26f,4.86f,.65f},Plaster);
        box(volume,"屋面边界",{0,6.60f,side*4.59f},{16.10f,.39f,.18f},Concrete);
        box(volume,"屋面侧边",{side*7.98f,6.60f,0},{.17f,.39f,9.23f},Concrete);
    }
    box(volume,"浅色平屋面",{0,6.51f,0},{16.1f,.175f,9.32f},RoofStone);
    box(volume,"中央屋面设备层",{0,7.083f,-.31f},{8.14f,.96f,4.63f},Plaster);
    box(volume,"屋面设备顶板",{0,7.61f,-.31f},{8.31f,.10f,4.82f},RoofStone);
    for(int i=0;i<9;++i) {
        const float x=(i-4)*.76f;
        box(volume,"屋顶高窗",{x,7.17f,2.01f},{.43f,.21f,.034f},WindowDark,false);
    }
    box(volume,"入口铭牌底板",{0,3.80f,5.49f},{3.72f,.50f,.13f},BaseStone);
    part(volume,"汇典楼入口铭牌",GroundQuad,SignNorth,signPose({0,3.80f,5.559f},3.62f,.46f),false);

    // 以汇元楼、汇紫楼呼应主楼两翼。条窗和架空体量采用参照中的构成。
    const int wings=group("汇元楼与汇紫楼组团",north);
    const auto flank=[&](const char* name,Vec3 place,float turn,float sx,float sz) {
        const int wing=group(name,wings,translation(place)*rotationY(turn));
        box(wing,"方柱下部",{0,.52f,0},{sx*.86f,1.04f,sz*.79f},Concrete);
        box(wing,"长条窗底色",{0,2.79f,0},{sx,3.82f,sz},WindowDark);
        for(int i=0;i<5;++i)
            box(wing,"横向白色窗间板",{0,1.12f+i*.88f,0},{sx+.13f,.37f,sz+.18f},Plaster);
        for(float x : {-sx*.45f,sx*.30f})
            box(wing,"实墙端部",{x,2.83f,sz*.506f},{sx*.086f,3.76f,.24f},Plaster);
        box(wing,"屋顶",{0,4.77f,0},{sx+.15f,.15f,sz+.17f},RoofStone);
    };
    // 适度精修北区核心组团横向尺度（约 0.85×），与扩大后的天人广场共同营造真实疏朗感。
    flank("汇元楼",at(administration),radians(17),4.65f,13.8f);
    flank("汇紫楼 A 座",at(teaching),radians(12),4.25f,8.2f);
    flank("汇紫楼 B 座",at({1197,1456}),radians(12),4.00f,6.7f);
    flank("汇紫楼 C 座",at({1141,1387}),radians(12),3.90f,6.1f);

    const Vec3 freshPos=at(southLibrary);
    // 南馆是粤海北区的另一座馆舍。模型按锚点朝向天人广场。
    const int fresh=group("汇智楼 南馆",north,translation(freshPos)*rotationY(towards(freshPos,at(tianren))));
    box(fresh,"公共底座",{0,.34f,-.42f},{20.5f,.65f,6.64f},Concrete);
    for(float x : {-5.5f,5.9f}) {
        const float span=x<0 ? 10.18f : 6.80f;
        const int wing=group("玻璃阅览翼",fresh,translation({x,0,0}));
        box(wing,"玻璃和窗格主体",{0,3.06f,-.25f},{span,4.83f,6.23f},GlassBlue);
        for(int floor=0;floor<6;++floor) {
            const float y=.73f+floor*.91f;
            box(wing,"铝合金楼面横框",{0,y,-.22f},{span+.21f,.097f,6.37f},Plaster);
        }
        const int bars=x<0 ? 17 : 11;
        for(int i=0;i<=bars;++i) {
            const float x1=span*(float(i)/bars-.5f);
            box(wing,"高窗细竖框",{x1,3.1f,2.91f},{.059f,4.70f,.063f},Plaster,false);
        }
        for(float x1 : {-1.f,1.f})
            box(wing,"玻璃翼边缘框",{x1*span*.503f,3.07f,-.24f},{.13f,4.76f,6.34f},Plaster);
        box(wing,"玻璃翼屋顶",{0,5.54f,-.25f},{span+.22f,.21f,6.38f},RoofStone);
        box(wing,"天台平台",{0,5.68f,-.65f},{span*.62f,.11f,2.72f},Stone);
        box(wing,"屋顶电梯间",{0,6.08f,-1.09f},{span*.39f,.73f,1.83f},Plaster);
    }
    box(fresh,"中间平台与屋顶花园",{.86f,3.13f,-1.10f},{5.92f,.26f,5.05f},Stone);
    box(fresh,"屋面平台种植条",{.86f,3.29f,.3f},{2.48f,.14f,.48f},Lawn);
    box(fresh,"中央主入口玻璃",{.81f,1.77f,2.39f},{5.64f,2.26f,.19f},WindowPale);
    box(fresh,"浅色入口雨棚",{.81f,2.96f,2.58f},{5.92f,.18f,1.77f},Plaster);
    for(int i=0;i<7;++i) {
        const float h=.12f+i*.14f;
        box(fresh,"宽台阶",{.81f,h*.5f,5.46f-i*.30f},{5.52f,h,.339f},Stone);
    }
    part(fresh,"汇智楼铭牌",GroundQuad,SignSouth,signPose({.81f,2.898f,3.473f},3.66f,.47f),false);
    // 装配示例百叶挂在玻璃翼前，每根都有自己的转轴和板片。
    const int briseSoleil=group("汇智楼模型百叶排",fresh,translation({-9.34f,3.17f,3.31f}));
    for(int& slat:slats) {
        slat=group("百叶纵向转轴",briseSoleil,identity(),true);
        box(slat,"浅色旋转百叶",{0,0,0},{.55f,3.83f,.075f},Plaster);
        box(slat,"百叶金属边",{.251f,0,.053f},{.034f,3.84f,.035f},Brass,false);
    }

    const Vec3 techPos=at(techBuilding);
    const int tech=group("汇星楼 科技楼",north,translation(techPos)*rotationY(radians(15)));
    // 航拍可见宽台基、四面深窗洞、浅灰横带及穿过屋顶的中央玻璃塔。
    box(tech,"科技楼石质台基",{0,.27f,0},{14.97f,.51f,11.23f},BaseStone);
    box(tech,"架空层上方大平台",{0,.73f,0},{14.48f,.41f,10.67f},RoofStone);
    box(tech,"退后的门厅玻璃",{0,1.19f,0},{8.63f,.73f,7.22f},WindowDark);
    for (float x : {-4.02f,-2.07f,0.f,2.07f,4.02f})
        box(tech,"架空层浅色支柱",{x,1.16f,3.86f},{.24f,.89f,.30f},Plaster);
    for (int step=0;step<5;++step) {
        const float height=.13f+.139f*step;
        box(tech,"台基入口阶梯",{0,height*.5f,6.38f-step*.245f},{5.14f,height,.27f},Stone);
    }

    box(tech,"低区浅色墙芯",{0,4.42f,0},{9.37f,5.72f,8.37f},Concrete);
    for (int row=0;row<10;++row) {
        const float level=1.90f+.553f*row;
        box(tech,"浅灰色楼层横带",{0,level,0},{9.51f,.195f,8.53f},Plaster);
        for (float edge : {-1.f,1.f}) {
            box(tech,"楼层窄横窗",{0,level+.244f,edge*4.196f},{8.93f,.159f,.043f},WindowPale,false);
            box(tech,"侧墙窄横窗",{edge*4.696f,level+.244f,0},{.043f,.159f,7.83f},WindowPale,false);
        }
    }
    for (float edge : {-1.f,1.f}) {
        for (int mullion=-5;mullion<=5;++mullion) {
            const float x=.737f*mullion;
            box(tech,"正侧面竖向窗梃",{x,4.45f,edge*4.235f},{.069f,5.45f,.102f},Concrete,false);
            box(tech,"两翼竖向窗梃",{edge*4.737f,4.45f,x},{.102f,5.45f,.069f},Concrete,false);
        }
    }

    const int projecting=group("科技楼挑出中段",tech);
    box(projecting,"出挑的窗洞基座",{0,7.48f,0},{10.49f,.52f,9.42f},Concrete);
    box(projecting,"大窗洞连续浅檐边",{0,7.75f,0},{10.58f,.135f,9.49f},Plaster);
    for (float x : {-4.36f,4.36f}) {
        for (float z : {-3.84f,3.84f}) {
            box(projecting,"大窗洞转角石柱",{x,8.94f,z},{1.73f,2.37f,1.66f},Plaster);
            box(projecting,"窗洞侧壁内衬",{x*.833f,8.98f,z*.818f},{.223f,2.32f,.86f},Concrete);
        }
    }
    box(projecting,"上部水平窗框体",{0,10.63f,0},{10.54f,1.16f,9.49f},Concrete);
    for (float level : {10.20f,10.62f,11.09f})
        box(projecting,"上部连续浅灰屋沿",{0,level,0},{10.66f,.153f,9.62f},Plaster);
    for (float edge : {-1.f,1.f}) {
        box(projecting,"顶层正面窗带",{0,10.43f,edge*4.756f},{9.89f,.144f,.043f},WindowPale,false);
        box(projecting,"顶层侧面窗带",{edge*5.282f,10.43f,0},{.043f,.144f,8.84f},WindowPale,false);
    }
    box(projecting,"屋顶平板",{0,11.26f,0},{10.26f,.162f,9.21f},RoofStone);

    const int glassTower=group("科技楼中央玻璃塔",tech,translation({-.18f,0,.02f}));
    box(glassTower,"贯穿窗洞并穿出屋顶的玻璃体",{0,11.01f,0},{2.97f,6.42f,3.40f},GlassBlue);
    for (float level : {8.21f,8.91f,9.58f,11.31f,12.08f,12.76f,13.45f,14.17f})
        box(glassTower,"玻璃塔水平钢框",{0,level,0},{3.05f,.074f,3.49f},Metal);
    for (float edge : {-1.f,1.f}) {
        for (float rail : {-1.40f,-.70f,0.f,.70f,1.40f}) {
            box(glassTower,"玻璃塔正面细框",{rail,11.02f,edge*1.727f},{.048f,6.35f,.060f},Metal,false);
            box(glassTower,"玻璃塔侧面细框",{edge*1.507f,11.02f,rail},{.060f,6.35f,.048f},Metal,false);
        }
    }
    box(glassTower,"玻璃塔顶部金属压边",{0,14.26f,0},{3.15f,.12f,3.56f},Metal);
    box(tech,"门厅标志背板",{0,1.46f,4.043f},{1.59f,.272f,.078f},BaseStone);
    part(tech,"汇星楼门厅字牌",GroundQuad,SignTech,signPose({0,1.46f,4.088f},1.48f,.25f),false);

    // 深圳大学档案馆（五层“印章”/“二维码大楼”）：位于汇紫楼北侧、立德路南侧、红榴斋西侧。
    // 正面嵌入粤海早期校园地图浅浮雕与凹入入口，两侧立面以深朱红阴刻凹槽构成“岁月如金”印章篆刻肌理。
    const int archives=group("档案馆 校史馆",north,translation(at(archivesBuilding))*rotationY(archivesYaw));
    constexpr float arcW=5.60f, arcH=4.45f, arcD=3.90f;
    box(archives,"档案馆深灰石质台基",{0,.14f,.18f},{arcW+1.25f,.28f,arcD+1.15f},BaseStone);
    // 入口转角宽大台阶，与实景暗灰步梯呼应。
    for (int step=0;step<4;++step) {
        const float h=.075f*(step+1);
        box(archives,"入口转角石阶",{-1.15f,h*.5f,arcD*.5f+.68f-step*.18f},{3.60f,h,.20f},Stone,false);
    }
    // 印章主体纯白方盒与屋顶平女儿墙，后右角设略退的楼梯/服务核。
    box(archives,"印章主体白墙",{0,arcH*.5f+.24f,0},{arcW-.08f,arcH,arcD-.08f},Plaster);
    box(archives,"平屋面",{0,arcH+.25f,0},{arcW+.06f,.14f,arcD+.06f},RoofStone);
    for (float s : {-1.f,1.f}) {
        box(archives,"屋顶前后女儿墙",{0,arcH+.40f,s*(arcD*.5f-.05f)},{arcW+.06f,.22f,.12f},Plaster);
        box(archives,"屋顶左右女儿墙",{s*(arcW*.5f-.05f),arcH+.40f,0},{.12f,.22f,arcD+.06f},Plaster);
    }
    box(archives,"后侧退进楼梯服务核",{-arcW*.34f,arcH*.46f+.24f,-arcD*.5f-.34f},{1.45f,arcH*.92f,.72f},Concrete);
    box(archives,"正面凹入玻璃门厅",{1.28f,.98f,arcD*.5f-.16f},{1.42f,1.38f,.36f},WindowDark);
    box(archives,"门厅内框与玻璃门",{1.28f,.92f,arcD*.5f-.02f},{1.12f,1.22f,.05f},GlassBlue,false);
    box(archives,"档案馆门牌底板",{1.28f,1.88f,arcD*.5f-.01f},{1.46f,.26f,.06f},BaseStone);
    part(archives,"档案馆入口字牌",GroundQuad,SignArchives,signPose({1.28f,1.88f,arcD*.5f+.032f},1.38f,.23f),false);

    // 正立面左上部：深圳大学早期粤海校园地图白色浮雕纹理（简化道路网、文山湖与楼群浅凸肋）。
    for (int k=0;k<6;++k) {
        const float rx=-2.15f+k*.52f;
        box(archives,"校图竖向浮雕脉络",{rx,2.75f,arcD*.5f-.015f},{.085f,2.65f-(k%2)*.48f,.055f},Concrete,false);
    }
    for (int k=0;k<5;++k) {
        const float ry=1.55f+k*.62f;
        box(archives,"校图横向浮雕脉络",{-.88f+(k%2)*.24f,ry,arcD*.5f-.015f},{2.75f-(k==0 ? .65f : 0.f),.085f,.055f},Concrete,false);
    }
    box(archives,"校图浮雕湖面意象",{-1.62f,2.10f,arcD*.5f-.010f},{.72f,.42f,.045f},Stone,false);
    box(archives,"校图浮雕组团块",{-.35f,3.15f,arcD*.5f-.010f},{.62f,.52f,.055f},Stone,false);

    // 两侧大面积“岁月如金”印章阴刻立面（昵称“二维码大楼”）：
    // 深朱红背板 + 内退暗窗 + 2×2 象限正交白色立体篆刻笔画，实时投射清晰几何阴影。
    for (float side : {-1.f,1.f}) {
        const int sealFace=group("岁月如金篆刻印章立面",archives,
            translation({side*(arcW*.5f-.02f),arcH*.5f+.28f,0})*rotationY(side>0 ? pi*.5f : -pi*.5f));
        constexpr float panelW=3.26f, panelH=3.74f;
        box(sealFace,"朱红印章凹槽底壁",{0,0,-.06f},{panelW,panelH,.10f},SealRed);
        for (int r=-2;r<=2;++r)
            box(sealFace,"篆刻槽内水平暗窗",{0,r*.66f,-.005f},{panelW-.26f,.13f,.035f},WindowDark,false);
        // 印章外白边与“岁/月/如/金”四字正交白墙凸起笔画阵列（7×8 篆刻网格）。
        const char* sealRows[8]={
            "#.###.##",
            "#.#.#..#",
            "###.####",
            "..#.#...",
            "###.####",
            "#...#..#",
            "###.##.#",
            "#.#.##.#"
        };
        constexpr int cols=8, rows=8;
        const float cw=(panelW-.24f)/cols, ch=(panelH-.24f)/rows;
        for (int r=0;r<rows;++r) {
            for (int c=0;c<cols;++c) {
                if (sealRows[r][c]!='#') continue;
                const float x=(c+.5f)*cw-(panelW-.24f)*.5f;
                const float y=(rows-1-r+.5f)*ch-(panelH-.24f)*.5f;
                box(sealFace,"篆刻白色凸起笔画",{x,y,.045f},{cw*.82f,ch*.80f,.145f},Plaster);
            }
        }
        // 中央十字细红槽分割四字，外圈补齐洁白包边框。
        for (float e : {-1.f,1.f}) {
            box(sealFace,"印章外框竖边",{e*(panelW*.5f+.08f),0,.05f},{.18f,panelH+.28f,.16f},Plaster);
            box(sealFace,"印章外框横边",{0,e*(panelH*.5f+.08f),.05f},{panelW+.28f,.18f,.16f},Plaster);
        }
    }
}

void Scene::buildSouth() {
    using namespace plan;
    const int south=group("粤海校区南区 沧海",root);

    // 致艺楼（L7 网红“洞洞楼”）：按官方地图与实景照片校正朝向（沿白石路西南—东北展开），
    // 保留现有双塔孔洞幕墙与展廊灯光展项机制，完善南北弯折翼、底层圆柱架空、二层悬挑白连廊
    // （与召南桥南侧直行支桥无缝衔接）、双层大洞口、内院横条窗与折线室外楼梯。
    const int art=group("致艺楼",south,translation(at(artBuilding))*rotationY(artBuildingYaw));

    // 西侧（白石路侧）还原为一楼深灰石材地面与广场（不与二楼连续），保留一楼展廊灯光展项。
    box(art,"西侧一楼深灰石材地面通道",{1.00f,.06f,2.75f},{15.8f,.12f,2.65f},Road,false);
    box(art,"西侧一楼前庭浅石广场",{1.00f,.04f,1.85f},{16.4f,.08f,4.60f},Stone,false);
    box(art,"内院中央铺装",{0,.08f,-2.15f},{11.8f,.16f,5.00f},Paving,false);
    box(art,"底层退进主裙房",{0,.92f,-.25f},{14.0f,1.82f,4.00f},BaseStone);
    box(art,"三层内向艺术展厅裙房",{-.20f,1.42f,-3.15f},{8.80f,2.82f,2.95f},Plaster);
    box(art,"裙房绿色种植屋面",{-.20f,2.87f,-3.15f},{8.20f,.08f,2.45f},Lawn,false);
    box(art,"内院二层退台裙房",{-.20f,.95f,-1.55f},{7.40f,1.88f,1.65f},Plaster);
    box(art,"内院二层绿植屋面",{-.20f,1.93f,-1.55f},{6.90f,.07f,1.28f},Lawn,false);
    for (int i=-3;i<=3;++i)
        box(art,"裙房水平条窗",{-.20f+i*1.12f,1.95f,-1.66f},{.80f,.52f,.05f},GlassBlue,false);

    // 致艺楼二层真实连廊（与召南桥南侧露天段连续，y=2.18）：
    // 1) 沿南侧平行直行 → 东南转角 90° 向北转弯（露天段由 buildBridge 连续构造）；
    // 2) 转弯向北走几步（x: 8.6 -> 5.6）保持露天，随后进入致艺楼上部悬挑翼（y=4.02..8.20）下方受建筑与暖木吊顶遮蔽。
    box(art,"转弯后遮蔽段二层底板",{3.15f,2.06f,-5.40f},{5.05f,.24f,2.75f},Plaster);
    box(art,"遮蔽段深灰石砖走道",{3.15f,2.20f,-5.40f},{4.85f,.03f,2.42f},Road,false);
    // 教学场景净空校正：石面顶 2.215，吊顶底 4.410，留出人物与行走摆动余量。
    box(art,"遮蔽段上部暖木吊顶",{3.05f,4.45f,-5.40f},{4.65f,.08f,2.62f},CourtWood,false);
    for (float px : {5.2f,3.4f,1.6f}) {
        part(art,"二层连廊外侧圆柱",Cylinder,Plaster,placement({px,1.00f,-6.50f},{.32f,1.98f,.32f}));
        part(art,"二层连廊内侧圆柱",Cylinder,Plaster,placement({px,1.00f,-4.30f},{.32f,1.98f,.32f}));
    }
    // 转角露天处直下草坪的白色斜墙室外大梯（顶部紧接转角平台 x=9.98，向外逐级下至草地）。
    for (int st=0;st<8;++st) {
        const float h=.26f*(8-st);
        box(art,"南东转角室外大梯",{10.06f+st*.24f,h*.5f,-5.40f},{.26f,h,1.25f},Plaster);
    }
    beam(art,"室外大梯白色实墙侧栏",{9.96f,2.40f,-4.72f},{11.88f,.44f,-4.72f},.14f,.56f,Plaster);
    beam(art,"室外大梯外侧白墙栏板",{9.96f,2.40f,-6.08f},{11.88f,.44f,-6.08f},.14f,.56f,Plaster);

    // 复用并细化孔洞立面生成逻辑：纯白外墙 + 错落方洞 + 偶发双层大洞口（内嵌暖木顶板）
    // + 内院侧横条窗 + 屋顶竖向百叶女儿墙。
    const auto buildHoleWing=[&](const char* name,Vec3 offset,float yaw,float width,float depth,
                                 float bottom,float top,int colsFront,int colsSide,int rows,
                                 int seedBase,bool courtyardBackStrip) {
        const int tower=group(name,art,translation(offset)*rotationY(yaw));
        box(tower,"带窗墙芯",{0,(top+bottom)*.5f,0},{width-.28f,top-bottom,depth-.28f},WindowDark);
        box(tower,"平屋面",{0,top-.02f,0},{width+.08f,.22f,depth+.08f},RoofStone);
        // 屋顶连续白色竖向格栅女儿墙（遮挡设备层，实景航拍标志特征）。
        for (float e : {-1.f,1.f}) {
            box(tower,"屋顶格栅檐梁",{0,top+.46f,e*(depth*.5f+.02f)},{width+.10f,.09f,.09f},Plaster);
            box(tower,"屋顶侧格栅檐梁",{e*(width*.5f+.02f),top+.46f,0},{.09f,.09f,depth+.10f},Plaster);
            for (int b=-colsFront/2;b<=colsFront/2;++b)
                box(tower,"屋顶竖向百叶肋",{b*(width/std::max(1,colsFront)),top+.24f,e*(depth*.5f+.02f)},
                    {.07f,.40f,.08f},Plaster,false);
        }
        box(tower,"屋面隐蔽设备间",{.35f,top+.26f,-.20f},{width*.34f,.46f,depth*.48f},Concrete);

        for (int face=0;face<4;++face) {
            const float angle=face*pi*.5f;
            const bool front=face%2==0;
            const float span=front ? width : depth;
            const float outside=(front ? depth : width)*.5f;
            const int wall=group("孔洞墙面",tower,rotationY(angle)*translation({0,0,outside}));
            // 内院侧立面按实景改为简洁白色窗间墙 + 连续深框横条窗。
            if (courtyardBackStrip && face==2) {
                for (int r=0;r<=rows;++r) {
                    const float y=bottom+r*(top-bottom)/rows;
                    box(wall,"内院白色窗间横带",{0,y,0},{span+.04f,.24f,.22f},Plaster);
                }
                for (int c=0;c<=colsFront;++c) {
                    const float x=c*(span/colsFront)-span*.5f;
                    box(wall,"内院竖向窗梃",{x,(top+bottom)*.5f,-.04f},{.09f,top-bottom,.16f},Plaster,false);
                }
                continue;
            }
            const int columns=front ? colsFront : colsSide;
            const float cellX=span/columns, cellY=(top-bottom)/rows;
            for (int row=0;row<rows;++row) {
                const int floor=group("立面层段",wall);
                for (int col=0;col<columns;++col) {
                    const float x=(col+.5f)*cellX-span*.5f, y=bottom+(row+.5f)*cellY;
                    const int seed=(row*19+col*13+face*7+seedBase+97)%23;
                    // 实景约 1/11 位置为大尺寸方洞/双层观景方洞，其余为错落中小方洞。
                    const bool bigHole=(seed==1 || seed==11) && row>0 && row<rows-1 && col>0 && col<columns-1;
                    const float w=cellX*(bigHole ? .74f : seed<5 ? .54f : seed<12 ? .40f : .26f);
                    const float h=cellY*(bigHole ? .76f : seed<5 ? .54f : seed<12 ? .42f : .28f);
                    const float lx=(cellX-w)*.5f, ly=(cellY-h)*.5f;
                    const float wallDepth=bigHole ? .34f : .26f;
                    box(floor,"孔洞左壁",{x-(w+lx)*.5f,y,0},{lx+.004f,cellY+.003f,wallDepth},Plaster);
                    box(floor,"孔洞右壁",{x+(w+lx)*.5f,y,0},{lx+.004f,cellY+.003f,wallDepth},Plaster);
                    box(floor,"孔洞上壁",{x,y+(h+ly)*.5f,0},{w+.004f,ly+.004f,wallDepth},Plaster);
                    box(floor,"孔洞下壁",{x,y-(h+ly)*.5f,0},{w+.004f,ly+.004f,wallDepth},Plaster);
                    if (bigHole)
                        box(floor,"大洞口暖木内顶",{x,y+h*.5f-.02f,-.04f},{w,.035f,.24f},CourtWood,false);
                    box(floor,"后退的深色窗面",{x,y,-.115f},{w+.02f,h+.02f,.032f},
                        seed%5==0 ? WindowPale : WindowDark,false);
                }
            }
        }
    };

    // 南西折角翼（近召南桥与桑田广场）：沿白石路主翼 + 约 90° 转向东南的折翼 + 架空挑出于二层连廊上方的遮蔽孔洞翼。
    buildHoleWing("致艺楼西南主翼",{3.75f,0,.15f},0.f,6.10f,3.05f,2.10f,9.10f,9,5,8,11,true);
    buildHoleWing("致艺楼西南东南折翼",{5.55f,0,-2.55f},radians(-5.f),2.80f,3.75f,2.10f,8.20f,5,5,7,31,false);
    // 二层连廊向北转弯走几步后即穿入此上部挑出孔洞体量下方（y=4.02..8.20），形成真实的建筑遮蔽效果。
    buildHoleWing("致艺楼二层连廊上方挑出遮蔽翼",{3.05f,0,-5.40f},0.f,4.75f,2.75f,4.51f,8.20f,7,4,5,41,false);
    // 北东弯折翼（近南区餐厅与致真楼）：沿白石路主翼 + 东北端钝角东折翼，形成官方图大 C/双折翼合围。
    buildHoleWing("致艺楼东北主翼",{-3.85f,0,.15f},0.f,6.30f,3.05f,2.10f,9.80f,9,5,9,53,true);
    buildHoleWing("致艺楼东北钝角折翼",{-6.05f,0,-2.45f},radians(18.f),2.85f,3.95f,2.10f,8.90f,5,5,8,79,false);

    // 两翼之间的窄缝空中玻璃连廊 + 实景标志性中庭白色折线室外楼梯塔。
    box(art,"两翼高层玻璃连桥",{-.05f,4.25f,-.35f},{1.85f,1.25f,1.75f},GlassBlue);
    box(art,"连桥白色上下檐线",{-.05f,4.92f,-.35f},{1.95f,.16f,1.86f},Plaster);
    box(art,"连桥白色底板",{-.05f,3.58f,-.35f},{1.95f,.16f,1.86f},Plaster);
    const int zigStair=group("中庭白色折线楼梯塔",art,translation({2.35f,0,-2.25f}));
    for (int f=0;f<4;++f) {
        const float y0=2.15f+f*1.32f;
        box(zigStair,"折线楼梯平台",{0,y0,0},{1.55f,.16f,1.15f},Plaster);
        beam(zigStair,"折线室外斜梯段",{-.62f,y0+.06f,.36f},{.62f,y0+.70f,.36f},.38f,.14f,Plaster);
        beam(zigStair,"折线室外回梯段",{.62f,y0+.70f,-.36f},{-.62f,y0+1.32f,-.36f},.38f,.14f,Plaster);
        box(zigStair,"楼梯白墙扶栏",{0,y0+.42f,.56f},{1.55f,.62f,.09f},Plaster);
    }

    // 展廊灯光展项位于沿白石路西北入口立面二层以下中段，与 F 键交互完全兼容。
    const int alcove=group("展廊灯光展项",art,translation({-.05f,1.08f,1.88f}));
    box(alcove,"深色展廊门框",{0,0,0},{4.50f,1.54f,.13f},WindowDark);
    for(int i=-1;i<=1;++i) {
        box(alcove,"展廊玻璃与灯罩",{i*1.42f,0,.082f},{1.28f,1.40f,.065f},GalleryLight,false);
        box(alcove,"展廊灯带",{i*1.42f,.67f,.14f},{1.20f,.062f,.055f},GalleryLight,false);
    }
    galleryLightPos=transformPoint(translation(at(artBuilding))*rotationY(artBuildingYaw),{-.05f,1.35f,2.95f});
    part(art,"致艺楼入口字标",GroundQuad,SignArt,signPose({-.05f,2.08f,2.04f},4.10f,.58f),false);

    // 致理楼 L1（A座）、L2（B座）、L3（C座）教学组团：按官方矢量图校正咬合布局。
    // L3 沿东南边界呈钝角折翼；L2 为嵌套在 L3 西北内院中的低层钩形 U/C 翼；L1 位于西南角并经连廊与 L3/L2 衔接。
    const int science=group("致理楼 L1–L3 教学组团",south);
    const auto scienceSection=[&](int parent,const char* label,Vec3 offset,float turn,
                                   float width,float depth,int stories,float levelHeight) {
        const int volume=group(label,parent,translation(offset)*rotationY(turn));
        constexpr float deck=1.23f;
        const float top=deck+stories*levelHeight;
        box(volume,"理工楼首层台基",{0,.11f,0},{width+.18f,.20f,depth+.16f},Concrete);
        box(volume,"首层退进的门厅",{0,.66f,0},{width-.75f,1.05f,depth-.65f},WindowDark);
        box(volume,"连续架空入口平台",{0,1.14f,.15f},{width+.20f,.20f,depth+.48f},Plaster);
        box(volume,"教学塔浅色墙芯",{0,(deck+top-.46f)*.5f,0},
            {width-.19f,top-deck-.46f,depth-.28f},Plaster);
        for (float face : {-1.f,1.f}) {
            for (int i=-4;i<=4;++i) {
                const float x=i*width*.101f;
                box(volume,"首层架空格架柱",{x,.62f,face*depth*.461f},{.12f,1.01f,.16f},Concrete);
            }
            const float z=face*depth*.5f;
            for (int row=0;row<stories-1;++row) {
                const float height=deck+row*levelHeight;
                box(volume,"教学层连续白色水平框",{0,height+.058f,z},
                    {width,.108f,.218f},Plaster);
                for (int bay=-4;bay<=4;++bay) {
                    const float x=bay*width*.098f;
                    box(volume,"理工楼后退窗格",{x,height+levelHeight*.56f,z-face*.126f},
                        {width*.067f,levelHeight*.50f,.076f},bay%3==0 ? GlassBlue : WindowDark,false);
                }
            }
            for (int bay=-5;bay<=5;++bay) {
                const float x=bay*width*.091f;
                box(volume,"屋缘连续竖向细格栅",{x,(deck+top)*.5f,z},
                    {.064f,top-deck,.216f},Plaster);
            }
            box(volume,"屋顶通高格栅的下沿",{0,top-.49f,z},{width,.091f,.214f},Plaster);
            box(volume,"窗格尽端的深色山墙",{face*(width*.5f-.064f),(deck+top-.12f)*.5f,0},
                {.20f,top-deck-.12f,depth+.043f},Metal);
        }
        box(volume,"屋顶细薄白色横框",{0,top+.022f,0},{width+.13f,.131f,depth+.135f},Plaster);
        box(volume,"透明高窗后的设备间",{width*.12f,top-.143f,.10f},
            {width*.33f,.44f,depth*.46f},WindowPale);
    };

    // L1（A座）：西南角 17 层长条塔楼，长轴沿西南—东北方向，与高新南九道和 L3 南翼呼应。
    const int l1=group("致理楼 L1",science,translation(at(scienceL1))*rotationY(radians(36)));
    scienceSection(l1,"十七层理工教学塔",{0,0,0},0.f,7.20f,3.25f,17,.520f);
    box(l1,"L1 西北面连入二层的浅檐",{0,1.36f,-2.05f},{4.25f,.192f,1.08f},Plaster);
    part(l1,"L1 楼宇标识",GroundQuad,SignScienceL1,signPose({0,1.39f,-2.61f},1.68f,.21f,pi),false);

    // L2（B座）：嵌套在 L3 与 L1 西北内院中的低层钩形 C/U 翼，朝东南开口，面向致艺楼与桑田广场。
    const int l2=group("致理楼 L2",science,translation(at(scienceL2))*rotationY(radians(28)));
    box(l2,"L2 西北主翼",{-.20f,2.45f,-1.45f},{6.60f,2.38f,2.30f},Plaster);
    box(l2,"L2 西南折翼",{-2.38f,2.40f,.70f},{2.25f,2.28f,3.95f},Plaster);
    box(l2,"L2 南侧内钩短翼",{-.75f,2.28f,2.15f},{2.90f,2.04f,1.65f},Plaster);
    box(l2,"L2 白色挑出台板",{-.20f,1.13f,-1.45f},{6.95f,.26f,2.68f},Plaster);
    box(l2,"L2 白色内庭台板",{-2.38f,1.13f,.75f},{2.52f,.26f,4.15f},Plaster);
    box(l2,"L2 首层退进门厅",{.35f,.39f,-1.65f},{4.50f,.72f,1.25f},WindowDark);
    box(l2,"L2 架空二层玻璃带",{-.20f,.88f,-1.52f},{5.90f,.28f,1.05f},GlassBlue);
    for (float x : {-2.85f,-1.75f,-.65f,.55f,1.65f,2.75f})
        box(l2,"L2 首层架空柱",{x,.58f,-.36f},{.18f,1.08f,.20f},Concrete);
    for (float z : {.35f,1.45f,2.45f})
        box(l2,"L2 折翼架空柱",{-1.42f,.58f,z},{.18f,1.08f,.20f},Concrete);
    for (float facingSide : {-1.f,1.f}) {
        const float z=-1.45f+facingSide*1.165f;
        for (int row=0;row<5;++row) {
            const float level=1.52f+row*.445f;
            box(l2,"L2 窗台水平细线",{-.20f,level-.14f,z},{6.32f,.048f,.072f},Concrete,false);
            for (int bay=-3;bay<=3;++bay) {
                const float width=(bay+row)%3==0 ? .22f : .48f;
                const float x=-.20f+bay*.82f+.06f*(row%2);
                box(l2,"L2 深色建筑窗",{x,level,z},{width,.23f,.032f},WindowDark,false);
            }
        }
    }
    for (float z : {-.55f,.18f,.92f,1.66f})
        box(l2,"L2 折翼内院玻璃窗",{-1.24f,2.62f,z},{.032f,.42f,.36f},GlassBlue,false);
    box(l2,"L2 屋面设备间",{1.45f,3.74f,-1.45f},{1.95f,.48f,1.25f},RoofStone);
    box(l2,"L2 西侧入口标志背墙",{-.20f,1.19f,-2.79f},{1.95f,.30f,.08f},BaseStone);
    part(l2,"L2 楼宇标识",GroundQuad,SignScienceL2,signPose({-.20f,1.19f,-2.84f},1.68f,.23f,pi),false);

    // L3（C座）：位于组团东侧与东南侧的大型钝角折翼（约 126° 弯折），北臂偏南北向、南臂沿高新南九道延伸向 L1。
    const int l3=group("致理楼 L3",science,translation(at(scienceL3))*rotationY(radians(36)));
    scienceSection(l3,"L3 东南长臂",{-.55f,0,2.35f},0.f,7.80f,2.88f,13,.492f);
    scienceSection(l3,"L3 东北折转臂",{2.45f,0,-2.25f},radians(54),7.20f,2.78f,13,.492f);
    box(l3,"L3 弯折转角核心体",{2.35f,4.45f,.75f},{3.10f,6.36f,3.05f},Plaster);
    box(l3,"L3 弯折转角屋面板",{2.35f,7.64f,.75f},{3.22f,.13f,3.18f},Plaster);
    box(l3,"L3 内庭侧架空廊",{-1.25f,1.24f,-1.35f},{4.35f,.21f,1.85f},Plaster);
    box(l3,"L3 中庭退进玻璃门厅",{-1.25f,.82f,-.65f},{2.25f,1.42f,.09f},GlassBlue);
    part(l3,"L3 楼宇标识",GroundQuad,SignScienceL3,signPose({-1.25f,1.27f,-2.29f},1.63f,.23f,pi),false);

    // 串联 L1、L2、L3 与桑田广场方向的二层空中连廊及宽大庭院阶梯（对应官方矢量图多条空中人行连桥）。
    const auto skyLink=[&](const char* name,Vec2 a,Vec2 b,float width) {
        const Vec3 pa=at(a,1.24f), pb=at(b,1.24f);
        beam(science,name,pa,pb,width,.22f,Plaster);
        const Vec3 mid=(pa+pb)*.5f;
        box(science,"连廊支撑方柱",{mid.x,.58f,mid.z},{.22f,1.14f,.22f},Concrete);
    };
    skyLink("L1 与 L3 空中连桥",{2312,2185},{2385,2096},1.55f);
    skyLink("L2 与 L3 内院连桥",{2314,2074},{2388,2026},1.48f);
    skyLink("L2 与 L1 庭院连桥",{2264,2132},{2266,2192},1.42f);
    skyLink("L2 西向广场引桥",{2240,2102},{2204,2132},1.55f);
    const int stair=group("致理架空平台阶梯",science,translation(at({2204,2132}))*rotationY(radians(62)));
    for (int step=0;step<8;++step) {
        const float height=.145f*(step+1);
        box(stair,"庭院与二层之间的宽阶梯",{0,height*.5f,-.63f+step*.25f},
            {1.75f,height,.265f},Plaster);
    }

    const int zhi=group("致信楼",south,translation(at(zhiXin))*rotationY(radians(-65)));
    box(zhi,"致信楼西翼",{0,2.52f,1.26f},{12.46f,5.01f,4.19f},GlassBlue);
    box(zhi,"致信楼北翼",{-4.34f,2.71f,-1.95f},{3.78f,5.40f,8.02f},GlassBlue);
    for(int i=0;i<5;++i) {
        box(zhi,"屋面与水平框",{0,1.08f+i*.985f,1.26f},{12.55f,.19f,4.31f},Plaster);
        box(zhi,"北翼横框",{-4.34f,1.33f+i*.99f,-1.95f},{3.88f,.18f,8.11f},Plaster);
    }
    box(zhi,"屋顶退台",{0,5.18f,1.26f},{12.63f,.24f,4.39f},Plaster);
    box(zhi,"北翼屋面",{-4.34f,5.49f,-1.95f},{3.92f,.19f,8.19f},Plaster);

    // 南苑两对子楼保留敞开的院落。竖肋山墙及错缝白色阳台框采用实际照片里可见的构成。
    struct Dorm {
        const char* name;
        Vec2 anchor;
        float width,depth,storyHeight;
        int stories;
        Paint sign;
    };
    constexpr Dorm residence[]={
        {"春笛",springDorm,7.45f,2.80f,.50f,16,SignDormSpring},
        {"夏筝",summerDorm,6.89f,2.57f,.54f,17,SignDormSummer},
        {"秋瑟",autumnDorm,7.74f,2.74f,.51f,15,SignDormAutumn},
        {"冬筑",winterDorm,8.62f,3.04f,.55f,17,SignDormWinter}
    };
    for (const Dorm& cfg : residence) {
        const int dorm=group(cfg.name,south,translation(at(cfg.anchor))*rotationY(southDormYaw));
        const float width=cfg.width,depth=cfg.depth,floor=cfg.storyHeight;
        constexpr float podium=.96f;
        const float top=podium+cfg.stories*floor;
        box(dorm,"浅色首层台基",{0,.102f,0},{width+.25f,.18f,depth+.21f},Concrete);
        box(dorm,"退后的底层门厅",{0,.53f,0},{width-.64f,.84f,depth-.78f},WindowDark);
        box(dorm,"白色宿舍墙芯",{0,(top+podium)*.5f,0},{width-.08f,top-podium,depth-.61f},Plaster);
        box(dorm,"宿舍平屋面",{0,top+.072f,0},{width+.14f,.19f,depth+.18f},RoofStone);
        box(dorm,"局部屋面出入口",{width*.24f,top+.254f,-.20f},{width*.22f,.36f,depth*.49f},Concrete);
        box(dorm,"宿舍入口门牌底座",{0,.76f,depth*.5f+.022f},{1.53f,.25f,.058f},BaseStone);
        part(dorm,"宿舍楼名牌",GroundQuad,cfg.sign,signPose({0,.76f,depth*.5f+.056f},1.42f,.225f),false);
        for (float face : {-1.f,1.f}) {
            const float facade=face*depth*.5f;
            box(dorm,"贯通的白色山墙",{face*(width*.5f-.065f),(top+podium)*.5f,0},
                {.16f,top-podium,depth+.01f},Plaster);
            for (int fin=0;fin<12;++fin) {
                const float z=(fin/11.f-.5f)*(depth-.17f);
                box(dorm,"山墙竖向白色细肋",{face*(width*.5f+.036f),(top+podium)*.5f,z},
                    {.071f,top-podium-.08f,.048f},Concrete,false);
            }
            for (int pier=-3;pier<=3;++pier) {
                box(dorm,"首层浅色立柱",{pier*width*.131f,.52f,facade*.82f},
                    {.092f,.81f,.10f},Plaster);
            }
            constexpr int bays=7;
            const float pitch=(width-.34f)/bays;
            for (int row=0;row<cfg.stories;++row) {
                const float slab=podium+floor*row, y=slab+.52f*floor;
                box(dorm,"连续浅色阳台楼板",{0,slab,facade-face*.13f},
                    {width-.12f,.071f,.42f},Concrete);
                box(dorm,"后退的宿舍阳台",{0,y,facade-face*.273f},
                    {width-.30f,.59f*floor,.028f},WindowDark,false);
                for (int bay=0;bay<bays;++bay) {
                    const float x=(bay-(bays-1)*.5f)*pitch;
                    const bool stepped=(bay+row/2)%3==1;
                    const float framedX=x+(stepped ? .055f : -.028f);
                    box(dorm,"凹入的房间窗扇",{x,y+.037f,facade-face*.243f},
                        {pitch*(stepped ? .45f : .66f),.47f*floor,.036f},stepped ? GlassBlue : WindowPale,false);
                    box(dorm,"白色阳台外框",{framedX-pitch*.47f,y,facade},
                        {.066f,floor-.055f,.16f},Plaster);
                    box(dorm,"阳台框上横槛",{framedX,y+floor*.433f,facade},
                        {pitch*.93f,.053f,.16f},Plaster);
                    box(dorm,"阳台内侧栏杆",{framedX,y-floor*.265f,facade-face*.063f},
                        {pitch*.82f,.055f,.037f},Metal,false);
                }
            }
        }
    }
    const auto residenceLink=[&](const char* name,Vec2 first,Vec2 second,float side) {
        const Vec3 offset=transformPoint(rotationY(southDormYaw),{side,0,0});
        const Vec3 a=at(first)+offset,b=at(second)+offset;
        const int link=group(name,south,translation((a+b)*.5f)*rotationY(towards(a,b)));
        const float span=length(b-a)+.25f;
        box(link,"围合院落的低层连廊",{0,1.08f,0},{1.82f,1.29f,span},Plaster);
        box(link,"连廊侧面窗带",{.916f,1.12f,0},{.035f,.54f,span-.30f},WindowDark,false);
        box(link,"连廊侧面窗带",{-.916f,1.12f,0},{.035f,.54f,span-.30f},WindowDark,false);
        for (float z : {-span*.33f,span*.33f})
            box(link,"连廊落地柱",{0,.26f,z},{.16f,.52f,.17f},Concrete);
        box(link,"连廊屋面及花槽",{0,1.83f,0},{2.13f,.20f,span+.20f},RoofStone);
        box(link,"屋面线形绿化",{-.67f,1.954f,0},{.40f,.074f,span-.36f},Lawn,false);
    };
    residenceLink("春笛夏筝院间连廊",springDorm,summerDorm,-2.49f);
    residenceLink("秋瑟冬筑院间连廊",autumnDorm,winterDorm,3.11f);
    const int sang=group("桑田广场",south,translation(at(sangtian))*rotationY(radians(14)));
    box(sang,"广场铺地",{0,.03f,0},{7.32f,.073f,5.80f},Paving,false);
    box(sang,"草坪",{0,.084f,0},{5.49f,.084f,3.9f},Lawn,false);
    part(sang,"桑田石",Crown,BaseStone,placement({1.37f,.49f,-.63f},{2.03f,1.03f,.86f},-.12f));
    part(sang,"桑田广场标记",GroundQuad,SignSangtian,signPose({0,.54f,2.41f},2.73f,.51f),false);
}

void Scene::buildArmillary() {
    const int place=group("天人广场",root,translation(plan::at(plan::tianren)));
    const int plaza=group("圆池和放射铺地",place);
    // 显著放大天人广场与中央圆池尺度（外半径由 5.58 扩至 8.65，圆池扩至 7.4 直径），呈现真实开阔中心广场。
    part(plaza,"外围开阔广场石坪",Cylinder,Stone,placement({0,.028f,0},{20.4f,.045f,20.4f}),false);
    constexpr int bands=96;
    for(int i=0;i<bands;++i) {
        constexpr float outer=8.65f,inner=3.95f;
        const float a=i*2*pi/bands+.003f,b=(i+1)*2*pi/bands-.003f;
        const auto point=[](float radius,float angle,float y) {return Vec3{std::cos(angle)*radius,y,std::sin(angle)*radius};};
        polygon(plaza,"环池辐射铺石",{
            point(inner,a,.054f),point(outer,a,.054f),point(outer,b,.054f),point(inner,b,.054f)
        },i%8==0 ? PoolRim : Paving);
    }
    const int pond=group("天人广场圆形水池",plaza);
    part(pond,"石质池基",Cylinder,BaseStone,placement({0,.020f,0},{8.05f,.115f,8.05f}),false);
    part(pond,"水面",Cylinder,Pond,placement({0,waterHeight-.006f,0},{7.40f,.012f,7.40f}),false);
    const int ring=group("两道池沿",pond);
    part(ring,"外圈花岗岩",Ring,PoolRim,
         translation({0,.127f,0})*rotationX(-pi*.5f)*scaling({7.75f,7.75f,2.3f}));
    part(ring,"里圈细边",Ring,RoadMark,
         translation({0,.166f,0})*rotationX(-pi*.5f)*scaling({7.25f,7.25f,.62f}));
    for(int i=0;i<9;++i) {
        const float theta=2*pi*i/9;
        part(pond,"池中喷头",Frustum,BaseStone,
             placement({3.05f*std::cos(theta),.158f,3.05f*std::sin(theta)},{.17f,.18f,.20f},theta));
    }

    const int landmark=group("天地人和",place);
    const int pedestal=group("方石座与八角过渡",landmark);
    box(pedestal,"深色方石座",{0,.135f,0},{1.67f,.242f,1.67f},BaseStone);
    part(pedestal,"八角过渡石台",Cylinder,Stone,placement({0,.355f,0},{1.49f,.214f,1.49f}));
    box(pedestal,"旋转方石",{0,.514f,0},{.93f,.16f,.93f},Concrete);
    part(pedestal,"环仪承轴",Cylinder,Copper,placement({0,.75f,0},{.29f,.45f,.29f}));

    const int mount=group("环仪轴心",landmark,translation({0,1.97f,0}));
    const int fixed=group("外侧固定经环",mount,rotationY(radians(8)));
    part(fixed,"宽金色外环",Ring,Brass,scaling({2.23f,2.23f,1.85f}));
    // 交互只更新内环组的局部旋转，基座与外经环使用固定矩阵。
    armillary=group("可操作内环",mount,identity(),true);
    const int circle=group("内环与轴杆",armillary,rotationY(radians(51)));
    part(circle,"内侧铜经环",Ring,Copper,scaling({1.94f,1.94f,1.4f}));
    part(circle,"内侧赤道环",Ring,Brass,rotationX(pi*.5f)*scaling({2.f,2.f,1.48f}));
    part(circle,"斜向环",Ring,Brass,rotationX(radians(28))*rotationZ(radians(18))*scaling({1.72f,1.72f,1.2f}));
    box(circle,"对准轴",{0,0,0},{.080f,1.81f,.08f},Copper);
    part(circle,"观察刻度指示",Frustum,Brass,
         translation({.88f,.09f,.02f})*rotationZ(-pi*.5f)*scaling({.197f,.345f,.197f}));
}

} // namespace campus
