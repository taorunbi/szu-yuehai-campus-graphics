#include "scene.hpp"
#include "swimming_layout.hpp"

namespace campus {
namespace {

struct PoolSize {
    float width,length,surface,legTime;
    int lanes,firstDemoLane;
};

// 模型用三条相邻实体泳道演示。场馆实际尺度在全校区模型中统一缩放。
constexpr std::array<PoolSize,2> mainPools{{{3.60f,7.05f,.205f,4.5f,10,3},
                                            {2.92f,5.82f,.178f,3.8f,6,1}}};
constexpr PoolSize practice{2.38f,2.79f,.195f,0.f,0,0};

float swimRoofY(float x) {
    const float blend=(x+5.05f)/10.1f;
    return 2.66f+.28f*blend+1.47f*std::sin(pi*std::pow(std::clamp(blend,0.f,1.f),.74f));
}

} // namespace

void Scene::buildSwimmingPools() {
    using namespace plan;
    const int north=group("北夏馆",root,translation(at(northSwim))*rotationY(northSwimYaw));
    const int south=group("南秋馆",root,translation(at(southSwim))*rotationY(southSwimYaw));
    const int outerNorth=groupLayer("北夏馆曲拱外观",north,5);
    const int sectionNorth=groupLayer("北夏馆看台剖视",north,6);
    const int outerSouth=groupLayer("南秋馆服务楼外观",south,7);
    const int sectionSouth=groupLayer("南秋馆池边剖视",south,8);
    const int northPool=group("北夏馆标准泳池",north,translation({1.39f,0,-4.08f})*rotationY(pi*.5f));
    const int practicePool=group("北夏馆练习池",north,translation({-3.79f,0,-4.02f})*rotationY(pi*.5f));
    const int southPool=group("南秋馆露天泳池",south);

    const auto basin=[&](int pool,const PoolSize& size,float deck) {
        const float w=size.width,l=size.length,water=size.surface;
        constexpr float rim=.078f;
        box(pool,"池底瓷砖基座",{0,water-.087f,0},{w+.15f,.156f,l+.15f},CourtBlue,false);
        part(pool,"蓝绿色泳池水面",GroundQuad,PoolCyan,placement({0,water,0},{w,1.f,l}),false);
        for (float edge : {-1.f,1.f}) {
            box(pool,"浅色步行池岸",{edge*(w+deck)*.5f,water+.017f,0},
                {deck,.144f,l+2*deck},Paving,false);
            box(pool,"浅色步行池岸",{0,water+.017f,edge*(l+deck)*.5f},{w,.144f,deck},Paving,false);
            box(pool,"贴网格瓷砖池沿",{edge*(w+rim)*.5f,water+.073f,0},{rim,.063f,l+2*rim},PoolRim,false);
            box(pool,"贴网格瓷砖池沿",{0,water+.073f,edge*(l+rim)*.5f},{w,.063f,rim},PoolRim,false);
        }

        // 扶梯和池壁台阶与泳道标高分开。出发台放在泳道两端的池岸区域。
        for (float end : {-1.f,1.f}) {
            const float z=end*(l*.5f-.34f);
            for (float offset : {-.084f,.084f}) {
                box(pool,"泳池不锈钢扶梯竖杆",{-w*.5f+.067f,water+.25f,z+offset},{.032f,.49f,.032f},Metal);
                box(pool,"扶梯上部握把",{-w*.5f-.025f,water+.474f,z+offset},{.21f,.035f,.036f},Metal);
            }
            for (float rise : {-.036f,.048f,.132f})
                box(pool,"扶梯横踏档",{-w*.5f+.09f,water+rise,z},{.071f,.024f,.182f},Metal);
        }

        const float laneWidth=w/std::max(1,size.lanes);
        for (int lane=0;lane<size.lanes;++lane) {
            const float x=(lane+.5f-size.lanes*.5f)*laneWidth;
            box(pool,"淡蓝的池底泳道标记",{x,water+.0015f,0},{.036f,.0024f,l-.61f},CourtBlue,false);
            for (float end : {-1.f,1.f}) {
                box(pool,"池底泳道转身端标记",{x,water+.0015f,end*(l*.5f-.31f)},
                    {laneWidth*.49f,.0024f,.027f},CourtBlue,false);
                const float start=end*(l*.5f+deck*.64f);
                box(pool,"出发台窄座台",{x,water+.144f,start},{.16f,.105f,.175f},Concrete);
                box(pool,"出发台蓝色防滑顶板",{x,water+.206f,start},{.24f,.043f,.22f},CourtBlue);
            }
        }
        for (int lane=1;lane<size.lanes;++lane) {
            const float x=-w*.5f+lane*laneWidth;
            constexpr int floats=24;
            const float pitch=(l-.13f)/floats;
            box(pool,"浮标泳道绳",{x,water+.024f,0},{.021f,.026f,l-.075f},CourtLine,false);
            for (int cell=0;cell<floats;++cell) {
                const float z=(cell+.5f-floats*.5f)*pitch;
                const Paint color=cell<4 || cell>=floats-4 ? BarrierRed : (cell/2)%2==0 ? CourtBlue : CourtLine;
                box(pool,"分段泳道浮标",{x,water+.032f,z},{.051f,.042f,pitch*.87f},color,false);
            }
        }
    };
    basin(northPool,mainPools[0],.36f);
    basin(practicePool,practice,.32f);
    basin(southPool,mainPools[1],.56f);

    // 校报照片的两池在看台北侧；蓝色单曲面网架覆盖立面、看台与附楼。
    box(north,"看台前连通两池的浅石铺地",{0,.132f,-1.99f},{10.04f,.20f,.81f},Paving,false);
    const int stand=group("北夏馆蓝色看台",north);
    for (float section : {-3.35f,-1.12f,1.12f,3.35f}) {
        for (int tier=0;tier<6;++tier) {
            const float rise=.257f+.138f*tier,z=-1.38f+tier*.365f;
            box(stand,"阶梯式看台台阶",{section,rise*.5f,z},{1.97f,rise,.382f},Concrete);
            for (int chair=-3;chair<=3;++chair) {
                const float x=section+chair*.265f;
                box(stand,"深蓝色看台座面",{x,rise+.051f,z},{.229f,.064f,.265f},CourtBlue,false);
                box(stand,"蓝色座椅靠板",{x,rise+.133f,z+.112f},{.217f,.125f,.038f},CourtBlue,false);
            }
        }
    }
    for (float aisle : {-2.24f,0.f,2.24f}) {
        for (int step=0;step<11;++step) {
            const float height=.222f+step*.073f;
            box(stand,"看台中部白色梯道",{aisle,height*.5f,-1.43f+step*.180f},
                {.272f,height,.194f},Stone);
        }
    }
    box(outerNorth,"浅灰看台后侧墙",{0,1.43f,1.44f},{9.41f,2.81f,.29f},Plaster);
    box(outerNorth,"看台后侧附楼屋面",{0,2.781f,2.09f},{9.59f,.127f,1.71f},RoofStone);
    box(outerNorth,"看台后侧附楼立面",{0,1.40f,2.87f},{9.35f,2.74f,.19f},Concrete);
    for (float x : {-3.66f,-2.58f,-1.51f,-.44f,.64f,1.71f,2.79f,3.86f}) {
        box(outerNorth,"看台上方窄窗",{x,2.17f,1.285f},{.21f,.25f,.048f},WindowDark,false);
        box(outerNorth,"附楼侧的通风窄窗",{x,2.17f,2.982f},{.26f,.24f,.043f},WindowDark,false);
    }
    for (float side : {-1.f,1.f}) {
        box(outerNorth,"泳池附楼端部墙体",{side*4.54f,1.19f,.35f},{.77f,2.33f,4.02f},Concrete);
        box(outerNorth,"端部门厅退后的深色门",{side*4.54f,.63f,-1.684f},{.44f,1.18f,.05f},WindowDark);
    }
    box(outerNorth,"北夏馆浅色门牌底板",{0,1.79f,2.993f},{1.75f,.293f,.062f},WindowDark);
    part(outerNorth,"北夏馆馆名牌",GroundQuad,SignSwimNorth,signPose({0,1.79f,3.029f},1.65f,.257f),false);
    box(north,"面向池岸的北夏馆门牌基座",{-4.54f,1.02f,-1.705f},{.66f,.29f,.067f},BaseStone);
    part(north,"北夏馆池侧馆名牌",GroundQuad,SignSwimNorth,
         signPose({-4.54f,1.02f,-1.746f},.608f,.232f,pi),false);
    box(sectionNorth,"剖面看台背侧矮栏",{0,1.07f,1.46f},{9.19f,.36f,.15f},Plaster);
    box(sectionNorth,"看台后更衣区地坪",{0,.128f,2.03f},{9.13f,.16f,1.31f},CourtWood);
    for (float x : {-3.20f,0.f,3.20f})
        box(sectionNorth,"剖面更衣区长凳",{x,.337f,2.34f},{1.39f,.25f,.27f},PoolRim);

    // 单曲面以 X 轴采样，沿 Z 方向保持直母线；前后钢弧杆跟随板材边缘。
    constexpr int roofSteps=32;
    constexpr float roofFront=-2.16f,roofBack=3.11f;
    Vertices cover,soffit;
    cover.reserve(roofSteps*6);
    soffit.reserve(roofSteps*6);
    for (int i=0;i<roofSteps;++i) {
        const float x0=10.1f*i/roofSteps-5.05f,x1=10.1f*(i+1)/roofSteps-5.05f;
        const float y0=swimRoofY(x0),y1=swimRoofY(x1);
        const Vec3 a{x0,y0,roofFront},b{x0,y0,roofBack},c{x1,y1,roofBack},d{x1,y1,roofFront};
        const Vec3 normal=normalize(cross(b-a,d-a));
        const float u0=float(i)/roofSteps,u1=float(i+1)/roofSteps;
        cover.insert(cover.end(),{{a,normal,{u0,0}},{b,normal,{u0,1}},{c,normal,{u1,1}},
                                  {a,normal,{u0,0}},{c,normal,{u1,1}},{d,normal,{u1,0}}});
        constexpr Vec3 underside{0,-.062f,0};
        const Vec3 down=normal*(-1.f);
        soffit.insert(soffit.end(),{{a+underside,down,{u0,0}},{c+underside,down,{u1,1}},{b+underside,down,{u0,1}},
                                    {a+underside,down,{u0,0}},{d+underside,down,{u1,0}},{c+underside,down,{u1,1}}});
        for (float edge : {roofFront,roofBack}) {
            beam(outerNorth,"浅银色弧形屋盖包边",{x0,y0-.035f,edge},{x1,y1-.035f,edge},.117f,.104f,Metal);
            beam(outerNorth,"北夏馆承重弧形下弦",{x0,y0-.24f,edge},{x1,y1-.24f,edge},.054f,.054f,Metal);
            if (i%2==0)
                beam(outerNorth,"弧形网架斜撑",{x0,y0-.224f,edge},{x1,y1-.060f,edge},.033f,.033f,Metal);
        }
    }
    addShape(outerNorth,"不对称单曲面网架屋盖",std::move(cover),CourtBlue,true);
    addShape(outerNorth,"看台上方浅银色屋盖下板",std::move(soffit),Metal,true);
    for (int bay=-7;bay<=7;++bay) {
        const float x=bay*.661f,y=swimRoofY(x);
        beam(outerNorth,"屋盖细银色直母线",{x,y+.011f,roofFront},{x,y+.011f,roofBack},.044f,.023f,RoofStone);
    }
    for (float x : {-4.79f,4.79f}) {
        const float columnTop=swimRoofY(x)-.11f;
        for (float z : {-1.65f,2.51f})
            box(outerNorth,"看台钢棚细立柱",{x,columnTop*.5f,z},{.14f,columnTop,.14f},Metal);
    }

    // 南秋馆保留敞开的池区，服务楼沿池侧布置。
    const int southServices=group("南秋馆白色服务楼",outerSouth,translation({-2.47f,0,-.10f}));
    box(southServices,"白色服务楼基层",{0,.14f,0},{1.91f,.26f,4.63f},Concrete);
    box(southServices,"泳池侧三层白色服务楼体",{0,1.29f,0},{1.83f,2.33f,4.52f},Plaster);
    box(southServices,"服务楼平屋面",{0,2.515f,0},{2.00f,.19f,4.75f},RoofStone);
    box(southServices,"屋面设备间",{-.24f,2.64f,-1.04f},{.86f,.22f,1.19f},Concrete);
    for (float y : {.66f,1.36f,2.05f}) {
        box(southServices,"服务楼分层白色楼带",{0,y-.32f,0},{1.94f,.057f,4.61f},Concrete,false);
        for (float z : {-1.61f,-.82f,-.03f,.76f,1.55f})
            box(southServices,"小白楼规整窗格",{.923f,y,z},{.047f,.36f,.43f},GlassBlue,false);
    }
    box(southServices,"朝向泳池的首层入口",{.943f,.529f,1.84f},{.075f,.81f,.55f},WindowDark);
    box(southServices,"白色入口挑檐",{1.10f,1.034f,1.80f},{.64f,.112f,.76f},Plaster);
    box(southServices,"服务楼入口馆名背板",{0,1.061f,2.305f},{1.42f,.276f,.086f},WindowDark);
    part(southServices,"南秋馆馆名牌",GroundQuad,SignSwimSouth,
         signPose({0,1.061f,2.356f},1.33f,.236f),false);
    box(sectionSouth,"服务楼剖面轮廓",{ -2.85f,.422f,-.10f},{.62f,.66f,4.37f},Plaster);
    for (float z : {-1.47f,0.f,1.47f})
        box(sectionSouth,"泳池服务区低柜及靠凳",{-2.41f,.409f,z},{.64f,.49f,.95f},PoolRim);

    for (int rail=-4;rail<=4;++rail)
        box(south,"露天池岸细护栏杆",{1.97f,.50f,rail*.71f},{.044f,.55f,.044f},Metal);
    for (float level : {.64f,.755f})
        box(south,"露天池岸细金属横栏杆",{1.97f,level,0},{.039f,.033f,5.75f},Metal,false);
    const int rescueChair=group("南秋馆救生椅",south,translation({-1.93f,0,1.14f}));
    for (float x : {-.13f,.13f}) {
        box(rescueChair,"救生椅白色立柱",{x,.53f,-.17f},{.045f,1.05f,.048f},Plaster);
        beam(rescueChair,"救生椅斜腿",{x,.18f,.245f},{x,.91f,-.17f},.045f,.047f,Metal);
    }
    for (int r=0;r<4;++r)
        box(rescueChair,"救生椅梯踏板",{0,.267f+.17f*r,.196f-.085f*r},{.29f,.032f,.057f},Metal);
    box(rescueChair,"救生椅红色坐面",{0,1.034f,-.13f},{.35f,.082f,.34f},BarrierRed);
    box(rescueChair,"救生椅红色靠背",{0,1.174f,-.25f},{.34f,.251f,.042f},BarrierRed);

    for (int i=0;i<2;++i) {
        const int swimmer=group("泳者",i==0 ? northPool : southPool,identity(),true);
        swimActors[i]=swimmer;
        part(swimmer,"泳衣上身",Ball,Purple,placement({0,-.013f,0},{.215f,.127f,.277f}));
        part(swimmer,"脖颈和脸侧",Ball,Skin,placement({0,.023f,.137f},{.13f,.121f,.146f}));
        part(swimmer,"亮色泳帽",Ball,i==0 ? GoldAccent : BarrierRed,
             placement({0,.065f,.158f},{.138f,.095f,.148f}));
        box(swimmer,"防水泳镜线",{0,.045f,.221f},{.111f,.026f,.028f},WindowDark,false);
        for (int arm=0;arm<2;++arm) {
            const float side=arm==0 ? -1.f : 1.f;
            part(swimmer,"蹬水小腿",Ball,Skin,placement({side*.055f,-.030f,-.220f},{.063f,.054f,.24f},side*.06f));
            const int pivot=group("水面划水转轴",swimmer,identity(),true);
            swimArms[i][arm]=pivot;
            part(pivot,"划水上臂",Ball,Skin,placement({0,0,.064f},{.056f,.052f,.161f}));
            part(pivot,"划水前臂与手",Ball,Skin,placement({side*.015f,.018f,.173f},{.043f,.043f,.118f},side*.14f));
            for (int drop=0;drop<3;++drop) {
                const float k=float(drop);
                part(pivot,"划水入水的浅色水滴",Ball,CourtLine,
                    placement({side*(.038f+.012f*k),.045f+.021f*k,.208f-.018f*k},
                        {.026f-.004f*k,.032f-.005f*k,.027f-.004f*k}),false);
            }
        }
        for (float side : {-1.f,1.f})
            part(swimmer,"轻微的水面尾迹",GroundQuad,CourtLine,
                placement({side*.112f,-.042f,-.30f},{.018f,1.f,.16f},side*.31f),false);
    }
}

void Scene::composeSwimmingPools() {
    for (int i=0;i<2;++i) {
        const PoolSize& pool=mainPools[i];
        const SwimState& state=swimming[i];
        const float time=std::max(0.f,state.clock);
        const float normalizedTrip=std::fmod(time/pool.legTime+.37f,2.f);
        const float travel=(pool.length*.5f-.52f);
        const float lengthwise=-travel*std::cos(pi*normalizedTrip);
        const float laneWidth=pool.width/pool.lanes;
        const float lane=(pool.firstDemoLane+std::clamp(state.lane,0,2)+.5f-pool.lanes*.5f)*laneWidth;
        const float stroke=2*pi*std::fmod(time,.87f)/.87f;
        constexpr float turnWidth=.14f;
        float yaw=0;
        if (normalizedTrip>=1.f-turnWidth && normalizedTrip<1.f+turnWidth) {
            yaw=pi*(normalizedTrip-(1.f-turnWidth))/(2*turnWidth);
        } else if (normalizedTrip>=1.f+turnWidth && normalizedTrip<2.f-turnWidth) {
            yaw=pi;
        } else if (normalizedTrip>=2.f-turnWidth || normalizedTrip<turnWidth) {
            const float nearZero=normalizedTrip>1.f ? normalizedTrip-2.f : normalizedTrip;
            yaw=pi+pi*(nearZero+turnWidth)/(2*turnWidth);
        }
        const float lift=.043f+.011f*std::sin(stroke*2.f);
        nodes[swimActors[i]].local=translation({lane,pool.surface+lift,lengthwise})*
            rotationY(yaw)*rotationZ(.10f*std::sin(stroke));
        for (int arm=0;arm<2;++arm) {
            const float side=arm==0 ? -1.f : 1.f;
            nodes[swimArms[i][arm]].local=translation({side*.088f,.010f,.061f})*
                rotationZ(-side*.215f)*rotationX(stroke+pi*arm);
        }
    }
}

} // namespace campus
