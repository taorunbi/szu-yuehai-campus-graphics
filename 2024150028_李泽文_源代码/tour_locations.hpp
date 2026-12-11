#pragma once
#include "architecture_layout.hpp"
#include "district_layout.hpp"
#include "scene.hpp"
#include "swimming_layout.hpp"

namespace campus {

enum class Area { North, South };
enum class MapFilter { All, North, South, Gates, Dining };
enum class LandmarkGroup { None, Dorms, Science };

inline constexpr Vec2 dormViewCenter{2420,1545};
inline constexpr Vec2 scienceViewCenter{2315,2115};

struct Landmark {
    Vec2 point;
    const wchar_t* name;
    const wchar_t* detail;
    Area area;
    float tagHeight;
    float radius;
    float yaw, pitch;
    Exhibit exhibit=Exhibit::None;
    bool isGate=false;
    LandmarkGroup neighborhood=LandmarkGroup::None;
    const Vec2* viewCenter=nullptr;
    bool isDining=false;
};

inline Landmark gateLocation(Vec2 point,Vec2 approach,const wchar_t* name,const wchar_t* detail,Area area,
                             float height,float radius,float yawOffset=0,float pitch=14,Exhibit exhibit=Exhibit::None,
                             LandmarkGroup neighborhood=LandmarkGroup::None) {
    const Vec3 outward=plan::at(approach)-plan::at(point);
    return {point,name,detail,area,height,radius,std::atan2(outward.x,outward.z)+radians(yawOffset),
            radians(pitch),exhibit,true,neighborhood};
}

// 地图标记、目录、3D 地标和相机使用同一组数据，避免名称与位置脱节。
inline const std::array landmarks=[] {
    using namespace plan;
    const auto north=Area::North, south=Area::South;
    return std::array{
        gateLocation(gateLide,gateLideApproach,L"立德门",L"南海大道一侧的正门 · 可操作模型道闸",
                     north,2.65f,10.5f,-7,12,Exhibit::Barrier),
        gateLocation(gateLiye,gateLiyeApproach,L"立业门",L"靠近西南学生区的小西门",north,1.86f,9.8f),
        gateLocation(gateLizhi,gateLizhiApproach,L"立志门",L"深南大道西段一侧的校门",north,1.80f,9.3f),
        gateLocation(gateLigong,gateLigongApproach,L"立功门",L"深南大道一侧的北门",north,2.38f,10.5f),
        gateLocation(gateLixin,gateLixinApproach,L"立心门",L"校区东北角，近深大地铁站",north,1.81f,9.6f),
        gateLocation(gateLiyan,gateLiyanApproach,L"立言门",L"召南桥西侧，白石路北岸",north,2.00f,15.6f,-24,26),
        Landmark{northLibrary,L"汇典楼",L"粤海北馆 · 打开滑门看二楼门厅",north,7.8f,11.4f,radians(12),radians(15),Exhibit::Doors},
        Landmark{tianren,L"天人广场",L"观察天地人和模型的内外环和倒影",north,3.65f,14.f,radians(-23),radians(25),Exhibit::Ring},
        Landmark{southLibrary,L"汇智楼",L"粤海南馆 · 可旋转模型百叶",north,6.5f,12.f,radians(-167),radians(18),Exhibit::Louvers},
        Landmark{techBuilding,L"汇星楼",L"立德路旁的科技楼，中央体量凸出",north,12.5f,28.5f,radians(29),radians(27)},
        Landmark{yuanping,L"元平体育馆",L"剖开屋盖查看室内球场和分层看台",north,5.4f,17.8f,
                 radians(23),radians(66),Exhibit::GymSection},
        Landmark{athleticField,L"田径运动场",L"红色环跑道与内场 · 可试踢足球",north,3.75f,14.8f,athleticYaw+pi,radians(22),Exhibit::Ball},
        Landmark{golfPractice,L"高尔夫练习场",L"田径场以北的练习场地",north,1.f,31.f,radians(-15),radians(47)},
        Landmark{humanitiesHall,L"汇文楼",L"荔枝林旁的文科楼组团",north,6.0f,32.f,radians(19),radians(34)},
        Landmark{educationHall,L"汇德楼",L"立德门内侧的教育学部片区",north,6.3f,31.f,radians(-24),radians(26)},
        Landmark{assemblyHall,L"演会中心",L"时光广场北侧的演会场馆",north,5.f,24.f,radians(12),radians(28)},
        Landmark{artVillage,L"艺术邨",L"元平体育馆附近的北区艺术空间",north,3.95f,22.f,radians(45),radians(38)},
        Landmark{lishanDorms,L"荔山生活区",L"艺术邨与运动广场之间的宿舍群",north,6.f,32.f,radians(18),radians(44)},
        Landmark{upperLake,L"上文山湖",L"沿湖步道与黑天鹅模型",north,.55f,12.6f,radians(-35),radians(38),Exhibit::Swans},
        Landmark{lowerLake,L"下文山湖",L"西南学生区西侧的狭长湖面",north,.5f,26.f,radians(-25),radians(52)},
        Landmark{southwestDorms,L"西南学生区",L"立业门、文山湖附近的生活组团",north,6.2f,33.f,radians(-41),radians(37)},
        Landmark{zhaoXi,L"朝夕楼",L"西南生活区东侧的综合服务楼",north,5.2f,21.f,radians(14),radians(28)},
        Landmark{sportsCourt,L"运动广场",L"白石路北侧的运动场群 · 可投篮",north,2.4f,9.45f,
                 radians(6),radians(24),Exhibit::Basket},
        Landmark{bridgeCenter,L"召南桥",L"2号天桥（召南天桥）· 架在白石路上的南北区步行联系",north,4.75f,35.f,radians(39),radians(41)},
        gateLocation(gateZhiyuan,gateZhiyuanApproach,L"致远门",L"召南桥西侧，白石路南岸",south,1.86f,15.6f,-24,26),
        gateLocation(gateZhixin,gateZhixinApproach,L"致新门",L"东北门，从夏筝与秋瑟间的道路到达",
                     south,2.05f,12.5f,0,14,Exhibit::None,LandmarkGroup::Dorms),
        gateLocation(gateZhicheng,gateZhichengApproach,L"致诚门",L"致知楼东侧，南区校道/海云路一侧",south,1.88f,10.2f),
        gateLocation(gateZhiheng,gateZhihengApproach,L"致恒门",L"高新南十道一侧，近南部教学楼群",south,1.88f,10.5f),
        gateLocation(gateZhihe,gateZhiheApproach,L"致和门",L"白石路南侧，近致腾楼与深大南地铁站",south,1.88f,10.2f),
        Landmark{artBuilding,L"致艺楼",L"网红白色洞洞楼与二层连廊 · 可点亮展廊",south,10.9f,18.5f,artBuildingYaw+radians(-14),radians(22),Exhibit::Gallery},
        Landmark{scienceViewCenter,L"致理楼",L"L1、L2、L3 与相连平台、宽梯",south,8.8f,39.f,radians(-137),radians(54),
                 Exhibit::None,false,LandmarkGroup::Science,&scienceViewCenter},
        Landmark{sangtian,L"桑田广场",L"致远门和南区教学楼之间的广场",south,.6f,14.f,radians(21),radians(37)},
        Landmark{southDining,L"南区餐厅",L"正门朝东面致新门 · 门前广场直通致新门步道",south,4.6f,22.f,radians(101),radians(28),
                 Exhibit::None,false,LandmarkGroup::None,nullptr,true},
        Landmark{zhiZhen,L"致真楼",L"致艺楼以东的沧海教学组团",south,5.9f,24.f,radians(-72),radians(32)},
        Landmark{zhiXin,L"致信楼",L"白石路内侧、桑田广场以南",south,6.0f,26.f,radians(-67),radians(32)},
        Landmark{zhiZhi,L"致知楼",L"致诚门旁的南区教学楼",south,6.2f,24.f,radians(-34),radians(33)},
        Landmark{zhiGong,L"致工楼",L"致知楼以南的阶梯状体量",south,6.6f,24.f,radians(-40),radians(34)},
        Landmark{zhiYuan,L"致原楼",L"高新南十道北侧的南部教学楼",south,6.0f,24.f,radians(-19),radians(35)},
        Landmark{zhiTeng,L"致腾楼",L"计算机与软件学院所在楼",south,8.5f,27.f,zhiTengFrontYaw+radians(-6),radians(26)},
        Landmark{springDorm,L"春笛",L"南区四栋白色宿舍的西北端",south,9.1f,19.5f,southDormYaw-radians(35),radians(30),
                 Exhibit::None,false,LandmarkGroup::Dorms},
        Landmark{summerDorm,L"夏筝",L"夏筝与秋瑟之间是通往致新门的路",south,9.1f,39.f,radians(81),radians(54),
                 Exhibit::None,false,LandmarkGroup::Dorms,&dormViewCenter},
        Landmark{autumnDorm,L"秋瑟",L"白色宿舍组团，从西北数第三座",south,9.1f,18.5f,southDormYaw-radians(38),radians(35),
                 Exhibit::None,false,LandmarkGroup::Dorms},
        Landmark{winterDorm,L"冬筑",L"南区四栋白色宿舍的东南端",south,9.1f,18.5f,southDormYaw-radians(38),radians(35),
                 Exhibit::None,false,LandmarkGroup::Dorms},
        Landmark{scienceL1,L"致理楼 L1",L"致理楼组团的西南塔楼与基座",south,10.9f,22.f,radians(-125),radians(31),
                 Exhibit::None,false,LandmarkGroup::Science},
        Landmark{scienceL2,L"致理楼 L2",L"三座之间的低层教学体量与平台",south,5.0f,20.f,radians(-141),radians(41),
                 Exhibit::None,false,LandmarkGroup::Science},
        Landmark{scienceL3,L"致理楼 L3",L"靠近致艺楼方向的理工楼体量",south,8.5f,23.f,radians(-132),radians(35),
                 Exhibit::None,false,LandmarkGroup::Science},
        Landmark{dujuanHill,L"杜鹃山",L"多峰山脊、登山石阶与杜鹃花丛 · 校园中部绿肺",north,9.2f,43.f,radians(-25),radians(39)},
        Landmark{hospital,L"校医院",L"荔山生活区旁的校内医疗服务建筑",north,4.0f,13.7f,hospitalYaw+radians(17),radians(24)},
        Landmark{softHall,L"至柔馆",L"元平体育馆以北，三层可逐层查看",north,7.5f,23.f,softHallYaw,radians(31),Exhibit::SoftSports},
        Landmark{newBridgeCenter,L"新天桥（周南桥）",L"1号天桥（周南桥）· 跨白石路连接南区餐厅与海边足球场/运动广场",north,4.2f,39.f,radians(-8),radians(43)},
        Landmark{northSwim,L"北夏馆",L"位于元平体育馆和至柔馆之间",north,5.8f,20.f,northSwimYaw+radians(-103),radians(40),Exhibit::NorthSwim},
        Landmark{southSwim,L"南秋馆",L"校医院旁的海滨游泳馆",north,3.9f,19.5f,southSwimYaw+radians(22),radians(37),Exhibit::SouthSwim},
        Landmark{archivesBuilding,L"档案馆",L"印章造型与岁月如金篆刻立面 · 一层校史馆",north,5.2f,12.2f,archivesYaw+radians(-36),radians(17)},
        Landmark{tingliDining,L"听荔餐厅",L"汇文楼南侧、文科环路旁的北区餐厅",north,4.3f,18.f,radians(28),radians(26),
                 Exhibit::None,false,LandmarkGroup::None,nullptr,true},
        Landmark{lishanDining,L"荔山餐厅",L"荔山生活区西侧与学生西路旁的校园餐厅",north,4.3f,18.f,radians(-24),radians(28),
                 Exhibit::None,false,LandmarkGroup::None,nullptr,true},
        Landmark{litianDining,L"荔天餐厅",L"荔山宿舍区东侧、近校医院的校园餐厅",north,4.5f,18.f,radians(18),radians(28),
                 Exhibit::None,false,LandmarkGroup::None,nullptr,true},
        Landmark{shiyanDining,L"实验餐厅",L"艺术邨南侧、荔山餐厅北侧的北区餐厅",north,4.3f,18.f,radians(36),radians(28),
                 Exhibit::None,false,LandmarkGroup::None,nullptr,true},
        Landmark{tingshanDining,L"听山餐厅",L"杜鹃山南麓、西南生活区旁的校园餐厅",north,4.3f,18.f,radians(-18),radians(28),
                 Exhibit::None,false,LandmarkGroup::None,nullptr,true},
        Landmark{kaifengDining,L"凯风餐厅",L"立业门与西南学生区南侧的校园餐厅",north,4.3f,18.f,radians(-32),radians(28),
                 Exhibit::None,false,LandmarkGroup::None,nullptr,true},
        Landmark{alumniPlaza,L"校友广场",L"元平体育馆南侧、艺术邨西侧的校友交流庭院广场",north,3.4f,19.f,radians(24),radians(34)},
        Landmark{shitouwuPlaza,L"石头坞广场",L"汇智楼东侧、校医院西南侧的石景休闲广场",north,3.1f,19.f,radians(-28),radians(35)},
        Landmark{seasideFootball,L"海边足球场",L"运动广场东北侧、白石路北岸的标准草坪足球场",north,2.8f,24.f,radians(-22),radians(38)}
    };
}();

inline bool included(const Landmark& place,MapFilter filter) {
    switch(filter) {
    case MapFilter::North: return place.area==Area::North;
    case MapFilter::South: return place.area==Area::South;
    case MapFilter::Gates: return place.isGate;
    case MapFilter::Dining: return place.isDining;
    default: return true;
    }
}

} // namespace campus
