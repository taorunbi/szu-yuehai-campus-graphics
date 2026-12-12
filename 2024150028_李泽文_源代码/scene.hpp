#pragma once
#include "campus_plan.hpp"
#include "character.hpp"
#include "locomotion.hpp"
#include <array>
#include <random>
#include <map>
#include <string>
#include <vector>

namespace campus {

using Vertex=CharacterVertex;
using Vertices=std::vector<Vertex>;
enum Geometry { Cube, GroundQuad, Cylinder, Frustum, Ball, Crown, Ring, PalmLeaf, ShapeCount };
enum Surface { Matte, Glazing, Water, Decal };

enum Paint {
    Grass, Lawn, Stone, Paving, Concrete, RoofStone, Plaster, Brick, GlassBlue,
    WindowDark, WindowPale, Metal, Copper, Brass, BaseStone, Pond, Lake,
    PoolRim, Road, RoadMark, CourtGreen, CourtRed, CourtBlue, CourtLine,
    Bark, LeafDeep, LeafMid, LeafLight, GardenBorder, Light, Purple, PaleCloth,
    Skin, Hair, GoldAccent, PoolCyan, LobbyGlass, SignNorth, SignSouth, SignArt, SignScience,
    SignBridge, SignSangtian, BridgeRoof, GalleryLight, GymRoof, CourtWood, BarrierRed, Basketball,
    SignGateLide, SignGateLigong, SignGateLiye, SignGateLiyan, SignGateLizhi, SignGateLixin,
    SignGateZhiyuan, SignGateZhixin, SignGateZhicheng, SignGateZhiheng, SignGateZhihe,
    SignSoftHall, SignHospital, SignNewBridge, SignDormSpring, SignDormSummer, SignDormAutumn,
    SignDormWinter, SignScienceL1, SignScienceL2, SignScienceL3, SignZhiTeng, SignTech,
    SignSwimNorth, SignSwimSouth, SignCirculation, SignElectronic, SignArchives, SealRed, AzaleaPink, MountainRock, Count
};

enum class Exhibit {
    None, Ring, Doors, Swans, Ball, Gallery, Barrier, Louvers, GymSection, Basket, SoftSports, NorthSwim, SouthSwim
};

inline constexpr bool isSwimming(Exhibit exhibit) {
    return exhibit==Exhibit::NorthSwim || exhibit==Exhibit::SouthSwim;
}

struct SwimState {
    bool open=false, playing=false;
    int lane=1;
    float clock=0;
};

struct Material {
    Vec3 tint;
    float roughness=.8f, metalness=0, emission=0;
    int texture=0;
    Vec2 repeat{1,1};
    Surface surface=Matte;
    float opacity=1;
    bool toon=false;
};
struct Node {
    std::string name;
    Mat4 local;
    int parent=-1;
    int geometry=-1, material=-1;
    bool shadow=true;
    bool moving=false;
    int layer=0;
};
struct DrawItem {
    Mat4 world;
    int geometry, material;
    bool shadow;
    int layer=0;
};
struct Camera {
    static constexpr float farPlane=780.f;
    Vec3 eye,at;
    float fov=radians(43);
    Mat4 view() const { return lookAt(eye,at,{0,1,0}); }
    Vec3 pointUnderCursor(Vec2 cursor,Vec2 viewport) const {
        const Vec3 forward=normalize(at-eye);
        const Vec3 right=normalize(cross(forward,{0,1,0}));
        const Vec3 up=cross(right,forward);
        const float pixelSlope=2*std::tan(fov*.5f)/std::max(1.f,viewport.y);
        const Vec3 ray=forward+right*((cursor.x-viewport.x*.5f)*pixelSlope)
                              +up*((viewport.y*.5f-cursor.y)*pixelSlope);
        // 浅角度保留中心射线的准确交点，仅对接近地平线的远交点限距。
        const float travel=std::min((eye.y-at.y)/std::max(.025f,-ray.y),length(eye-at)*12.f);
        return {eye.x+ray.x*travel,at.y,eye.z+ray.z*travel};
    }
    Vec3 panForDrag(Vec2 from,Vec2 to,Vec2 viewport) const {
        return pointUnderCursor(from,viewport)-pointUnderCursor(to,viewport);
    }
    // 全景提高近裁面，保留远处道路标线与地面之间的深度精度。
    float nearPlane() const { return std::clamp(length(eye-at)*.014f,.14f,3.8f); }
};

Mat4 placement(Vec3 at,Vec3 size,float yaw=0);
Mat4 signPose(Vec3 at,float width,float height,float yaw=0);

class Scene {
public:
    static constexpr float waterHeight=.087f;
    static constexpr float walkSpeed=1.65f;
    std::vector<Vertices> shapes;
    std::vector<std::string> textures;
    std::vector<Material> materials;
    std::vector<Node> nodes;
    std::vector<DrawItem> drawItems;
    const std::vector<DrawItem>& cameraStaticItems() const { return staticDraws; }

    explicit Scene(const std::filesystem::path&characterDirectory={},bool deferTraffic=false);
    void prepareTraffic(const class CameraObstacles* sharedObstacles=nullptr);
    std::vector<int> dynamicShapes;
    void update(float dt,int walkDirection,int ringDirection,bool running=false);
    void compose();
    void reset();
    void selectRoute(plan::Route route);
    bool selectCustomRoute(std::vector<Vec3> points);
    bool customRouteActive() const { return !customWalk.empty(); }
    const std::vector<Vec3>& customRoutePoints() const { return customWalk; }
    plan::Route route() const { return walkingRoute; }
    Vec3 guidePosition() const;
    Vec3 guideDirection() const;
    Vec3 routePoint(float offset) const {
        const float arc=distance+offset;
        const float bounded=std::clamp(arc,0.f,routeLength);
        const auto sample=guideSample(bounded);
        return sample.position+sample.direction*(arc-bounded);
    }
    bool bridgeApproach() const {
        if(customWalk.empty() && walkingRoute!=plan::Route::Bridge && walkingRoute!=plan::Route::NewBridge)return false;
        if(customWalk.empty() && walkingRoute==plan::Route::NewBridge && distance<12.f)return true;
        for(float offset:{0.f,3.f,-3.f,6.f,-6.f})
            if(routePoint(offset).y>.35f)return true;
        return false;
    }
    Vec3 guideFacing()const{return {std::sin(locomotion.yaw),0,std::cos(locomotion.yaw)};}
    struct GuideMotion {float speed=0,phase=0;std::array<Vec3,2>feet{};std::array<float,2>support{};};
    const GuideMotion&guideMotion()const{return guideMotionState;}
    float guideProgress() const { return routeLength>0 ? distance/routeLength : 0; }
    void restartWalk();
    bool shuttleYieldShowcase() const { return shuttleYieldTimer>0.f; }
    Vec3 shuttleYieldTarget() const { return shuttleYieldBusPos; }
    Vec3 shuttlePosition(int index) const;
    Vec3 shuttleDirection(int index) const;
    float ringDegrees() const { return spin; }
    void trigger(Exhibit exhibit);
    bool exhibitActive(Exhibit exhibit) const;
    float galleryPower() const { return galleryLevel; }
    Vec3 galleryPosition() const { return galleryLightPos; }
    Vec3 lobbyLightPosition() const { return lobbyLightPos; }
    int sportsFloor() const { return softFloor; }
    bool sportsPlaying() const { return softPlaying; }
    float sportsTime() const { return softClock; }
    void setSportsFloor(int floor);
    void toggleSports();
    SwimState swimState(Exhibit exhibit) const;
    void setSwimView(Exhibit exhibit,bool open);
    void closeSwimmingHalls();
    void toggleSwimming(Exhibit exhibit);
    void setSwimLane(Exhibit exhibit,int lane);
    int depth() const;

private:
    struct AnimatedPerson {
        CharacterPose pose;int kind,parent,anchor;float scale;std::vector<int>meshes;
        struct Foot {Vec3 lock{};bool planted=false;};
        std::array<Foot,2>feet;Vec3 previousRoot{};
        AnimatedPerson(std::shared_ptr<const CharacterAsset>a,int k,int p,int n,float s):pose(std::move(a)),kind(k),parent(p),anchor(n),scale(s){}
    };
    std::vector<AnimatedPerson>people;
    void buildCharacters(const std::filesystem::path&directory);
    void composeCharacters();
    static constexpr float kickDuration=1.85f;
    static constexpr float shotDuration=2.12f;
    int root=-1, armillary=-1, guide=-1, ball=-1, barrier=-1, basketball=-1;
    std::array<int,6> shuttles{};
    std::array<std::array<int,4>,6> shuttleWheels{};
    float shuttleDistance=0, shuttleWheelSpin=0;
    std::array<float,6> shuttleArcs{}, shuttleSpins{};
    bool shuttlesReady=false;
    float shuttleYieldTimer=0.f;
    int shuttleYieldBusIndex=-1;
    Vec3 shuttleYieldBusPos{};
    struct GateGuard {
        int head=-1, leftArm=-1, rightArm=-1;
        float phase=0.f;
    };
    std::vector<GateGuard> gateGuards;
    struct CampusWalker {
        int root=-1, leftLeg=-1, rightLeg=-1, leftArm=-1, rightArm=-1;
        std::vector<Vec3> path;
        float length=1.f, dist=0.f, speed=1.25f, phase=0.f, lateral=.54f;
        int from=-1, to=-1;
        bool runner=false, yielding=false;
        float yieldTimer=0.f;
        int walkAnchor=-1, idleAnchor=-1;
        Mat4 normPose=identity();
    };
    void placeWalkers();
    bool walkerSegmentFree(int a,int b,const CampusWalker& self) const;
    std::vector<Vec3> walkPoints;
    std::mt19937 trafficRandom{std::random_device{}()};
    std::vector<std::vector<int>> walkLinks;
    std::vector<CampusWalker> campusWalkers;
    struct CityVehicle {
        int root=-1;
        std::array<int,4> wheels{};
        float arc=0.f, speed=9.f, wheelSpin=0.f;
        int route=-1;
    };
    struct TrafficRoute {
        std::vector<Vec3> path;
        float length,stopArc;
        int signalAxis; // 0: unsignalled, 1: Baishi, 2: Keji/Gangyuan
        bool clear=true;
    };
    std::vector<TrafficRoute> trafficRoutes;
    std::vector<CityVehicle> cityVehicles;
    float trafficClock=0.f;
    // Traffic light emissive materials (EW red/yellow/green, NS red/yellow/green)
    std::array<int,6> trafficLightMats{{-1,-1,-1,-1,-1,-1}};
    std::array<int,96> routeMarkers{};
    std::array<int,2> feet{}, hands{};
    std::array<int,2> doors{};
    std::array<int,3> swans{};
    std::array<Vec2,3> swanPositions{},swanTargets{};
    std::array<float,3> swanHeadings{},swanTimers{};
    std::mt19937 swanRandom{std::random_device{}()};
    void resetSwans();
    Vec2 swanRandomTarget();
    std::array<int,12> slats{};
    std::array<int,3> softActors{};
    std::array<int,2> tablePlayers{}, tableShoulders{}, tableForearms{}, tableLegs{};
    std::array<int,2> tableTorsos{}, tableRackets{};
    std::array<std::array<int,2>,2> tableThighs{}, tableShins{};
    std::array<int,2> tennisPlayers{}, tennisShoulders{}, tennisForearms{}, tennisLegs{}, tennisTorsos{}, tennisRackets{};
    std::array<std::array<int,2>,2> tennisThighs{}, tennisShins{};
    std::array<std::array<int,2>,2> tennisFeet{};
    std::array<int,2> swimActors{};
    std::array<std::array<int,2>,2> swimArms{};
    std::array<SwimState,2> swimming{};
    plan::Route walkingRoute=plan::Route::Bridge;
    std::vector<Vec3> customWalk;
    float distance=0, spin=0, phase=0, stepping=0, direction=1;
    float runningBlend=0,gaitClock=0,turnSway=0,characterTime=0;
    LocomotionState locomotion;
    GuideMotion guideMotionState;
    float guideWalkStride=1.46f,guideRunStride=2.2f;
    plan::WalkSample guideSample(float arc)const;
    float routeLength=plan::walkLength();
    bool doorRequested=false, swanSwimming=false, galleryRequested=false;
    bool barrierRequested=false, louversRequested=false, gymSection=false;
    float doorOpen=0, swanPhase=0, ballTime=-1, galleryLevel=0;
    float barrierRaised=0, louverAngle=0, shotTime=-1;
    float softClock=0;
    int softFloor=0;
    bool softPlaying=false;
    Vec3 galleryLightPos{};
    Vec3 lobbyLightPos{};
    std::vector<Mat4> world;
    std::vector<DrawItem> staticDraws;
    std::vector<int> movingDraws;
    struct WalkSupport {Mat4 inverse;float top,width,depth;};
    std::vector<WalkSupport> walkSupports;
    std::map<std::pair<int,int>,std::vector<std::array<Vec3,3>>> groundSupports;

    int group(std::string name,int parent,Mat4 local=identity(),bool moving=false);
    int groupLayer(std::string name,int parent,int layer,Mat4 local=identity());
    void part(int parent,std::string name,int geometry,int material,Mat4 local,bool shadow=true);
    void box(int parent,const char* name,Vec3 at,Vec3 size,int material,bool shadow=true);
    void polygon(int parent,const char* name,const std::vector<Vec3>& edge,int material,bool shadow=false);
    void strip(int parent,const char* name,const std::vector<Vec3>& line,float width,int material,bool shadow=false);
    void beam(int parent,const char* name,Vec3 a,Vec3 b,float width,float height,int material);
    void addShape(int parent,const char* name,Vertices vertices,int material,bool shadow);
    int customMaterial(unsigned color,float rough=.78f,float metal=0.f,float emission=0.f);
    void addGateGuard(int parent,Vec3 pos,float yaw,float phaseSeed);
    void paint();
    void buildGround();
    void buildNorth();
    void buildLibraryLobby(int library);
    void buildSouth();
    void buildBridge();
    void buildGarden();
    void buildArmillary();
    void buildGuide();
    void buildDistricts();
    void buildExhibits();
    void updateExhibits(float dt);
    void composeExhibits();
    void buildCampusVisits();
    void composeSoftSports();
    void buildSwimmingPools();
    void composeSwimmingPools();
    void bakeStatic();
};
} // namespace campus
