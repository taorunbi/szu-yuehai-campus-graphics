// ============================================================================
// scene.cpp — 基本三维几何生成、材质纹理表、层级场景树与静态空间合批
// 核心图形学要点：
//   1. 程序化生成立方体、圆柱/圆台、球体、圆环、棕榈叶、凹多边形耳切网格与带状道路网格；
//   2. 场景树以 childWorld = parentWorld * childLocal 逐层递推变换（最深层次超过 6 层）；
//   3. 静态不透明节点按（材质、阴影、楼层、24 单位空间格）合批，并利用余子式矩阵保持非均匀缩放法线正确。
// ============================================================================
#include "scene.hpp"
#include "render_visibility.hpp"
#include "architecture_layout.hpp"

#include <algorithm>
#include <map>
#include <numeric>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace campus {
namespace {

Vec3 rgb(unsigned hex) {
    return {((hex>>16)&255)/255.f,((hex>>8)&255)/255.f,(hex&255)/255.f};
}

void append(Vertices& out,Vec3 a,Vec3 b,Vec3 c,Vec3 normal,Vec2 u={},Vec2 v={1,0},Vec2 w={1,1}) {
    if (dot(cross(b-a,c-a),normal)<0) {std::swap(b,c); std::swap(v,w);}
    out.insert(out.end(),{{a,normal,u},{b,normal,v},{c,normal,w}});
}
void face(Vertices& out,Vec3 center,Vec3 u,Vec3 v) {
    const Vec3 a=center-(u+v)*.5f, b=a+u,c=b+v,d=a+v,n=normalize(cross(u,v));
    append(out,a,b,c,n,{0,0},{1,0},{1,1});
    append(out,a,c,d,n,{0,0},{1,1},{0,1});
}

Vertices boxMesh() {
    Vertices v;
    face(v,{0,0,.5f},{1,0,0},{0,1,0});
    face(v,{0,0,-.5f},{-1,0,0},{0,1,0});
    face(v,{0,.5f,0},{1,0,0},{0,0,-1});
    face(v,{0,-.5f,0},{1,0,0},{0,0,1});
    face(v,{.5f,0,0},{0,0,-1},{0,1,0});
    face(v,{-.5f,0,0},{0,0,1},{0,1,0});
    return v;
}

Vertices columnMesh(float top) {
    Vertices out;
    constexpr int count=30;
    for(int i=0;i<count;++i) {
        const float a=2*pi*i/count,b=2*pi*(i+1)/count;
        Vec3 p{std::sin(a),0,std::cos(a)},q{std::sin(b),0,std::cos(b)};
        const Vec3 low{0,-.5f,0},high{0,.5f,0};
        const Vec3 n=normalize(p+q+Vec3{0,1-2*top,0});
        append(out,low+p*.5f,low+q*.5f,high+q*top,n);
        append(out,low+p*.5f,high+q*top,high+p*top,n,{0,0},{1,1},{0,1});
        append(out,high,high+p*top,high+q*top,{0,1,0});
        append(out,low,low+p*.5f,low+q*.5f,{0,-1,0});
    }
    return out;
}

Vertices sphereMesh(int rows,int cols,bool smooth) {
    const auto sample=[rows,cols](int i,int j) {
        const float theta=pi*i/rows,phi=2*pi*j/cols;
        return Vec3{.5f*std::cos(phi)*std::sin(theta),.5f*std::cos(theta),.5f*std::sin(phi)*std::sin(theta)};
    };
    Vertices out;
    for(int r=0;r<rows;++r) {
        for(int c=0;c<cols;++c) {
            const Vec3 a=sample(r,c),b=sample(r+1,c),d=sample(r,c+1),e=sample(r+1,c+1);
            if(r!=rows-1) append(out,a,b,e,normalize(cross(b-a,e-a)*(dot(cross(b-a,e-a),a+b+e)<0?-1.f:1.f)));
            if(r!=0) append(out,a,e,d,normalize(cross(e-a,d-a)*(dot(cross(e-a,d-a),a+e+d)<0?-1.f:1.f)));
        }
    }
    if(smooth) for(Vertex& v:out) v.n=normalize(v.p);
    return out;
}

Vertices ringMesh() {
    // 截面采用有厚度的矩形，宽铜带以环路样条分段生成。
    constexpr int divisions=100;
    Vertices v;
    for(int i=0;i<divisions;++i) {
        const float a=2*pi*i/divisions,b=2*pi*(i+1)/divisions;
        const Vec3 p{std::cos(a),std::sin(a),0},q{std::cos(b),std::sin(b),0};
        const Vec3 edge{0,0,.021f};
        for(float side : {-1.f,1.f}) {
            append(v,p*.47f+edge*side,q*.47f+edge*side,q*.53f+edge*side,{0,0,side});
            append(v,p*.47f+edge*side,q*.53f+edge*side,p*.53f+edge*side,{0,0,side});
        }
        for(float radius : {.47f,.53f}) {
            const Vec3 n=normalize(p+q)*(radius>.5f ? 1.f : -1.f);
            append(v,p*radius-edge,q*radius-edge,q*radius+edge,n);
            append(v,p*radius-edge,q*radius+edge,p*radius+edge,n);
        }
    }
    return v;
}

Vertices palmMesh() {
    Vertices v;
    for(int i=0;i<9;++i) {
        const float t=float(i)/10.f;
        const float next=t+.13f;
        const Vec3 p{0,.56f*std::sin(pi*t)-.21f*t,t*1.62f};
        const Vec3 q{0,.56f*std::sin(pi*next)-.21f*next,next*1.62f};
        for(float side : {-1.f,1.f}) {
            const Vec3 tip=q+Vec3{side*.32f*std::sin(pi*(t+.085f)),-.11f,.11f};
            const Vec3 front=normalize(cross(q-p,tip-p))*side;
            append(v,p,q,tip,front);
            append(v,p,q,tip,front*(-1));
        }
    }
    return v;
}

float uprightArea(Vec3 a,Vec3 b,Vec3 c) { return cross(b-a,c-a).y; }

Vertices polygonMesh(std::vector<Vec3> edge) {
    // 耳切三角化允许湖岸轮廓有凹角。沿 Y 方向保持统一正面。
    float area=0;
    for(size_t i=0;i<edge.size();++i) area+=cross(edge[i],edge[(i+1)%edge.size()]).y;
    if(area<0) std::reverse(edge.begin(),edge.end());
    std::vector<size_t> left(edge.size());
    std::iota(left.begin(),left.end(),0);
    auto uv=[](Vec3 p) {return Vec2{p.x/16,-p.z/16};};
    Vertices out;
    while(left.size()>3) {
        bool clipped=false;
        for(size_t i=0;i<left.size();++i) {
            const size_t ip=left[(i+left.size()-1)%left.size()],ic=left[i],in=left[(i+1)%left.size()];
            const Vec3 a=edge[ip],b=edge[ic],c=edge[in];
            if(uprightArea(a,b,c)<.00001f) continue;
            bool occupied=false;
            for(size_t k:left) {
                if(k==ip||k==ic||k==in) continue;
                const Vec3 p=edge[k];
                if(uprightArea(a,b,p)>=0 && uprightArea(b,c,p)>=0 && uprightArea(c,a,p)>=0) {
                    occupied=true;
                    break;
                }
            }
            if(occupied) continue;
            append(out,a,b,c,{0,1,0},uv(a),uv(b),uv(c));
            left.erase(left.begin()+i);
            clipped=true;
            break;
        }
        if(!clipped) throw std::runtime_error("Invalid ground polygon. Check campus outline points.");
    }
    if(left.size()==3) {
        const Vec3 a=edge[left[0]],b=edge[left[1]],c=edge[left[2]];
        append(out,a,b,c,{0,1,0},uv(a),uv(b),uv(c));
    }
    return out;
}

Vec3 perpendicular(Vec3 direction) { return normalize({direction.z,0,-direction.x}); }

Vertices ribbonMesh(const std::vector<Vec3>& line,float width) {
    // 中线点同时提供标高。转角点共享两侧边线，避免桥面或道路接缝张开。
    std::vector<Vec3> sides;
    for(size_t i=0;i<line.size();++i) {
        const Vec3 before=perpendicular(i>0 ? line[i]-line[i-1] : line[1]-line[0]);
        const Vec3 after=perpendicular(i+1<line.size() ? line[i+1]-line[i] : line.back()-line[line.size()-2]);
        const Vec3 diagonal=normalize(before+after);
        sides.push_back(diagonal*(width*.5f/std::max(.55f,dot(diagonal,before))));
    }
    Vertices v;
    float along=0;
    for(size_t i=1;i<line.size();++i) {
        const Vec3 a=line[i-1]-sides[i-1], b=line[i-1]+sides[i-1], c=line[i]+sides[i], d=line[i]-sides[i];
        Vec3 n=normalize(cross(b-a,d-a));
        if(n.y<0) n=n*(-1);
        const float next=along+length(line[i]-line[i-1])/width;
        append(v,a,b,c,n,{0,along},{1,along},{1,next});
        append(v,a,c,d,n,{0,along},{1,next},{0,next});
        along=next;
    }
    return v;
}

} // namespace

Mat4 placement(Vec3 at,Vec3 size,float yaw) {
    return translation(at)*rotationY(yaw)*scaling(size);
}
Mat4 signPose(Vec3 at,float width,float height,float yaw) {
    return translation(at)*rotationY(yaw)*rotationX(pi*.5f)*scaling({width,1,height});
}

Scene::Scene(const std::filesystem::path&characterDirectory,bool deferTraffic) : shapes(ShapeCount) {
    shapes[Cube]=boxMesh();
    face(shapes[GroundQuad],{},{1,0,0},{0,0,-1});
    shapes[Cylinder]=columnMesh(.5f);
    shapes[Frustum]=columnMesh(.20f);
    shapes[Ball]=sphereMesh(10,16,true);
    shapes[Crown]=sphereMesh(6,9,false);
    shapes[Ring]=ringMesh();
    shapes[PalmLeaf]=palmMesh();
    paint();
    root=group("深圳大学粤海校区",-1);
    buildGround();
    buildNorth();
    buildSouth();
    buildDistricts();
    buildBridge();
    buildGarden();
    buildArmillary();
    buildGuide();
    buildExhibits();
    buildCampusVisits();
    buildSwimmingPools();
    if(!characterDirectory.empty())buildCharacters(characterDirectory);
    for(int& marker:routeMarkers) {
        marker=group("自主导航路面引导标记",root,identity(),true);
        part(marker,"金色步行路标",Cube,GoldAccent,identity(),false);
    }
    reset();
    bakeStatic();
    compose();
    if(!deferTraffic){ prepareTraffic(); compose(); }
}

int Scene::customMaterial(unsigned color,float rough,float metal,float emission) {
    materials.push_back({rgb(color),rough,metal,emission,0,{1,1},Matte,1.f,false});
    return int(materials.size())-1;
}

void Scene::paint() {
    textures={"","grass.tga","stone.tga","plaza.tga","concrete.tga","glass.tga","asphalt.tga",
              "north.tga","south.tga","art.tga","science.tga","bridge.tga","sangtian.tga",
              "gate-lide.tga","gate-ligong.tga","gate-liye.tga","gate-liyan.tga","gate-lizhi.tga","gate-lixin.tga",
              "gate-zhiyuan.tga","gate-zhixin.tga","gate-zhicheng.tga","gate-zhiheng.tga","gate-zhihe.tga",
              "soft-hall.tga","hospital.tga","new-bridge.tga","dorm-spring.tga","dorm-summer.tga",
              "dorm-autumn.tga","dorm-winter.tga","science-l1.tga","science-l2.tga","science-l3.tga",
              "zhiteng.tga","huixing.tga","swim-north.tga","swim-south.tga",
              "library-circulation.tga","library-electronic.tga","archives.tga"};
    materials.resize(Count);
    auto material=[&](Paint p,unsigned color,float rough=.78f,float metal=0,float emissive=0,
                      int texture=0,Vec2 repeat={1,1},Surface surface=Matte,float alpha=1) {
        materials[p]={rgb(color),rough,metal,emissive,texture,repeat,surface,alpha};
    };
    material(Grass,0xafb794,.95f,0,0,1,{20,20});
    material(Lawn,0xb2bc8a,.95f,0,0,1,{4,8});
    material(Stone,0xf7efe0,.76f,0,0,2,{3,3});
    material(Paving,0xf1e7d6,.79f,0,0,3,{1,1});
    material(Concrete,0xd9dfd9,.82f,0,0,4,{2,2});
    material(RoofStone,0xe0dad0,.82f,0,0,2,{3,3});
    material(Plaster,0xf6f3e8,.75f,0,0,4,{3,3});
    material(Brick,0xa96c55,.83f,0,0,4,{1,4});
    material(GlassBlue,0xc4dde4,.23f,.28f,.035f,5,{1,1});
    material(WindowDark,0x4c6467,.41f,.14f,.03f);
    material(WindowPale,0xa1b8b4,.27f,.22f,.07f);
    material(Metal,0x697c80,.34f,.53f);
    material(Copper,0x99865f,.33f,.52f);
    material(Brass,0xe3c591,.28f,.62f);
    material(BaseStone,0x7d7870,.92f);
    material(Pond,0x305856,.20f,.25f,0,0,{1,1},Water);
    material(Lake,0x285d60,.28f,.18f,0,0,{1,1},Water);
    material(PoolRim,0xd1c2a8,.75f);
    material(Road,0x686f73,.93f,0,0,6,{1,3});
    material(RoadMark,0xffe7b4,.87f);
    material(CourtGreen,0x7aab79,.93f);
    material(CourtRed,0xb86a57,.93f);
    material(CourtBlue,0x6b9ab2,.93f);
    material(CourtLine,0xe8f1e5,.96f,0,.13f);
    material(Bark,0x726452,.85f);
    material(LeafDeep,0x4e6e4e,.92f);
    material(LeafMid,0x789759,.92f);
    material(LeafLight,0xa1af6c,.92f);
    material(GardenBorder,0xa5ac8f,.85f);
    material(Light,0xffd089,.38f,0,.95f);
    material(Purple,0x65436e,.73f);
    material(PaleCloth,0xe4e3cf,.73f);
    material(Skin,0xd0a47f,.74f);
    material(Hair,0x333531,.9f);
    material(GoldAccent,0xe4b25f,.76f);
    material(PoolCyan,0x59b8c9,.27f,.14f,.04f);
    material(LobbyGlass,0xc8ddda,.29f,.14f,0,0,{1,1},Glazing,.44f);
    material(SignNorth,0xffffff,.86f,0,.09f,7,{1,1},Decal);
    material(SignSouth,0xffffff,.86f,0,.09f,8,{1,1},Decal);
    material(SignArt,0xffffff,.86f,0,.09f,9,{1,1},Decal);
    material(SignScience,0xffffff,.86f,0,.09f,10,{1,1},Decal);
    material(SignBridge,0xffffff,.86f,0,.09f,11,{1,1},Decal);
    material(SignSangtian,0xffffff,.86f,0,.09f,12,{1,1},Decal);
    material(BridgeRoof,0xe2e6de,.66f,.13f,0,4,{3,1});
    material(GalleryLight,0x36525f,.52f);
    material(GymRoof,0xf4ecd7,.82f,0,0,2,{3,3});
    material(CourtWood,0xd7aa77,.39f,0,0,2,{5,8});
    material(BarrierRed,0xc63034,.55f);
    material(Basketball,0xe28038,.67f);
    for(int p=SignGateLide;p<=SignArchives;++p)
        material(static_cast<Paint>(p),0xffffff,.86f,0,.12f,13+p-SignGateLide,{1,1},Decal);
    // 档案馆“岁月如金”篆刻凹槽深朱红色材质，用于印章立面高对比阴刻槽壁。
    material(SealRed,0x851d23,.68f,.04f,0);
    // 杜鹃山粉紫杜鹃花丛与山腰裸露岩石材质（不开启树冠风摆）。
    material(AzaleaPink,0xc8587e,.86f,0,0);
    material(MountainRock,0x7d796f,.91f,0,0,2,{2,2});
}

int Scene::group(std::string name,int parent,Mat4 local,bool moving) {
    nodes.push_back({std::move(name),local,parent,-1,-1,true,moving || (parent>=0 && nodes[parent].moving),
                     parent>=0 ? nodes[parent].layer : 0});
    return int(nodes.size())-1;
}
int Scene::groupLayer(std::string name,int parent,int layer,Mat4 local) {
    const int index=group(std::move(name),parent,local);
    nodes[index].layer=layer;
    return index;
}
void Scene::part(int parent,std::string name,int geometry,int material,Mat4 local,bool shadow) {
    nodes.push_back({std::move(name),local,parent,geometry,material,shadow,nodes[parent].moving,nodes[parent].layer});
}
void Scene::box(int p,const char* name,Vec3 at,Vec3 size,int material,bool casts) {
    part(p,name,Cube,material,placement(at,size),casts);
}
void Scene::addShape(int p,const char* name,Vertices vertices,int material,bool shadow) {
    shapes.push_back(std::move(vertices));
    part(p,name,int(shapes.size()-1),material,identity(),shadow);
}
void Scene::polygon(int p,const char* name,const std::vector<Vec3>& edge,int material,bool shadow) {
    addShape(p,name,polygonMesh(edge),material,shadow);
}
void Scene::strip(int p,const char* name,const std::vector<Vec3>& line,float width,int material,bool shadow) {
    addShape(p,name,ribbonMesh(line,width),material,shadow);
}
void Scene::beam(int p,const char* name,Vec3 a,Vec3 b,float width,float height,int material) {
    const Vec3 z=normalize(b-a),x=normalize(cross({0,1,0},z)),y=cross(z,x);
    Mat4 m=identity();
    m.m[0]=x.x*width; m.m[1]=x.y*width; m.m[2]=x.z*width;
    m.m[4]=y.x*height; m.m[5]=y.y*height; m.m[6]=y.z*height;
    m.m[8]=b.x-a.x; m.m[9]=b.y-a.y; m.m[10]=b.z-a.z;
    const Vec3 midpoint=(a+b)*.5f;
    m.m[12]=midpoint.x; m.m[13]=midpoint.y; m.m[14]=midpoint.z;
    part(p,name,Cube,material,m);
}

void Scene::buildGuide() {
    guide=group("过桥导览员",root,identity(),true);
    const int body=group("躯干",guide);
    const int clothes=group("外套及背包",body);
    part(clothes,"紫色外套",Frustum,Purple,placement({0,1.15f,0},{.47f,.58f,.30f}));
    box(clothes,"帆布背包",{0,1.21f,-.21f},{.34f,.43f,.16f},GoldAccent);
    box(clothes,"背包扣",{0,1.17f,-.297f},{.24f,.045f,.017f},Metal);
    const int head=group("头部",body);
    part(head,"脖子",Cylinder,Skin,placement({0,1.441f,.02f},{.115f,.15f,.115f}));
    part(head,"脸",Ball,Skin,placement({0,1.61f,.03f},{.267f,.316f,.252f}));
    part(head,"头发",Ball,Hair,placement({0,1.707f,.007f},{.287f,.198f,.271f}));
    for(int i=0;i<2;++i) {
        const float side=i==0 ? -1.f : 1.f;
        feet[i]=group("髋关节",guide,translation({side*.109f,.885f,0}));
        const int ankle=group("踝与鞋",feet[i],translation({0,-.79f,0}));
        box(feet[i],"裤腿",{0,-.395f,0},{.165f,.80f,.178f},WindowDark);
        box(ankle,"运动鞋",{0,-.021f,.066f},{.18f,.114f,.28f},PaleCloth);
        hands[i]=group("肩关节",body,translation({side*.225f,1.34f,0}));
        part(hands[i],"袖口",Frustum,Purple,placement({0,-.20f,0},{.134f,.42f,.145f}));
        part(hands[i],"手",Ball,Skin,placement({0,-.448f,0},{.110f,.152f,.113f}));
    }
}

void Scene::reset() {
    selectRoute(plan::Route::Bridge);
    spin=doorOpen=swanPhase=galleryLevel=characterTime=0;
    guideMotionState={};
    shuttleDistance=shuttleWheelSpin=0;
    shuttleArcs={};shuttleSpins={};shuttlesReady=false;shuttleYieldTimer=0.f;shuttleYieldBusIndex=-1;shuttleYieldBusPos={};trafficClock=0.f;
    for(std::size_t i=0;i<cityVehicles.size();++i) {
        auto& v=cityVehicles[i];
        v.wheelSpin=0.f;
        if(!trafficRoutes.empty() && v.route>=0 && v.route<int(trafficRoutes.size())) {
            const float L=std::max(1.f,trafficRoutes[v.route].length);
            v.arc=std::fmod(float(i)*7.3f,L);
        }
    }
    constexpr std::array<float,4> runnerStarts{{.06f,.31f,.58f,.83f}};
    int runnerIdx=0;
    for(auto& w:campusWalkers) {
        if(w.runner) { w.dist=w.length*runnerStarts[runnerIdx%4]; ++runnerIdx; }
        else { w.from=w.to=-1; w.dist=0.f; w.lateral=.52f; }
    }
    placeWalkers();
    barrierRaised=louverAngle=0;
    ballTime=shotTime=-1;
    doorRequested=galleryRequested=false;
    swanSwimming=true;
    resetSwans();
    barrierRequested=louversRequested=gymSection=false;
    softFloor=0;
    softClock=0;
    softPlaying=false;
    swimming={};
}

void Scene::setSportsFloor(int floor) {
    softFloor=std::clamp(floor,0,3);
    if(softFloor==0) softPlaying=false;
}

void Scene::toggleSports() {
    if(softFloor>0) softPlaying=!softPlaying;
}

static constexpr std::size_t swimIndex(Exhibit exhibit) {
    return exhibit==Exhibit::SouthSwim ? 1 : 0;
}

SwimState Scene::swimState(Exhibit exhibit) const {
    return isSwimming(exhibit) ? swimming[swimIndex(exhibit)] : SwimState{};
}

void Scene::setSwimView(Exhibit exhibit,bool open) {
    if(!isSwimming(exhibit)) return;
    SwimState& state=swimming[swimIndex(exhibit)];
    state.open=open;
    if(!open) state.playing=false;
}

void Scene::closeSwimmingHalls() {
    setSwimView(Exhibit::NorthSwim,false);
    setSwimView(Exhibit::SouthSwim,false);
}

void Scene::toggleSwimming(Exhibit exhibit) {
    if(!isSwimming(exhibit)) return;
    SwimState& state=swimming[swimIndex(exhibit)];
    if(state.open) state.playing=!state.playing;
}

void Scene::setSwimLane(Exhibit exhibit,int lane) {
    if(!isSwimming(exhibit) || lane<0 || lane>2) return;
    SwimState& state=swimming[swimIndex(exhibit)];
    if(state.lane!=lane) {
        state.lane=lane;
        state.clock=0;
    }
}

void Scene::selectRoute(plan::Route route) {
    customWalk.clear();
    walkingRoute=route;
    routeLength=plan::walkLength(route);
    distance=phase=stepping=runningBlend=gaitClock=turnSway=0;
    shuttleYieldTimer=0.f; shuttleYieldBusIndex=-1;
    direction=1;
    const Vec3 facing=guideDirection();locomotion.reset(std::atan2(facing.x,facing.z));
}

bool Scene::selectCustomRoute(std::vector<Vec3> points) {
    if(points.size()<2) return false;
    float total=0;
    for(std::size_t i=1;i<points.size();++i) {
        const float edge=length(points[i]-points[i-1]);
        if(!std::isfinite(edge) || edge<.0001f) return false;
        total+=edge;
    }
    customWalk=std::move(points);
    placeWalkers();
    routeLength=total;
    restartWalk();
    return true;
}

void Scene::restartWalk() {
    distance=phase=stepping=runningBlend=gaitClock=turnSway=0;
    shuttleYieldTimer=0.f; shuttleYieldBusIndex=-1;
    direction=1;
    const Vec3 facing=guideDirection();locomotion.reset(std::atan2(facing.x,facing.z));
}

void Scene::update(float dt,int walkDirection,int ringDirection,bool running) {
    characterTime+=dt;
    spin=std::remainder(spin+ringDirection*79.f*dt,360.f);
    float targetSpeed=(running?3.5f:walkSpeed)*walkDirection;
    if((distance<=0&&targetSpeed<0)||(distance>=routeLength&&targetSpeed>0))targetSpeed=0;
    const float next=std::clamp(distance+locomotion.advance(dt,targetSpeed),0.f,routeLength);
    const float signedDisplacement=next-distance,displacement=std::abs(signedDisplacement);
    if(displacement>0) direction=signedDisplacement>0?1.f:-1.f;
    distance=next;
    // 以走过的距离推进步态，停下时平滑过渡到站姿。
    locomotion.travel(displacement,guideWalkStride,guideRunStride);
    phase=locomotion.phase*(2*pi);stepping=locomotion.moving;runningBlend=locomotion.running;
    if(displacement>0)gaitClock+=dt;
    const Vec3 heading=guideDirection();
    locomotion.face(std::atan2(heading.x,heading.z),dt);turnSway=locomotion.turnRate;
    updateExhibits(dt);
    if(softPlaying) softClock+=dt;
    for(SwimState& state:swimming) if(state.playing) state.clock+=dt;
}

static plan::WalkSample onCustomWalk(const std::vector<Vec3>& points,float distance) {
    for(std::size_t i=1;i<points.size();++i) {
        const Vec3 delta=points[i]-points[i-1];
        const float span=length(delta);
        if(distance<=span || i==points.size()-1)
            return {points[i-1]+delta*std::clamp(distance/span,0.f,1.f),delta/span};
        distance-=span;
    }
    return {};
}

plan::WalkSample Scene::guideSample(float arc)const{
    if(!customWalk.empty())return roundedWalk(customWalk.data(),customWalk.size(),arc);
    const auto&path=plan::path(walkingRoute);return roundedWalk(path.points,path.count,arc);
}
Vec3 Scene::guidePosition() const {
    Vec3 p=guideSample(distance).position+Vec3{0,.005f,0};
    // The new bridge has a 0.021-unit asphalt layer above the route.
    if(!customRouteActive() && walkingRoute==plan::Route::NewBridge)
        p.y+=smoothUnit((p.y-.12f)/.26f)*.021f;
    const float pathHeight=p.y;
    const auto support=groundSupports.find({int(std::floor(p.x/8)),int(std::floor(p.z/8))});
    if(support!=groundSupports.end())for(const auto&t:support->second){
        const Vec3 a=t[0],b=t[1],c=t[2];const float area=(b.z-c.z)*(a.x-c.x)+(c.x-b.x)*(a.z-c.z);
        if(std::abs(area)<1e-8f)continue;
        const float u=((b.z-c.z)*(p.x-c.x)+(c.x-b.x)*(p.z-c.z))/area;
        const float v=((c.z-a.z)*(p.x-c.x)+(a.x-c.x)*(p.z-c.z))/area,w=1-u-v;
        if(u>=-1e-5f&&v>=-1e-5f&&w>=-1e-5f){const float height=a.y*u+b.y*v+c.y*w;
            if(height>=pathHeight-.015f&&height<pathHeight+.25f)p.y=std::max(p.y,height+.012f);}
    }
    for(const auto&deck:walkSupports){
        if(deck.top<pathHeight-.03f||deck.top>pathHeight+.75f)continue;
        const Vec3 local=transformPoint(deck.inverse,p);
        const float x=std::max(0.f,std::abs(local.x)-.5f)*deck.width;
        const float z=std::max(0.f,std::abs(local.z)-.5f)*deck.depth;
        const float blend=1-smoothUnit(std::sqrt(x*x+z*z)/1.25f);
        p.y=std::max(p.y,pathHeight+(deck.top+.012f-pathHeight)*blend);
    }
    const Vec3 local=transformPoint(rotationY(-plan::artBuildingYaw),p-plan::at(plan::artBuilding));
    if(std::abs(local.x-3.15f)<2.425f&&std::abs(local.z+5.40f)<1.21f&&std::abs(p.y-2.185f)<.05f)
        p.y=2.220f; // corridor stone surface is y=2.215, not the route centre at 2.18.
    return p;
}
Vec3 Scene::guideDirection() const {
    return guideSample(distance).direction*direction;
}

// 逐帧递推动态节点世界矩阵（childWorld = parentWorld * local），并根据场馆剖视层筛选可见绘制项。
void Scene::compose() {
    for(std::size_t i=0;i<routeMarkers.size();++i) {
        Mat4 marker=translation({0,-350,0});
        if(!customWalk.empty()) {
            const auto sample=onCustomWalk(customWalk,routeLength*(float(i)+.5f)/routeMarkers.size());
            marker=translation(sample.position+Vec3{0,.055f,0})*
                   rotationY(std::atan2(sample.direction.x,sample.direction.z))*scaling({.11f,.035f,.40f});
        }
        nodes[routeMarkers[i]].local=marker;
    }
    nodes[guide].local=translation(guidePosition())*rotationY(locomotion.yaw);
    nodes[armillary].local=rotationY(radians(spin));
    for(int i=0;i<2;++i) {
        const float side=i==0 ? -1.f : 1.f, swing=std::sin(phase)*.31f*side*stepping;
        nodes[feet[i]].local=translation({side*.109f,.885f,0})*rotationX(swing);
        nodes[hands[i]].local=translation({side*.225f,1.34f,0})*rotationX(-swing*.76f);
    }
    composeExhibits();
    composeSoftSports();
    composeSwimmingPools();
    composeCharacters();
    for(size_t i=0;i<nodes.size();++i)
        if(nodes[i].moving) world[i]=world[nodes[i].parent]*nodes[i].local;
    // 主场景、阴影和反射共用可见性，以楼层或场馆剖视选择对应的模型。
    const int activeLayer=softFloor==0 ? 4 : softFloor;
    const int northSwimLayer=swimming[0].open ? 6 : 5;
    const int southSwimLayer=swimming[1].open ? 8 : 7;
    const auto visible=[=](int layer){
        return layer==0 || layer==activeLayer || layer==northSwimLayer || layer==southSwimLayer;
    };
    drawItems.clear();
    for(const DrawItem& item:staticDraws)
        if(visible(item.layer) && (!gymSection || item.material!=GymRoof)) drawItems.push_back(item);
    for(int i:movingDraws) {
        const Node& node=nodes[i];
        if(visible(node.layer)) drawItems.push_back({world[i],node.geometry,node.material,node.shadow,node.layer});
    }
}

void Scene::bakeStatic() {
    // 静态不透明网格按材质及投影状态合批。变换后的法线使用线性矩阵余子式。
    // 可动物体保留节点矩阵，便于逐帧更新并供阴影和反射共同使用。
    std::map<std::tuple<int,bool,int,int,int>,Vertices> batches;
    world.resize(nodes.size());
    for(size_t i=0;i<nodes.size();++i) {
        const Node& n=nodes[i];
        const Mat4 m=n.parent<0 ? n.local : world[n.parent]*n.local;
        world[i]=m;
        if(n.geometry==Cube && n.name.find("平台")!=std::string::npos &&
           n.material!=BridgeRoof && n.material!=Metal && n.material!=WindowDark){
            bool onBridge=false;for(int p=int(i);p>=0;p=nodes[p].parent)if(nodes[p].name.find("桥")!=std::string::npos){onBridge=true;break;}
            Mat4 inverse;
            if(onBridge&&std::abs(m.m[1])+std::abs(m.m[9])<.001f&&inverseAffine(m,inverse))
                walkSupports.push_back({inverse,transformPoint(m,{0,.5f,0}).y,length({m.m[0],m.m[1],m.m[2]}),length({m.m[8],m.m[9],m.m[10]})});
        }
        if(n.geometry<0) continue;
        if(n.moving) { movingDraws.push_back(int(i)); continue; }
        if(n.material==Stone||n.material==BaseStone||n.material==Paving||n.material==Road||n.material==Concrete){
            const auto&v=shapes[n.geometry];
            for(std::size_t k=0;k+2<v.size();k+=3){const Vec3 a=transformPoint(m,v[k].p),b=transformPoint(m,v[k+1].p),c=transformPoint(m,v[k+2].p);
                if(std::max({a.y,b.y,c.y})>.4f||std::min({a.y,b.y,c.y})<.06f||normalize(cross(b-a,c-a)).y<.85f)continue;
                const int x0=int(std::floor(std::min({a.x,b.x,c.x})/8)),x1=int(std::floor(std::max({a.x,b.x,c.x})/8));
                const int z0=int(std::floor(std::min({a.z,b.z,c.z})/8)),z1=int(std::floor(std::max({a.z,b.z,c.z})/8));
                for(int x=x0;x<=x1;++x)for(int z=z0;z<=z1;++z)groundSupports[{x,z}].push_back({a,b,c});
            }
        }
        if(materials[n.material].surface==Glazing) {
            staticDraws.push_back({m,n.geometry,n.material,n.shadow,n.layer});
            continue;
        }
        // 材质合批同时保留约 24 单位空间分区，供视锥剔除跳过远处片区。
        Vec3 localCenter{};
        if(n.geometry>=ShapeCount && !shapes[n.geometry].empty()) {
            Vec3 low=shapes[n.geometry].front().p, high=low;
            for(const Vertex& vertex:shapes[n.geometry]) {
                low={std::min(low.x,vertex.p.x),std::min(low.y,vertex.p.y),std::min(low.z,vertex.p.z)};
                high={std::max(high.x,vertex.p.x),std::max(high.y,vertex.p.y),std::max(high.z,vertex.p.z)};
            }
            localCenter=(low+high)*.5f;
        }
        const Vec3 center=transformPoint(m,localCenter);
        const int cellX=int(std::floor(center.x/24.f)),cellZ=int(std::floor(center.z/24.f));
        Vertices& output=batches[{n.material,n.shadow,n.layer,cellX,cellZ}];
        const Vec3 x{m.m[0],m.m[1],m.m[2]},y{m.m[4],m.m[5],m.m[6]},z{m.m[8],m.m[9],m.m[10]};
        const Vec3 nx=cross(y,z),ny=cross(z,x),nz=cross(x,y);
        const float sign=dot(x,nx)<0 ? -1.f : 1.f;
        for(const Vertex& input:shapes[n.geometry]) {
            const Vec3 normal=normalize((nx*input.n.x+ny*input.n.y+nz*input.n.z)*sign);
            output.push_back({transformPoint(m,input.p),normal,input.uv});
        }
    }
    // 自定义静态网格的顶点已进入合批缓冲，上传前释放原始副本。
    for(const Node& n:nodes)
        if(n.geometry>=ShapeCount && !n.moving && materials[n.material].surface!=Glazing)
            Vertices{}.swap(shapes[n.geometry]);
    for(auto& batch:batches) {
        shapes.push_back(std::move(batch.second));
        const auto [material,shadow,layer,cellX,cellZ]=batch.first;
        (void)cellX;
        (void)cellZ;
        staticDraws.push_back({identity(),int(shapes.size()-1),material,shadow,layer});
    }
}

// 统计场景层级树最大深度（课程要求至少 4 层，本工程人物关节与建筑展项最深达 6~7 层）。
int Scene::depth() const {
    std::vector<int> levels(nodes.size(),1);
    int maximum=1;
    for(size_t i=0;i<nodes.size();++i) {
        if(nodes[i].parent>=0) levels[i]=levels[nodes[i].parent]+1;
        maximum=std::max(maximum,levels[i]);
    }
    return maximum;
}

} // namespace campus

