#include "cinematic_camera.hpp"
#include "district_layout.hpp"
#include "tour_locations.hpp"
#include <chrono>
#include <fstream>
#include <iostream>
#include <map>
using namespace campus;
int main(int argc,char**argv){
 Scene s(argc>1?std::filesystem::u8path(argv[1]):std::filesystem::path{},true);CameraObstacles q;q.rebuild(s);
 s.prepareTraffic(&q);s.compose();q.sync(s);
 std::cout<<"Occluder triangles "<<q.triangleCount()<<" mobile "<<q.movingTriangleCount()<<" nodes "<<s.nodes.size()<<"\n";
 std::map<int,int> counts;for(auto&n:s.nodes)if(n.moving&&n.geometry>=0&&std::find(s.dynamicShapes.begin(),s.dynamicShapes.end(),n.geometry)==s.dynamicShapes.end())counts[n.material]+=int(s.shapes[n.geometry].size()/3);
 for(auto p:counts)if(p.second>2000)std::cout<<"moving material "<<p.first<<" triangles "<<p.second<<"\n";
 std::ofstream csv("../../../.work/campus-safety.csv");csv<<"route,frame,progress,blocked,cuts,eye_x,eye_y,eye_z,root_x,root_y,root_z,query_ms\n";
 int failures=0,count=0;double total=0,max=0;
 std::vector<const Node*> runners,walkers,shuttleNodes;
 float minGuide=1e6f,minStart=1e6f,minBus=1e6f,minPeople=1e6f;

 int buses=0,students=0,ballSites=0;
 for(const auto& n:s.nodes){
  if(n.name=="田径场跑者")runners.push_back(&n);
  if(n.name=="荔园小巴"){++buses;shuttleNodes.push_back(&n);}
  if(n.name=="校园行人"){++students;walkers.push_back(&n);}
  if(n.name=="上文山湖拱桥"||n.name.find("候车亭")!=std::string::npos)++failures;
 }
 for(const auto& site:landmarks)if(site.exhibit==Exhibit::Ball){
  ++ballSites;
  if(length(plan::at(site.point)-plan::at(plan::seasideFootball))>.01f)++failures;
 }
 if(ballSites!=1||runners.size()!=4||buses!=6||students<22)++failures;
 const Mat4 toField=rotationY(-plan::athleticYaw)*translation(plan::at(plan::athleticField)*-1.f);
 std::vector<const Node*> vehicles;
 for(const auto& n:s.nodes)if(n.name=="荔园小巴"||n.name=="城市机动车辆")vehicles.push_back(&n);
 float gateClearance=1e6f,nearestCar=1e6f;
 constexpr float dt=1.f/60;
 for(bool running:{true,false})for(int route=0;route<plan::routeCount;++route){
  const bool bridge=route==int(plan::Route::Bridge)||route==int(plan::Route::NewBridge);
  if(!running&&!bridge)continue;
  s.selectRoute(static_cast<plan::Route>(route));CinematicCamera c;c.enter();c.toggle();int blocked=0; float peak=0; Vec3 lastEye{}; int fronts=0,sides=0;
  for(int i=0;i<7200;++i){s.update(dt,1,0,running);s.compose();
   const auto horizontal=[](Vec3 a,Vec3 b){Vec3 d=a-b;d.y=0;return length(d);};
   const Vec3 guide=s.guidePosition();
   for(size_t k=0;k<walkers.size();++k){
    const Vec3 p=transformPoint(walkers[k]->local,{});
    const float gap=horizontal(p,guide);
    minGuide=std::min(minGuide,gap);
    if(bridge&&gap<3.f)++failures;
    minStart=std::min(minStart,horizontal(p,plan::routes[route].points[0]));
    for(auto* bus:shuttleNodes)minBus=std::min(minBus,horizontal(p,transformPoint(bus->local,{})));
    for(size_t j=0;j<k;++j)minPeople=std::min(minPeople,horizontal(p,transformPoint(walkers[j]->local,{})));
   }
   for(const auto* runner:runners){
    const Vec3 p=transformPoint(toField*runner->local,{});
    const float dz=std::max(0.f,std::abs(p.z)-5.3f);
    const float r=std::sqrt(p.x*p.x+dz*dz);
    if(r<4.31f||r>5.75f)++failures;
   }
   for(const Node* v:vehicles){
    const Vec3 p=transformPoint(v->local,{});
    if(v->name=="城市机动车辆"){nearestCar=std::min(nearestCar,length(p-plan::at(plan::gateZhiyuan)));continue;}
    for(auto target:{plan::at(plan::gateZhiyuan),plan::walk.back()}){
     Vec3 d=p-target;d.y=0;gateClearance=std::min(gateClearance,length(d));
    }
   }
   auto start=std::chrono::steady_clock::now();q.sync(s);auto synced=std::chrono::steady_clock::now();Camera raw{s.guidePosition()+Vec3{0,2,5},s.guidePosition()+Vec3{0,1,0},radians(43)};
   c.update(dt,s.guidePosition(),s.guideFacing(),1.6f,q,raw,false,s.guideProgress()>=.9999f,false,s.shuttleYieldShowcase(),s.shuttleYieldTarget(),&s);
   double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();total+=ms;max=std::max(max,ms);++count;
   if(route==0&&i==0)std::cout<<"sync "<<std::chrono::duration<double,std::milli>(synced-start).count()<<" director "<<ms-std::chrono::duration<double,std::milli>(synced-start).count()<<"\n";
   const auto e=c.camera().eye,r=s.guidePosition();if(i){
    const float jump=length(e-lastEye);
    if(jump>.32f)std::cout<<"jump "<<route<<" "<<s.guideProgress()<<" "<<jump<<" y "<<r.y<<"\n";
    peak=std::max(peak,jump);
   }
   Vec3 view=e-r; view.y=0;
   const float facing=dot(normalize(view),s.guideFacing());
   fronts+=facing>.65f;
   sides+=std::abs(facing)<.60f;
   lastEye=e;
   csv<<route<<','<<i<<','<<s.guideProgress()<<','<<c.blocked()<<','<<c.cuts<<','<<e.x<<','<<e.y<<','<<e.z<<','<<r.x<<','<<r.y<<','<<r.z<<','<<ms<<'\n';
   if(c.blocked()){++blocked;if(blocked<3){std::cout<<"blocked route "<<route<<" progress "<<s.guideProgress()<<" root "<<r.x<<','<<r.y<<','<<r.z<<"\n";
     for(float y:{.13f,.85f,1.68f}){const Vec3 p=r+Vec3{0,y,0};const bool hit=q.blocked(r+s.guideFacing()*3.f+Vec3{0,1,0},p,.018f);auto t=q.lastHit;int mat=-1;for(auto&d:s.cameraStaticItems())if(d.geometry==t.geometry){mat=d.material;break;}
      std::cout<<"anchor "<<y<<" hit "<<hit<<" geom "<<t.geometry<<" mat "<<mat<<" tri "<<t.a.x<<','<<t.a.y<<','<<t.a.z<<" / "<<t.b.x<<','<<t.b.y<<','<<t.b.z<<" / "<<t.c.x<<','<<t.c.y<<','<<t.c.z<<"\n";}
   }}
   else if(!q.safe(c.camera(),r,1.6f)){std::cout<<"UNSAFE final camera\n";++failures;}
   if(s.guideProgress()>=1)break;
  }
  if(s.guideProgress()<.9999f || peak>.32f || (bridge && (fronts<30 || sides<10)))++failures;
  std::cout<<(running?"Run ":"Walk ");
  failures+=blocked;std::cout<<"Route "<<route<<" blocked "<<blocked<<" cuts "<<c.cuts<<" peak "<<peak<<" fronts "<<fronts<<" sides "<<sides<<"\n";
 }
 std::cout<<"Pedestrian gaps: guide "<<minGuide<<" start "<<minStart<<" shuttle "<<minBus<<" peers "<<minPeople<<"\n";
 if(minGuide<1.45f||minStart<5.99f||minBus<1.9f||minPeople<.95f)++failures;
 std::cout<<"Gate clearance "<<gateClearance<<" vehicles "<<vehicles.size()<<"\n";
 std::cout<<"nearest city car to Zhiyuan="<<nearestCar<<"\n";
 if(vehicles.empty()||gateClearance<6.f||nearestCar>12.f)++failures;
 std::cout<<"Query/update mean "<<total/count<<"ms max "<<max<<" failures "<<failures<<"\n";return failures?1:0;
}
