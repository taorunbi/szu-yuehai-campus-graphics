#include "cinematic_camera.hpp"
#include <chrono>
#include <fstream>
#include <iostream>
#include <map>
using namespace campus;
int main(int argc,char**argv){
 Scene s(argc>1?std::filesystem::u8path(argv[1]):std::filesystem::path{});CameraObstacles q;q.rebuild(s);
 std::cout<<"Occluder triangles "<<q.triangleCount()<<" mobile "<<q.movingTriangleCount()<<" nodes "<<s.nodes.size()<<"\n";
 std::map<int,int> counts;for(auto&n:s.nodes)if(n.moving&&n.geometry>=0&&std::find(s.dynamicShapes.begin(),s.dynamicShapes.end(),n.geometry)==s.dynamicShapes.end())counts[n.material]+=int(s.shapes[n.geometry].size()/3);
 for(auto p:counts)if(p.second>2000)std::cout<<"moving material "<<p.first<<" triangles "<<p.second<<"\n";
 std::ofstream csv("../../../.work/campus-safety.csv");csv<<"route,frame,progress,blocked,cuts,eye_x,eye_y,eye_z,root_x,root_y,root_z,query_ms\n";
 int failures=0,count=0;double total=0,max=0;
 constexpr float dt=1.f/60;
 for(bool running:{true,false})for(int route=0;route<plan::routeCount;++route){
  const bool bridge=route==int(plan::Route::Bridge)||route==int(plan::Route::NewBridge);
  if(!running&&!bridge)continue;
  s.selectRoute(static_cast<plan::Route>(route));CinematicCamera c;c.enter();c.toggle();int blocked=0; float peak=0; Vec3 lastEye{}; int fronts=0,sides=0;
  for(int i=0;i<7200;++i){s.update(dt,1,0,running);s.compose();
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
  if(s.guideProgress()<.9999f || (bridge && (peak>.32f || fronts<30 || sides<10)))++failures;
  std::cout<<(running?"Run ":"Walk ");
  failures+=blocked;std::cout<<"Route "<<route<<" blocked "<<blocked<<" cuts "<<c.cuts<<" peak "<<peak<<" fronts "<<fronts<<" sides "<<sides<<"\n";
 }
 std::cout<<"Query/update mean "<<total/count<<"ms max "<<max<<" failures "<<failures<<"\n";return failures?1:0;
}
