#include "scene.hpp"
#include <cassert>
#include <iostream>
int main(int argc,char**argv){using namespace campus;assert(argc==2);float worst=0,average=0;int samples=0;
 for(bool run:{false,true}){Scene scene(std::filesystem::u8path(argv[1]));auto previous=scene.guideMotion();float sum=0,maxSlip=0;int count=0;
   for(int f=0;f<240;++f){scene.update(1.f/60,1,0,run);scene.compose();auto now=scene.guideMotion();
     if(f>60)for(int i=0;i<2;++i)if(now.support[i]>.99f&&previous.support[i]>.99f){Vec3 delta=now.feet[i]-previous.feet[i];delta.y=0;const float v=length(delta)*60;sum+=v;maxSlip=std::max(maxSlip,v);++count;}
     previous=now;}
   std::cout<<(run?"run":"walk")<<" planted samples="<<count<<" mean slip="<<(count?sum/count:0)<<"m/s max="<<maxSlip<<"m/s\n";
   if(count){average+=sum;samples+=count;}worst=std::max(worst,maxSlip);assert(count>10);
   Vec3 facing=scene.guideFacing();for(int i=0;i<60;++i){scene.update(1.f/60,0,0);scene.compose();}assert(dot(facing,scene.guideFacing())>.95f);assert(std::abs(scene.guideMotion().speed)<.01f);
 }
 std::cout<<"Combined planted mean="<<average/std::max(1,samples)<<"m/s, max="<<worst<<"m/s\n";
 assert(average/std::max(1,samples)<.05f);assert(worst<.2f);
}
