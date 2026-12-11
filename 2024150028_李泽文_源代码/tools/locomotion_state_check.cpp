#include "locomotion.hpp"
#include <cassert>
#include <iostream>
int main(){using namespace campus;float distances[2]{};
 for(int trial=0;trial<2;++trial){LocomotionState m;const int fps=trial?120:30;
   for(int i=0;i<fps*4;++i){float target=i<fps?1.65f:i<fps*3?3.5f:0.f;const float d=m.advance(1.f/fps,target);distances[trial]+=d;m.travel(d,1.3f,2.8f);assert(std::isfinite(m.phase));}
   assert(m.speed<.01f);}
 assert(std::abs(distances[0]-distances[1])<1e-4f);
 Vec3 path[]={{0,0,0},{0,0,3},{3,0,3}};
 for(float d=2.70f;d<3.30f;d+=.005f){auto a=roundedWalk(path,3,d-.001f),b=roundedWalk(path,3,d),c=roundedWalk(path,3,d+.001f);
   assert(length((c.position-b.position)-(b.position-a.position))<.00005f);}
 std::cout<<"Exact speed integration agrees at 30/120Hz; stop and rounded turn continuity passed.\n";
}
