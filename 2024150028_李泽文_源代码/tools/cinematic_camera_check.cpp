#include "cinematic_camera.hpp"
#include <cassert>
#include <iostream>
using namespace campus;
int main(){
 CameraObstacles empty;empty.setTriangles({},{});
 CinematicCamera paused;paused.enter();paused.toggle();Camera initial{{0,2,6},{0,1,0},radians(43)};
 paused.update(1,{}, {0,0,1},1.6f,empty,initial,true,false);assert(paused.time()==0);
 CinematicCamera a,b;a.enter();b.enter();Camera raw{{0,2,6},{0,1,0},radians(43)};
 for(int i=0;i<60;++i)a.update(1.f/30,{0,0,0},{0,0,1},1.6f,empty,raw,false,false);
 for(int i=0;i<240;++i)b.update(1.f/120,{0,0,0},{0,0,1},1.6f,empty,raw,false,false);
 assert(length(a.camera().eye-b.camera().eye)<.02f);
 assert(a.camera().eye.z>0);assert(empty.safe(a.camera(),{},1.6f));
 CinematicCamera tracking;tracking.enter();for(int i=0;i<600;++i)tracking.update(1.f/60,{0,0,i*3.5f/60},{0,0,1},1.6f,empty,raw,false,false);
 assert(tracking.cuts==0); // A straight run must not force periodic framing cuts.
 assert(std::abs(tracking.camera().at.z-599*3.5f/60)<.2f); // Follow the actor, not a metre behind it.
 a.toggle();assert(a.directing());a.update(8,{}, {0,0,1},1.6f,empty,raw,false,false);
 assert(a.shotIndex()>0);float time=a.time();a.update(2,{}, {0,0,1},1.6f,empty,raw,true,false);assert(a.time()==time);
 a.takeover();assert(!a.directing()&&a.manual());
 a.update(.016f,{}, {0,0,1},.8f,empty,raw,false,false);assert(empty.safe(a.camera(),{},.8f));
 // A wall blocks the preferred shot. The chosen alternative and its final smoothed result remain safe.
 CameraObstacles wall;wall.setTriangles({{{-4,0,2},{4,0,2},{4,4,2},0},{{-4,0,2},{4,4,2},{-4,4,2},0}},{});
 a.enter();for(int i=0;i<100;++i){a.update(.016f,{}, {0,0,1},1.6f,wall,raw,false,false);assert(!a.blocked());assert(wall.safe(a.camera(),{},1.6f));}
 a.toggle();for(int i=0;i<200;++i)a.update(.016f,{}, {0,0,1},1.6f,empty,raw,false,true);
 assert(!a.directing()&&a.finished());
 a.enter();a.toggle();a.update(.1f,{}, {0,0,1},1.6f,empty,raw,false,false);time=a.time();
 CameraObstacles trapped;trapped.setTriangles({{{-20,.9f,-20},{20,.9f,-20},{20,.9f,20},0},{{-20,.9f,-20},{20,.9f,20},{-20,.9f,20},0}},{});
 a.update(1,{}, {0,0,1},1.6f,trapped,raw,false,false);assert(a.blocked());assert(a.time()==time);
 a.update(1,{}, {0,0,1},1.6f,empty,raw,false,false);assert(!a.safetyPaused()&&!a.blocked());assert(a.time()==time);
 a.update(.1f,{}, {0,0,1},1.6f,empty,raw,false,false);assert(a.time()>time);
 assert(!CinematicCamera::restartForCinema(true,1));assert(!CinematicCamera::restartForCinema(false,.999f));assert(CinematicCamera::restartForCinema(false,1));
 CinematicCamera ending;ending.enter();ending.toggle();ending.update(2.35f,{}, {0,0,1},1.6f,empty,raw,false,true);
 ending.update(.1f,{}, {0,0,1},1.6f,trapped,raw,false,true);assert(ending.directing()&&!ending.finished());
 std::cout<<"Frame-rate independent framing, pause, shot progression, manual takeover, wall avoidance and arrival passed.\n";
}
