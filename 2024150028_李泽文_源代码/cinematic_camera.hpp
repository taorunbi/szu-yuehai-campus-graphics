#pragma once
#include "camera_obstacles.hpp"

namespace campus {
class CinematicCamera {
public:
 void enter(){ready=false;manualControl=false;director=false;failed=done=holding=false;clock=arrival=0;angleIndex=0;shot=0;}
 void toggle(){director=!director;manualControl=false;done=holding=false;clock=arrival=0;}
 void angle(){director=false;manualControl=false;done=holding=false;angleIndex=(angleIndex+1)%4;}
 void takeover(){director=false;manualControl=true;done=holding=false;}
 static bool restartForCinema(bool wasDirecting,float progress){return !wasDirecting&&progress>=1.f;}
 bool safetyPaused()const{return holding;}
 bool directing()const{return director;}
 bool manual()const{return manualControl;}
 bool blocked()const{return failed;}
 bool finished()const{return done;}
 bool initialized()const{return ready;}
 int shotIndex()const{return shot;}
 int angleMode()const{return angleIndex;}
 float time()const{return clock;}
 const Camera&camera()const{return value;}
 unsigned cuts=0;
 void update(float dt,Vec3 root,Vec3 heading,float aspect,const CameraObstacles&q,
             const Camera&raw,bool paused,bool ended,bool canopy=false){
  aspect=std::max(.3f,aspect);dt=std::max(0.f,dt);
  if(paused&&ready)return;
  if(paused)dt=0;
  const float previousClock=clock,previousArrival=arrival;
  const bool previousDirector=director,previousDone=done;
  if(director&&!holding){clock+=dt;if(ended)arrival+=dt;else arrival=0;if(arrival>=2.4f){director=false;done=true;}}
  const float wantedHeading=std::atan2(heading.x,heading.z);
  const float alpha=1-std::exp(-dt*4.5f);
  bearing=ready?bearing+std::remainder(wantedHeading-bearing,2*pi)*alpha:wantedHeading;
  float offset=radians(angleIndex==0?42.f:angleIndex==1?0.f:angleIndex==2?85.f:180.f);
  float distance=3.9f,pitch=radians(11),fov=radians(42);
  shot=angleIndex;
  if(director||done){
   const float t=std::fmod(clock,25.f);
   if(t<3){shot=0;offset=radians(38);distance=6.4f;pitch=radians(16);fov=radians(43);}
   else if(t<9){shot=1;offset=radians(5);distance=3.6f;fov=radians(39);}
   else if(t<15){shot=2;offset=radians(76);distance=4.0f;fov=radians(42);}
   else if(t<19){shot=3;offset=radians(-40);distance=6.2f;pitch=radians(16);fov=radians(44);}
   else {shot=4;offset=radians(-23);distance=3.7f;fov=radians(40);}
   // Small motivated arc rather than endless orbiting.
   offset+=radians(3)*std::sin(clock*.28f);
   if(ended){shot=5;distance=4.1f+std::min(arrival,2.4f)*.3f;offset=radians(25);}
  }
  if(canopy){distance=3.05f;pitch=radians(6);fov=radians(45);}
  // Portrait windows need distance as well as vertical field-of-view to fit shoulders/skirt.
  distance*=std::max(1.f,.95f/aspect);
  const Vec3 focus=root+Vec3{0,.94f,0};
  const auto make=[&](float az,float dist,float elevation){
   const Vec3 out{std::sin(az)*std::cos(elevation),std::sin(elevation),std::cos(az)*std::cos(elevation)};
   const Vec3 right{std::cos(az),0,-std::sin(az)};
   return Camera{focus+out*dist,focus+right*.10f,fov};
  };
  Camera desired=manualControl?raw:make(bearing+offset,distance,pitch);
  Camera candidate=desired;
  bool found=q.safe(candidate,root,aspect);
  if(!found){
   float best=1e30f;
   // Reproject the previous safe composition with the actor before considering a side change.
   if(ready){Camera tracked=value;tracked.eye=tracked.eye+root-previousRoot;tracked.at=tracked.at+root-previousRoot;
    if(q.safe(tracked,root,aspect)){candidate=tracked;best=length(tracked.eye-desired.eye)*.8f;found=true;}}
   const float az=manualControl?std::atan2(raw.eye.x-root.x,raw.eye.z-root.z):bearing+offset;
   struct Trial { Camera cam; float score; };
   std::vector<Trial> trials;trials.reserve(144);
   for(float delta:{0.f,22.f,-22.f,45.f,-45.f,75.f,-75.f,105.f,-105.f,145.f,-145.f,180.f}){
    for(float dist:{distance,std::min(distance,3.1f),2.6f,2.25f})for(float elevation:{pitch,radians(3),radians(21)}){
     Camera trial=make(az+radians(delta),dist,elevation);
     const float score=std::abs(delta)*.025f+std::abs(dist-distance)*.7f+(ready?length(trial.eye-value.eye)*.55f:0);
     if(score<best)trials.push_back({trial,score});
    }
   }
   std::sort(trials.begin(),trials.end(),[](const Trial& a,const Trial& b){return a.score<b.score;});
   for(const auto& t:trials){if(q.safe(t.cam,root,aspect)){candidate=t.cam;best=t.score;found=true;break;}}
  }
  failed=!found;
  if(!found){clock=previousClock;arrival=previousArrival;director=previousDirector;done=previousDone;holding=true;previousRoot=root;return;}
  if(ready){
   // Critically important: validate the final interpolated camera, not only its endpoints.
   const float blend=1-std::exp(-dt*2.6f);
   const Vec3 translation=root-previousRoot;
   const Vec3 trackedEye=value.eye+translation,trackedAt=value.at+translation;
   Camera smooth{trackedEye+(candidate.eye-trackedEye)*blend,trackedAt+(candidate.at-trackedAt)*blend,value.fov+(candidate.fov-value.fov)*blend};
   if(q.safe(smooth,root,aspect)&&!q.blocked(value.eye,smooth.eye,.20f))candidate=smooth;
   else ++cuts; // An unsafe transition is replaced by a clean cut, never a wall traversal.
  }
  value=candidate;previousRoot=root;ready=true;
 }
private:
 Camera value{};Vec3 previousRoot{};
 bool ready=false,director=false,manualControl=false,failed=false,done=false,holding=false;
 int angleIndex=0,shot=0;float clock=0,arrival=0,bearing=0;
};
} // namespace campus
