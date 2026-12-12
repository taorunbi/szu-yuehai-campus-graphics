#pragma once
#include "camera_obstacles.hpp"
#include <algorithm>
#include <cmath>
#include <vector>

namespace campus {
class CinematicCamera {
public:
 void enter(){
  ready=false;manualControl=false;director=false;failed=done=holding=false;
  clock=arrival=0;angleIndex=0;shot=0;prevShot=-1;cuts=0;previousRoot={};value={};
  bearing=bearingVel=0;
  actorSpeed=speedVel=0;
  slopeAngle=slopeVel=0;
  corridorBlend=corridorVel=0;
  narrowBlend=narrowVel=0;
  overheadBlend=overheadVel=0;
  yieldBlend=yieldVel=0;
  rigAz=rigAzVel=0;rigDist=3.9f;rigDistVel=0;rigPitch=radians(11);rigPitchVel=0;rigFov=radians(42);rigFovVel=0;
  avoidAz=0;avoidDistScale=1.f;avoidHold=0;
  eyeVel={};atVel={};
  trail.clear();
 }
 void toggle(){
  director=!director;manualControl=false;done=holding=false;clock=arrival=0;
  avoidAz=0;avoidDistScale=1.f;avoidHold=0;prevShot=-1;
 }
 void angle(){
  director=false;manualControl=false;done=holding=false;
  angleIndex=(angleIndex+1)%4;
  avoidAz=0;avoidDistScale=1.f;avoidHold=0;
 }
 void takeover(){director=false;manualControl=true;done=holding=false;avoidHold=0;}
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
             const Camera&raw,bool paused,bool ended,bool canopy=false,bool yieldShowcase=false,Vec3 yieldTarget={},const Scene* path=nullptr){
  aspect=std::max(.3f,aspect);dt=std::max(0.f,dt);
  if(paused&&ready)return;
  if(paused)dt=0;
  const float previousClock=clock,previousArrival=arrival;
  const bool previousDirector=director,previousDone=done;
  if(director&&!holding){
   clock+=dt;
   if(ended)arrival+=dt;else arrival=0;
   if(arrival>=2.4f){director=false;done=true;}
  }

  holding=false;

  // 0. Maintain breadcrumb trail of actor positions for pillar-free bridge/corridor Steadicam tracking.
  if(trail.empty()||length(root-trail.back())>2.5f){
   trail.clear();trail.push_back(root);
  } else if(length(root-trail.back())>=.08f){
   trail.push_back(root);
   if(trail.size()>140)trail.erase(trail.begin());
  }

  // 1. Frame-rate independent critically damped heading, speed & ramp-slope tracking.
  const float wantedHeading=std::atan2(heading.x,heading.z);
  const float headingHoriz=std::sqrt(heading.x*heading.x+heading.z*heading.z);
  float wantedSlope=headingHoriz>1e-4f?std::atan2(heading.y,headingHoriz):0.f;
  if(!ready){
   bearing=wantedHeading;bearingVel=0;
   actorSpeed=0;speedVel=0;
   slopeAngle=std::clamp(wantedSlope,radians(-22.f),radians(26.f));slopeVel=0;
  } else {
   const float headingOmega=4.6f+2.0f*corridorBlend;
   springStepAngle(bearing,bearingVel,wantedHeading,headingOmega,dt);
   if(dt>1e-4f){
    const Vec3 fullDelta=root-previousRoot;
    const float horiz=std::sqrt(fullDelta.x*fullDelta.x+fullDelta.z*fullDelta.z);
    const float instSpeed=std::min(horiz/dt,8.f);
    springStep(actorSpeed,speedVel,instSpeed,5.2f,dt);
    actorSpeed=std::clamp(actorSpeed,0.f,8.f);
    if(horiz>1e-4f)wantedSlope=std::atan2(fullDelta.y,horiz);
   }
   wantedSlope=std::clamp(wantedSlope,radians(-22.f),radians(26.f));
   springStep(slopeAngle,slopeVel,wantedSlope,5.0f,dt);
  }
  const float runBlend=std::clamp((actorSpeed-1.75f)/1.85f,0.f,1.f);

  // 2. Predictive spatial corridor & canopy sensing (at actor AND 2.2m / 3.6m ahead along ramp).
  const Vec3 fwd{std::sin(wantedHeading),0.f,std::cos(wantedHeading)};
  const Vec3 lat{std::cos(wantedHeading),0.f,-std::sin(wantedHeading)};
  const Vec3 aheadNear=root+fwd*2.2f+Vec3{0,std::tan(slopeAngle)*2.2f,0};
  const Vec3 aheadFar=root+fwd*3.6f+Vec3{0,std::tan(slopeAngle)*3.6f,0};
  const auto probeCorridor=[&](Vec3 p,float halfSpan){
   const bool l=q.blocked(p+Vec3{0,.58f,0},p+Vec3{0,.58f,0}-lat*halfSpan,.10f)||
                q.blocked(p+Vec3{0,1.40f,0},p+Vec3{0,1.40f,0}-lat*halfSpan,.10f);
   const bool r=q.blocked(p+Vec3{0,.58f,0},p+Vec3{0,.58f,0}+lat*halfSpan,.10f)||
                q.blocked(p+Vec3{0,1.40f,0},p+Vec3{0,1.40f,0}+lat*halfSpan,.10f);
   return l&&r;
  };
  const bool overheadHit=canopy||
                         q.blocked(root+Vec3{0,1.45f,0},root+Vec3{0,3.15f,0},.10f)||
                         q.blocked(aheadNear+Vec3{0,1.45f,0},aheadNear+Vec3{0,3.15f,0},.10f);
  const bool corridorHere=probeCorridor(root,1.85f);
  const bool corridorAhead=probeCorridor(aheadNear,1.85f)||probeCorridor(aheadFar,1.85f);
  const bool narrowHere=probeCorridor(root,1.18f)||probeCorridor(aheadNear,1.18f);
  const float targetCorridor=(overheadHit||corridorHere||corridorAhead)?1.f:0.f;
  const float targetNarrow=narrowHere?1.f:0.f;
  const float targetOverhead=overheadHit?1.f:0.f;
  if(!ready){
   corridorBlend=targetCorridor;corridorVel=0;
   narrowBlend=targetNarrow;narrowVel=0;
   overheadBlend=targetOverhead;overheadVel=0;
   yieldBlend=yieldShowcase?1.f:0.f;yieldVel=0;
  } else {
   springStep(corridorBlend,corridorVel,targetCorridor,3.2f,dt);
   springStep(narrowBlend,narrowVel,targetNarrow,3.8f,dt);
   springStep(overheadBlend,overheadVel,targetOverhead,3.6f,dt);
   springStep(yieldBlend,yieldVel,yieldShowcase?1.f:0.f,yieldShowcase?2.8f:1.8f,dt);
   corridorBlend=std::clamp(corridorBlend,0.f,1.f);
   narrowBlend=std::clamp(narrowBlend,0.f,1.f);
   overheadBlend=std::clamp(overheadBlend,0.f,1.f);
   yieldBlend=std::clamp(yieldBlend,0.f,1.f);
  }

  // 3. Shot parameters (open campus vs bridge/corridor).
  float openOff=radians(42.f),corrOff=radians(176.f);
  float openDist=3.9f,corrDist=2.65f;
  float openPitch=radians(11.f),corrPitch=radians(7.0f);
  float openFov=radians(42.f),corrFov=radians(45.f);
  shot=angleIndex;
  if(!director&&!done){
   if(angleIndex==0){openOff=radians(42.f);corrOff=radians(176.f);openDist=3.9f;corrDist=2.65f;openPitch=radians(11.f);corrPitch=radians(7.0f);openFov=radians(42.f);corrFov=radians(45.f);}
   else if(angleIndex==1){openOff=0.f;corrOff=0.f;openDist=3.85f;corrDist=2.55f;openPitch=radians(10.f);corrPitch=radians(4.8f);openFov=radians(40.f);corrFov=radians(45.f);}
   else if(angleIndex==2){openOff=radians(85.f);corrOff=radians(-6.f);openDist=4.0f;corrDist=2.55f;openPitch=radians(10.f);corrPitch=radians(4.5f);openFov=radians(41.f);corrFov=radians(45.f);}
   else {openOff=radians(180.f);corrOff=radians(180.f);openDist=3.9f;corrDist=2.65f;openPitch=radians(11.f);corrPitch=radians(7.0f);openFov=radians(42.f);corrFov=radians(45.f);}
  } else {
   // 电影巡游增加斜正面 3/4 主视角比重（开阔路段与宽幅主桥跨均优先斜正面构图，窄坡道自动切回轨迹跟拍）。
   const float t=std::fmod(clock,26.f);
   if(t<5.0f){shot=0;openOff=radians(34.f);corrOff=radians(24.f);openDist=4.65f;corrDist=2.68f;openPitch=radians(12.f);corrPitch=radians(6.2f);openFov=radians(42.f);corrFov=radians(45.f);}
   else if(t<10.5f){shot=1;openOff=radians(-28.f);corrOff=radians(-22.f);openDist=3.55f;corrDist=2.48f;openPitch=radians(9.0f);corrPitch=radians(5.0f);openFov=radians(39.f);corrFov=radians(45.f);}
   else if(t<15.5f){shot=2;openOff=radians(158.f);corrOff=radians(176.f);openDist=4.15f;corrDist=2.65f;openPitch=radians(11.f);corrPitch=radians(6.8f);openFov=radians(42.f);corrFov=radians(45.f);}
   else if(t<21.0f){shot=3;openOff=radians(42.f);corrOff=radians(26.f);openDist=5.15f;corrDist=2.76f;openPitch=radians(13.5f);corrPitch=radians(6.8f);openFov=radians(43.f);corrFov=radians(45.f);}
   else {shot=4;openOff=radians(-36.f);corrOff=radians(-24.f);openDist=3.75f;corrDist=2.55f;openPitch=radians(9.5f);corrPitch=radians(5.5f);openFov=radians(40.f);corrFov=radians(45.f);}
   const float arc=radians(2.2f)*std::sin(clock*.26f)*(1.f-.65f*corridorBlend);
   openOff+=arc;corrOff+=arc*.35f;
   if(ended){
    shot=5;
    openOff=radians(26.f);corrOff=radians(22.f);
    openDist=4.0f+std::min(arrival,2.4f)*.3f;
    corrDist=2.65f+std::min(arrival,2.4f)*.15f;
    openPitch=radians(10.5f);corrPitch=radians(6.5f);
   }
  }
  const bool shotChanged=ready&&(director||done)&&(shot!=prevShot);
  if(shotChanged){avoidAz=0;avoidDistScale=1.f;avoidHold=0;}

  float offset=lerpAngle(openOff,corrOff,corridorBlend);
  float distance=openDist+(corrDist-openDist)*corridorBlend;
  float pitch=openPitch+(corrPitch-openPitch)*corridorBlend;
  float fov=openFov+(corrFov-openFov)*corridorBlend;

  // Walk vs Run dynamic camera response.
  distance+=runBlend*(.42f*(1.f-.55f*corridorBlend));
  fov+=radians(3.0f)*runBlend;
  pitch-=radians(1.4f)*runBlend;
  if(overheadBlend>.01f){
   distance=std::min(distance,2.95f+(1.f-overheadBlend)*3.5f);
   pitch=std::min(pitch,radians(7.5f)+(1.f-overheadBlend)*radians(11.f));
  }
  // 下天桥第二段坡道（下坡且前方 5.4m 已开阔落地）平滑转为侧正面镜头。
  const Vec3 aheadExit=root+fwd*5.4f+Vec3{0,std::tan(slopeAngle)*5.4f,0};
  const bool downhillSecondRamp=(slopeAngle<-radians(3.5f))&&(!probeCorridor(aheadFar,1.45f)||!probeCorridor(aheadExit,1.45f));
  if((director||done)&&downhillSecondRamp&&yieldBlend<.2f){
   offset=lerpAngle(offset,radians(34.f),.92f);
   distance=std::clamp(distance,2.55f,3.15f);
   pitch=radians(6.5f);
   fov=radians(45.f);
  }

  // 小巴礼让行人及人走后小巴重新起步期间，镜头平滑拉远并抬高，对准人与小巴的中点，完整呈现礼让与起步过程。
  const bool hasYieldTarget=yieldShowcase||(yieldBlend>.01f);
  const Vec3 toYieldBus{yieldTarget.x-root.x,0.f,yieldTarget.z-root.z};
  const float yieldBusDist=length(toYieldBus);
  if(hasYieldTarget&&yieldBlend>.01f){
   const float openWeight=1.f-corridorBlend*.30f;
   const float wideDist=std::max(distance,yieldBusDist>.5f?std::clamp(5.8f+yieldBusDist*.55f,7.2f,9.2f):7.6f);
   distance=distance+(wideDist-distance)*yieldBlend*openWeight;
   pitch=pitch+(radians(21.f)-pitch)*yieldBlend*openWeight;
   fov=fov+(radians(48.f)-fov)*yieldBlend*openWeight;
   if(yieldBusDist>.5f&&corridorBlend<.55f){
    const float busAz=std::atan2(toYieldBus.x,toYieldBus.z);
    const float candA=std::remainder(busAz+radians(92.f),2.f*pi);
    const float candB=std::remainder(busAz-radians(92.f),2.f*pi);
    const float curRef=ready?rigAz:std::remainder(bearing+radians(48.f),2.f*pi);
    const float broadsideAz=std::abs(std::remainder(candA-curRef,2.f*pi))<=std::abs(std::remainder(candB-curRef,2.f*pi))?candA:candB;
    offset=lerpAngle(offset,std::remainder(broadsideAz-bearing,2.f*pi),yieldBlend*.90f);
   } else if(corridorBlend<.55f) {
    offset=lerpAngle(offset,radians(52.f),yieldBlend*.85f);
   }
  }
  distance*=std::max(1.f,.95f/aspect);

  // Subtle velocity lead room (bounded < 0.12m so actor stays cleanly centered), blended toward yielding bus midpoint during yield showcase.
  const Vec3 smoothFwd{std::sin(bearing),0.f,std::cos(bearing)};
  const float lead=std::clamp(actorSpeed*.030f,0.f,.12f);
  Vec3 focus=root+Vec3{0,.94f-.04f*runBlend,0}+smoothFwd*lead;
  if(yieldBlend>.01f&&yieldBusDist>.5f&&yieldBusDist<14.f&&corridorBlend<.55f){
   const Vec3 busFocus=yieldTarget+Vec3{0,.85f,0};
   focus=focus+(busFocus-focus)*(.36f*yieldBlend);
  }
  const float sideBias=(.10f-.06f*corridorBlend)*(1.f-yieldBlend);

  // Slope-parallel dolly track elevation.
  const auto slopeCompensatedPitch=[&](float az,float baseElev){
   const float align=std::cos(std::remainder(az-bearing,2.f*pi));
   return std::clamp(baseElev+slopeAngle*align,radians(-18.f),radians(34.f));
  };
  const auto make=[&](float az,float dist,float baseElev,float lensFov){
   const float elevation=slopeCompensatedPitch(az,baseElev);
   const Vec3 out{std::sin(az)*std::cos(elevation),std::sin(elevation),std::cos(az)*std::cos(elevation)};
   const Vec3 right{std::cos(az),0,-std::sin(az)};
   return Camera{focus+out*dist,focus+right*sideBias,lensFov};
  };

  // Stage the orbit on the wide span and keep a stable rail through switchbacks.
  // Sample in arc length so the camera also follows the ramp elevation.
  const bool bridgeTrack=path && (path->bridgeApproach() ||
      (!path->customRouteActive() && path->route()==plan::Route::NewBridge));
  const bool descent=path&&!path->customRouteActive()&&path->route()==plan::Route::Bridge&&
                      (director||done)&&path->guideProgress()>.535f;
  if((bridgeTrack||descent) && !manualControl){
   const float progress=path->guideProgress();
   const bool staged=(director||done)&&!path->customRouteActive();
   const bool mainSpan=staged&&path->route()==plan::Route::Bridge;
   const bool front=(director||done) ? (staged && path->route()==plan::Route::NewBridge)
                                     : !manualControl&&(angleIndex==1||angleIndex==2);
   const float side=front?1.f:-1.f;
   const Vec3 aim=root+Vec3{0,.90f,0};
   // Swing to the open side of the sports plaza before the rail runs out.
   const float arrivalArc=front&&!path->customRouteActive()&&path->route()==plan::Route::NewBridge
       ? smoothUnit((path->guideProgress()-.91f)/.075f) : 0.f;
   for(float span:{2.25f,1.95f,1.68f,1.4f}){
    // Ease the dolly inward before passing the columns, then pull back on descent.
    const float sweep=mainSpan?smoothUnit(progress/.105f)
        +smoothUnit((progress-.235f)/.076f)+smoothUnit((progress-.333f)/.076f):0.f;
    const float turn=pi*sweep;
    const float closeIn=mainSpan?smoothUnit((progress-.21f)/.045f)*(1.f-smoothUnit((progress-.39f)/.047f)):0.f;
    const float orbitRadius=span+(1.14f-span)*closeIn;
    const float offset=mainSpan?orbitRadius*std::cos(turn):side*span*(1.f-.58f*arrivalArc);
    const Vec3 base=path->routePoint(offset);
    const Vec3 tangent=path->routePoint(offset+.3f)-path->routePoint(offset-.3f);
    const Vec3 lateral=normalize({tangent.z,0,-tangent.x});
    const float drift=(director?.19f*std::sin(clock*.53f):(angleIndex==2?.32f:0.f))-2.f*arrivalArc;
    const float swing=front&&staged ? 1.8f*std::sin(pi*smoothUnit((progress-.69f)/.21f)) : 0.f;
    const float pan=mainSpan ? orbitRadius*std::sin(turn)+drift*(1.f-closeIn)*(1.f-smoothUnit((progress-.36f)/.07f)) : drift+swing;
    Vec3 eye=base+Vec3{0,1.31f-.30f*closeIn,0}+lateral*pan;
    if(descent){
     // Follow a continuous world-space arc across both corners of the hairpin.
     const float blend=smoothUnit((progress-.535f)/.036f);
     const float arc=smoothUnit((progress-.551f)/.15f);
     const float rise=smoothUnit((progress-.727f)/.23f);
     const float az=radians(-40.4f+8.f*arc+26.f*rise);
     const float platform=smoothUnit((progress-.55f)/.04f)*(1.f-smoothUnit((progress-.61f)/.05f));
     const float reach=span-.32f*arc-.50f*platform+2.15f*rise;
     const float y=root.y+1.56f-.43f*arc+1.49f*rise;
     const Vec3 goal{root.x+reach*std::sin(az),y,root.z+reach*std::cos(az)};
     eye=eye+(goal-eye)*blend;
    }
    const float radius=std::max(.8f,length(eye-aim));
    const float lens=std::max(radians(54.f),2*std::atan(std::max(1.08f,.51f/aspect)/radius));
    Camera rail{eye,aim,lens};
    if(!q.safe(rail,root,aspect))continue;
    if(ready){
     const float alpha=1-std::exp(-dt*12.f);
     const Vec3 tracked=value.eye+(root-previousRoot);
     Camera smooth{tracked+(eye-tracked)*alpha,aim,value.fov+(lens-value.fov)*alpha};
     if(q.safe(smooth,root,aspect)&&!q.blocked(value.eye,smooth.eye,.14f))rail=smooth;
     else if(length(rail.eye-value.eye)>.32f)++cuts;
    }
    value=rail;syncRigFromCamera(value,focus);eyeVel={};atVel={};
    previousRoot=root;prevShot=shot;failed=false;ready=true;
    return;
   }
  }

  // Manual takeover path.
  if(manualControl){
   Camera candidate=raw;
   bool found=q.safe(candidate,root,aspect);
   if(!found){
    float best=1e30f;
    if(ready){
     Camera tracked=value;tracked.eye=tracked.eye+root-previousRoot;tracked.at=tracked.at+root-previousRoot;
     if(q.safe(tracked,root,aspect)){candidate=tracked;best=length(tracked.eye-raw.eye)*.8f;found=true;}
    }
    const float az=std::atan2(raw.eye.x-root.x,raw.eye.z-root.z);
    struct Trial{Camera cam;float score;};
    std::vector<Trial> trials;trials.reserve(72);
    for(float delta:{0.f,20.f,-20.f,45.f,-45.f,80.f,-80.f,125.f,-125.f,180.f}){
     for(float dist:{std::min(distance,3.1f),2.45f,1.95f})
      for(float elev:{pitch,radians(5.f),radians(18.f)}){
       Camera trial=make(az+radians(delta),dist,elev,raw.fov);
       const float score=std::abs(delta)*.025f+std::abs(dist-distance)*.7f+(ready?length(trial.eye-value.eye)*.55f:0.f);
       if(score<best)trials.push_back({trial,score});
      }
    }
    std::sort(trials.begin(),trials.end(),[](const Trial&a,const Trial&b){return a.score<b.score;});
    for(const auto&tr:trials){if(q.safe(tr.cam,root,aspect)){candidate=tr.cam;found=true;break;}}
   }
   if(!found)found=compactView(root,aspect,q,bearing,candidate);
   failed=!found;
   if(!found){clock=previousClock;arrival=previousArrival;director=previousDirector;done=previousDone;holding=true;previousRoot=root;return;}
   if(ready){
    const float blend=1.f-std::exp(-dt*4.5f);
    const Vec3 tr=root-previousRoot;
    const Vec3 te=value.eye+tr,ta=value.at+tr;
    Camera smooth{te+(candidate.eye-te)*blend,ta+(candidate.at-ta)*blend,value.fov+(candidate.fov-value.fov)*blend};
    if(q.safe(smooth,root,aspect)&&!q.blocked(value.eye,smooth.eye,.18f))candidate=smooth;
    else ++cuts;
   }
   value=candidate;syncRigFromCamera(candidate,focus);eyeVel={};atVel={};previousRoot=root;prevShot=shot;ready=true;
   return;
  }

  // 4. Bridge/Corridor Breadcrumb-Trail Steadicam (glides dead-center along walked path: 0 pillar occlusion, silky 90/180 turns).
  // In Director Cinema, keep oblique front-3/4 shots on the wide flat main bridge span AND the 2nd downhill ramp;
  // use trail only on steep uphill/1st narrow downhill ramp or shot 2.
  const bool directorNeedsTrail=!downhillSecondRamp&&((shot==2)||(narrowBlend>.28f)||(slopeAngle>radians(8.f))||(slopeAngle<-radians(8.f)&&corridorBlend>.5f));
  const bool useTrailMode=(yieldBlend<.12f)&&(corridorBlend>.22f)&&((director||done)?directorNeedsTrail:(angleIndex==0||angleIndex==3));
  if(useTrailMode){
   float trailDist=2.62f+.24f*runBlend-.14f*narrowBlend;
   float eyeHeight=1.52f-.08f*runBlend;
   float shoulder=(angleIndex==0?.14f:-.10f)*(1.f-narrowBlend);
   float trailFov=radians(45.f)+radians(3.0f)*runBlend;
   if(director||done){
    if(shot==0){trailDist=2.72f+.20f*runBlend;eyeHeight=1.56f;shoulder=.16f*(1.f-narrowBlend);trailFov=radians(45.f)+radians(2.5f)*runBlend;}
    else if(shot==1){trailDist=2.42f+.18f*runBlend;eyeHeight=1.24f;shoulder=-.14f*(1.f-narrowBlend);trailFov=radians(46.5f)+radians(2.5f)*runBlend;}
    else if(shot==2){trailDist=2.65f+.20f*runBlend;eyeHeight=1.50f;shoulder=-.16f*(1.f-narrowBlend);trailFov=radians(45.f)+radians(2.5f)*runBlend;}
    else if(shot==3){trailDist=2.85f+.20f*runBlend;eyeHeight=1.74f;shoulder=.10f*(1.f-narrowBlend);trailFov=radians(46.f)+radians(2.5f)*runBlend;}
    else {trailDist=2.50f+.18f*runBlend;eyeHeight=1.46f;shoulder=0.f;trailFov=radians(45.5f)+radians(2.5f)*runBlend;}
    if(ended){trailDist=2.65f+std::min(arrival,2.4f)*.16f;eyeHeight=1.52f;shoulder=.12f*(1.f-narrowBlend);}
   }
   trailDist*=std::max(1.f,.95f/aspect);
   const float minFit=.86f/(std::tan(trailFov*.5f)*.88f);
   trailDist=std::max(trailDist,minFit);

   const auto makeTrailCam=[&](float backDist,float sh,float h,float f){
    const Vec3 base=sampleTrail(root,smoothFwd,backDist);
    Vec3 toActor=root-base;toActor.y=0;
    const Vec3 dir=length(toActor)>1e-4f?normalize(toActor):smoothFwd;
    const Vec3 right{dir.z,0.f,-dir.x};
    const Vec3 eye=base+Vec3{0,h,0}+right*sh;
    const Vec3 at=focus+right*(sh*.25f);
    return Camera{eye,at,f};
   };

   // Pick the furthest clear point along the breadcrumb trail (smoothly slides closer on 180-deg hairpins).
   Camera targetCam=makeTrailCam(trailDist,shoulder,eyeHeight,trailFov);
   bool foundTrail=q.safe(targetCam,root,aspect);
   if(!foundTrail){
    for(float scale:{.94f,.88f,.82f,.76f,.70f,.64f}){
     const float d=std::max(minFit,trailDist*scale);
     Camera c0=makeTrailCam(d,0.f,eyeHeight,trailFov);
     if(q.safe(c0,root,aspect)){targetCam=c0;foundTrail=true;break;}
     Camera cLow=makeTrailCam(d,0.f,1.26f,std::max(trailFov,radians(47.f)));
     if(q.safe(cLow,root,aspect)){targetCam=cLow;foundTrail=true;break;}
    }
   }

   if(foundTrail){
    if(!ready){
     value=targetCam;syncRigFromCamera(targetCam,focus);eyeVel={};atVel={};
     previousRoot=root;prevShot=shot;failed=false;ready=true;
     return;
    }
    // Critically damped Steadicam glide: if far angularly from trail (entering bridge), orbit smoothly around actor;
    // once aligned on trail, use 3D critically damped spring with bounded per-frame step so corners never snap.
    const Vec3 tr=root-previousRoot;
    Vec3 curEye=value.eye+tr, curAt=value.at+tr;
    const Vec3 dCur=curEye-focus, dTar=targetCam.eye-focus;
    const float curAz=std::atan2(dCur.x,dCur.z), tarAz=std::atan2(dTar.x,dTar.z);
    const float angGap=std::abs(std::remainder(tarAz-curAz,2.f*pi));
    if(angGap>radians(28.f)){
     // Smooth orbital arc around actor (never cuts a straight chord across the character or railings).
     const float curDist=std::max(1.4f,length(dCur)), tarDist=std::max(1.4f,length(dTar));
     const float curElev=std::atan2(dCur.y,std::max(1e-4f,std::sqrt(dCur.x*dCur.x+dCur.z*dCur.z)));
     const float tarElev=std::atan2(dTar.y,std::max(1e-4f,std::sqrt(dTar.x*dTar.x+dTar.z*dTar.z)));
     const float maxArc=radians(std::clamp(150.f*dt,.8f,8.f));
     const float stepDir=std::remainder(tarAz-curAz,2.f*pi)>0?1.f:-1.f;
     const float stepAz=std::remainder(curAz+stepDir*std::min(angGap,maxArc),2.f*pi);
     const float frac=std::min(1.f,maxArc/std::max(1e-4f,angGap));
     const float stepDist=curDist+(tarDist-curDist)*frac;
     const float stepElev=curElev+(tarElev-curElev)*frac;
     const Vec3 out{std::sin(stepAz)*std::cos(stepElev),std::sin(stepElev),std::cos(stepAz)*std::cos(stepElev)};
     Camera arcCam{focus+out*stepDist,curAt+(targetCam.at-curAt)*frac,value.fov+(targetCam.fov-value.fov)*frac};
     if(q.safe(arcCam,root,aspect)&&!q.blocked(value.eye,arcCam.eye,.14f)){
      value=arcCam;eyeVel={};atVel={};
      syncRigFromCamera(arcCam,focus);
      previousRoot=root;prevShot=shot;failed=false;
      return;
     }
    }
    Vec3 nextEye=curEye, nextEyeVel=eyeVel;
    Vec3 nextAt=curAt, nextAtVel=atVel;
    float nextFov=value.fov, nextFovVel=rigFovVel;
    const float omega=5.2f+1.2f*narrowBlend;
    springStep3(nextEye,nextEyeVel,targetCam.eye,omega,dt);
    springStep3(nextAt,nextAtVel,targetCam.at,7.5f,dt);
    springStep(nextFov,nextFovVel,targetCam.fov,4.5f,dt);
    // Bound single-frame eye motion so tight hairpins never visually jerk.
    const float maxMove=std::clamp(6.5f*dt,.04f,.35f);
    const Vec3 stepVec=nextEye-curEye;
    if(length(stepVec)>maxMove){nextEye=curEye+normalize(stepVec)*maxMove;nextEyeVel={};}
    Camera smooth{nextEye,nextAt,nextFov};
    if(q.safe(smooth,root,aspect)&&!q.blocked(value.eye,smooth.eye,.14f)){
     value=smooth;eyeVel=nextEyeVel;atVel=nextAtVel;rigFovVel=nextFovVel;
     syncRigFromCamera(smooth,focus);
     previousRoot=root;prevShot=shot;failed=false;
     return;
    }
    // Gentle bounded fractional slide along the clear corridor (smallest smooth steps first).
    const float totalDist=length(targetCam.eye-curEye);
    const float maxFrac=totalDist>1e-4f?std::min(1.f,maxMove/totalDist):1.f;
    for(float mult:{1.f,.65f,.35f}){
     const float frac=maxFrac*mult;
     Camera blendCam{curEye+(targetCam.eye-curEye)*frac,curAt+(targetCam.at-curAt)*frac,value.fov+(targetCam.fov-value.fov)*frac};
     if(q.safe(blendCam,root,aspect)&&!q.blocked(value.eye,blendCam.eye,.14f)){
      value=blendCam;eyeVel={};atVel={};
      syncRigFromCamera(blendCam,focus);
      previousRoot=root;prevShot=shot;failed=false;
      return;
     }
    }
    // If previous safe tracked position is clear, hold smoothly one frame instead of cutting.
    Camera held{curEye,curAt,value.fov};
    if(q.safe(held,root,aspect)&&!q.blocked(value.eye,held.eye,.14f)){
     value=held;eyeVel={};atVel={};
     syncRigFromCamera(held,focus);
     previousRoot=root;prevShot=shot;failed=false;
     return;
    }
    // Clean cut to targetCam if crossing an obstacle boundary (e.g., entering bridge from wide open side).
    ++cuts;
    value=targetCam;eyeVel={};atVel={};
    syncRigFromCamera(targetCam,focus);
    previousRoot=root;prevShot=shot;failed=false;
    return;
   }
  }

  // 5. Open-Campus / Explicit Front-Side Orbital Spring-Arm Update.
  const float targetAz=std::remainder(bearing+offset,2.f*pi);
  const float targetDist=distance;
  const float targetPitch=pitch;
  const float targetFov=fov;

  if(!ready){
   Camera initCam=make(targetAz,targetDist,targetPitch,targetFov);
   float initAz=targetAz,initDist=targetDist,initPitch=targetPitch;
   bool found=q.safe(initCam,root,aspect);
   if(!found){
    found=findFallback(root,aspect,q,make,targetAz,targetAz,targetDist,targetPitch,targetFov,false,initCam,initAz,initDist,initPitch);
   }
   failed=!found;
   if(!found){clock=previousClock;arrival=previousArrival;director=previousDirector;done=previousDone;holding=true;previousRoot=root;return;}
   value=initCam;
   syncRigFromCamera(initCam,focus);
   rigAzVel=rigDistVel=rigPitchVel=rigFovVel=0;eyeVel={};atVel={};
   avoidAz=std::remainder(initAz-targetAz,2.f*pi);
   avoidDistScale=targetDist>1e-3f?std::clamp(initDist/targetDist,.45f,1.2f):1.f;
   avoidHold=std::abs(avoidAz)>radians(3.f)||std::abs(avoidDistScale-1.f)>.05f?.45f:0.f;
   previousRoot=root;prevShot=shot;ready=true;
   return;
  }

  if(avoidHold>0.f)avoidHold=std::max(0.f,avoidHold-dt);
  if(avoidHold<=0.f&&(std::abs(avoidAz)>1e-3f||std::abs(avoidDistScale-1.f)>1e-3f)){
   const Camera desiredClean=make(targetAz,targetDist,targetPitch,targetFov);
   if(q.safe(desiredClean,root,aspect)){
    const float relax=1.f-std::exp(-dt*2.4f);
    avoidAz*=(1.f-relax);
    avoidDistScale+=(1.f-avoidDistScale)*relax;
    if(std::abs(avoidAz)<radians(.5f))avoidAz=0.f;
    if(std::abs(avoidDistScale-1.f)<.01f)avoidDistScale=1.f;
   } else {
    avoidHold=.28f;
   }
  }

  const float goalAz=std::remainder(targetAz+avoidAz,2.f*pi);
  const float goalDist=std::max(1.55f,targetDist*avoidDistScale);
  const float goalPitch=targetPitch;

  float nextAz=rigAz,nextAzVel=rigAzVel;
  float nextDist=rigDist,nextDistVel=rigDistVel;
  float nextPitch=rigPitch,nextPitchVel=rigPitchVel;
  float nextFov=rigFov,nextFovVel=rigFovVel;
  // 电影巡游取消生硬硬切，改为临界阻尼平滑弧线转场，机位切换自然流畅。
  const float azOmega=(director||done)?(2.6f+1.4f*corridorBlend):(4.4f+1.6f*corridorBlend);
  springStepAngle(nextAz,nextAzVel,goalAz,azOmega,dt);
  springStep(nextDist,nextDistVel,goalDist,3.6f,dt);
  springStep(nextPitch,nextPitchVel,goalPitch,3.8f,dt);
  springStep(nextFov,nextFovVel,targetFov,3.4f,dt);

  Camera stepped=make(nextAz,nextDist,nextPitch,nextFov);
  if(q.safe(stepped,root,aspect)&&!q.blocked(value.eye,stepped.eye,.16f)){
   value=stepped;
   rigAz=nextAz;rigAzVel=nextAzVel;
   rigDist=nextDist;rigDistVel=nextDistVel;
   rigPitch=nextPitch;rigPitchVel=nextPitchVel;
   rigFov=nextFov;rigFovVel=nextFovVel;
   eyeVel={};atVel={};
   previousRoot=root;prevShot=shot;failed=false;
   return;
  }

  // Stage 1: Fine spring-arm pull-in + gentle pitch lift.
  const float minFit=.86f/(std::tan(nextFov*.5f)*.88f);
  const Vec3 trackedEye=value.eye+(root-previousRoot);
  const float maxStageMove=std::clamp(16.f*dt,.12f,.45f);
  for(float dp:{0.f,radians(5.f),radians(-4.f),radians(10.f)}){
   const float tryPitch=std::clamp(nextPitch+dp,radians(-4.f),radians(24.f));
   for(float scale:{.95f,.86f,.75f,.62f,.50f}){
    const float tryDist=std::max(minFit,nextDist*scale);
    Camera trial=make(nextAz,tryDist,tryPitch,nextFov);
    if(length(trial.eye-trackedEye)<=maxStageMove&&q.safe(trial,root,aspect)&&!q.blocked(value.eye,trial.eye,.14f)){
     float chosenDist=tryDist;
     Camera chosenCam=trial;
     const float midDist=(tryDist+nextDist)*.5f;
     Camera mid=make(nextAz,midDist,tryPitch,nextFov);
     if(length(mid.eye-trackedEye)<=maxStageMove&&q.safe(mid,root,aspect)&&!q.blocked(value.eye,mid.eye,.14f)){chosenDist=midDist;chosenCam=mid;}
     value=chosenCam;
     rigAz=nextAz;rigAzVel=nextAzVel*.5f;
     rigDist=chosenDist;rigDistVel=0;
     rigPitch=tryPitch;rigPitchVel=0;
     rigFov=nextFov;rigFovVel=nextFovVel;eyeVel={};atVel={};
     avoidDistScale=targetDist>1e-3f?std::clamp(chosenDist/targetDist,.45f,1.f):1.f;
     avoidHold=.45f;
     previousRoot=root;prevShot=shot;failed=false;
     return;
    }
   }
  }

  // Stage 2: Smooth bounded local angular slide (strictly <= 4.5 deg/frame — zero snaps).
  {
   struct LocalTrial{Camera cam;float az,dist,pitch,score;};
   std::array<LocalTrial,16> locals{};
   int localCount=0;
   for(float deg:{2.f,-2.f,4.5f,-4.5f}){
    const float tryAz=std::remainder(rigAz+radians(deg),2.f*pi);
    const float distToTarget=std::abs(std::remainder(tryAz-targetAz,2.f*pi));
    for(float tryDist:{nextDist,std::max(minFit,std::min(nextDist,2.25f))}){
     for(float tryPitch:{nextPitch,radians(6.f)}){
      Camera trial=make(tryAz,tryDist,tryPitch,nextFov);
      const float score=std::abs(deg)*.04f+distToTarget*.35f+std::abs(tryDist-nextDist)*.55f+std::abs(tryPitch-nextPitch)*.8f;
      locals[localCount++]={trial,tryAz,tryDist,tryPitch,score};
     }
    }
   }
   std::sort(locals.begin(),locals.begin()+localCount,[](const LocalTrial&a,const LocalTrial&b){return a.score<b.score;});
   for(int li=0;li<localCount;++li){
    const auto&lt=locals[li];
    if(length(lt.cam.eye-trackedEye)<=maxStageMove&&q.safe(lt.cam,root,aspect)&&!q.blocked(value.eye,lt.cam.eye,.14f)){
     value=lt.cam;
     rigAz=lt.az;rigAzVel=0;
     rigDist=lt.dist;rigDistVel=0;
     rigPitch=lt.pitch;rigPitchVel=0;
     rigFov=nextFov;rigFovVel=nextFovVel;eyeVel={};atVel={};
     avoidAz=std::remainder(lt.az-targetAz,2.f*pi);
     avoidDistScale=targetDist>1e-3f?std::clamp(lt.dist/targetDist,.45f,1.1f):1.f;
     avoidHold=.55f;
     previousRoot=root;prevShot=shot;failed=false;
     return;
    }
   }
  }

  // Stage 3: Translate previous safe camera with the actor.
  {
   Camera tracked=value;
   tracked.eye=tracked.eye+root-previousRoot;
   tracked.at=tracked.at+root-previousRoot;
   if(q.safe(tracked,root,aspect)&&!q.blocked(value.eye,tracked.eye,.14f)){
    value=tracked;
    syncRigFromCamera(tracked,focus);eyeVel={};atVel={};
    avoidAz=std::remainder(rigAz-targetAz,2.f*pi);
    avoidDistScale=targetDist>1e-3f?std::clamp(rigDist/targetDist,.45f,1.2f):1.f;
    avoidHold=.45f;
    previousRoot=root;prevShot=shot;failed=false;
    return;
   }
  }

  // Stage 4: Two-pass 360 safety fallback.
  Camera fallbackCam{};
  float fbAz=targetAz,fbDist=targetDist,fbPitch=targetPitch;
  const bool found=findFallback(root,aspect,q,make,targetAz,rigAz,targetDist,targetPitch,targetFov,true,fallbackCam,fbAz,fbDist,fbPitch);
  failed=!found;
  if(!found){clock=previousClock;arrival=previousArrival;director=previousDirector;done=previousDone;holding=true;previousRoot=root;return;}

  const Vec3 tr=root-previousRoot;
  const Vec3 te=value.eye+tr,ta=value.at+tr;
  const float blend=std::min(1.f-std::exp(-dt*3.2f), length(fallbackCam.eye-te)>1e-4f?std::max(.16f,6.5f*dt)/length(fallbackCam.eye-te):1.f);
  Camera smooth{te+(fallbackCam.eye-te)*blend,ta+(fallbackCam.at-ta)*blend,value.fov+(fallbackCam.fov-value.fov)*blend};
  if(q.safe(smooth,root,aspect)&&!q.blocked(value.eye,smooth.eye,.16f)){
   value=smooth;
   syncRigFromCamera(smooth,focus);
  } else {
   ++cuts;
   value=fallbackCam;
   syncRigFromCamera(fallbackCam,focus);
   rigAzVel=rigDistVel=rigPitchVel=rigFovVel=0;
  }
  eyeVel={};atVel={};
  avoidAz=std::remainder(fbAz-targetAz,2.f*pi);
  avoidDistScale=targetDist>1e-3f?std::clamp(fbDist/targetDist,.45f,1.2f):1.f;
  avoidHold=.90f;
  previousRoot=root;prevShot=shot;
 }

private:
 static void springStep(float&val,float&vel,float target,float omega,float dt){
  if(dt<=0.f)return;
  const float d=val-target;
  const float e=std::exp(-omega*dt);
  const float b=vel+omega*d;
  val=target+(d+b*dt)*e;
  vel=(vel-omega*b*dt)*e;
 }
 static void springStep3(Vec3&val,Vec3&vel,Vec3 target,float omega,float dt){
  springStep(val.x,vel.x,target.x,omega,dt);
  springStep(val.y,vel.y,target.y,omega,dt);
  springStep(val.z,vel.z,target.z,omega,dt);
 }
 static void springStepAngle(float&angle,float&vel,float target,float omega,float dt){
  if(dt<=0.f)return;
  const float d=std::remainder(angle-target,2.f*pi);
  const float e=std::exp(-omega*dt);
  const float b=vel+omega*d;
  angle=std::remainder(target+(d+b*dt)*e,2.f*pi);
  vel=(vel-omega*b*dt)*e;
 }
 static float lerpAngle(float a,float b,float t){
  return std::remainder(a+std::remainder(b-a,2.f*pi)*t,2.f*pi);
 }
 Vec3 sampleTrail(Vec3 root,Vec3 fallbackFwd,float backDist)const{
  float rem=backDist;
  Vec3 cur=root;
  for(int i=int(trail.size())-1;i>=0;--i){
   const Vec3 prev=trail[i];
   const float seg=length(cur-prev);
   if(seg>=rem&&seg>1e-5f)return cur+(prev-cur)*(rem/seg);
   rem-=seg;cur=prev;
  }
  return cur-fallbackFwd*rem;
 }
 void syncRigFromCamera(const Camera&cam,Vec3 focus){
  const Vec3 d=cam.eye-focus;
  const float horiz=std::sqrt(d.x*d.x+d.z*d.z);
  rigDist=std::max(1.2f,length(d));
  rigAz=horiz>1e-4f?std::atan2(d.x,d.z):rigAz;
  const float rawElev=std::atan2(d.y,std::max(1e-4f,horiz));
  const float align=std::cos(std::remainder(rigAz-bearing,2.f*pi));
  rigPitch=rawElev-slopeAngle*align;
  rigFov=cam.fov;
  rigAzVel=rigDistVel=rigPitchVel=rigFovVel=0;
 }
 static bool compactView(Vec3 root,float aspect,const CameraObstacles&q,float az,Camera&out){
  const Vec3 center=root+Vec3{0,.90f,0};
  for(float d:{1.66f,1.32f})for(int i=0;i<16;++i){
   const float a=az+i*pi/8.f;
   Camera trial{center+Vec3{std::sin(a)*d,.15f,std::cos(a)*d},center,
                2*std::atan(std::max(1.08f,.52f/aspect)/d)};
   if(q.safe(trial,root,aspect)){out=trial;return true;}
  }
  return false;
 }
 template<class MakeFn>
 bool findFallback(Vec3 root,float aspect,const CameraObstacles&q,const MakeFn&make,
                   float targetAz,float curAz,float targetDist,float targetPitch,float lensFov,
                   bool hasCur,Camera&outCam,float&outAz,float&outDist,float&outPitch)const{
  struct Trial{Camera cam;float az,dist,pitch,score;};
  const auto search=[&](std::initializer_list<float> deltas,std::initializer_list<float> dists,std::initializer_list<float> elevs,float useFov){
   std::vector<Trial> trials;
   for(float delta:deltas){
    const float az=std::remainder(targetAz+radians(delta),2.f*pi);
    const float curPen=hasCur?std::abs(std::remainder(az-curAz,2.f*pi))*.85f:0.f;
    for(float dist:dists){
     for(float elev:elevs){
      Camera trial=make(az,dist,elev,useFov);
      const float score=std::abs(delta)*.016f+curPen+std::abs(dist-targetDist)*.50f+std::abs(elev-targetPitch)*.75f;
      trials.push_back({trial,az,dist,elev,score});
     }
    }
   }
   std::sort(trials.begin(),trials.end(),[](const Trial&a,const Trial&b){return a.score<b.score;});
   for(const auto&tr:trials){
    if(q.safe(tr.cam,root,aspect)){
     outCam=tr.cam;outAz=tr.az;outDist=tr.dist;outPitch=tr.pitch;
     return true;
    }
   }
   return false;
  };
  if(search({0.f,180.f,20.f,-20.f,45.f,-45.f},{std::min(targetDist,2.85f),2.20f,1.65f},{targetPitch,radians(6.f)},lensFov))return true;
  const float wideFov=std::max(lensFov,radians(46.f));
  if(search({0.f,22.f,-22.f,45.f,-45.f,75.f,-75.f,105.f,-105.f,145.f,-145.f,180.f},
            {3.6f,3.1f,2.65f,2.30f,2.00f},
            {targetPitch,radians(-4.f),radians(4.f),radians(14.f),radians(22.f)},wideFov))return true;
  if(compactView(root,aspect,q,curAz,outCam)){
   const Vec3 delta=outCam.eye-outCam.at;
   outAz=std::atan2(delta.x,delta.z);outDist=length(delta);outPitch=std::asin(delta.y/outDist);
   return true;
  }
  // Pass 3: 15-degree world-horizon safety net (independent of ramp slope) for tight curved ramps.
  const Vec3 rawFocus=root+Vec3{0,.94f,0};
  for(int step=0;step<24;++step){
   const float delta=step==0?0.f:(step%2?1.f:-1.f)*15.f*float((step+1)/2);
   const float az=std::remainder(targetAz+radians(delta),2.f*pi);
   for(float dist:{2.25f,2.85f,3.6f,4.5f}){
    for(float elev:{radians(5.f),radians(15.f),radians(24.f),radians(-5.f)}){
     const Vec3 out{std::sin(az)*std::cos(elev),std::sin(elev),std::cos(az)*std::cos(elev)};
     Camera trial{rawFocus+out*dist,rawFocus,wideFov};
     if(q.safe(trial,root,aspect)){outCam=trial;outAz=az;outDist=dist;outPitch=elev;return true;}
    }
   }
  }
  return false;
 }

 Camera value{};Vec3 previousRoot{};
 Vec3 eyeVel{},atVel{};
 std::vector<Vec3> trail;
 bool ready=false,director=false,manualControl=false,failed=false,done=false,holding=false;
 int angleIndex=0,shot=0,prevShot=-1;
 float clock=0,arrival=0;
 float bearing=0,bearingVel=0;
 float actorSpeed=0,speedVel=0;
 float slopeAngle=0,slopeVel=0;
 float corridorBlend=0,corridorVel=0;
 float narrowBlend=0,narrowVel=0;
 float overheadBlend=0,overheadVel=0;
 float yieldBlend=0,yieldVel=0;
 float rigAz=0,rigAzVel=0,rigDist=3.9f,rigDistVel=0,rigPitch=radians(11),rigPitchVel=0,rigFov=radians(42),rigFovVel=0;
 float avoidAz=0,avoidDistScale=1.f,avoidHold=0;
};
} // namespace campus
