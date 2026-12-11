#include "scene.hpp"
#include <limits>
#include <map>

namespace campus {
namespace {
Vec3 atOrigin(const Mat4&m){return {m.m[12],m.m[13],m.m[14]};}
Mat4 around(Vec3 p,const Mat4&r){return translation(p)*r*translation(p*-1);}
}

void Scene::buildCharacters(const std::filesystem::path&directory){
    std::map<std::string,std::shared_ptr<const CharacterAsset>>assets;
    const auto descendant=[&](int child,int parent){while(child>=0&&child!=parent)child=nodes[child].parent;return child==parent;};
    const auto add=[&](const char*file,const char*name,int kind,int parent,float height,int racket=-1){
        auto&asset=assets[file];if(!asset)asset=CharacterAsset::load(directory/(std::string(file)+".skin"));
        const int oldCount=int(nodes.size());
        for(int i=parent+1;i<oldCount;++i)if(descendant(i,parent)){
            const bool keep=racket>=0&&descendant(i,racket)&&nodes[i].material!=Skin;
            if(!keep)nodes[i].geometry=-1;
        }
        const float factor=height/asset->height();
        if(kind==0)for(const auto&clip:asset->clips){if(clip.name=="walk"&&clip.stride>0)guideWalkStride=clip.stride*factor;if(clip.name=="run"&&clip.stride>0)guideRunStride=clip.stride*factor;}
        Mat4 normalization=scaling({factor,factor,factor})*translation({0,-asset->floor,0});
        // Pool basins use a separate compressed scale (7.05 scene units for a full pool).
        // Match the existing swimmer scale instead of placing a full-size person across lanes.
        if(kind>=6)normalization=scaling({.35f,.35f,.35f})*rotationX(pi*.5f)*translation({0,-height*.51f,0})*normalization;
        const int anchor=group(name,parent,normalization,true);
        people.emplace_back(asset,kind,parent,anchor,factor);auto&person=people.back();
        for(std::size_t i=0;i<asset->parts.size();++i){
            const auto&partData=asset->parts[i];int textureIndex=0;
            if(!partData.texture.empty()){
                auto found=std::find(textures.begin(),textures.end(),partData.texture);
                if(found==textures.end()){textures.push_back(partData.texture);textureIndex=int(textures.size()-1);}else textureIndex=int(found-textures.begin());
            }
            Material mat;mat.tint=partData.tint;mat.roughness=partData.roughness;mat.texture=textureIndex;mat.surface=partData.alphaCut?Decal:Matte;mat.toon=(partData.cloth&8)!=0;
            const int material=int(materials.size());materials.push_back(mat);
            const int mesh=int(shapes.size());shapes.push_back(person.pose.skin(i,0));person.meshes.push_back(mesh);
            part(anchor,"骨骼蒙皮 / "+partData.name,mesh,material,identity(),mat.toon||!partData.alphaCut);
        }
    };
    const bool nilou=std::filesystem::exists(directory/"nilou.skin");
    add(nilou?"nilou":"guide_dress","长发长裙校园导览女生",0,guide,1.70f);
    add("athlete_male","红队骨骼乒乓球员",1,tablePlayers[0],1.72f,tableRackets[0]);
    add("athlete_female","蓝队骨骼乒乓球员",2,tablePlayers[1],1.68f,tableRackets[1]);
    // The existing tennis parent carries a .86 scene scale; cancel it before sizing the person.
    add("athlete_male","红队骨骼网球员",3,tennisPlayers[0],1.72f/.86f,tennisRackets[0]);
    add("athlete_female","蓝队骨骼网球员",4,tennisPlayers[1],1.68f/.86f,tennisRackets[1]);
    add(nilou?"nilou":"dancer","骨骼舞者",5,softActors[0],1.66f);
    add("swimmer_male","北夏馆骨骼泳者",6,swimActors[0],1.72f);
    add("swimmer_female","南秋馆骨骼泳者",7,swimActors[1],1.66f);
}

void Scene::composeCharacters(){
    dynamicShapes.clear();
    for(auto&person:people){
        const int kind=person.kind;
        if((kind==1||kind==2)&&softFloor!=2)continue;
        if((kind==3||kind==4)&&softFloor!=3)continue;
        if(kind==5&&softFloor!=1)continue;
        if(kind>=6&&!swimming[kind-6].open)continue;
        auto&pose=person.pose;const float factor=person.scale;
        const auto modelPoint=[&](Vec3 p){return p/factor+Vec3{0,pose.asset->floor,0};};
        float clock=kind==0?characterTime:kind>=6?swimming[kind-6].clock:softClock;
        const bool authoredGuide=kind==0&&std::any_of(pose.asset->clips.begin(),pose.asset->clips.end(),[](const CharacterClip&c){return c.name=="run"&&c.stride>0;});
        if(kind==0){
          if(authoredGuide)pose.locomotion(locomotion.phase,characterTime,stepping,runningBlend);
          else{
            const std::string clipName=stepping>.05f?"walk":"idle_breathe";
            float clipTime=characterTime;
            if(clipName=="walk")for(const auto&clip:pose.asset->clips)if(clip.name==clipName)
                clipTime=std::fmod(phase/(2*pi)+1.f,1.f)*float(clip.frameCount-1)/clip.fps;
            pose.sample(clipName,clipTime);
            if(pose.asset->clips.empty()){
                const float swing=std::clamp(stepping,0.f,1.f),run=runningBlend,t=phase;
                const float bob=(.009f+.023f*run)*(1-std::cos(t*2))*swing;
                for(std::size_t b=0;b<pose.asset->bones.size();++b)if(pose.asset->bones[b].parent<0)
                    pose.transformSubtree(pose.asset->bones[b].name,translation({0,bob,0}));
                pose.transformSubtree("spine_01",around(pose.position("spine_01"),rotationX(.12f*run*swing)*rotationY(.045f*std::sin(t)*swing)));
                // PMX supplies a bind skeleton, not a walk clip. Author a planted gait with IK.
                for(int i=0;i<2;++i){const std::string s=i==0?"l":"r";const float side=i==0?1.f:-1.f,cycle=t+i*pi;
                    const Vec3 hand=modelPoint({side*.19f,.90f+.18f*run,.04f+.10f*run-(.14f+.08f*run)*std::cos(cycle)*swing});
                    // Keep elbows low and close to the ribs, bending in the sagittal plane.
                    pose.solveLimb("upperarm_"+s,"lowerarm_"+s,"hand_"+s,hand,{side*.08f,-1.f,-.35f});
                    const float u=std::fmod(cycle/(2*pi)+2.f,1.f),contact=.62f-.25f*run;
                    const float stride=.37f+.27f*run,lift=.095f+.14f*run;
                    float z,y;
                    if(u<contact){z=stride*(.5f-u/contact);y=0;}
                    else{const float f=(u-contact)/(1-contact);z=stride*(-.5f+f*f*(3-2*f));y=lift*std::sin(pi*f);}
                    Vec3 foot=pose.position("foot_"+s);foot.x+=side*.025f*run*swing;foot.z+=z*swing;foot.y+=y*swing-bob;
                    pose.solveLimb("thigh_"+s,"calf_"+s,"foot_"+s,foot,{0,0,1});
                }
            }
          }
        }else if(kind<=4){
            pose.reset();const int i=(kind==1||kind==3)?0:1;const bool tennis=kind>=3;
            const int torsoNode=tennis?tennisTorsos[i]:tableTorsos[i];const int racketNode=tennis?tennisRackets[i]:tableRackets[i];
            Mat4 torso=nodes[torsoNode].local;const Vec3 hips=atOrigin(torso);torso.m[12]=torso.m[13]=torso.m[14]=0;
            pose.transformSubtree("pelvis",translation(modelPoint(hips)-pose.position("pelvis")));
            pose.transformSubtree("pelvis",around(pose.position("pelvis"),torso));
            // Racket path is unchanged; solve the imported shoulder/elbow chain to its grip.
            const Mat4 racket=nodes[racketNode].local;
            Vec3 grip=transformPoint(racket,{0,tennis?-.223f:-.146f,0});
            pose.solveLimb("upperarm_l","lowerarm_l","hand_l",modelPoint(grip),{1,-.35f,-.25f});
            Vec3 freeHand={-.32f,1.04f,.30f+.06f*std::sin(clock*3)};
            pose.solveLimb("upperarm_r","lowerarm_r","hand_r",modelPoint(freeHand),{-1,-.2f,.2f});
            for(int leg=0;leg<2;++leg){
                const Mat4 shin=nodes[tennis?tennisShins[i][leg]:tableShins[i][leg]].local;
                const Vec3 foot=transformPoint(shin,{0,0,1});
                const std::string side=leg==0?"r":"l";
                pose.solveLimb("thigh_"+side,"calf_"+side,"foot_"+side,modelPoint(foot),{0,0,1});
            }
        }else if(kind==5){
            pose.sample("idle_breathe",clock);const float t=clock*2.2f;
            Vec3 hips=pose.position("pelvis");pose.transformSubtree("pelvis",around(hips,rotationY(.17f*std::sin(t))*rotationZ(.07f*std::sin(t*.5f))));
            for(int i=0;i<2;++i){const float side=i==0?1.f:-1.f;const std::string suffix=i==0?"l":"r";
                pose.solveLimb("upperarm_"+suffix,"lowerarm_"+suffix,"hand_"+suffix,modelPoint({side*(.45f+.08f*std::cos(t)),1.27f+.23f*std::sin(t+i*pi),.18f+.12f*std::cos(t)}),{side,0,-.3f});
                pose.solveLimb("thigh_"+suffix,"calf_"+suffix,"foot_"+suffix,modelPoint({side*.14f,.095f,.055f*std::sin(t+i*pi)}),{0,0,1});
            }
        }else{
            pose.reset();const float stroke=2*pi*clock/.87f;
            for(int i=0;i<2;++i){const float side=i==0?1.f:-1.f;const std::string suffix=i==0?"l":"r";const float t=stroke+i*pi;
                pose.solveLimb("upperarm_"+suffix,"lowerarm_"+suffix,"hand_"+suffix,modelPoint({side*.30f,1.27f+.48f*std::cos(t),.43f*std::sin(t)}),{side,.4f,.2f});
                pose.solveLimb("thigh_"+suffix,"calf_"+suffix,"foot_"+suffix,modelPoint({side*.09f,.09f,.11f*std::sin(t*2)}),{0,0,1});
            }
        }
        if(authoredGuide){
            const Vec3 rootPosition=guidePosition();const Mat4 model=nodes[person.parent].local*nodes[person.anchor].local;
            const Mat4 inverseYaw=rotationY(-locomotion.yaw);
            const auto toModel=[&](Vec3 world){return transformPoint(inverseYaw,world-rootPosition)/factor+Vec3{0,pose.asset->floor,0};};
            if(length(rootPosition-person.previousRoot)>1.f)for(auto&foot:person.feet)foot.planted=false;
            person.previousRoot=rootPosition;
            float contact=.6f;
            for(const auto&clip:pose.asset->clips)if(clip.name=="walk")contact=clip.contact*(1-runningBlend);
            for(const auto&clip:pose.asset->clips)if(clip.name=="run")contact+=clip.contact*runningBlend;
            for(int i=0;i<2;++i){
                const auto&sole=pose.asset->soles[i];if(sole.bone<0)continue;auto&foot=person.feet[i];
                const std::string side=i==0?"l":"r";
                Vec3 heel=transformPoint(model,transformPoint(pose.world[sole.bone],sole.heel));
                Vec3 toe=transformPoint(model,transformPoint(pose.world[sole.bone],sole.toe));Vec3 centre=(heel+toe)*.5f;
                const Vec3 tangent=guideSample(distance).direction;
                const float forward=dot(centre-rootPosition,tangent);
                const float surface=guideSample(distance+forward).position.y+(rootPosition.y-guideSample(distance).position.y);
                const float u=std::fmod(locomotion.phase+i*.5f,1.f);
                const bool moving=stepping>.08f,stance=moving&&u<contact;
                float weight=0;
                if(stance){
                    if(!foot.planted){foot.lock={centre.x,surface,centre.z};foot.planted=true;}
                    weight=smoothUnit(u/.065f)*smoothUnit((contact-u)/.065f);
                }else foot.planted=false;
                Vec3 goalWorld=centre;
                if(stance){goalWorld.x+=(foot.lock.x-centre.x)*weight;goalWorld.z+=(foot.lock.z-centre.z)*weight;}
                const float vertical=stance?(foot.lock.y-std::min(heel.y,toe.y))*weight:
                    moving?std::max(0.f,surface-std::min(heel.y,toe.y)):surface-std::min(heel.y,toe.y);
                goalWorld.y+=std::clamp(vertical,-.18f,.18f);
                const Vec3 delta=toModel(goalWorld)-toModel(centre),ankle=pose.position("foot_"+side),hip=pose.position("thigh_"+side);
                Vec3 pole=pose.position("calf_"+side)-hip;
                // Contact correction changes the limb endpoint, while retaining the authored ankle roll.
                pose.solveLimb("thigh_"+side,"calf_"+side,"foot_"+side,ankle+delta,pole,true);
                heel=transformPoint(model,transformPoint(pose.world[sole.bone],sole.heel));toe=transformPoint(model,transformPoint(pose.world[sole.bone],sole.toe));
                guideMotionState.feet[i]={(heel.x+toe.x)*.5f,std::min(heel.y,toe.y),(heel.z+toe.z)*.5f};guideMotionState.support[i]=weight;
            }
            guideMotionState.speed=locomotion.speed;guideMotionState.phase=locomotion.phase;
        }
        if((kind==0||kind==5)&&!pose.asset->parts.empty()&&(pose.asset->parts.front().cloth&8)){
            // 头发（含后发根骨）与裙摆按朝向分区飘动：奔跑时后发/后裙向后飘扬，前裙随步态向外张开避免贴腿穿模。
            const float move=kind==0?stepping:1.f,run=kind==0?runningBlend:0.f;
            const Vec3 hipCenter=pose.position("pelvis");
            const float stridePulse=kind==0?std::abs(std::sin(phase)):0.f;
            for(std::size_t b=0;b<pose.asset->bones.size();++b){const auto&name=pose.asset->bones[b].name;
                const bool cloth=name.rfind("cloth_root::",0)==0;
                const bool sideHair=name.rfind("hair_root::",0)==0;
                const bool backHair=(name=="右HF_0_1"||name=="左HF_0_1");
                if(!cloth&&!sideHair&&!backHair)continue;
                const Vec3 pivot=pose.position(name);
                const float lag=clock*(cloth?6.4f:5.1f)+float(b)*.47f;
                const float sway=kind==0?turnSway*.11f:0.f;
                if(backHair){
                    // rotationX(+r) 使下垂骨骼向 -Z（后方）飘扬。
                    const float trail=move*(.16f+.46f*run);
                    const float flutter=std::sin(lag)*(.035f+move*(.07f+.11f*run));
                    const float sideSign=pivot.x>=hipCenter.x?1.f:-1.f;
                    const float flareZ=sideSign*move*(.03f+.08f*run)+.05f*std::sin(lag*.75f)-sway;
                    pose.transformSubtree(name,around(pivot,rotationX(trail+flutter)*rotationZ(flareZ)));
                } else if(sideHair){
                    const float trail=move*(.10f+.28f*run);
                    const float flutter=std::sin(lag)*(.025f+move*(.05f+.07f*run));
                    const float sideSign=pivot.x>=hipCenter.x?1.f:-1.f;
                    const float flareZ=sideSign*move*(.04f+.10f*run)+.035f*std::sin(lag*.7f)-sway;
                    pose.transformSubtree(name,around(pivot,rotationX(trail+flutter)*rotationZ(flareZ)));
                } else {
                    const float dx=pivot.x-hipCenter.x, dz=pivot.z-hipCenter.z;
                    const float wave=std::sin(lag)*(.025f+move*(.065f+.095f*run));
                    float pitchX=0.f, rollZ=0.f;
                    if(dz<-.012f){
                        // 后裙片与后飘带：奔跑时向后上方明显飘扬。
                        pitchX=move*(.14f+.36f*run)+wave;
                    } else if(dz>.025f){
                        // 前裙片：随抬腿向前外侧张开（rotationX(-r) 向前抬起），远离大腿与小腿。
                        pitchX=-move*(.08f+.22f*run+.09f*run*stridePulse)+wave*.65f;
                    } else {
                        // 侧裙片：向后微飘并向外侧张开。
                        pitchX=move*(.08f+.22f*run)+wave*.75f;
                    }
                    const float sideSign=dx>=0.f?1.f:-1.f;
                    const float sideFactor=std::clamp(std::abs(dx)/.12f,0.f,1.f);
                    rollZ=sideSign*sideFactor*move*(.06f+.16f*run)+.04f*std::sin(lag*.7f)-sway;
                    pose.transformSubtree(name,around(pivot,rotationX(pitchX)*rotationZ(rollZ)));
                }
            }
        }
        // 为长裙角色构建实时大腿与小腿胶囊体，蒙皮后将穿透腿部胶囊的裙摆顶点平滑推出，消除奔跑小腿穿模。
        struct LegCapsule{Vec3 a,b;float r;};
        std::array<LegCapsule,4> legCapsules{};
        bool hasLegCapsules=false;
        float legHipLimit=0.f;
        if((kind==0||kind==5)&&!pose.asset->parts.empty()&&(pose.asset->parts.front().cloth&8)){
            const Vec3 tl=pose.position("thigh_l"),cl=pose.position("calf_l"),fl=pose.position("foot_l");
            const Vec3 tr=pose.position("thigh_r"),cr=pose.position("calf_r"),fr=pose.position("foot_r");
            legCapsules={{
                {tl,cl,.088f},{cl,fl,.072f},
                {tr,cr,.088f},{cr,fr,.072f}
            }};
            legHipLimit=std::max(tl.y,tr.y)+.04f;
            hasLegCapsules=true;
        }
        // Authored guide uses sole contacts above. Other legacy actors retain their floor correction.
        float lowest=std::numeric_limits<float>::max();
        for(std::size_t i=0;i<person.meshes.size();++i){
            auto&vertices=shapes[person.meshes[i]];pose.skinInto(i,clock,vertices);const auto&partData=pose.asset->parts[i];const auto&name=partData.name;
            if(hasLegCapsules&&(partData.cloth&1)){
                for(auto&v:vertices){
                    if(v.p.y>legHipLimit)continue;
                    for(const auto&cap:legCapsules){
                        const Vec3 ab=cap.b-cap.a;
                        const float ab2=dot(ab,ab);
                        if(ab2<1e-6f)continue;
                        const float t=std::clamp(dot(v.p-cap.a,ab)/ab2,0.f,1.f);
                        const Vec3 closest=cap.a+ab*t;
                        Vec3 diff=v.p-closest;
                        const float d2=dot(diff,diff);
                        const float minR=cap.r+.008f;
                        if(d2<minR*minR){
                            if(d2<1e-8f) diff={0.f,0.f,-1.f};
                            else diff=diff*(1.f/std::sqrt(d2));
                            v.p=closest+diff*minR;
                        }
                    }
                }
            }
            if(!authoredGuide&&kind<6&&(name.find("shoes")!=std::string::npos||pose.asset->clips.empty()))for(const auto&v:vertices)lowest=std::min(lowest,v.p.y);
        }
        float flight=0;
        if(kind==0&&!authoredGuide&&runningBlend>.5f){
            const float u=std::fmod(phase/(2*pi)+2.f,.5f),contact=.62f-.25f*runningBlend;
            if(u>contact)flight=.065f*runningBlend*stepping*std::sin(pi*(u-contact)/(.5f-contact));
        }
        const float correction=lowest<std::numeric_limits<float>::max()?pose.asset->floor-lowest+flight:0.f;
        for(std::size_t i=0;i<person.meshes.size();++i){
            if(correction!=0)for(auto&v:shapes[person.meshes[i]])v.p.y+=correction;
            dynamicShapes.push_back(person.meshes[i]);
        }
    }
}
}
