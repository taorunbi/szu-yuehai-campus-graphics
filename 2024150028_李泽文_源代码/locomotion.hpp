#pragma once
#include "campus_plan.hpp"

namespace campus {
inline float smoothUnit(float x){x=std::clamp(x,0.f,1.f);return x*x*(3-2*x);}
struct LocomotionState {
    float speed=0,phase=0,moving=0,running=0,yaw=0,turnRate=0;
    void reset(float facing){speed=phase=moving=running=turnRate=0;yaw=facing;}
    float advance(float dt,float target){
        constexpr float response=8.f;const float decay=std::exp(-response*dt),old=speed;
        speed=target+(old-target)*decay;
        if(std::abs(speed)<.0001f&&target==0)speed=0;
        moving=smoothUnit(std::abs(speed)/.9f);
        running=smoothUnit((std::abs(speed)-1.65f)/(3.5f-1.65f));
        return target*dt+(old-target)*(1-decay)/response;
    }
    void travel(float displacement,float walkStride,float runStride){
        const float stride=walkStride*(1-running)+runStride*running;
        phase=std::fmod(phase+std::abs(displacement)/std::max(.3f,stride),1.f);
    }
    void face(float target,float dt){
        const float delta=std::remainder(target-yaw,2*pi)*(1-std::exp(-dt*10.f));yaw=std::remainder(yaw+delta,2*pi);
        const float rate=dt>0?delta/dt:0;turnRate+=(rate-turnRate)*(1-std::exp(-dt*7));
    }
};

// A short C1-continuous quadratic corner, wholly inside the adjacent path widths.
// The route's original distance/endpoint ordering remains available for navigation.
inline plan::WalkSample roundedWalk(const Vec3*points,std::size_t count,float distance){
    float travelled=0;
    for(std::size_t i=1;i+1<count;++i){const float before=length(points[i]-points[i-1]),after=length(points[i+1]-points[i]);travelled+=before;
        const float radius=std::min(.28f,std::min(before,after)*.2f);
        if(radius<.001f||distance<travelled-radius||distance>travelled+radius)continue;
        Vec3 in=normalize(points[i]-points[i-1]),out=normalize(points[i+1]-points[i]);
        const float t=std::clamp((distance-travelled+radius)/(2*radius),0.f,1.f);
        const Vec3 a=points[i]-in*radius,b=points[i],c=points[i]+out*radius;
        return {a*((1-t)*(1-t))+b*(2*t*(1-t))+c*(t*t),normalize((b-a)*(1-t)+(c-b)*t)};
    }
    distance=std::max(0.f,distance);
    for(std::size_t i=1;i<count;++i){const Vec3 edge=points[i]-points[i-1];const float span=length(edge);
        if(span<1e-6f)continue;
        if(distance<=span||i+1==count)return {points[i-1]+edge*std::clamp(distance/span,0.f,1.f),edge/span};distance-=span;}
    return {};
}
}
