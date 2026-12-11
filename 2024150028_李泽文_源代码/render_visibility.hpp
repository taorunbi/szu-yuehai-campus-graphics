#pragma once
#include "math3d.hpp"

#include <array>

namespace campus {

struct Bounds {
    Vec3 center, half;

    bool contains(Vec3 point) const {
        const Vec3 d=point-center;
        return std::abs(d.x)<=half.x && std::abs(d.y)<=half.y && std::abs(d.z)<=half.z;
    }
};

inline Bounds transformBounds(const Bounds& bounds,const Mat4& model) {
    const Vec3 h=bounds.half;
    const auto halfOnAxis=[&](int row) {
        return std::abs(model.m[row])*h.x+std::abs(model.m[4+row])*h.y+std::abs(model.m[8+row])*h.z;
    };
    return {transformPoint(model,bounds.center),{halfOnAxis(0),halfOnAxis(1),halfOnAxis(2)}};
}

class ViewFrustum {
public:
    explicit ViewFrustum(const Mat4& clip) {
        for(int axis=0;axis<3;++axis) {
            for(int side=0;side<2;++side) {
                const float sign=side==0 ? 1.f : -1.f;
                auto coefficient=[&](int column) {
                    return clip.m[column*4+3]+sign*clip.m[column*4+axis];
                };
                planes[axis*2+side]={{coefficient(0),coefficient(1),coefficient(2)},coefficient(3)};
            }
        }
    }

    bool intersects(const Bounds& bounds) const {
        for(const Plane& plane:planes) {
            const Vec3 n=plane.normal;
            const Vec3 magnitude{std::abs(n.x),std::abs(n.y),std::abs(n.z)};
            if(dot(n,bounds.center)+plane.offset+dot(magnitude,bounds.half)<-.0001f) return false;
        }
        return true;
    }

private:
    struct Plane { Vec3 normal; float offset; };
    std::array<Plane,6> planes;
};

inline bool inverseAffine(const Mat4& m,Mat4& inverse) {
    const Vec3 x{m.m[0],m.m[1],m.m[2]}, y{m.m[4],m.m[5],m.m[6]}, z{m.m[8],m.m[9],m.m[10]};
    const Vec3 nx=cross(y,z);
    const float determinant=dot(x,nx);
    if(std::abs(determinant)<1.0e-8f) return false;
    const Vec3 rows[]={nx/determinant,cross(z,x)/determinant,cross(x,y)/determinant};
    const Vec3 origin{m.m[12],m.m[13],m.m[14]};
    inverse=identity();
    for(int i=0;i<3;++i) {
        inverse.m[i]=rows[i].x; inverse.m[4+i]=rows[i].y; inverse.m[8+i]=rows[i].z;
        inverse.m[12+i]=-dot(rows[i],origin);
    }
    return true;
}

inline bool intersectsSegment(const Bounds& bounds,Vec3 from,Vec3 to) {
    const Vec3 start=from-bounds.center, direction=to-from;
    const float p[]={start.x,start.y,start.z}, d[]={direction.x,direction.y,direction.z};
    const float half[]={bounds.half.x,bounds.half.y,bounds.half.z};
    float entry=0,exit=1;
    for(int i=0;i<3;++i) {
        if(std::abs(d[i])<1.0e-7f) {
            if(std::abs(p[i])>half[i]) return false;
            continue;
        }
        float first=(-half[i]-p[i])/d[i],last=(half[i]-p[i])/d[i];
        if(first>last) std::swap(first,last);
        entry=std::max(entry,first);
        exit=std::min(exit,last);
        if(entry>exit) return false;
    }
    return true;
}

} // namespace campus
