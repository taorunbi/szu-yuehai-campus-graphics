#pragma once
#include "math3d.hpp"

namespace campus {

enum class CursorKind { Arrow, Pointer, Grab, Grabbing, Count };

constexpr CursorKind cursorKind(bool grabbing,bool clickable,bool pannable) {
    if(grabbing) return CursorKind::Grabbing;
    if(clickable) return CursorKind::Pointer;
    return pannable ? CursorKind::Grab : CursorKind::Arrow;
}

struct MapView {
    float scale=1;
    Vec2 offset{};

    Vec2 project(Vec2 map) const {
        return {.5f+(map.x-.5f)*scale+offset.x,.5f+(map.y-.5f)*scale+offset.y};
    }

    Vec2 unproject(Vec2 screen) const {
        return {.5f+(screen.x-.5f-offset.x)/scale,.5f+(screen.y-.5f-offset.y)/scale};
    }

    void zoomAt(float steps,Vec2 anchor) {
        // 保持光标指向的地图坐标，直到画布到达可平移边界。
        const Vec2 fixed=unproject(anchor);
        scale=std::clamp(scale*std::pow(1.27f,steps),1.f,7.f);
        offset={anchor.x-.5f-(fixed.x-.5f)*scale,anchor.y-.5f-(fixed.y-.5f)*scale};
        constrain();
    }

    void drag(Vec2 delta) {
        offset.x+=delta.x;
        offset.y+=delta.y;
        constrain();
    }

private:
    void constrain() {
        const float reach=(scale-1.f)*.5f;
        offset.x=std::clamp(offset.x,-reach,reach);
        offset.y=std::clamp(offset.y,-reach,reach);
    }
};

} // namespace campus
