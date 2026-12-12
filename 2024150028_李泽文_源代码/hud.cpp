// ============================================================================
// hud.cpp — 二维界面（HUD）与三维地标标签投影模块
// 核心图形学要点：
//   1. 利用 GDI 将中文字形栅格化为单通道灰度纹理并缓存，在 OpenGL 3.3 中直接混合叠加；
//   2. 通过 View-Projection 矩阵将三维地标锚点投影到屏幕空间，并做防重叠排布；
//   3. 提供总览指北针、交互卡片、F1 帮助面板及 F3 实时图形学渲染诊断浮层。
// ============================================================================
#include "hud.hpp"

#include <chrono>
#include <cwchar>
#include <numeric>
#include <stdexcept>

namespace campus {

Hud::Color Hud::rgba(unsigned rgb,float alpha) {
    return {((rgb>>16)&255)/255.f,((rgb>>8)&255)/255.f,(rgb&255)/255.f,alpha};
}
void Hud::init(const std::filesystem::path& root) {
    program.load(root/"shaders","hud");
    gl.GenVertexArrays(1,&vao);
    gl.GenBuffers(1,&vbo);
    gl.BindVertexArray(vao);
    gl.BindBuffer(ArrayBuffer,vbo);
    gl.EnableVertexAttribArray(0);
    gl.VertexAttribPointer(0,2,GL_FLOAT,GL_FALSE,4*sizeof(float),nullptr);
    gl.EnableVertexAttribArray(1);
    gl.VertexAttribPointer(1,2,GL_FLOAT,GL_FALSE,4*sizeof(float),(void*)(2*sizeof(float)));
    initMap();
}
Hud::~Hud() {
    clearLabels();
    if (atlas) glDeleteTextures(1,&atlas);
    if (vao) gl.DeleteVertexArrays(1,&vao);
    if (vbo) gl.DeleteBuffers(1,&vbo);
}
void Hud::clearLabels() {
    for(const auto& label:labels) glDeleteTextures(1,&label.second.texture);
    labels.clear();
}

const Hud::Glyph& Hud::raster(const std::wstring& value,int size,bool title) {
    // 使用 GDI 把中文绘制为灰度覆盖率，并在同一个 OpenGL 窗口内混合显示。
    const auto key=std::make_pair(title ? -size : size,value);
    if(auto found=labels.find(key);found!=labels.end()) { found->second.lastUsed=frameCounter; return found->second; }
    while(labels.size()>=512) {
        auto oldest=std::min_element(labels.begin(),labels.end(),[](const auto& a,const auto& b){ return a.second.lastUsed<b.second.lastUsed; });
        glDeleteTextures(1,&oldest->second.texture);
        labels.erase(oldest);
    }
    HDC dc=CreateCompatibleDC(nullptr);
    if (!dc) throw std::runtime_error("Cannot allocate UI draw context.");
    HFONT font=CreateFontW(-size,0,0,0,title ? FW_SEMIBOLD : FW_NORMAL,FALSE,FALSE,FALSE,
                          DEFAULT_CHARSET,OUT_DEFAULT_PRECIS,CLIP_DEFAULT_PRECIS,ANTIALIASED_QUALITY,
                          DEFAULT_PITCH,L"Microsoft YaHei UI");
    HGDIOBJ previousFont=SelectObject(dc,font);
    SIZE extent{};
    GetTextExtentPoint32W(dc,value.c_str(),int(value.size()),&extent);
    const int w=std::max(1L,extent.cx)+4, h=std::max(1L,extent.cy)+4;
    BITMAPINFO info{};
    info.bmiHeader.biSize=sizeof(BITMAPINFOHEADER);
    info.bmiHeader.biWidth=w;
    info.bmiHeader.biHeight=-h;
    info.bmiHeader.biPlanes=1;
    info.bmiHeader.biBitCount=32;
    info.bmiHeader.biCompression=BI_RGB;
    void* raw=nullptr;
    HBITMAP bitmap=CreateDIBSection(dc,&info,DIB_RGB_COLORS,&raw,nullptr,0);
    if (!bitmap) {
        SelectObject(dc,previousFont); DeleteObject(font); DeleteDC(dc);
        throw std::runtime_error("Cannot allocate text raster.");
    }
    const HGDIOBJ previousBitmap=SelectObject(dc,bitmap);
    PatBlt(dc,0,0,w,h,BLACKNESS);
    SetTextColor(dc,RGB(255,255,255));
    SetBkMode(dc,TRANSPARENT);
    TextOutW(dc,2,1,value.c_str(),int(value.size()));
    GdiFlush();
    std::vector<unsigned char> coverage(size_t(w)*h);
    const auto* pixels=static_cast<const unsigned char*>(raw);
    for(size_t i=0;i<coverage.size();++i) coverage[i]=pixels[i*4];
    SelectObject(dc,previousBitmap);
    SelectObject(dc,previousFont);
    DeleteObject(bitmap);
    DeleteObject(font);
    DeleteDC(dc);

    GLuint id=0;
    glGenTextures(1,&id);
    glBindTexture(GL_TEXTURE_2D,id);
    glPixelStorei(GL_UNPACK_ALIGNMENT,1);
    constexpr GLenum Red=0x1903;
    glTexImage2D(GL_TEXTURE_2D,0,Red,w,h,0,Red,GL_UNSIGNED_BYTE,coverage.data());
    glPixelStorei(GL_UNPACK_ALIGNMENT,4);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,ClampToEdge);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,ClampToEdge);
    return labels.emplace(key,Glyph{id,w,h,frameCounter}).first->second;
}

void Hud::quad(Rect r,Color c,float radius,GLuint texture,int mode) {
    const float x=r.x+r.w, y=r.y+r.h;
    const float vertices[]={r.x,r.y,0,0, x,r.y,1,0, x,y,1,1,
                            r.x,r.y,0,0, x,y,1,1, r.x,y,0,1};
    gl.BufferData(ArrayBuffer,sizeof(vertices),vertices,StreamDraw);
    program.set("uColor",c.r,c.g,c.b,c.a);
    program.set("uRectSize",Vec2{r.w,r.h});
    program.set("uRadius",radius);
    program.set("uDrawText",texture ? mode : 0);
    glBindTexture(GL_TEXTURE_2D,texture);
    glDrawArrays(GL_TRIANGLES,0,6);
}

void Hud::text(float x,float y,const std::wstring& value,int pixels,Color c,bool title) {
    const Glyph& g=raster(value,std::max(8,pixels),title);
    quad({x,y,float(g.w),float(g.h)},c,0,g.texture);
}

Command Hud::hit(int x,int y) const {
    for(auto item=buttons.rbegin();item!=buttons.rend();++item) {
        const Rect& r=item->bounds;
        if(x>=r.x && x<r.x+r.w && y>=r.y && y<r.y+r.h) return item->command;
    }
    return {};
}

void Hud::render(int w,int h,const HudState& state) {
    ++frameCounter;
    clearHitTargets();
    const float s=std::clamp(std::min(w/1390.f,h/865.f),.49f,1.46f);
    const float margin=24*s;
    const Color ink=rgba(0x332b2f), cream=rgba(0xf9f5e8,.97f), quiet=rgba(0x606052);
    const Color deep=rgba(0x492a38,.95f), white=rgba(0xfff7e8), copper=rgba(0x94425d);
    const Color bright=rgba(0xedc887), paleLine=rgba(0xb399a4,.42f);

    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
    gl.ActiveTexture(Texture0);
    program.use();
    program.set("uViewport",Vec2{float(w),float(h)});
    program.set("uText",0);
    gl.BindVertexArray(vao);
    gl.BindBuffer(ArrayBuffer,vbo);

    if(state.mapOpen) {
        renderMap(w,h,s,state);
        glDisable(GL_BLEND);
        glEnable(GL_DEPTH_TEST);
        glEnable(GL_CULL_FACE);
        return;
    }

    // 将地标投影到三维画面。楼群近景只标出同组建筑和相邻校门。
    const LandmarkGroup nearGroup=state.focus==Action::LandmarkView && state.destination>=0 ?
        landmarks[state.destination].neighborhood : LandmarkGroup::None;
    if(state.showLabels && (state.focus==Action::Overview || state.focus==Action::South || nearGroup!=LandmarkGroup::None)) {
        const Camera& camera=state.camera;
        const Mat4 vp=perspective(camera.fov,float(w)/h,camera.nearPlane(),Camera::farPlane)*camera.view();
        const Vec3 forward=normalize(camera.at-camera.eye);
        std::vector<Rect> occupied;
        std::vector<int> order(landmarks.size());
        std::iota(order.begin(),order.end(),0);
        const auto priority=[&](int i) {
            const auto& place=landmarks[i];
            if(i==state.destination) return 100;
            if(place.exhibit!=Exhibit::None) return 60;
            if(place.isGate) return 40;
            return place.isDining ? 30 : 0;
        };
        std::stable_sort(order.begin(),order.end(),[&](int a,int b) {
            return priority(a)>priority(b);
        });
        for(int i:order) {
            const Landmark& place=landmarks[i];
            if(nearGroup!=LandmarkGroup::None &&
               (place.neighborhood!=nearGroup || place.viewCenter==&scienceViewCenter)) continue;
            if(state.focus==Action::South && place.area!=Area::South && place.point.x!=plan::bridgeCenter.x &&
               place.point.x!=plan::newBridgeCenter.x) continue;
            const Vec3 world=plan::at(place.point,place.tagHeight);
            if(dot(world-camera.eye,forward)<.2f) continue;
            const Vec3 ndc=transformPoint(vp,world);
            const float cx=(ndc.x*.5f+.5f)*w, cy=(.5f-ndc.y*.5f)*h;
            const Glyph& glyph=raster(place.name,std::max(8,int(12*s)),false);
            const bool interactive=place.exhibit!=Exhibit::None;
            const float bw=glyph.w+(interactive ? 22 : 12)*s,bh=23*s;
            Rect rect{cx-bw*.5f,cy-34*s,bw,bh};
            if(rect.x<margin || rect.x+rect.w>w-margin || rect.y<margin+38*s ||
               rect.y+rect.h>h-margin-74*s ||
               (rect.x<margin+325*s && rect.y<margin+98*s)) continue;
            // 仅避免文字彼此重叠，不因远景或建筑遮挡隐藏地标。
            const Rect anchor=rect;
            bool placed=false;
            for(int slot=0;slot<11 && !placed;++slot) {
                rect=anchor;
                if(slot>0) rect.y+=((slot+1)/2)*(slot%2 ? -1.f : 1.f)*25*s;
                if(rect.y<margin+38*s || rect.y+rect.h>h-margin-74*s) continue;
                bool overlaps=false;
                for(Rect previous:occupied)
                    if(rect.x<previous.x+previous.w+2*s && rect.x+rect.w+2*s>previous.x &&
                       rect.y<previous.y+previous.h+2*s && rect.y+rect.h+2*s>previous.y) overlaps=true;
                placed=!overlaps;
            }
            if(!placed) continue;
            occupied.push_back(rect);
            stroke({cx,rect.y+rect.h},{cx,cy},1.1f*s,cream);
            block({cx-2*s,cy-2*s,4*s,4*s},bright,2*s);
            const bool selected=i==state.destination;
            if(selected) block({rect.x-2*s,rect.y-2*s,rect.w+4*s,rect.h+4*s},bright,6*s);
            const Color tagBg=place.isGate ? rgba(0x285b53,.95f) :
                              place.isDining ? rgba(0x9a4f24,.95f) : deep;
            block(rect,tagBg,5*s);
            if(interactive) block({rect.x+6*s,rect.y+9*s,4*s,4*s},bright,2*s);
            text(rect.x+(interactive ? 13 : 5)*s,rect.y+3*s,place.name,int(12*s),white);
            buttons.push_back({rect,{Action::EnterLandmark,i}});
        }
    }
    if(state.focus==Action::Overview) {
        // 将指北针放在“F3 诊断”与“X 探索”按钮左侧，避免与右上角第二排按钮重叠。
        const Camera& camera=state.camera;
        const Vec3 forward=normalize(camera.at-camera.eye);
        const float compassX=w-margin-248*s, compassY=margin+43*s;
        block({compassX,compassY,68*s,31*s},cream,7*s);
        const Vec3 right=normalize(cross(forward,{0,1,0})), up=cross(right,forward);
        const float a=-right.z,b=up.z, length=std::max(.02f,std::hypot(a,b));
        const Vec2 center{compassX+17*s,compassY+15.5f*s}, tip{center.x+a/length*9*s,center.y+b/length*9*s};
        stroke({center.x-a/length*7*s,center.y-b/length*7*s},tip,2.2f*s,copper);
        stroke(tip,{tip.x+(-a+b)*4*s/length,tip.y+(-b-a)*4*s/length},2.f*s,copper);
        stroke(tip,{tip.x+(-a-b)*4*s/length,tip.y+(-b+a)*4*s/length},2.f*s,copper);
        text(compassX+34*s,compassY+4*s,L"北",int(15*s),ink,true);
    }

    block({margin,margin,325*s,95*s},cream,10*s);
    block({margin+19*s,margin+19*s,4*s,52*s},copper,1.5f*s);
    text(margin+33*s,margin+11*s,L"深大校园漫游",int(33*s),ink,true);
    text(margin+34*s,margin+54*s,L"粤海校区  ·  北区与南区（沧海）",int(14*s),quiet);

    auto labelButton=[&](Rect r,const wchar_t* value,Action action,bool selected=false) {
        block(r,selected ? deep : cream,8*s);
        text(r.x+10*s,r.y+8*s,value,int(13.5f*s),selected ? white : ink,selected);
        buttons.push_back({r,{action}});
    };
    const float utility=w-margin-337*s;
    labelButton({utility-86*s,margin,81*s,36*s},L"P 手型",Action::HandTool,state.handTool);
    labelButton({utility,margin,56*s,36*s},L"晨光",Action::Morning,!state.dusk);
    labelButton({utility+61*s,margin,56*s,36*s},L"蓝调",Action::Dusk,state.dusk);
    labelButton({utility+122*s,margin,79*s,36*s},L"M 地图",Action::Map,true);
    labelButton({utility+206*s,margin,63*s,36*s},L"F12 截图",Action::Capture);
    labelButton({utility+274*s,margin,63*s,36*s},L"F1 帮助",Action::Help);
    labelButton({utility+163*s,margin+43*s,88*s,31*s},L"F3 诊断",Action::ToggleDebug,state.showDebug);
    labelButton({utility+256*s,margin+43*s,81*s,31*s},L"X 探索",Action::Explore,state.exploring);
    if(state.exploring) {
        block({margin,margin+106*s,325*s,80*s},cream,8*s);
        text(margin+13*s,margin+113*s,L"深大新生探索  "+std::to_wstring(state.exploreProgress)+L" / 4",int(18*s),ink,true);
        text(margin+13*s,margin+140*s,L"图书馆 · 击球3次 · 游泳1圈 · 走过桥",int(12*s),quiet);
        text(margin+13*s,margin+160*s,L"X 启停探索，R 复位全部状态",int(12*s),quiet);
    }

    if(state.focus==Action::Walk) {
        const float row=state.exploring ? 193.f : 106.f;
        block({margin,margin+row*s,325*s,57*s},cream,8*s);
        text(margin+13*s,margin+(row+7)*s,state.routeName.empty() ? plan::path(state.route).name : state.routeName,int(17*s),ink,true);
        text(margin+13*s,margin+(row+31)*s,state.routeStops.empty() ? plan::path(state.route).stops : state.routeStops,int(12.8f*s),quiet);
    }

    // F3 计算机图形学实时渲染与交互对比面板（含连续昼夜时间轴 + 阴影图/水反射实时画中画预览）。
    if(state.showDebug && state.renderer) {
        const auto& st=state.renderer->stats();
        const auto& cfg=state.renderConfig;
        const float topY=margin+(state.exploring ? (state.focus==Action::Walk ? 258.f : 193.f) :
                                 (state.focus==Action::Walk ? 171.f : 106.f))*s;
        block({margin,topY,392*s,290*s},rgba(0x231a21,.92f),9*s);
        text(margin+13*s,topY+9*s,L"F3 图形学实时渲染信息与对比面板",int(14.5f*s),bright,true);
        const double nowSec=std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        if(debugSnapshotTime<0 || nowSec-debugSnapshotTime>=0.25) {
            debugSnapshotTime=nowSec;
            debugFps=int(std::round(state.fps));
            debugFrameMs=state.frameMs;
        }
        const int hour=int(state.timeOfDay);
        const int minute=int(std::round((state.timeOfDay-float(hour))*60.f))%60;
        wchar_t fpsLine[96];
        std::swprintf(fpsLine,96,L"帧率: %d FPS (%.1f ms) · MSAA %dx · %02d:%02d",
                      debugFps,debugFrameMs,st.samples,hour,minute);
        const std::wstring shadowLine=cfg.shadows
            ? L"阴影图: "+std::to_wstring(st.shadowSize)+L"² (绘 "+std::to_wstring(st.shadowDrawn)+L" / 剔 "+std::to_wstring(st.shadowCulled)+L")"
            : L"阴影图: 已关闭（点击下方按钮实时恢复）";
        const std::wstring mirrorLine=cfg.reflection
            ? (st.reflectionWidth>0
                ? L"水反射: "+std::to_wstring(st.reflectionWidth)+L"×"+std::to_wstring(st.reflectionHeight)+
                  L" (绘 "+std::to_wstring(st.reflectionDrawn)+L" / 剔 "+std::to_wstring(st.reflectionCulled)+L")"
                : L"水反射: 开启（当前视野无水面）")
            : L"水反射: 已关闭（仅天空菲涅尔近似）";
        const std::wstring lines[]={
            fpsLine,
            L"场景树: 深度 "+std::to_wstring(state.sceneDepth)+L" 层  ·  节点 "+std::to_wstring(state.nodeCount),
            L"主场景批次: 绘制 "+std::to_wstring(st.sceneDrawn)+L" / 剔除 "+std::to_wstring(st.sceneCulled),
            shadowLine,
            mirrorLine,
            cfg.usePbr ? L"着色模型: Cook-Torrance GGX PBR + ACES 色调映射"
                       : L"着色模型: 经典 Blinn-Phong + Reinhard 对比模式"
        };
        for(int i=0;i<6;++i)
            text(margin+13*s,topY+(34+i*21)*s,lines[i],int(11.4f*s),white);
        block({margin+13*s,topY+164*s,366*s,1*s},paleLine);
        auto togglePill=[&](Rect r,const wchar_t* label,Action act,bool active) {
            block(r,active ? rgba(0x366d62,.96f) : rgba(0x473842,.95f),6*s);
            text(r.x+8*s,r.y+6*s,label,int(11.4f*s),active ? white : rgba(0xdfd5dc),active);
            buttons.push_back({r,{act}});
        };
        togglePill({margin+13*s,topY+172*s,179*s,30*s},
                   cfg.usePbr ? L"PBR 光照 (切 Phong)" : L"Blinn-Phong (切 PBR)",Action::TogglePbr,cfg.usePbr);
        togglePill({margin+200*s,topY+172*s,179*s,30*s},
                   cfg.shadows ? L"16-tap 软阴影: 开" : L"16-tap 软阴影: 关",Action::ToggleShadows,cfg.shadows);
        togglePill({margin+13*s,topY+210*s,117*s,30*s},
                   cfg.reflection ? L"水反射: 开" : L"水反射: 关",Action::ToggleReflection,cfg.reflection);
        togglePill({margin+138*s,topY+210*s,117*s,30*s},
                   cfg.wind ? L"风摆: 开" : L"风摆: 关",Action::ToggleWind,cfg.wind);
        togglePill({margin+263*s,topY+210*s,116*s,30*s},
                   cfg.wireframe ? L"线框F4: 开" : L"线框F4: 关",Action::ToggleWireframe,cfg.wireframe);
        togglePill({margin+13*s,topY+248*s,76*s,30*s},L"[ -1h",Action::TimeEarlier,false);
        togglePill({margin+95*s,topY+248*s,116*s,30*s},
                   state.autoTime ? L"昼夜流逝: 开" : L"昼夜流逝: 关",Action::ToggleAutoTime,state.autoTime);
        togglePill({margin+217*s,topY+248*s,76*s,30*s},L"] +1h",Action::TimeLater,false);
        togglePill({margin+299*s,topY+248*s,80*s,30*s},
                   cfg.showPip ? L"画中画:开" : L"画中画:关",Action::TogglePip,cfg.showPip);

        // 阴影深度图 & 水面平面反射通道实时画中画预览（PiP）
        if(cfg.showPip) {
            const float pipY=topY+298*s, pipW=192*s, pipH=124*s;
            block({margin,pipY,pipW,pipH},rgba(0x231a21,.92f),8*s);
            text(margin+8*s,pipY+5*s,L"阴影深度图 (Shadow Map)",int(10.5f*s),bright,true);
            if(cfg.shadows && state.renderer->shadowMapTexture())
                quad({margin+7*s,pipY+24*s,pipW-14*s,pipH-31*s},rgba(0xffffff),0,state.renderer->shadowMapTexture(),3);
            else
                text(margin+26*s,pipY+62*s,L"阴影通道已关闭",int(11.f*s),rgba(0xc8bec5));

            const float rx=margin+200*s;
            block({rx,pipY,pipW,pipH},rgba(0x231a21,.92f),8*s);
            text(rx+8*s,pipY+5*s,L"水面反射通道 (Mirror)",int(10.5f*s),bright,true);
            if(cfg.reflection && st.reflectionWidth>0 && state.renderer->mirrorMapTexture())
                quad({rx+7*s,pipY+24*s,pipW-14*s,pipH-31*s},rgba(0xffffff),0,state.renderer->mirrorMapTexture(),2);
            else
                text(rx+22*s,pipY+62*s,cfg.reflection ? L"当前视野无水面（已跳过）" : L"水反射通道已关闭",int(10.5f*s),rgba(0xc8bec5));
        }
    }

    const float bottom=h-margin-53*s;
    block({margin,bottom,554*s,53*s},cream,11*s);
    const Action views[]={Action::Overview,Action::North,Action::South,Action::Walk,Action::ShuttleRide};
    const wchar_t* names[]={L"全校总览",L"天人广场",L"沧海南区",L"步行跟随",L"乘小巴"};
    for(int i=0;i<5;++i) {
        const Rect r{margin+(6+i*109)*s,bottom+6*s,106*s,41*s};
        const bool checked=state.focus==views[i];
        if(checked) block(r,deep,6*s);
        text(r.x+9*s,r.y+9*s,std::to_wstring(i+1),int(15*s),checked ? bright : copper,true);
        text(r.x+24*s,r.y+10*s,names[i],int(15*s),checked ? white : ink,checked);
        buttons.push_back({r,{views[i]}});
    }

    if(state.focus==Action::ShuttleRide) {
        const Rect card{w-margin-308*s,h-margin-140*s,308*s,140*s};
        block(card,deep,10*s);
        const std::wstring dirText=state.shuttleIndex<3 ? L"顺时针环线" : L"逆时针环线";
        text(card.x+14*s,card.y+10*s,L"荔园小巴 #"+std::to_wstring(state.shuttleIndex+1)+L"  ·  "+dirText,int(16*s),white,true);
        text(card.x+14*s,card.y+36*s,L"立德门 ↔ 立功门环岛 ↔ 荔山 ↔ 立言门",int(12.2f*s),rgba(0xe5ded6));
        labelButton({card.x+13*s,card.y+66*s,136*s,36*s},L"Tab 换乘小巴",Action::NextShuttle);
        labelButton({card.x+157*s,card.y+66*s,138*s,36*s},state.shuttleCabinPov ? L"K 切车外跟拍" : L"K 切客舱视角",Action::ShuttlePov);
        text(card.x+14*s,card.y+110*s,L"左键拖动可自由环顾四周 · 1-4 退出乘车",int(11.5f*s),bright);
    } else if(state.focus==Action::Walk) {
        const Rect meter{w-margin-292*s,h-margin-192*s,292*s,192*s};
        block(meter,deep,10*s);
        text(meter.x+13*s,meter.y+8*s,L"W/S 行走 · Shift 跑步",int(15*s),white);
        text(meter.x+227*s,meter.y+7*s,std::to_wstring(int(std::round(state.progress*100)))+L"%",int(17*s),bright,true);
        block({meter.x+13*s,meter.y+41*s,266*s,3*s},paleLine,1.5f*s);
        block({meter.x+13*s,meter.y+41*s,std::max(3.f,266*s*state.progress),3*s},bright,1.5f*s);
        labelButton({meter.x+12*s,meter.y+55*s,102*s,36*s},L"J 换路线",Action::Route);
        labelButton({meter.x+121*s,meter.y+55*s,158*s,36*s},state.autoWalk ? L"空格 暂停" : L"空格 自动走",Action::AutoWalk);
        labelButton({meter.x+12*s,meter.y+98*s,127*s,36*s},state.cinema ? L"C 结束巡游" : L"C 电影巡游",Action::Cinema,state.cinema);
        const wchar_t* angles[]={L"侧前方",L"正面",L"侧面",L"背后"};
        const int angleIdx=(state.cameraAngle%4+4)%4;
        const std::wstring label=state.cameraBlocked?L"取景受阻":state.cameraManual?L"K 恢复跟拍":L"K "+std::wstring(angles[angleIdx]);
        labelButton({meter.x+147*s,meter.y+98*s,132*s,36*s},label.c_str(),Action::CameraAngle);
        labelButton({meter.x+12*s,meter.y+142*s,267*s,36*s},L"回到起点  ·  Home",Action::RestartWalk);
    } else if(state.exhibit==Exhibit::SoftSports) {
        if(state.softFloor==2) {
            const Rect timing{w-margin-367*s,h-margin-201*s,367*s,43*s};
            labelButton(timing,(L"B 节拍击球  ·  "+std::to_wstring(state.tableScore)+L" 次命中").c_str(),Action::TableHit);
            const float phase=std::fmod(state.tableTime,1.20f);
            block({timing.x+12*s,timing.y+35*s,343*s,3*s},paleLine,1.5f*s);
            block({timing.x+12*s,timing.y+35*s,343*s*phase/1.20f,3*s},
                  phase<.20f || phase>1.f ? rgba(0x338b68) : copper,1.5f*s);
        }
        const Rect card{w-margin-367*s,h-margin-151*s,367*s,151*s};
        const wchar_t* rooms[]={L"场馆外观",L"1F 舞蹈室",L"2F 乒乓球馆",L"3F 网球馆"};
        const wchar_t* keys[]={L"外观",L"1F",L"2F",L"3F"};
        block(card,cream,10*s);
        text(card.x+14*s,card.y+9*s,L"至柔馆",int(22*s),ink,true);
        text(card.x+104*s,card.y+16*s,rooms[std::clamp(state.softFloor,0,3)],int(16*s),copper,true);
        for(int floor=0;floor<=3;++floor) {
            labelButton({card.x+(13+84*floor)*s,card.y+47*s,76*s,35*s},keys[floor],
                        Action::SoftFloor,floor==state.softFloor);
            buttons.back().command.index=floor;
        }
        labelButton({card.x+13*s,card.y+96*s,150*s,39*s},
                    state.softPlaying ? L"V 暂停演示" : L"V 播放演示",Action::PlayMotion,true);
        text(card.x+190*s,card.y+106*s,L"F 切换楼层",int(14*s),quiet);
    } else if(isSwimming(state.exhibit) && state.destination>=0 && state.destination<int(landmarks.size())) {
        const Landmark& place=landmarks[state.destination];
        const Rect card{w-margin-367*s,h-margin-151*s,367*s,151*s};
        block(card,cream,10*s);
        text(card.x+14*s,card.y+9*s,place.name,int(22*s),ink,true);
        const std::wstring swimStatus=state.swim.open ? L"往返 "+std::to_wstring(state.swimLaps)+L" 圈" : L"场馆外观";
        text(card.x+104*s,card.y+16*s,swimStatus,int(15*s),copper,true);
        labelButton({card.x+13*s,card.y+47*s,159*s,35*s},
                    state.swim.open ? L"F 返回外观" : L"F 查看泳池",Action::UseExhibit,true);
        labelButton({card.x+184*s,card.y+47*s,170*s,35*s},
                    state.swim.playing ? L"V 暂停游泳" : L"V 开始游泳",Action::PlayMotion);
        const wchar_t* laneLabels[]={L"泳道 1",L"泳道 2",L"泳道 3"};
        for(int i=0;i<3;++i) {
            labelButton({card.x+(13+115*i)*s,card.y+96*s,103*s,39*s},
                        laneLabels[i],Action::SwimLane,i==state.swim.lane);
            buttons.back().command.index=i;
        }
    } else if(state.focus==Action::LandmarkView || state.focus==Action::North) {
        const Landmark* place=state.destination>=0 ? &landmarks[state.destination] : nullptr;
        const bool available=state.exhibit!=Exhibit::None;
        const float cardHeight=(available ? 128.f : 79.f)*s;
        const Rect card{w-margin-334*s,h-margin-cardHeight,334*s,cardHeight};
        block(card,cream,10*s);
        text(card.x+14*s,card.y+9*s,place ? place->name : L"天人广场",int(22*s),ink,true);
        text(card.x+14*s,card.y+40*s,place ? place->detail : L"天地人和 · 按 Q / E 连续旋转",int(13*s),quiet);
        if(available) {
            const wchar_t* prompt=L"交互";
            std::wstring value;
            switch(state.exhibit) {
            case Exhibit::Ring:
                prompt=L"F 转动内环";
                value=std::to_wstring(int(std::round(state.ringDegrees)))+L"° · Q / E";
                break;
            case Exhibit::Doors: prompt=state.exhibitActive ? L"F 合上滑门" : L"F 打开滑门"; value=state.exhibitActive ? L"二楼门厅" : L"闭合"; break;
            case Exhibit::Swans: prompt=state.exhibitActive ? L"F 停止游动" : L"F 随机游动"; value=state.exhibitActive ? L"随机游动中" : L"静止"; break;
            case Exhibit::Ball: prompt=L"F 踢球"; value=state.exhibitActive ? L"飞行中" : L"待发球"; break;
            case Exhibit::Gallery: prompt=state.exhibitActive ? L"F 关闭展廊灯" : L"F 点亮展廊"; value=state.exhibitActive ? L"灯光开启" : L"灯光关闭"; break;
            case Exhibit::Barrier: prompt=state.exhibitActive ? L"F 放下道闸" : L"F 抬起道闸"; value=state.exhibitActive ? L"抬起" : L"放下"; break;
            case Exhibit::Louvers: prompt=state.exhibitActive ? L"F 合拢百叶" : L"F 旋开百叶"; value=state.exhibitActive ? L"打开" : L"合拢"; break;
            case Exhibit::GymSection: prompt=state.exhibitActive ? L"F 恢复屋盖" : L"F 剖视屋盖"; value=state.exhibitActive ? L"显示室内" : L"完整外观"; break;
            case Exhibit::Basket: prompt=L"F 投篮"; value=state.exhibitActive ? L"投篮中" : L"可投篮"; break;
            default: break;
            }
            labelButton({card.x+12*s,card.y+76*s,174*s,39*s},prompt,Action::UseExhibit,true);
            text(card.x+197*s,card.y+84*s,value,int(17*s),ink,true);
        }
    } else {
        const Rect card{w-margin-250*s,h-margin-44*s,250*s,44*s};
        labelButton(card,L"G 查看校门  ·  10 处",Action::MapFilter);
        buttons.back().command.index=static_cast<int>(MapFilter::Gates);
    }

    if(!state.notice.empty()) {
        // 顶部提示框按文案实测像素宽度自适应，防止长中文通知溢出。
        const Glyph& g=raster(state.notice,std::max(8,int(15*s)),false);
        const float boxW=std::max(246.f*s,float(g.w)+32.f*s);
        const float x=w*.5f-boxW*.5f, y=margin+9*s;
        block({x,y,boxW,39*s},deep,9*s);
        text(x+(boxW-float(g.w))*.5f,y+7*s,state.notice,int(15*s),white);
    }

    if(state.help) {
        buttons.clear();
        block({0,0,float(w),float(h)},rgba(0x251b24,.40f));
        const float x=w*.5f-336*s, y=h*.5f-305*s;
        block({x,y,672*s,610*s},cream,14*s);
        text(x+26*s,y+20*s,L"场景操作",int(28*s),ink,true);
        labelButton({x+582*s,y+24*s,64*s,35*s},L"关闭",Action::Help,true);
        block({x+27*s,y+67*s,618*s,s},paleLine);
        const wchar_t* keys[]={L"左拖 / 滚轮",L"P / 右拖",L"W / A / S / D",L"M / G",L"地图左键 / 滚轮",L"点击地标 / Enter",
                              L"1 / 2 / 3 / 4",L"J / 空格 / 0",L"F / V",L"Q / E",L"T / R",L"U / H / F12",
                              L"N / O / L",L"X / B",L"F3 / F4",L"C / K"};
        const wchar_t* meanings[]={L"三维默认平移 / 围绕光标缩放",L"切换左拖平移与环绕 / 右拖平移",L"自由漫游 / 跟随模式 W/S 行走，Shift 加速跑",
                                  L"打开校园地图 / 只看校门",L"拖动地图 / 围绕光标缩放",L"进入对应三维视点",
                                  L"总览、天人广场、南区、步行跟随",L"切换路线 / 自动走或暂停 / 回到起点",
                                  L"操作展项或切换剖视 / 播放或暂停演示",L"旋转天地人和的模型内环",L"切换晨光和蓝调 / 复位",
                                  L"开关三维地标标签 / 隐藏界面 / 保存 PNG",L"地图设起点 / 设终点 / 规划路线",
                                  L"新生探索 / 乒乓节拍击球",L"开关图形学渲染诊断 / 切换线框网格视图",L"电影巡游 / 切换人物角度；鼠标或W/S接管"};
        for(int i=0;i<int(std::size(keys));++i) {
            const float rowY=y+(80+i*33)*s;
            text(x+26*s,rowY,keys[i],int(14.5f*s),ink,true);
            text(x+204*s,rowY,meanings[i],int(14.5f*s),quiet);
        }
    }
    glDisable(GL_BLEND);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_CULL_FACE);
}

} // namespace campus
