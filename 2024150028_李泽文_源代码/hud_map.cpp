#include "hud.hpp"

#include <stdexcept>

namespace campus {
namespace {
constexpr int mapSize=1024;

// 北向地图直接投影世界 X/Z，适配展开后的沧海南区范围并保持全校居中。
Vec2 northUp(Vec3 point) { return {(point.x+96.f)/244.f,(point.z+120.f)/244.f}; }

POINT mapPoint(Vec3 position) {
    const Vec2 fraction=northUp(position);
    return {LONG(std::lround(fraction.x*mapSize)),LONG(std::lround(fraction.y*mapSize))};
}

COLORREF rgb(unsigned value) { return RGB((value>>16)&255,(value>>8)&255,value&255); }

template<std::size_t Size>
std::array<POINT,Size> pathPoints(const std::array<Vec2,Size>& points) {
    std::array<POINT,Size> result{};
    for(std::size_t i=0;i<points.size();++i) result[i]=mapPoint(plan::at(points[i]));
    return result;
}

void area(HDC dc,const POINT* points,int count,unsigned fill,unsigned outline) {
    const HBRUSH brush=CreateSolidBrush(rgb(fill));
    const HPEN pen=CreatePen(PS_SOLID,2,rgb(outline));
    const HGDIOBJ previousPen=SelectObject(dc,pen), previousBrush=SelectObject(dc,brush);
    Polygon(dc,points,count);
    SelectObject(dc,previousBrush);
    SelectObject(dc,previousPen);
    DeleteObject(brush);
    DeleteObject(pen);
}

template<std::size_t Size>
void land(HDC dc,const std::array<Vec2,Size>& points,unsigned fill,unsigned outline) {
    const auto path=pathPoints(points);
    area(dc,path.data(),int(path.size()),fill,outline);
}

template<std::size_t Size>
void road(HDC dc,const std::array<Vec2,Size>& points,int width,unsigned color) {
    const auto path=pathPoints(points);
    const HPEN pen=CreatePen(PS_SOLID,width,rgb(color));
    const HGDIOBJ prior=SelectObject(dc,pen);
    Polyline(dc,path.data(),int(path.size()));
    SelectObject(dc,prior);
    DeleteObject(pen);
}

void stadium(HDC dc,float width,float height,unsigned fill) {
    std::array<POINT,64> edge{};
    const Mat4 model=translation(plan::at(plan::athleticField))*rotationY(plan::athleticYaw);
    for(int i=0;i<int(edge.size());++i) {
        const float angle=i*2*pi/edge.size();
        edge[i]=mapPoint(transformPoint(model,{std::cos(angle)*width,0,std::sin(angle)*height}));
    }
    area(dc,edge.data(),int(edge.size()),fill,fill);
}

void drawAtlas(HDC dc) {
    using namespace plan;
    const RECT surface{0,0,mapSize,mapSize};
    HBRUSH base=CreateSolidBrush(rgb(0xf0efe8));
    FillRect(dc,&surface,base);
    DeleteObject(base);
    const HPEN grid=CreatePen(PS_SOLID,1,rgb(0xe3e5da));
    const HGDIOBJ previous=SelectObject(dc,grid);
    for(int i=32;i<mapSize;i+=64) {
        MoveToEx(dc,i,0,nullptr); LineTo(dc,i,mapSize);
        MoveToEx(dc,0,i,nullptr); LineTo(dc,mapSize,i);
    }
    SelectObject(dc,previous);
    DeleteObject(grid);
    land(dc,northBoundary,0xd6e1cb,0x91a78a);
    land(dc,southBoundary,0xcbe2d9,0x7faaa0);
    for(const auto& district : {0,1}) {
        const unsigned tint=district==0 ? 0xb8c4af : 0x96b9ad;
        for(const auto& place : landmarks) {
            if(place.isGate || (place.area==Area::North) != (district==0) || place.tagHeight<4) continue;
            const Vec3 p=at(place.point);
            const POINT d=mapPoint(p);
            const int size=place.radius>27 ? 13 : 9;
            const POINT footprint[]={{d.x-size,d.y-5},{d.x+size,d.y-8},{d.x+size,d.y+4},{d.x-size,d.y+8}};
            area(dc,footprint,4,tint,tint);
        }
    }
    land(dc,upperShore,0x6ba9b4,0x5d9aa8);
    land(dc,lowerShore,0x6ba9b4,0x5d9aa8);
    stadium(dc,6.5f,11.f,0xbc7862);
    stadium(dc,4.2f,8.55f,0x93aa70);
    road(dc,lideRoad,6,0xf7f4e8);
    road(dc,ligongRoad,6,0xf7f4e8);
    {
        const POINT tc=mapPoint(at({1242,430}));
        HBRUSH rBrush=CreateSolidBrush(rgb(0xf7f4e8));
        HPEN rPen=CreatePen(PS_SOLID,1,rgb(0xf7f4e8));
        HGDIOBJ ob=SelectObject(dc,rBrush), op=SelectObject(dc,rPen);
        Ellipse(dc,tc.x-9,tc.y-9,tc.x+9,tc.y+9);
        HBRUSH iBrush=CreateSolidBrush(rgb(0x91a78a));
        SelectObject(dc,iBrush);
        Ellipse(dc,tc.x-3,tc.y-3,tc.x+3,tc.y+3);
        SelectObject(dc,ob); SelectObject(dc,op);
        DeleteObject(rBrush); DeleteObject(iBrush); DeleteObject(rPen);
    }
    road(dc,liyanRoad,6,0xf7f4e8);
    road(dc,liyanEast,6,0xf7f4e8);
    road(dc,liyanGateRoad,6,0xf7f4e8);
    road(dc,xueshengWestRoad,5,0xf7f4e8);
    road(dc,wenkeLoopRoad,5,0xf7f4e8);
    road(dc,sportsConnectorRoad,5,0xf7f4e8);
    road(dc,southwestLoopRoad,5,0xf7f4e8);
    road(dc,canghaiRoad,6,0xf7f4e8);
    road(dc,canghaiEast,6,0xf7f4e8);
    road(dc,canghaiEastSouth,6,0xf7f4e8);
    road(dc,shennanRoad,15,0xbec4b6);
    road(dc,nanhaiRoad,14,0xbec4b6);
    road(dc,xuefuRoad,13,0xbec4b6);
    road(dc,kejiSouth1stRoad,12,0xbec4b6);
    road(dc,gangyuanRoad,12,0xbec4b6);
    road(dc,gaoxinSouth9thRoad,12,0xbec4b6);
    road(dc,baishi,20,0xabb6ae);
    road(dc,baishi,13,0xfffcf3);
}
} // namespace

void Hud::initMap() {
    // 本地图底图由地块与路网绘制，不把学校的图像贴入程序。
    const HDC dc=CreateCompatibleDC(nullptr);
    if(!dc) throw std::runtime_error("Cannot allocate the atlas canvas.");
    BITMAPINFO info{};
    info.bmiHeader.biSize=sizeof(BITMAPINFOHEADER);
    info.bmiHeader.biWidth=mapSize;
    info.bmiHeader.biHeight=-mapSize;
    info.bmiHeader.biPlanes=1;
    info.bmiHeader.biBitCount=32;
    info.bmiHeader.biCompression=BI_RGB;
    void* data=nullptr;
    const HBITMAP bitmap=CreateDIBSection(dc,&info,DIB_RGB_COLORS,&data,nullptr,0);
    if(!bitmap) {
        DeleteDC(dc);
        throw std::runtime_error("Cannot create the atlas texture.");
    }
    const HGDIOBJ previous=SelectObject(dc,bitmap);
    drawAtlas(dc);
    GdiFlush();
    glGenTextures(1,&atlas);
    glBindTexture(GL_TEXTURE_2D,atlas);
    glTexImage2D(GL_TEXTURE_2D,0,GL_RGB,mapSize,mapSize,0,0x80e1,GL_UNSIGNED_BYTE,data); // BGRA DIB
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,ClampToEdge);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,ClampToEdge);
    SelectObject(dc,previous);
    DeleteObject(bitmap);
    DeleteDC(dc);
}

void Hud::stroke(Vec2 a,Vec2 b,float width,Color c) {
    const float dx=b.x-a.x,dy=b.y-a.y,span=std::hypot(dx,dy);
    if(span<.5f) return;
    const float x=-dy*width/(2*span),y=dx*width/(2*span);
    const float vertices[]={
        a.x-x,a.y-y,0,0, b.x-x,b.y-y,1,0, b.x+x,b.y+y,1,1,
        a.x-x,a.y-y,0,0, b.x+x,b.y+y,1,1, a.x+x,a.y+y,0,1
    };
    gl.BufferData(ArrayBuffer,sizeof(vertices),vertices,StreamDraw);
    program.set("uColor",c.r,c.g,c.b,c.a);
    program.set("uRectSize",Vec2{span,width});
    program.set("uRadius",0.f);
    program.set("uDrawText",0);
    glDrawArrays(GL_TRIANGLES,0,6);
}

void Hud::renderMap(int w,int h,float s,const HudState& state) {
    const Color cream=rgba(0xfaf8ef), ink=rgba(0x2c292c), purple=rgba(0x512f42);
    const Color green=rgba(0x286258), quiet=rgba(0x535b53), line=rgba(0xe2dfd6);
    const Color white=rgba(0xfffbef), gold=rgba(0xf4ce83), blue=rgba(0x3b6776), amber=rgba(0xa85524);
    const float margin=24*s, bodyY=margin+82*s, bodyBottom=h-margin-18*s;
    const float bodyWidth=w-2*margin, split=margin+bodyWidth*.505f, listX=split+18*s;
    const float listWidth=w-margin-20*s-listX;
    block({0,0,float(w),float(h)},rgba(0x1a2a29,.65f));
    block({margin,margin,bodyWidth,h-2*margin},cream,14*s);
    text(margin+22*s,margin+14*s,L"粤海校区地图",int(32*s),ink,true);
    text(margin+224*s,margin+27*s,L"北区  /  南区（沧海）",int(14*s),quiet);
    block({margin+20*s,margin+69*s,bodyWidth-40*s,1*s},line);

    auto control=[&](Rect r,const wchar_t* label,Command command,bool selected) {
        block(r,selected ? purple : line,6*s);
        text(r.x+8*s,r.y+5*s,label,int(13.8f*s),selected ? white : ink,true);
        buttons.push_back({r,command});
    };
    control({w-margin-106*s,margin+22*s,84*s,33*s},L"M 关闭",{Action::Map},true);
    control({w-margin-249*s,margin+22*s,132*s,33*s},L"卫星参考",{Action::Satellite},false);
    if(!state.notice.empty()) text(w-margin-455*s,margin+27*s,state.notice,int(13*s),quiet);

    const float canvasWidth=split-margin-28*s;
    const float canvasHeight=bodyBottom-bodyY-42*s;
    const float size=std::min(canvasWidth,canvasHeight);
    mapRect={margin+14*s+(canvasWidth-size)*.5f,bodyY+(canvasHeight-size)*.5f,size,size};
    const auto clipMap=[&] {
        glEnable(GL_SCISSOR_TEST);
        glScissor(int(mapRect.x),h-int(std::ceil(mapRect.y+mapRect.h)),int(std::ceil(size)),int(std::ceil(size)));
    };
    const auto project=[&](Vec3 point) {
        const Vec2 frac=state.mapView.project(northUp(point));
        return Vec2{mapRect.x+mapRect.w*frac.x,mapRect.y+mapRect.h*frac.y};
    };
    const Vec2 corner=state.mapView.project({});
    const float enlarged=size*state.mapView.scale;
    clipMap();
    quad({mapRect.x+size*corner.x,mapRect.y+size*corner.y,enlarged,enlarged},rgba(0xffffff),0,atlas,2);
    const auto drawStreetName=[&](Vec2 point,const wchar_t* name) {
        const Vec2 screen=project(plan::at(point));
        text(screen.x,screen.y,name,int(12*s),quiet);
    };
    drawStreetName({485,500},L"深南大道");
    drawStreetName({333,2051},L"南海大道");
    drawStreetName({1721,2248},L"白石路");
    drawStreetName({1180,3260},L"学府路");
    drawStreetName({2180,2975},L"高新南十道");
    drawStreetName({1930,560},L"科技南一路");
    drawStreetName({2650,1410},L"岗园路");
    drawStreetName({2625,2160},L"高新南九道");
    drawStreetName({2570,2540},L"海云路");
    drawStreetName({1540,1115},L"深大东路");
    drawStreetName({2340,2340},L"南区校道");
    // 周边地铁站醒目标识（深大站、深大南站）
    const auto drawMetro=[&](Vec2 point,const wchar_t* name) {
        const Vec2 sc=project(plan::at(point));
        const int fs=std::max(8,int(11*s));
        const Glyph& g=raster(name,fs,true);
        block({sc.x-4*s,sc.y-3*s,g.w+8*s,g.h+6*s},rgba(0x1f6fa8),4*s);
        text(sc.x,sc.y,name,fs,white,true);
    };
    drawMetro({1755,280},L"M 深大站");
    drawMetro({1685,2795},L"M 深大南站");
    // 荔园小巴北环与南区环线示意线
    const auto drawShuttleRing=[&](const auto& pts,bool close) {
        const Color teal=rgba(0x1f8a7a);
        for(std::size_t i=1;i<pts.size();++i)
            stroke(project(plan::at(pts[i-1])),project(plan::at(pts[i])),1.6f*s,teal);
        if(close && pts.size()>2)
            stroke(project(plan::at(pts.back())),project(plan::at(pts.front())),1.6f*s,teal);
    };
    drawShuttleRing(plan::lideRoad,false);
    drawShuttleRing(plan::ligongRoad,false);
    drawShuttleRing(plan::liyanEast,false);
    drawShuttleRing(plan::liyanRoad,false);
    drawShuttleRing(plan::canghaiRoad,false);
    drawShuttleRing(plan::canghaiEast,false);
    {
        const Vec2 yy=project(plan::at({1800,1105}));
        text(yy.x,yy.y,L"阳光粤海（校外）",int(11*s),rgba(0x7c847a));
    }

    const auto route=state.plannedPath ? plan::RoutePath{L"自主导航",L"",state.plannedPath->data(),state.plannedPath->size()} :
                                       plan::path(state.route);
    const Color pathTint=state.route==plan::Route::Bridge || state.route==plan::Route::NewBridge ? blue : rgba(0xa26a50);
    const auto drawBridge=[&](const auto& line) {
        for(std::size_t i=1;i<line.size();++i)
            if(line[i].y>1 && line[i-1].y>1)
                stroke(project(line[i-1]),project(line[i]),2.4f*s,blue);
    };
    drawBridge(plan::walk);
    drawBridge(plan::bridgeToArt);
    drawBridge(plan::newBridgeWalk);
    for(std::size_t i=1;i<route.count;++i)
        stroke(project(route.points[i-1]),project(route.points[i]),3.5f*s,pathTint);
    const Vec2 walker=project(state.walker);
    block({walker.x-4*s,walker.y-4*s,8*s,8*s},gold,4*s);
    block({walker.x-2*s,walker.y-2*s,4*s,4*s},purple,2*s);
    glDisable(GL_SCISSOR_TEST);
    text(mapRect.x+3*s,bodyBottom-29*s,std::wstring(L"路线  ·  ")+route.name,int(13*s),quiet);
    text(mapRect.x+mapRect.w*.48f,bodyBottom-29*s,L"滚轮缩放  ·  左键拖动",int(13*s),quiet);

    const MapFilter filters[]={MapFilter::All,MapFilter::North,MapFilter::South,MapFilter::Gates,MapFilter::Dining};
    const wchar_t* names[]={L"全部地标",L"北区",L"沧海南区",L"校门",L"餐厅"};
    const float tabWidths[]={.23f,.16f,.23f,.19f,.19f};
    float tabX=listX;
    for(int i=0;i<5;++i) {
        const float tabW=listWidth*tabWidths[i];
        control({tabX,bodyY,tabW-4*s,31*s},names[i],{Action::MapFilter,static_cast<int>(filters[i])},state.filter==filters[i]);
        tabX+=tabW;
    }
    std::vector<int> visible;
    for(int i=0;i<int(landmarks.size());++i)
        if(included(landmarks[i],state.filter)) visible.push_back(i);
    const float cardHeight=158*s, cardTop=bodyBottom-cardHeight;
    const float listTop=bodyY+45*s, colWidth=listWidth*.5f;
    const int rowCount=(int(visible.size())+1)/2;
    const float rowHeight=std::min(28*s,(cardTop-listTop-9*s)/std::max(1,rowCount));

    auto mapPin=[&](int i,bool selected) {
        const Landmark& p=landmarks[i];
        const Vec2 center=project(plan::at(p.point));
        const Color fill=selected ? purple : p.isGate ? green : p.isDining ? amber : blue;
        const float r=(selected ? 12.f : 9.f)*s;
        if(!inMap(int(center.x),int(center.y))) return;
        const Rect hitbox{center.x-r,center.y-r,r*2,r*2};
        block({center.x-r-s,center.y-r-s,(r+s)*2,(r+s)*2},p.exhibit!=Exhibit::None ? gold : white,r+s);
        block(hitbox,fill,r);
        const auto number=std::to_wstring(i+1);
        const int font=std::max(8,int(10*s));
        const Glyph& mark=raster(number,font,true);
        text(center.x-mark.w*.5f,center.y-mark.h*.5f,number,font,white,true);
        const auto addVisibleTarget=[&](Rect rect) {
            const float x=std::max(rect.x,mapRect.x), y=std::max(rect.y,mapRect.y);
            const float right=std::min(rect.x+rect.w,mapRect.x+mapRect.w);
            const float bottom=std::min(rect.y+rect.h,mapRect.y+mapRect.h);
            if(right>x && bottom>y) buttons.push_back({{x,y,right-x,bottom-y},{Action::SelectLandmark,i}});
        };
        addVisibleTarget(hitbox);
        if(state.filter==MapFilter::Gates || state.filter==MapFilter::Dining) {
            const int labelSize=std::max(8,int(12*s));
            const Glyph& label=raster(p.name,labelSize,true);
            const bool left=p.point.x==plan::gateLiyan.x || p.point.x==plan::lishanDining.x ||
                            center.x>mapRect.x+mapRect.w*.83f;
            const float offset=6*s+label.w;
            const Rect tag{center.x+(left ? -r-offset-4*s : r+4*s),
                           center.y-9*s,offset,18*s};
            block(tag,fill,4*s);
            text(tag.x+3*s,center.y-label.h*.5f,p.name,labelSize,white,true);
            addVisibleTarget(tag);
        }
    };
    clipMap();
    for(int i:visible) if(i!=state.selected) mapPin(i,false);
    if(state.selected>=0) mapPin(state.selected,true);
    glDisable(GL_SCISSOR_TEST);
    const float mapToolsX=mapRect.x+mapRect.w-133*s, mapToolsY=mapRect.y+10*s;
    const Rect compass{mapRect.x+9*s,mapToolsY,52*s,29*s};
    block(compass,cream,5*s);
    buttons.push_back({compass,{}});
    text(mapRect.x+13*s,mapToolsY+4*s,L"↑ 北",int(15*s),ink,true);
    control({mapToolsX,mapToolsY,29*s,29*s},L"−",{Action::MapZoom,-1},false);
    control({mapToolsX+34*s,mapToolsY,29*s,29*s},L"+",{Action::MapZoom,1},false);
    control({mapToolsX+68*s,mapToolsY,54*s,29*s},L"复位",{Action::MapReset},false);
    for(int j=0;j<int(visible.size());++j) {
        const int i=visible[j];
        const Landmark& p=landmarks[i];
        const bool active=i==state.selected;
        const Rect row{listX+(j/rowCount)*colWidth,listTop+(j%rowCount)*rowHeight,colWidth-4*s,rowHeight-s};
        if(active) block(row,purple,4*s);
        else if(j%2==0) block(row,rgba(0xf0ede5),4*s);
        const Color badge=active ? gold : p.isGate ? green : p.isDining ? amber : blue;
        text(row.x+3*s,row.y+1*s,std::to_wstring(i+1),int(11*s),badge,true);
        text(row.x+26*s,row.y+1*s,p.name,int(13*s),active ? white : ink,active);
        if(p.exhibit!=Exhibit::None) block({row.x+row.w-10*s,row.y+row.h*.5f-2*s,4*s,4*s},gold,2*s);
        buttons.push_back({row,{Action::SelectLandmark,i}});
    }

    block({listX,cardTop,listWidth,cardHeight},rgba(0xede8de),8*s);
    if(state.selected>=0) {
        const auto& p=landmarks[state.selected];
        text(listX+12*s,cardTop+9*s,p.name,int(23*s),ink,true);
        text(listX+13*s,cardTop+43*s,p.detail,int(13*s),quiet);
        control({listX+listWidth-123*s,cardTop+10*s,109*s,34*s},L"进入三维",
                {Action::EnterLandmark,state.selected},true);
        text(listX+13*s,cardTop+66*s,p.exhibit!=Exhibit::None ? L"进入后按 F 操作展项" :
             p.isGate ? L"校门  ·  可进入校门视角" :
             p.isDining ? L"校园餐厅  ·  Enter 进入三维视角" : L"Enter 进入所选地点",int(12*s),quiet);
        const float navigationY=cardTop+91*s;
        control({listX+12*s,navigationY,93*s,29*s},L"N 设起点",{Action::RouteStart},false);
        control({listX+111*s,navigationY,93*s,29*s},L"O 设终点",{Action::RouteEnd},false);
        control({listX+210*s,navigationY,104*s,29*s},L"L 规划步行",{Action::PlanRoute},true);
        if(state.routeStart>=0 && state.routeEnd>=0)
            text(listX+13*s,cardTop+129*s,std::wstring(landmarks[state.routeStart].name)+L" → "+
                 landmarks[state.routeEnd].name,int(12*s),quiet);
    }
}

} // namespace campus
