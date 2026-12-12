#pragma once
#include "renderer.hpp"
#include "tour_locations.hpp"
#include "map_view.hpp"
#include <map>

namespace campus {

enum class Action {
    None, Overview, North, South, Walk, LandmarkView, Morning, Dusk, Capture, Help,
    Map, MapFilter, SelectLandmark, EnterLandmark, Route, AutoWalk, UseExhibit,
    HandTool, MapZoom, MapReset, Satellite, SoftFloor, PlayMotion, SwimLane,
    RouteStart, RouteEnd, PlanRoute, Explore, TableHit,
    ToggleDebug, TogglePbr, ToggleShadows, ToggleReflection, ToggleWind, ToggleWireframe, Cinema, CameraAngle, RestartWalk,
    ShuttleRide, NextShuttle, ShuttlePov, ToggleAutoTime, TimeEarlier, TimeLater, TogglePip
};
struct Command { Action action=Action::None; int index=-1; };

struct HudState {
    Action focus;
    bool dusk, help;
    float ringDegrees, progress;
    Camera camera;
    std::wstring notice;
    bool mapOpen, autoWalk, exhibitActive;
    MapFilter filter;
    int selected, destination;
    plan::Route route;
    Vec3 walker;
    Exhibit exhibit;
    bool handTool;
    MapView mapView;
    int softFloor;
    bool softPlaying;
    SwimState swim;
    const Renderer* renderer=nullptr;
    const std::vector<Vec3>* plannedPath=nullptr;
    int routeStart=-1,routeEnd=-1;
    std::wstring routeName,routeStops;
    bool exploring=false;
    int exploreProgress=0,swimLaps=0,tableScore=0;
    float tableTime=0;
    bool showLabels=true, showDebug=false;
    RenderConfig renderConfig{};
    float fps=60.f, frameMs=16.6f;
    int sceneDepth=0, nodeCount=0;
    bool cinema=false, cameraManual=false, cameraBlocked=false;
    int cameraAngle=0;
    int shuttleIndex=0;
    bool shuttleCabinPov=true;
    float timeOfDay=9.5f;
    bool autoTime=false;
};

class Hud {
public:
    ~Hud();
    void init(const std::filesystem::path& root);
    void render(int w,int h,const HudState& state);
    Command hit(int x,int y) const;
    void clearHitTargets() { buttons.clear(); mapRect={}; }
    bool inMap(int x,int y) const {
        return mapRect.w>0 && x>=mapRect.x && x<mapRect.x+mapRect.w &&
               y>=mapRect.y && y<mapRect.y+mapRect.h;
    }
    Vec2 mapFraction(int x,int y) const {
        return {(x-mapRect.x)/mapRect.w,(y-mapRect.y)/mapRect.h};
    }
    float mapSizePixels() const { return mapRect.w; }

private:
    struct Rect { float x,y,w,h; };
    struct Color { float r,g,b,a; };
    struct Glyph { GLuint texture; int w,h; unsigned long long lastUsed=0; };
    struct Button { Rect bounds; Command command; };
    Program program;
    GLuint vao{}, vbo{}, atlas{};
    std::map<std::pair<int,std::wstring>,Glyph> labels;
    unsigned long long frameCounter=0;
    double debugSnapshotTime=-1.0;
    int debugFps=60;
    float debugFrameMs=16.6f;
    std::vector<Button> buttons;
    Rect mapRect{};

    static Color rgba(unsigned rgb,float alpha=1);
    void clearLabels();
    const Glyph& raster(const std::wstring& value,int pixels,bool title);
    void initMap();
    void renderMap(int w,int h,float scale,const HudState& state);
    void quad(Rect rect,Color color,float radius,GLuint texture,int mode=1);
    void stroke(Vec2 a,Vec2 b,float width,Color color);
    void block(Rect rect,Color color,float radius=0) { quad(rect,color,radius,0); }
    void text(float x,float y,const std::wstring& value,int pixels,Color color,bool title=false);
};

} // namespace campus
