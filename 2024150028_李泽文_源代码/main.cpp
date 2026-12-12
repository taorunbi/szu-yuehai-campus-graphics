// ============================================================================
// main.cpp — 程序入口、Win32/WGL 窗口管理、Orbit 相机变换与用户交互分发
// 核心图形学要点：
//   1. Orbit 轨道相机支持左键抓手式平面平移、P 键环绕观察、光标锚点平滑缩放及 WASD 自由漫游；
//   2. 响应键盘与鼠标事件控制十余处校园层级展项（滑门、道闸、百叶、浑天仪、球类、场馆剖视等）；
//   3. 主循环驱动场景层次树更新、阴影/反射/主场景三通道渲染、HUD 叠加及 F12 帧缓冲 PNG 导出。
// ============================================================================
#include "hud.hpp"
#include "navigation.hpp"
#include "frame_timing.hpp"
#include "cinematic_camera.hpp"
#include "cursors/cursor_ids.h"

#include <shellapi.h>
#include <windowsx.h>
#include <wincodec.h>

#include <array>
#include <chrono>
#include <cwchar>
#include <memory>
#include <stdexcept>
#include <vector>

namespace campus {
namespace {

constexpr wchar_t satelliteUrl[]=L"https://www.arcgis.com/apps/mapviewer/index.html?"
    L"basemapUrl=https%3A%2F%2Fservices.arcgisonline.com%2FArcGIS%2Frest%2Fservices%2FWorld_Imagery%2FMapServer"
    L"&center=113.93480%2C22.53245&level=16";

std::filesystem::path executableDirectory() {
    std::wstring buffer(32768,L'\0');
    const DWORD n=GetModuleFileNameW(nullptr,buffer.data(),DWORD(buffer.size()));
    if (!n || n>=buffer.size()) throw std::runtime_error("Cannot locate the executable directory.");
    buffer.resize(n);
    return std::filesystem::path(buffer).parent_path();
}

struct Window {
    HWND handle{};
    HDC dc{};
    HGLRC context{};
    bool vsyncEnabled=false;
    ~Window() {
        if(context) { wglMakeCurrent(nullptr,nullptr); wglDeleteContext(context); }
        if(dc) ReleaseDC(handle,dc);
        if(handle) { SetWindowLongPtrW(handle,GWLP_USERDATA,0); DestroyWindow(handle); }
    }
    void open(HWND hwnd) {
        handle=hwnd;
        dc=GetDC(hwnd);
        PIXELFORMATDESCRIPTOR pfd{};
        pfd.nSize=sizeof(pfd);
        pfd.nVersion=1;
        pfd.dwFlags=PFD_DRAW_TO_WINDOW|PFD_SUPPORT_OPENGL|PFD_DOUBLEBUFFER;
        pfd.iPixelType=PFD_TYPE_RGBA;
        pfd.cColorBits=32;
        pfd.cDepthBits=24;
        pfd.iLayerType=PFD_MAIN_PLANE;
        const int selected=ChoosePixelFormat(dc,&pfd);
        if(!selected || !SetPixelFormat(dc,selected,&pfd))
            throw std::runtime_error("Failed to set the OpenGL pixel format.");
        context=wglCreateContext(dc);
        if(!context || !wglMakeCurrent(dc,context)) throw std::runtime_error("Cannot initialize OpenGL.");
        gl.load();
        auto vsync=reinterpret_cast<BOOL (WINAPI*)(int)>(wglGetProcAddress("wglSwapIntervalEXT"));
        if (vsync && reinterpret_cast<std::uintptr_t>(vsync)>3 &&
            reinterpret_cast<std::uintptr_t>(vsync)!=(std::uintptr_t)-1) vsyncEnabled=vsync(1)!=FALSE;
    }
};

struct ComSession {
    HRESULT status=CoInitializeEx(nullptr,COINIT_APARTMENTTHREADED);
    ~ComSession() { if (SUCCEEDED(status)) CoUninitialize(); }
};
struct ReleaseCom {
    template<typename T> void operator()(T* p) const { if(p) p->Release(); }
};
template<typename T> using ComPtr=std::unique_ptr<T,ReleaseCom>;
void wicCheck(HRESULT hr) { if (FAILED(hr)) throw std::runtime_error("Windows PNG encoder failed."); }

void writePng(const std::filesystem::path& file,int w,int h,std::vector<BYTE>& pixels) {
    ComSession com;
    wicCheck(com.status);
    IWICImagingFactory* rawFactory=nullptr;
    wicCheck(CoCreateInstance(CLSID_WICImagingFactory,nullptr,CLSCTX_INPROC_SERVER,
                              IID_IWICImagingFactory,reinterpret_cast<void**>(&rawFactory)));
    ComPtr<IWICImagingFactory> factory(rawFactory);
    IWICStream* rawStream=nullptr;
    wicCheck(factory->CreateStream(&rawStream));
    ComPtr<IWICStream> stream(rawStream);
    wicCheck(stream->InitializeFromFilename(file.c_str(),GENERIC_WRITE));
    IWICBitmapEncoder* rawEncoder=nullptr;
    wicCheck(factory->CreateEncoder(GUID_ContainerFormatPng,nullptr,&rawEncoder));
    ComPtr<IWICBitmapEncoder> encoder(rawEncoder);
    wicCheck(encoder->Initialize(stream.get(),WICBitmapEncoderNoCache));
    IWICBitmapFrameEncode* rawFrame=nullptr;
    wicCheck(encoder->CreateNewFrame(&rawFrame,nullptr));
    ComPtr<IWICBitmapFrameEncode> frame(rawFrame);
    wicCheck(frame->Initialize(nullptr));
    wicCheck(frame->SetSize(w,h));
    WICPixelFormatGUID format=GUID_WICPixelFormat24bppBGR;
    wicCheck(frame->SetPixelFormat(&format));
    if(!IsEqualGUID(format,GUID_WICPixelFormat24bppBGR))
        throw std::runtime_error("The PNG encoder does not accept BGR pixels.");
    wicCheck(frame->WritePixels(h,w*3,UINT(pixels.size()),pixels.data()));
    wicCheck(frame->Commit());
    wicCheck(encoder->Commit());
}

void captureFrame(const std::filesystem::path& root,int w,int h) {
    const size_t stride=size_t(w)*3;
    std::vector<BYTE> pixels(stride*h);
    constexpr GLenum Bgr=0x80e0;
    // 在 SwapBuffers 前读当前完整画面，包含此时可见的界面。PNG 的行方向与 GL 相反。
    glReadBuffer(GL_BACK);
    glPixelStorei(GL_PACK_ALIGNMENT,1);
    glReadPixels(0,0,w,h,Bgr,GL_UNSIGNED_BYTE,pixels.data());
    glPixelStorei(GL_PACK_ALIGNMENT,4);
    for(int row=0; row<h/2; ++row) {
        auto top=pixels.begin()+stride*row, bottom=pixels.begin()+stride*(h-1-row);
        std::swap_ranges(top,top+stride,bottom);
    }

    const auto dir=root/L"截图";
    std::filesystem::create_directories(dir);
    SYSTEMTIME now{};
    GetLocalTime(&now);
    wchar_t filename[96];
    std::swprintf(filename,96,L"深大粤海漫游_%04u%02u%02u_%02u%02u%02u_%03u.png",
                  unsigned(now.wYear),unsigned(now.wMonth),unsigned(now.wDay),unsigned(now.wHour),
                  unsigned(now.wMinute),unsigned(now.wSecond),unsigned(now.wMilliseconds));
    const auto output=dir/filename;
    const auto pending=dir/(std::wstring(filename)+L".tmp");
    try {
        writePng(pending,w,h,pixels);
        std::filesystem::rename(pending,output);
    } catch (...) {
        std::error_code ignored;
        std::filesystem::remove(pending,ignored);
        throw;
    }
}

// 轨道与自由漫游相机：统一管理预设视点飞行插值、抓手平移、光标中心缩放、环绕旋转与 WASD 水平漫游。
struct Orbit {
    Action view=Action::Overview;
    Vec3 target{}, pan{};
    float yaw{}, pitch{}, radius{}, rearYaw{};
    Camera departing{};
    float flight=1.f;
    float zoomPending=0;
    float fieldOfView=radians(43);
    Vec2 zoomCursor{};

    void preset(Action which) {
        fieldOfView=radians(43);
        zoomPending=0;
        pan={};
        view=which;
        switch (which) {
        case Action::North:
            target={-.45f,1.65f,-2.85f};
            yaw=radians(-25); pitch=radians(28); radius=23.5f;
            break;
        case Action::South:
            target=plan::at({2190,2080},2.45f);
            yaw=radians(-54); pitch=radians(32); radius=64.f;
            break;
        case Action::Walk:
            yaw=0; pitch=radians(20); radius=7.3f;
            break;
        default:
            target={14.f,1.50f,8.f};
            yaw=radians(47); pitch=radians(60); radius=278.f;
            break;
        }
    }

    void landmark(const Landmark& site) {
        zoomPending=0;
        using namespace plan;
        view=Action::LandmarkView;
        pan={};
        const Vec2 center=site.viewCenter ? *site.viewCenter : site.point;
        target=plan::at(center,site.isGate ? site.tagHeight*.64f : site.tagHeight*.49f);
        yaw=site.yaw; pitch=site.pitch; radius=site.radius;
        switch(site.exhibit) {
        case Exhibit::Ring:
            preset(Action::North);
            view=Action::LandmarkView;
            break;
        case Exhibit::Doors: {
            const Vec3 plaza=plan::at(tianren)-plan::at(northLibrary);
            yaw=std::atan2(plaza.x,plaza.z);
            target=transformPoint(translation(plan::at(northLibrary))*rotationY(yaw),plan::libraryDoor+Vec3{0,-.07f,-.29f});
            pitch=radians(4.6f);
            radius=5.85f;
            break;
        }
        case Exhibit::Swans:
            target=plan::at({1018,2167},.29f);
            break;
        case Exhibit::Ball:
            target=transformPoint(translation(plan::at(seasideFootball))*rotationY(radians(-22)),{0,1.10f,3.3f});
            break;
        case Exhibit::Gallery:
            target=transformPoint(translation(plan::at(artBuilding))*rotationY(artBuildingYaw),{-.05f,2.35f,1.95f});
            yaw=artBuildingYaw+radians(-14);
            pitch=radians(17);
            radius=13.5f;
            break;
        case Exhibit::Louvers: {
            const Vec3 toPlaza=plan::at(tianren)-plan::at(southLibrary);
            const float faced=std::atan2(toPlaza.x,toPlaza.z);
            target=transformPoint(translation(plan::at(southLibrary))*rotationY(faced),{-5.46f,3.17f,3.31f});
            yaw=faced+radians(-7);
            break;
        }
        case Exhibit::Basket:
            target=transformPoint(translation(plan::at(sportsCourt))*rotationY(plan::sportsCourtYaw),{-2.41f,1.65f,-2.31f});
            break;
        case Exhibit::SoftSports:
            sports(0);
            break;
        case Exhibit::NorthSwim:
            target=transformPoint(translation(plan::at(northSwim))*rotationY(northSwimYaw),{0,1.05f,-1.65f});
            break;
        default: break;
        }
    }

    void sports(int floor) {
        zoomPending=0;
        pan={};
        target=plan::at(plan::softHall,floor ? plan::softFloorLevels[floor-1]+.55f : 2.8f);
        yaw=plan::softHallYaw+radians(23);
        pitch=radians(floor ? 46.f : 30.f);
        radius=floor ? 12.7f : 23.f;
    }

    void pool(const Landmark& site) {
        zoomPending=0;
        pan={};
        const bool outdoor=site.exhibit==Exhibit::SouthSwim;
        target=outdoor ? plan::at(site.point,.65f) :
            transformPoint(translation(plan::at(plan::northSwim))*rotationY(plan::northSwimYaw),{.75f,.48f,-3.60f});
        // 北夏泳池北侧紧邻至柔馆，从南侧用更陡的俯角观察，避开屋顶遮挡。
        yaw=outdoor ? site.yaw+radians(7) : plan::northSwimYaw+radians(20);
        pitch=radians(outdoor ? 55.f : 65.f);
        radius=outdoor ? 11.8f : 13.3f;
    }

    void startFlight(Camera from) { departing=from; flight=0.f; }
    void stopFlight(const Scene& scene,float aspect) {
        if(flight>=1.f) return;
        const Camera now=camera(scene,aspect);
        const Vec3 outward=now.eye-now.at;
        const float actualDistance=std::max(.001f,length(outward));
        const float safeAspect=std::max(.001f,aspect);
        pan=now.at-focus(scene);
        radius=actualDistance/(view==Action::Overview ? std::clamp(1.18f/safeAspect,1.f,1.5f) : 1.f);
        pitch=std::asin(std::clamp(outward.y/actualDistance,-1.f,1.f));
        yaw=std::atan2(outward.x,outward.z)-(view==Action::Walk ? rearYaw : 0.f);
        flight=1.f;
    }
    float bearing() const { return yaw+(view==Action::Walk ? rearYaw : 0.f); }
    void adopt(const Camera& camera,const Scene& scene) {
        const Vec3 delta=camera.eye-camera.at;
        radius=length(delta);pitch=std::asin(std::clamp(delta.y/std::max(.001f,radius),-1.f,1.f));
        yaw=std::atan2(delta.x,delta.z)-(view==Action::Walk?rearYaw:0.f);
        pan=camera.at-focus(scene);flight=1.f;zoomPending=0;
        fieldOfView=camera.fov;
    }
    void update(float dt,Vec3 heading,bool /*underCanopy*/=false,bool snap=false) {
        flight=std::min(1.f,flight+dt*1.6f);
        if(view!=Action::Walk) return;
        const float rear=std::atan2(heading.x,heading.z)+pi;
        rearYaw=snap ? rear : rearYaw+std::remainder(rear-rearYaw,2*pi)*(1-std::exp(-dt*6.8f));
    }

    static Vec3 boundFocus(Vec3 focus) {
        focus.x=std::clamp(focus.x,-132.f,132.f);
        focus.z=std::clamp(focus.z,-137.f,136.f);
        return focus;
    }

    Vec3 focus(const Scene& scene) const {
        return view==Action::Walk ? scene.guidePosition()+Vec3{0,1.00f,0} : target;
    }

    Camera camera(const Scene& scene,float aspect) const {
        // 步道的弧长参数确定目标位置；走入召南桥顶棚段时平滑压低俯角与视距，沉浸穿行于廊桥顶棚下方。
        const Vec3 at=boundFocus(focus(scene)+pan);
        const float turn=bearing();
        // Shared cinematic safety handles canopies, including manual takeover; do not apply a second zoom here.
        const float effPitch=pitch;
        const float effRadius=radius;
        const Vec3 outward{std::cos(effPitch)*std::sin(turn),std::sin(effPitch),std::cos(effPitch)*std::cos(turn)};
        const float distance=view==Action::Overview ? effRadius*std::clamp(1.18f/aspect,1.f,1.5f) : effRadius;
        const Vec3 eye=at+outward*distance;
        if(flight>=1) return {eye,at,fieldOfView};
        const float weight=flight*flight*(3-2*flight);
        const float rise=std::min(23.f,length(eye-departing.eye)*.15f)*std::sin(pi*weight);
        return {departing.eye*(1-weight)+eye*weight+Vec3{0,rise,0},
                departing.at*(1-weight)+at*weight,fieldOfView};
    }
    void rotate(int x,int y) {
        zoomPending=0;
        flight=1.f;
        yaw=std::remainder(yaw-x*.007f,2*pi);
        pitch=std::clamp(pitch+y*.0063f,radians(5),radians(83));
    }
    void scroll(float steps,Vec2 cursor) {
        flight=1.f;
        zoomPending=std::clamp(zoomPending+steps,-18.f,18.f);
        zoomCursor=cursor;
    }
    void advanceZoom(float dt,Vec2 viewport,const Scene& scene) {
        if(std::abs(zoomPending)<.0001f) { zoomPending=0; return; }
        const float step=zoomPending*(1-std::exp(-dt*17.f));
        const Camera before=camera(scene,viewport.x/viewport.y);
        const Vec3 oldAnchor=before.pointUnderCursor(zoomCursor,viewport);
        radius=std::clamp(radius*std::pow(.87f,step),3.20f,365.f);
        const Camera after=camera(scene,viewport.x/viewport.y);
        const Vec3 newAnchor=after.pointUnderCursor(zoomCursor,viewport);
        pan=boundFocus(after.at+oldAnchor-newAnchor)-focus(scene);
        zoomPending-=step;
    }
    void translate(Vec2 from,Vec2 to,Vec2 viewport,const Scene& scene) {
        zoomPending=0;
        flight=1.f;
        const Camera before=camera(scene,viewport.x/viewport.y);
        pan=boundFocus(before.at+before.panForDrag(from,to,viewport))-focus(scene);
    }
    // 自由视角 WASD 水平漫游：沿相机当前水平前向与右向平滑移动观察目标，速度随距离自适应缩放。
    void glide(float forwardInput,float rightInput,float dt,const Scene& scene) {
        if (forwardInput==0.f && rightInput==0.f) return;
        zoomPending=0;
        flight=1.f;
        const float turn=bearing();
        const Vec3 fwd{-std::sin(turn),0.f,-std::cos(turn)};
        const Vec3 right{std::cos(turn),0.f,-std::sin(turn)};
        Vec3 move=fwd*forwardInput+right*rightInput;
        const float len=length(move);
        if (len>.001f) move=move/len;
        const float speed=std::clamp(radius*.65f,7.5f,68.f);
        pan=boundFocus(focus(scene)+pan+move*(speed*dt))-focus(scene);
    }
};

class App {
public:
    Window window;
    explicit App(std::filesystem::path location) : root(std::move(location)),scene(root/"assets"/"characters",true) { orbit.preset(Action::Overview); }
    ~App(){if(timeQueries[0])gl.DeleteQueries(4,timeQueries.data());}
    void init(HWND hwnd) {
        const HINSTANCE module=GetModuleHandleW(nullptr);
        cursors={LoadCursorW(nullptr,IDC_ARROW),LoadCursorW(nullptr,IDC_HAND),
                 LoadCursorW(module,MAKEINTRESOURCEW(IDR_CURSOR_GRAB)),
                 LoadCursorW(module,MAKEINTRESOURCEW(IDR_CURSOR_GRABBING))};
        if(std::find(cursors.begin(),cursors.end(),nullptr)!=cursors.end())
            throw std::runtime_error("Cannot load the map cursors.");
        window.open(hwnd);
        renderer.init(root,scene);
        obstacles.rebuild(scene);
        scene.prepareTraffic(&obstacles);
        scene.compose();
        obstacles.sync(scene);
        hud.init(root);
        if(frameTrace.file){
            gl.GenQueries(4,timeQueries.data());DEVMODEW display{};display.dmSize=sizeof(display);EnumDisplaySettingsW(nullptr,ENUM_CURRENT_SETTINGS,&display);
            frameTrace.metadata(reinterpret_cast<const char*>(glGetString(GL_VENDOR)),reinterpret_cast<const char*>(glGetString(GL_RENDERER)),reinterpret_cast<const char*>(glGetString(GL_VERSION)),window.vsyncEnabled,display.dmDisplayFrequency);
        }
        RECT rect{};
        GetClientRect(hwnd,&rect);
        width=rect.right;
        height=rect.bottom;
    }

    int run() {
        using Clock=std::chrono::steady_clock;
        auto previous=Clock::now();
        while(running) {
            MSG message{};
            while(PeekMessageW(&message,nullptr,0,0,PM_REMOVE)) {
                if(message.message==WM_QUIT) running=false;
                TranslateMessage(&message);
                DispatchMessageW(&message);
            }
            if (!running) break;
            const auto now=Clock::now();
            const float rawDt=std::chrono::duration<float>(now-previous).count();
            const float dt=std::min(.050f,rawDt);
            previous=now;
            if(width<=0 || height<=0) {
                Sleep(18);
                continue;
            }
            frame(dt,rawDt);
            if(!window.vsyncEnabled)Sleep(1);
        }
        return 0;
    }

    LRESULT input(HWND hwnd,UINT message,WPARAM wp,LPARAM lp) {
        switch(message) {
        case WM_CLOSE: running=false; return 0;
        case WM_DESTROY: PostQuitMessage(0); return 0;
        case WM_ERASEBKGND: return 1;
        case WM_GETMINMAXINFO: {
            auto* bounds=reinterpret_cast<MINMAXINFO*>(lp);
            bounds->ptMinTrackSize={690,465};
            return 0;
        }
        case WM_SIZE:
            width=LOWORD(lp); height=HIWORD(lp); return 0;
        case WM_KILLFOCUS:
            keys.fill(false); stopDrag(); return 0;
        case WM_CANCELMODE:
            stopDrag(); return DefWindowProcW(hwnd,message,wp,lp);
        case WM_CAPTURECHANGED:
            drag=Drag::None;
            if(!lp) refreshInputCursor();
            return 0;
        case WM_SETCURSOR:
            if(LOWORD(lp)==HTCLIENT && window.handle) {
                POINT point{};
                if(GetCursorPos(&point) && ScreenToClient(hwnd,&point)) {
                    setInputCursor(point);
                    return TRUE;
                }
            }
            return DefWindowProcW(hwnd,message,wp,lp);
        case WM_KEYDOWN:
            // 持续位移读取按住状态，预设和截图只响应按键按下的第一条消息。
            if(wp<keys.size()) keys[wp]=true;
            if(!(lp & (LPARAM(1)<<30))) pressed(wp);
            return 0;
        case WM_KEYUP:
            if(wp<keys.size()) keys[wp]=false;
            return 0;
        case WM_LBUTTONDOWN: {
            if(drag!=Drag::None) return 0;
            const int x=GET_X_LPARAM(lp), y=GET_Y_LPARAM(lp);
            const Command target=showUi ? hud.hit(x,y) : Command{};
            if(mapOpen && hud.inMap(x,y) && (target.action==Action::None || target.action==Action::SelectLandmark)) {
                beginDrag(Drag::Map,{x,y},target);
            } else if(!help && !mapOpen && (target.action==Action::None || target.action==Action::EnterLandmark)) {
                beginDrag(handTool ? Drag::Hand : Drag::Orbit,{x,y},target);
            } else if(target.action!=Action::None) activate(target);
            return 0;
        }
        case WM_RBUTTONDOWN:
            if(drag==Drag::None && !help && !mapOpen) {
                beginDrag(Drag::RightPan,{GET_X_LPARAM(lp),GET_Y_LPARAM(lp)});
            }
            return 0;
        case WM_LBUTTONUP: {
            if(drag==Drag::None || drag==Drag::RightPan) return 0;
            const POINT point{GET_X_LPARAM(lp),GET_Y_LPARAM(lp)};
            moveDrag(point);
            const Command released=showUi ? hud.hit(point.x,point.y) : Command{};
            const Command clicked=waitingForClick() && released.action==dragPress.action &&
                                  released.index==dragPress.index ? dragPress : Command{};
            stopDrag();
            activate(clicked);
            return 0;
        }
        case WM_RBUTTONUP:
            if(drag==Drag::RightPan) {
                moveDrag({GET_X_LPARAM(lp),GET_Y_LPARAM(lp)});
                stopDrag();
            }
            return 0;
        case WM_MOUSEMOVE:
            if(drag!=Drag::None) {
                const POINT mouse{GET_X_LPARAM(lp),GET_Y_LPARAM(lp)};
                moveDrag(mouse);
                setInputCursor(mouse);
            }
            return 0;
        case WM_MOUSEWHEEL: {
            const float steps=float(GET_WHEEL_DELTA_WPARAM(wp))/WHEEL_DELTA;
            if(mapOpen) {
                POINT cursor{GET_X_LPARAM(lp),GET_Y_LPARAM(lp)};
                ScreenToClient(hwnd,&cursor);
                if(hud.inMap(cursor.x,cursor.y)) {
                    mapView.zoomAt(steps,hud.mapFraction(cursor.x,cursor.y));
                    if(drag==Drag::Map) dragMoved=true;
                }
            } else if(!help) {
                takeCamera();
                POINT cursor{GET_X_LPARAM(lp),GET_Y_LPARAM(lp)};
                ScreenToClient(hwnd,&cursor);
                orbit.stopFlight(scene,float(std::max(1,width))/std::max(1,height));
                orbit.scroll(steps,{float(cursor.x),float(cursor.y)});
                if(drag!=Drag::None) dragMoved=true;
            }
            return 0;
        }
        default: return DefWindowProcW(hwnd,message,wp,lp);
        }
    }

private:
    std::filesystem::path root;
    Scene scene;
    Renderer renderer;
    Hud hud;
    Orbit orbit;
    CameraObstacles obstacles;
    CinematicCamera cinema;
    enum class Drag { None, Orbit, Hand, RightPan, Map };
    std::array<HCURSOR,static_cast<std::size_t>(CursorKind::Count)> cursors{};
    int width=0,height=0;
    Drag drag=Drag::None;
    POINT prevCursor{};
    MapView mapView;
    Command dragPress;
    bool running=true, dusk=false, showUi=true, help=false, capture=false;
    bool mapOpen=false, autoWalk=false, handTool=true, dragMoved=false;
    bool showLabels=true, showDebug=false;
    RenderConfig renderConfig{};
    float smoothFps=60.f, smoothMs=16.6f;
    FrameTrace frameTrace;
    std::array<GLuint,4>timeQueries{};unsigned queryIndex=0;
    MapFilter filter=MapFilter::All;
    int selected=0, destination=-1;
    int routeStart=25,routeEnd=37;
    std::wstring routeName,routeStops;
    bool exploring=false;
    std::array<bool,4> exploration{};
    int tableScore=0;
    float lastTableHit=-10.f;
    std::array<bool,256> keys{};
    float setting=0, elapsed=0, noticeTime=0;
    int shuttleIndex=0;
    bool shuttleCabinPov=false;
    float shuttleCabinBlend=0.f;      // 0 = 车外 3/4 跟拍，1 = 车内客舱视角（0.55s Smoothstep 丝滑过渡）
    float shuttleSwapTimer=0.f;       // Tab 换车 / 5 登车 0.55s 平滑飞越计时器
    Camera shuttleSwapFrom{};
    float shuttleLookYaw=0, shuttleLookPitch=0;
    bool autoTime=false;
    std::wstring notice;

    Camera shuttleTargetCamera() const {
        const Vec3 pos=scene.shuttlePosition(shuttleIndex);
        const Vec3 dir=scene.shuttleDirection(shuttleIndex);
        const Vec3 side=normalize(cross(dir,{0,1,0})); // -X when dir=+Z (right passenger side)
        const float busYaw=std::atan2(dir.x,dir.z)+shuttleLookYaw;
        const Vec3 lookDir{std::sin(busYaw)*std::cos(shuttleLookPitch),std::sin(shuttleLookPitch),std::cos(busYaw)*std::cos(shuttleLookPitch)};
        // 车外 3/4 英雄跟拍机位
        const float chaseYaw=busYaw-radians(28.f);
        const Vec3 back{std::sin(chaseYaw),0,std::cos(chaseYaw)};
        const Vec3 extEye=pos-back*5.0f+Vec3{0,2.05f-shuttleLookPitch*1.5f,0};
        const Vec3 extTarget=pos+Vec3{0,.95f,0}+dir*1.25f;
        const float extFov=radians(44.f);
        // 车内左舵前排右侧观光乘客机位
        const Vec3 cabEye=pos+Vec3{0,1.22f,0}+dir*.16f+side*.14f;
        const Vec3 cabTarget=cabEye+lookDir*10.f;
        const float cabFov=radians(56.f);
        const float t=std::clamp(shuttleCabinBlend,0.f,1.f);
        const float s=t*t*(3.f-2.f*t);
        // 飞入/飞出客舱时叠加柔和侧向弧线偏移，从敞开式客舱右侧优雅切入，不穿车顶/立柱
        const Vec3 arc=side*(.48f*std::sin(pi*s))+Vec3{0,.12f*std::sin(pi*s),0};
        return {extEye*(1.f-s)+cabEye*s+arc, extTarget*(1.f-s)+cabTarget*s, extFov*(1.f-s)+cabFov*s};
    }

    Camera currentCamera() const {
        if(orbit.view==Action::ShuttleRide) {
            const Camera dst=shuttleTargetCamera();
            if(shuttleSwapTimer>1e-4f) {
                const float u=1.f-std::clamp(shuttleSwapTimer/.55f,0.f,1.f);
                const float s=u*u*(3.f-2.f*u);
                return {shuttleSwapFrom.eye*(1.f-s)+dst.eye*s,
                        shuttleSwapFrom.at*(1.f-s)+dst.at*s,
                        shuttleSwapFrom.fov*(1.f-s)+dst.fov*s};
            }
            return dst;
        }
        if(orbit.view==Action::Walk && cinema.initialized())return cinema.camera();
        return orbit.camera(scene,float(std::max(1,width))/std::max(1,height));
    }
    void takeCamera() {
        if(orbit.view!=Action::Walk)return;
        if(cinema.initialized()&&!cinema.manual())orbit.adopt(cinema.camera(),scene);
        if(cinema.directing())autoWalk=false;
        cinema.takeover();
    }

    Exhibit currentExhibit() const {
        if(orbit.view==Action::North) return Exhibit::Ring;
        if(orbit.view==Action::LandmarkView && destination>=0) return landmarks[destination].exhibit;
        return Exhibit::None;
    }

    bool waitingForClick() const {
        return !dragMoved && dragPress.action!=Action::None;
    }

    void setInputCursor(POINT point) const {
        const bool clickable=showUi && hud.hit(point.x,point.y).action!=Action::None;
        const bool pannable=mapOpen ? hud.inMap(point.x,point.y) : handTool && !help;
        const bool grabbing=drag==Drag::RightPan ||
                            ((drag==Drag::Hand || drag==Drag::Map) && !waitingForClick());
        const auto shape=drag==Drag::Orbit && !waitingForClick() ?
            CursorKind::Arrow : cursorKind(grabbing,clickable,pannable);
        const HCURSOR cursor=cursors[static_cast<std::size_t>(shape)];
        if(cursor && GetCursor()!=cursor) SetCursor(cursor);
    }

    void refreshInputCursor() const {
        POINT point{};
        if(!window.handle || GetForegroundWindow()!=window.handle ||
           !GetCursorPos(&point) || WindowFromPoint(point)!=window.handle) return;
        if(!ScreenToClient(window.handle,&point)) return;
        if(point.x>=0 && point.x<width && point.y>=0 && point.y<height) setInputCursor(point);
    }

    void moveDrag(POINT point) {
        const int dx=int(point.x-prevCursor.x),dy=int(point.y-prevCursor.y);
        // 地标上留少量移动阈值，避免一次拖动触发取景切换。
        if((dx==0 && dy==0) || (waitingForClick() && std::abs(dx)+std::abs(dy)<4)) return;
        if(drag==Drag::Map) {
            const float size=hud.mapSizePixels();
            if(size>0) mapView.drag({dx/size,dy/size});
        } else if(drag==Drag::Orbit) {
            if(orbit.view==Action::ShuttleRide) {
                shuttleLookYaw=std::clamp(shuttleLookYaw-dx*.005f,-radians(120.f),radians(120.f));
                shuttleLookPitch=std::clamp(shuttleLookPitch-dy*.004f,-radians(28.f),radians(35.f));
            } else {
                takeCamera();
                orbit.rotate(dx,dy);
            }
        } else {
            if(orbit.view==Action::ShuttleRide) {
                shuttleLookYaw=std::clamp(shuttleLookYaw-dx*.005f,-radians(120.f),radians(120.f));
                shuttleLookPitch=std::clamp(shuttleLookPitch-dy*.004f,-radians(28.f),radians(35.f));
            } else {
                takeCamera();
                orbit.translate({float(prevCursor.x),float(prevCursor.y)},{float(point.x),float(point.y)},
                                {float(std::max(1,width)),float(std::max(1,height))},scene);
            }
        }
        dragMoved=true;
        prevCursor=point;
    }

    void beginDrag(Drag type,POINT point,Command pressed={}) {
        if(type!=Drag::Map) orbit.stopFlight(scene,float(std::max(1,width))/std::max(1,height));
        drag=type;
        dragPress=pressed;
        dragMoved=false;
        prevCursor=point;
        SetCapture(window.handle);
        setInputCursor(point);
    }

    void stopDrag() {
        const bool changed=drag!=Drag::None;
        drag=Drag::None;
        if(window.handle && GetCapture()==window.handle) ReleaseCapture();
        if(changed) refreshInputCursor();
    }

    void selectAdjacent(int step) {
        const int count=int(landmarks.size());
        for(int trial=0;trial<count;++trial) {
            selected=(selected+step+count)%count;
            if(included(landmarks[selected],filter)) {

                return;
            }
        }
    }

    void showMap(MapFilter option) {
        stopDrag();
        if(!mapOpen || filter!=option) hud.clearHitTargets();
        showUi=mapOpen=true;
        help=false;
        filter=option;
        if(!included(landmarks[selected],filter)) selectAdjacent(1);
    }

    void chooseView(Action action) {
        stopDrag();
        hud.clearHitTargets();
        scene.setSportsFloor(0);
        scene.closeSwimmingHalls();
        mapOpen=help=false;
        if(action!=Action::Walk) autoWalk=false;
        if(action==orbit.view) {
            orbit.preset(action);
            orbit.flight=1.f;
        } else {
            const Camera now=currentCamera();
            orbit.preset(action);
            orbit.startFlight(now);
        }
        destination=-1;
        orbit.update(0,scene.guideDirection(),underBridgeCanopy(),true);
        cinema.enter();
        if(action==Action::Walk) {cinema.toggle();autoWalk=true;}
    }

    void goTo(int index) {
        if(index<0 || index>=int(landmarks.size())) return;
        stopDrag();
        hud.clearHitTargets();
        const Camera now=currentCamera();
        scene.setSportsFloor(0);
        scene.closeSwimmingHalls();
        selected=destination=index;

        mapOpen=help=autoWalk=false;
        orbit.landmark(landmarks[index]);
        orbit.startFlight(now);
    }

    void showPool(Exhibit exhibit,bool open) {
        stopDrag();
        scene.setSwimView(exhibit,open);
        const Landmark& site=landmarks[destination];
        if(open) orbit.pool(site);
        else orbit.landmark(site);
        orbit.flight=1.f;
    }

    void planRoute() {
        if(routeStart==routeEnd) { notice=L"请选择不同的起点和终点"; noticeTime=3; return; }
        auto planned=navigation::findRoute(routeStart,routeEnd);
        if(planned.points.size()==1) {
            notice=L"两处共用同一入口，无需步行";
            noticeTime=4;
            return;
        }
        if(!planned.found() || !scene.selectCustomRoute(std::move(planned.points))) {
            notice=L"该路线暂不可达，请更换端点"; noticeTime=3; return;
        }
        routeName=L"自主导航";
        routeStops=std::wstring(landmarks[routeStart].name)+L" → "+landmarks[routeEnd].name;
        autoWalk=false;
        chooseView(Action::Walk);
    }

    // 判断导览员当前是否处于召南桥带顶棚路段（跨白石路主跨 walk[3..4] 及南侧折返坡道 walk[4..7]），
    // 供步行跟随相机自动压低视角穿行于顶棚之下（不再隐藏顶棚）。
    bool underBridgeCanopy() const {
        if(orbit.view!=Action::Walk) return false;
        const Vec3 point=scene.guidePosition();
        for(std::size_t i=4;i<=7;++i) {
            const Vec3 a=plan::walk[i-1], edge=plan::walk[i]-a;
            const float l2=dot(edge,edge);
            const float t=l2>1e-5f ? std::clamp(dot(point-a,edge)/l2,0.f,1.f) : 0.f;
            if(length(point-(a+edge*t))<2.45f) return true;
        }
        return false;
    }

    void activate(Command command) {
        switch(command.action) {
        case Action::Overview: case Action::North: case Action::South: case Action::Walk:
            chooseView(command.action); break;
        case Action::ShuttleRide:
            shuttleSwapFrom=currentCamera();
            shuttleSwapTimer=.55f;
            stopDrag(); hud.clearHitTargets();
            scene.setSportsFloor(0); scene.closeSwimmingHalls();
            mapOpen=help=autoWalk=false; destination=-1;
            orbit.view=Action::ShuttleRide;
            shuttleCabinBlend=shuttleCabinPov ? 1.f : 0.f;
            shuttleLookYaw=shuttleLookPitch=0;
            notice=L"已登上深大荔园小巴 · Tab 换车 · K 切换客舱/车外视角"; noticeTime=3.0f;
            break;
        case Action::NextShuttle:
            shuttleSwapFrom=currentCamera();
            shuttleSwapTimer=.55f;
            shuttleIndex=(shuttleIndex+1)%6;
            shuttleLookYaw=shuttleLookPitch=0;
            if(orbit.view!=Action::ShuttleRide) orbit.view=Action::ShuttleRide;
            notice=L"已换乘荔园小巴 #"+std::to_wstring(shuttleIndex+1)+(shuttleIndex<3?L"（顺时针）":L"（逆时针）");
            noticeTime=2.2f;
            break;
        case Action::ShuttlePov:
            shuttleCabinPov=!shuttleCabinPov;
            notice=shuttleCabinPov ? L"已切换至敞开式客舱第一视角" : L"已切换至车外跟拍视角";
            noticeTime=2.0f;
            break;
        case Action::Morning: dusk=false; autoTime=false; renderConfig.timeOfDay=9.5f; break;
        case Action::Dusk: dusk=true; autoTime=false; renderConfig.timeOfDay=20.2f; break;
        case Action::ToggleAutoTime:
            autoTime=!autoTime;
            notice=autoTime ? L"已开启 06:00–22:00 连续昼夜太阳轨迹流逝" : L"已暂停昼夜时间流逝";
            noticeTime=2.2f;
            break;
        case Action::TimeEarlier:
            autoTime=false;
            renderConfig.timeOfDay=std::clamp(renderConfig.timeOfDay-1.0f,6.0f,22.0f);
            dusk=renderConfig.timeOfDay>=18.5f;
            break;
        case Action::TimeLater:
            autoTime=false;
            renderConfig.timeOfDay=std::clamp(renderConfig.timeOfDay+1.0f,6.0f,22.0f);
            dusk=renderConfig.timeOfDay>=18.5f;
            break;
        case Action::TogglePip:
            renderConfig.showPip=!renderConfig.showPip;
            notice=renderConfig.showPip ? L"已开启阴影图与水反射实时画中画" : L"已关闭画中画预览";
            noticeTime=2.0f;
            break;
        case Action::Help:
            stopDrag(); hud.clearHitTargets(); help=!help; mapOpen=false; showUi=true;
            break;
        case Action::Capture: capture=true; break;
        case Action::Map:
            if(mapOpen) { stopDrag(); hud.clearHitTargets(); mapOpen=false; }
            else showMap(MapFilter::All);
            break;
        case Action::MapFilter: showMap(static_cast<MapFilter>(command.index)); break;
        case Action::SelectLandmark:
            if(mapOpen && command.index>=0 && command.index<int(landmarks.size()) &&
               included(landmarks[command.index],filter)) {
                selected=command.index;

            }
            break;
        case Action::RouteStart: routeStart=selected; break;
        case Action::RouteEnd: routeEnd=selected; break;
        case Action::PlanRoute: planRoute(); break;
        
        case Action::Explore:
            exploring=!exploring;
            if(exploring) {
                exploration={};
                tableScore=0;
                notice=L"探索开始：图书馆、乒乓球、游泳、过桥";
                noticeTime=5;
            }
            break;
        case Action::TableHit:
            if(currentExhibit()==Exhibit::SoftSports && scene.sportsFloor()==2 && scene.sportsPlaying()) {
                const float now=scene.sportsTime();
                const float phase=std::fmod(now,1.20f);
                if(now-lastTableHit>.45f && (phase<.20f || phase>1.f)) {
                    ++tableScore;
                    lastTableHit=now;
                    notice=L"击球命中 +1";
                } else notice=L"靠近击球节拍再按 B";
                noticeTime=1.5f;
                if(exploring && tableScore>=3) exploration[1]=true;
            }
            break;
        case Action::EnterLandmark: goTo(mapOpen ? selected : command.index); break;
        case Action::UseExhibit: {
            const Exhibit exhibit=currentExhibit();
            if(exhibit==Exhibit::SoftSports) activate({Action::SoftFloor,(scene.sportsFloor()+1)%4});
            else if(isSwimming(exhibit)) showPool(exhibit,!scene.swimState(exhibit).open);
            else scene.trigger(exhibit);
            break;
        }
        case Action::HandTool: stopDrag(); handTool=!handTool; break;
        case Action::MapZoom: mapView.zoomAt(float(command.index),{.5f,.5f}); break;
        case Action::MapReset: mapView={}; break;
        case Action::Satellite:
            if(reinterpret_cast<INT_PTR>(ShellExecuteW(window.handle,L"open",satelliteUrl,nullptr,nullptr,SW_SHOWNORMAL))<=32) {
                notice=L"无法打开浏览器";
                noticeTime=4.f;
            }
            break;
        case Action::SoftFloor:
            if(currentExhibit()==Exhibit::SoftSports && command.index>=0 && command.index<=3) {
                stopDrag();
                scene.setSportsFloor(command.index);
                orbit.sports(command.index);
                orbit.flight=1.f;
            }
            break;
        case Action::PlayMotion: {
            const Exhibit exhibit=currentExhibit();
            if(exhibit==Exhibit::SoftSports) {
                if(!scene.sportsFloor()) activate({Action::SoftFloor,1});
                scene.toggleSports();
            } else if(isSwimming(exhibit)) {
                if(!scene.swimState(exhibit).open) showPool(exhibit,true);
                scene.toggleSwimming(exhibit);
            }
            break;
        }
        case Action::SwimLane: {
            const Exhibit exhibit=currentExhibit();
            if(isSwimming(exhibit) && command.index>=0 && command.index<=2) {
                if(!scene.swimState(exhibit).open) showPool(exhibit,true);
                scene.setSwimLane(exhibit,command.index);
            }
            break;
        }
        case Action::Route: {
            const Camera now=currentCamera();
            const int index=(static_cast<int>(scene.route())+1)%plan::routeCount;
            scene.selectRoute(static_cast<plan::Route>(index));
            routeName.clear(); routeStops.clear();
            autoWalk=false;
            chooseView(Action::Walk);
            orbit.startFlight(now);
            break;
        }
        case Action::AutoWalk: {
            const bool wasAuto=autoWalk;
            if(orbit.view!=Action::Walk) chooseView(Action::Walk);
            autoWalk=!wasAuto;
            if(autoWalk && scene.guideProgress()>=1.f) {
                scene.restartWalk();
                cinema.enter();
                cinema.toggle();
                orbit.update(0,scene.guideDirection(),underBridgeCanopy(),true);
            }
            break;
        }
        case Action::Cinema:
            if(orbit.view!=Action::Walk){chooseView(Action::Walk);break;}
            if(CinematicCamera::restartForCinema(cinema.directing(),scene.guideProgress()))scene.restartWalk();
            cinema.toggle();autoWalk=cinema.directing();
            notice=autoWalk?L"电影巡游：正面 / 侧面 / 环境；W/S 或鼠标立即接管":L"已结束电影巡游";noticeTime=3;
            break;
        case Action::CameraAngle:
            if(orbit.view!=Action::Walk)chooseView(Action::Walk);
            if(cinema.directing())autoWalk=false;
            cinema.angle();break;
        case Action::RestartWalk:
            if(orbit.view!=Action::Walk)chooseView(Action::Walk);
            scene.restartWalk();
            cinema.enter();
            cinema.toggle();
            autoWalk=cinema.directing();
            orbit.update(0,scene.guideFacing(),underBridgeCanopy(),true);
            notice=L"已回到当前路线起点（电影巡游已开启）";noticeTime=1.8f;
            break;
        case Action::ToggleDebug: showDebug=!showDebug; break;
        case Action::TogglePbr:
            renderConfig.usePbr=!renderConfig.usePbr;
            notice=renderConfig.usePbr ? L"已切换至 Cook-Torrance PBR + ACES 光照" : L"已切换至经典 Blinn-Phong 对比模式";
            noticeTime=2.2f;
            break;
        case Action::ToggleShadows:
            renderConfig.shadows=!renderConfig.shadows;
            notice=renderConfig.shadows ? L"已开启 16-tap Vogel 软阴影" : L"已关闭实时阴影对比";
            noticeTime=2.0f;
            break;
        case Action::ToggleReflection:
            renderConfig.reflection=!renderConfig.reflection;
            notice=renderConfig.reflection ? L"已开启水面平面反射通道" : L"已关闭平面反射（仅天空近似）";
            noticeTime=2.0f;
            break;
        case Action::ToggleWind:
            renderConfig.wind=!renderConfig.wind;
            notice=renderConfig.wind ? L"已开启顶点风摆动画" : L"已暂停顶点风摆动画";
            noticeTime=2.0f;
            break;
        case Action::ToggleWireframe:
            renderConfig.wireframe=!renderConfig.wireframe;
            notice=renderConfig.wireframe ? L"已开启 OpenGL 线框网格视图（按 F4 退出）" : L"已恢复实体着色视图";
            noticeTime=2.2f;
            break;
        default: break;
        }
    }

    void pressed(WPARAM key) {
        switch(key) {
        case '1': activate({Action::Overview}); break;
        case '2': activate({Action::North}); break;
        case '3': activate({Action::South}); break;
        case '4': activate({Action::Walk}); break;
        case '5': activate({Action::ShuttleRide}); break;
        case VK_TAB: if(!mapOpen&&!help&&orbit.view==Action::ShuttleRide) activate({Action::NextShuttle}); break;
        case VK_OEM_4: if(!mapOpen&&!help) activate({Action::TimeEarlier}); break;
        case VK_OEM_6: if(!mapOpen&&!help) activate({Action::TimeLater}); break;
        case '0': case VK_HOME: case VK_BACK:
            if(!mapOpen&&!help&&orbit.view==Action::Walk)activate({Action::RestartWalk});
            break;
        case 'C': if(!mapOpen&&!help)activate({Action::Cinema});break;
        case 'K':
            if(!mapOpen&&!help) activate({orbit.view==Action::ShuttleRide ? Action::ShuttlePov : Action::CameraAngle});
            break;
        case 'M': activate({Action::Map}); break;
        case 'P': if(!mapOpen && !help) activate({Action::HandTool}); break;
        case 'G': showMap(MapFilter::Gates); break;
        case 'N': if(mapOpen) activate({Action::RouteStart}); break;
        case 'O': if(mapOpen) activate({Action::RouteEnd}); break;
        case 'L': if(mapOpen) activate({Action::PlanRoute}); break;
        
        case 'X': activate({Action::Explore}); break;
        case 'B': if(!mapOpen && !help) activate({Action::TableHit}); break;
        case VK_UP: if(mapOpen) selectAdjacent(-1); break;
        case VK_DOWN: if(mapOpen) selectAdjacent(1); break;
        case VK_RETURN: if(mapOpen) goTo(selected); break;
        case 'F': if(!mapOpen && !help) activate({Action::UseExhibit}); break;
        case 'V': if(!mapOpen && !help) activate({Action::PlayMotion}); break;
        case 'J': activate({Action::Route}); break;
        case VK_SPACE: if(!mapOpen && !help) activate({Action::AutoWalk}); break;
        case 'T':
            dusk=!dusk; autoTime=false;
            renderConfig.timeOfDay=dusk ? 20.2f : 9.5f;
            break;
        case 'R':
            scene.reset(); autoWalk=dusk=autoTime=false; handTool=showUi=showLabels=true; renderConfig={};
            shuttleIndex=0; shuttleCabinPov=false; shuttleCabinBlend=0.f; shuttleSwapTimer=0.f; shuttleLookYaw=shuttleLookPitch=0;
            selected=0; mapView={};
            exploring=false; exploration={}; tableScore=0; lastTableHit=-10;
            routeName.clear(); routeStops.clear();
            chooseView(Action::Overview); break;
        case 'U':
            if(!mapOpen && !help) {
                showLabels=!showLabels;
                notice=showLabels ? L"已显示三维地标标签" : L"已隐藏三维地标标签（按 U 恢复）";
                noticeTime=2.2f;
            }
            break;
        case 'H': stopDrag(); hud.clearHitTargets(); showUi=!showUi; help=mapOpen=false; break;
        case VK_F1: activate({Action::Help}); break;
        case VK_F3: activate({Action::ToggleDebug}); break;
        case VK_F4: activate({Action::ToggleWireframe}); break;
        case VK_F12: activate({Action::Capture}); break;
        case VK_ESCAPE:
            stopDrag();
            if(help || mapOpen) hud.clearHitTargets();
            help=mapOpen=false;
            break;
        default: break;
        }
    }

    void frame(float dt,float rawDt) {
        const auto began=FrameTrace::Clock::now();
        elapsed+=dt;
        if(dt>.0001f) {
            const float alpha=1.f-std::exp(-rawDt*6.f);
            smoothMs+=(rawDt*1000.f-smoothMs)*alpha;
            smoothFps=1000.f/std::max(.001f,smoothMs);
        }
        if(autoTime && dt>0.f) {
            renderConfig.timeOfDay+=dt*.75f;
            if(renderConfig.timeOfDay>22.f) renderConfig.timeOfDay=6.0f;
            dusk=renderConfig.timeOfDay>=18.5f;
        }
        const float duskRamp=std::clamp((renderConfig.timeOfDay-17.2f)/2.2f,0.f,1.f);
        const float dawnRamp=std::clamp((7.2f-renderConfig.timeOfDay)/1.2f,0.f,1.f)*.38f;
        const float targetEvening=std::max(duskRamp,dawnRamp);
        setting+=(targetEvening-setting)*(1-std::exp(-dt*5.4f));
        if(dt>0.f) {
            const float targetCabin=shuttleCabinPov ? 1.f : 0.f;
            const float step=dt/.55f;
            if(shuttleCabinBlend<targetCabin) shuttleCabinBlend=std::min(targetCabin,shuttleCabinBlend+step);
            else if(shuttleCabinBlend>targetCabin) shuttleCabinBlend=std::max(targetCabin,shuttleCabinBlend-step);
            if(shuttleCabinBlend>0.001f && shuttleCabinBlend<0.999f) {
                const float decay=std::exp(-dt*7.5f);
                shuttleLookYaw*=decay;
                shuttleLookPitch*=decay;
            }
            if(shuttleSwapTimer>0.f) shuttleSwapTimer=std::max(0.f,shuttleSwapTimer-dt);
        }
        const bool controlling=!showUi || (!help && !mapOpen);
        const bool inWalk=(orbit.view==Action::Walk);
        const int manual=(controlling && inWalk) ? int(keys['W'])-int(keys['S']) : 0;
        if(manual && cinema.directing()) takeCamera();
        if(manual || scene.guideProgress()>=1.f) autoWalk=false;
        const int walking=controlling && autoWalk ? 1 : manual;
        if(controlling && !inWalk) {
            const float fwd=float(int(keys['W'])-int(keys['S']));
            const float strafe=float(int(keys['D'])-int(keys['A']));
            orbit.glide(fwd,strafe,dt,scene);
        }
        const float simulationDt=inWalk&&!controlling?0.f:dt;
        scene.update(simulationDt,walking,controlling ? int(keys['E'])-int(keys['Q']) : 0,controlling&&inWalk&&keys[VK_SHIFT]);
        const auto updated=FrameTrace::Clock::now();
        scene.compose();
        const auto composed=FrameTrace::Clock::now();
        const Exhibit active=currentExhibit();
        if(exploring && active==Exhibit::Doors && scene.exhibitActive(active)) exploration[0]=true;
        const auto swim=scene.swimState(active);
        const int laps=isSwimming(active) ? int(swim.clock/(active==Exhibit::NorthSwim ? 9.f : 7.6f)) : 0;
        if(exploring && laps>0) exploration[2]=true;
        const bool customBridge=scene.customRouteActive() && std::any_of(
            scene.customRoutePoints().begin(),scene.customRoutePoints().end(),[](Vec3 p){return p.y>2.f;});
        if(exploring && orbit.view==Action::Walk && scene.guideProgress()>.94f &&
           (customBridge || (!scene.customRouteActive() &&
            (scene.route()==plan::Route::Bridge || scene.route()==plan::Route::NewBridge))))
            exploration[3]=true;
        orbit.update(dt,scene.guideFacing(),underBridgeCanopy());
        orbit.advanceZoom(dt,{float(width),float(height)},scene);
        if(inWalk) {
            obstacles.sync(scene);
            cinema.update(dt,scene.guidePosition(),scene.guideFacing(),float(width)/std::max(1,height),obstacles,
                          orbit.camera(scene,float(width)/std::max(1,height)),!controlling,scene.guideProgress()>=.9999f,underBridgeCanopy(),scene.shuttleYieldShowcase(),scene.shuttleYieldTarget(),&scene);
            if(cinema.finished())autoWalk=false;
        }
        // 截图在 HUD 绘制完且前后缓冲交换之前读取。召南桥顶棚始终保留可见。
        const Camera camera=currentCamera();
        double gpuMs=-1;const GLuint query=timeQueries[queryIndex%4];
        if(query){
            GLint ready=0;if(queryIndex>=4)gl.GetQueryObjectiv(query,0x8867,&ready);
            if(ready){unsigned long long ns=0;gl.GetQueryObjectui64v(query,0x8866,&ns);gpuMs=double(ns)/1e6;}
            gl.BeginQuery(0x88BF,query);
        }
        renderer.render(scene,camera,width,height,elapsed,setting,
                        false,renderConfig);
        const auto rendered=FrameTrace::Clock::now();

        noticeTime=std::max(0.f,noticeTime-dt);
        if (showUi) {
            const Exhibit exhibit=currentExhibit();
            hud.render(width,height,{orbit.view,dusk,help,scene.ringDegrees(),scene.guideProgress(),camera,
                       noticeTime>0 && !capture ? notice : L"",mapOpen,autoWalk,scene.exhibitActive(exhibit),
                       filter,selected,destination,scene.route(),scene.guidePosition(),exhibit,
                       handTool,mapView,scene.sportsFloor(),scene.sportsPlaying(),scene.swimState(exhibit),
                       &renderer,scene.customRouteActive() ? &scene.customRoutePoints() : nullptr,
                       routeStart,routeEnd,routeName,routeStops,exploring,
                       int(std::count(exploration.begin(),exploration.end(),true)),laps,tableScore,scene.sportsTime(),
                       showLabels,showDebug,renderConfig,smoothFps,smoothMs,scene.depth(),int(scene.nodes.size()),
                       cinema.directing(),cinema.manual(),cinema.blocked()||cinema.safetyPaused(),cinema.angleMode(),
                       shuttleIndex,shuttleCabinPov,renderConfig.timeOfDay,autoTime});
        } else hud.clearHitTargets();
        if(drag==Drag::None) refreshInputCursor();

        if(capture) {
            capture=false;
            try {
                captureFrame(root,width,height);
                notice=L"已保存到程序目录的截图文件夹";
            } catch(const std::exception& error) {
                OutputDebugStringA(error.what());
                notice=L"截图保存失败，请检查目录权限";
            }
            noticeTime=3.0f;
        }
        if(query){gl.EndQuery(0x88BF);++queryIndex;}
        const auto drawn=FrameTrace::Clock::now();
        SwapBuffers(window.dc);
        const auto swapped=FrameTrace::Clock::now();
        frameTrace.record(walking?(keys[VK_SHIFT]?2:1):0,width,height,rawDt*1000.,
            FrameTrace::milliseconds(began,updated),FrameTrace::milliseconds(updated,composed),
            FrameTrace::milliseconds(composed,rendered),FrameTrace::milliseconds(rendered,drawn),FrameTrace::milliseconds(drawn,swapped),gpuMs);
    }
};

LRESULT CALLBACK windowProcedure(HWND window,UINT message,WPARAM wp,LPARAM lp) {
    if (message==WM_NCCREATE) {
        const auto* create=reinterpret_cast<const CREATESTRUCTW*>(lp);
        SetWindowLongPtrW(window,GWLP_USERDATA,reinterpret_cast<LONG_PTR>(create->lpCreateParams));
        return DefWindowProcW(window,message,wp,lp);
    }
    if (message==WM_NCDESTROY) {
        SetWindowLongPtrW(window,GWLP_USERDATA,0);
        return DefWindowProcW(window,message,wp,lp);
    }
    auto* app=reinterpret_cast<App*>(GetWindowLongPtrW(window,GWLP_USERDATA));
    return app ? app->input(window,message,wp,lp) : DefWindowProcW(window,message,wp,lp);
}

} // namespace
} // namespace campus

int WINAPI wWinMain(HINSTANCE instance,HINSTANCE,PWSTR,int showCommand) {
    using namespace campus;
    SetProcessDPIAware();
    try {
        App app(executableDirectory());
        const wchar_t* className=L"SzuYuehaiCampusGl";
        WNDCLASSW cls{};
        cls.style=CS_OWNDC;
        cls.lpfnWndProc=windowProcedure;
        cls.hInstance=instance;
        cls.hCursor=LoadCursorW(nullptr,IDC_ARROW);
        cls.hIcon=LoadIconW(nullptr,IDI_APPLICATION);
        cls.lpszClassName=className;
        if(!RegisterClassW(&cls)) throw std::runtime_error("Cannot register the window class.");
        RECT display{};
        SystemParametersInfoW(SPI_GETWORKAREA,0,&display,0);
        RECT requested{0,0,std::clamp(display.right-display.left-76L,640L,1600L),
                      std::clamp(display.bottom-display.top-98L,410L,1000L)};
        AdjustWindowRect(&requested,WS_OVERLAPPEDWINDOW,FALSE);
        const int windowW=requested.right-requested.left, windowH=requested.bottom-requested.top;
        const int x=display.left+std::max(0L,display.right-display.left-windowW)/2;
        const int y=display.top+std::max(0L,display.bottom-display.top-windowH)/2;
        HWND win=CreateWindowExW(0,className,L"2024150028_李泽文_期末大作业",WS_OVERLAPPEDWINDOW,
                                 x,y,windowW,windowH,nullptr,nullptr,instance,&app);
        if(!win) throw std::runtime_error("Cannot create the graphics window.");
        app.init(win);
        ShowWindow(win,showCommand);
        return app.run();
    } catch(const std::exception& error) {
        const int size=MultiByteToWideChar(CP_UTF8,0,error.what(),-1,nullptr,0);
        std::wstring wide(std::max(size,1),L'\0');
        if(size>0) MultiByteToWideChar(CP_UTF8,0,error.what(),-1,wide.data(),size);
        const std::wstring message=L"深大粤海校园漫游启动失败。\n请确认显卡支持 OpenGL 3.3，"
            L"并保留程序目录中的 assets 与 shaders。\n\n"+wide;
        MessageBoxW(nullptr,message.c_str(),L"深大粤海校园漫游",MB_OK|MB_ICONERROR);
        return 1;
    }
}
