// ============================================================================
// renderer.cpp — OpenGL 3.3 Core 多通道实时渲染器
// 核心图形学要点：
//   1. 深度阴影通道（depthPass）：从太阳光源正交视锥生成 24 位深度阴影贴图，配合 texel 对齐消除抖动；
//   2. 平面反射通道（viewPass mirror=true）：沿水面 y=waterHeight 镜像变换相机并裁切水下实体；
//   3. 主场景通道：Cook-Torrance PBR 微表面光照 + 16-tap 旋转 Vogel 盘软阴影 + MSAA 多重采样；
//   4. 透明玻璃按距相机远近从后往前排序混合，并结合视锥剔除（ViewFrustum）跳过视野外批次。
// ============================================================================
#include "renderer.hpp"

#include <array>
#include <cstdint>
#include <fstream>
#include <iterator>
#include <stdexcept>

namespace campus {
Gl gl;

void Gl::load() {
#define RESOLVE(result, name, ...) \
    name = reinterpret_cast<decltype(name)>(wglGetProcAddress("gl" #name)); \
    if (!name || reinterpret_cast<std::uintptr_t>(name) <= 3 || \
        reinterpret_cast<std::uintptr_t>(name) == (std::uintptr_t)-1) \
        throw std::runtime_error("OpenGL 3.3 required. Entry point unavailable: gl" #name);
    GL_FUNCTIONS(RESOLVE)
#undef RESOLVE
}

namespace {
std::string readShader(const std::filesystem::path& file) {
    std::ifstream stream(file,std::ios::binary);
    if (!stream) throw std::runtime_error("Cannot open shaders/" + file.filename().string());
    return std::string(std::istreambuf_iterator<char>(stream),{});
}

GLuint compile(GLenum type,const std::filesystem::path& file) {
    const std::string source=readShader(file);
    const char* pointer=source.c_str();
    const GLuint shader=gl.CreateShader(type);
    gl.ShaderSource(shader,1,&pointer,nullptr);
    gl.CompileShader(shader);
    GLint ok=0, size=0;
    gl.GetShaderiv(shader,CompileStatus,&ok);
    if (ok) return shader;
    gl.GetShaderiv(shader,InfoLogLength,&size);
    std::string log(std::max(size,1),'\0');
    gl.GetShaderInfoLog(shader,size,nullptr,log.data());
    gl.DeleteShader(shader);
    throw std::runtime_error(file.filename().string() + ": " + log);
}

GLuint texture(const std::filesystem::path& file) {
    std::vector<unsigned char> rgba{255,255,255,255};
    int width=1, height=1;
    if (!file.empty()) {
        std::ifstream stream(file,std::ios::binary);
        std::array<unsigned char,18> h{};
        stream.read(reinterpret_cast<char*>(h.data()),h.size());
        width=h[12]+256*h[13];
        height=h[14]+256*h[15];
        const int channels=h[16]/8;
        if (!stream || h[1]!=0 || h[2]!=2 || width<1 || height<1 ||
            width>4096 || height>4096 || (channels!=3 && channels!=4) || (h[17]&0x10)) {
            throw std::runtime_error("Invalid uncompressed TGA: " + file.filename().string());
        }
        stream.ignore(h[0]);
        std::vector<unsigned char> raw(size_t(width)*height*channels);
        if(!stream.read(reinterpret_cast<char*>(raw.data()),raw.size()))
            throw std::runtime_error("Truncated texture: " + file.filename().string());
        rgba.resize(size_t(width)*height*4);
        const bool topOrigin=(h[17]&0x20)!=0;
        // TGA 按 BGR(A) 读入，上传时使用 RGBA 与 OpenGL 的左下原点。
        for (int y=0;y<height;++y) {
            const int srcY=topOrigin ? height-1-y : y;
            for (int x=0;x<width;++x) {
                const size_t from=(size_t(srcY)*width+x)*channels, to=(size_t(y)*width+x)*4;
                rgba[to]=raw[from+2]; rgba[to+1]=raw[from+1]; rgba[to+2]=raw[from];
                rgba[to+3]=channels==4 ? raw[from+3] : 255;
            }
        }
    }
    GLuint handle{};
    glGenTextures(1,&handle);
    glBindTexture(GL_TEXTURE_2D,handle);
    glTexImage2D(GL_TEXTURE_2D,0,Rgba8,width,height,0,GL_RGBA,GL_UNSIGNED_BYTE,rgba.data());
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,GL_REPEAT);
    gl.GenerateMipmap(GL_TEXTURE_2D);
    return handle;
}

void filter(GLint mode) {
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,mode);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,mode);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,ClampToEdge);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,ClampToEdge);
}

struct QualityProfile { int reflectionPercent, shadowPercent, minimumShadow, maximumShadow, samples; };
constexpr QualityProfile highQuality{75,185,1536,3072,4};

Bounds meshBounds(const Vertices& vertices) {
    Vec3 low=vertices.front().p, high=low;
    for (const Vertex& vertex:vertices) {
        const Vec3 p=vertex.p;
        low={std::min(low.x,p.x),std::min(low.y,p.y),std::min(low.z,p.z)};
        high={std::max(high.x,p.x),std::max(high.y,p.y),std::max(high.z,p.z)};
    }
    return {(low+high)*.5f,(high-low)*.5f};
}

// 阴影正交投影矩阵：随相机视距在局部高精与全校覆盖之间平滑插值，并按阴影纹素步长对齐中心抑制边缘闪烁。
Mat4 shadowProjection(const Camera& camera,Vec3 sun,int resolution) {
    const Vec3 campusCenter{-8,0,-4};
    const Vec3 focus{camera.at.x,0,camera.at.z};
    const float blend=std::clamp((length(camera.eye-camera.at)-30.f)/135.f,0.f,1.f);
    Vec3 target=focus*(1.f-blend)+campusCenter*blend;
    const float span=41.f+(132.f-41.f)*blend;
    const float vertical=39.f+(125.f-39.f)*blend;
    const Vec3 right=normalize(cross(sun*(-1.f),{0,1,0}));
    const Vec3 up=cross(right,sun*(-1.f));
    const float stepX=2.f*span/resolution, stepY=2.f*vertical/resolution;
    const float x=dot(target,right), y=dot(target,up);
    target=target+right*(std::round(x/stepX)*stepX-x)+up*(std::round(y/stepY)*stepY-y);
    return orthographic(-span,span,-vertical,vertical,4,405)*lookAt(target+sun*193.f,target,{0,1,0});
}
} // namespace

Program::~Program() {
    if (handle) gl.DeleteProgram(handle);
}
void Program::load(const std::filesystem::path& dir,const char* stem) {
    const GLuint vert=compile(VertexShader,dir/(std::string(stem)+".vert"));
    GLuint frag=0;
    try { frag=compile(FragmentShader,dir/(std::string(stem)+".frag")); }
    catch (...) { gl.DeleteShader(vert); throw; }

    handle=gl.CreateProgram();
    gl.AttachShader(handle,vert);
    gl.AttachShader(handle,frag);
    gl.LinkProgram(handle);
    gl.DeleteShader(vert);
    gl.DeleteShader(frag);
    GLint ok=0, size=0;
    gl.GetProgramiv(handle,LinkStatus,&ok);
    if (!ok) {
        gl.GetProgramiv(handle,InfoLogLength,&size);
        std::string log(std::max(size,1),'\0');
        gl.GetProgramInfoLog(handle,size,nullptr,log.data());
        throw std::runtime_error(std::string(stem) + ": " + log);
    }
}
GLint Program::location(const char* name) const {
    auto found=uniforms.find(name);
    if (found!=uniforms.end()) return found->second;
    return uniforms.emplace(name,gl.GetUniformLocation(handle,name)).first->second;
}

Renderer::~Renderer() {
    for(const GpuShape& shape:meshes) {
        if (shape.buffer) gl.DeleteBuffers(1,&shape.buffer);
        if (shape.array) gl.DeleteVertexArrays(1,&shape.array);
    }
    if (!images.empty()) glDeleteTextures(GLsizei(images.size()),images.data());
    if (emptyArray) gl.DeleteVertexArrays(1,&emptyArray);
    if (depthTexture) glDeleteTextures(1,&depthTexture);
    if (mirrorTexture) glDeleteTextures(1,&mirrorTexture);
    if (depthFbo) gl.DeleteFramebuffers(1,&depthFbo);
    if (mirrorFbo) gl.DeleteFramebuffers(1,&mirrorFbo);
    if (mirrorDepth) gl.DeleteRenderbuffers(1,&mirrorDepth);
    if (screenFbo) gl.DeleteFramebuffers(1,&screenFbo);
    if (screenColor) gl.DeleteRenderbuffers(1,&screenColor);
    if (screenDepth) gl.DeleteRenderbuffers(1,&screenDepth);
}

void Renderer::init(const std::filesystem::path& root,const Scene& scene) {
    const auto shaders=root/"shaders";
    sceneProgram.load(shaders,"scene");
    depthProgram.load(shaders,"depth");
    skyProgram.load(shaders,"sky");
    meshes.resize(scene.shapes.size());
    for (size_t i=0;i<meshes.size();++i) {
        const Vertices& vertices=scene.shapes[i];
        if(vertices.empty()) continue;
        GpuShape& shape=meshes[i];
        gl.GenVertexArrays(1,&shape.array);
        gl.BindVertexArray(shape.array);
        gl.GenBuffers(1,&shape.buffer);
        gl.BindBuffer(ArrayBuffer,shape.buffer);
        gl.BufferData(ArrayBuffer,std::ptrdiff_t(vertices.size()*sizeof(Vertex)),vertices.data(),StaticDraw);
        gl.EnableVertexAttribArray(0);
        gl.VertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,sizeof(Vertex),(void*)offsetof(Vertex,p));
        gl.EnableVertexAttribArray(1);
        gl.VertexAttribPointer(1,3,GL_FLOAT,GL_FALSE,sizeof(Vertex),(void*)offsetof(Vertex,n));
        gl.EnableVertexAttribArray(2);
        gl.VertexAttribPointer(2,2,GL_FLOAT,GL_FALSE,sizeof(Vertex),(void*)offsetof(Vertex,uv));
        shape.count=GLsizei(vertices.size());
        shape.bounds=meshBounds(vertices);
    }
    cacheLabelOccluders(scene);
    gl.GenVertexArrays(1,&emptyArray);
    for (const auto& filename:scene.textures)
        images.push_back(texture(filename.empty() ? std::filesystem::path{} : root/"assets"/filename));

    gl.GenFramebuffers(1,&depthFbo);
    gl.BindFramebuffer(Framebuffer,depthFbo);
    glGenTextures(1,&depthTexture);
    glBindTexture(GL_TEXTURE_2D,depthTexture);
    filter(GL_NEAREST);
    gl.FramebufferTexture2D(Framebuffer,DepthAttachment,GL_TEXTURE_2D,depthTexture,0);
    glDrawBuffer(GL_NONE);
    glReadBuffer(GL_NONE);
    gl.GenFramebuffers(1,&mirrorFbo);
    glGenTextures(1,&mirrorTexture);
    gl.GenRenderbuffers(1,&mirrorDepth);
    GLint supported=0, textureLimit=0;
    glGetIntegerv(MaximumSamples,&supported);
    glGetIntegerv(GL_MAX_TEXTURE_SIZE,&textureLimit);
    maxSamples=std::clamp(supported,1,4);
    maxTexture=std::max(1,int(textureLimit));
    if (maxSamples>1) {
        gl.GenFramebuffers(1,&screenFbo);
        gl.GenRenderbuffers(1,&screenColor);
        gl.GenRenderbuffers(1,&screenDepth);
        glEnable(Multisample);
    }
    gl.BindFramebuffer(Framebuffer,0);
    glClearDepth(1);
    glDepthFunc(GL_LEQUAL);
    glCullFace(GL_BACK);
    sceneProgram.use();
    sceneProgram.set("uAlbedo",0);
    sceneProgram.set("uShadow",1);
    sceneProgram.set("uMirror",2);
}

void Renderer::resizeShadow(int side) {
    if (side==shadowSide) return;
    gl.ActiveTexture(Texture0);
    glBindTexture(GL_TEXTURE_2D,depthTexture);
    glTexImage2D(GL_TEXTURE_2D,0,DepthComponent24,side,side,0,GL_DEPTH_COMPONENT,GL_UNSIGNED_INT,nullptr);
    gl.BindFramebuffer(Framebuffer,depthFbo);
    if (gl.CheckFramebufferStatus(Framebuffer)!=FbComplete)
        throw std::runtime_error("Cannot initialize the shadow depth buffer.");
    shadowSide=side;
    gl.BindFramebuffer(Framebuffer,0);
}

void Renderer::resizeMirror(int width,int height) {
    if (width==mirrorWidth && height==mirrorHeight) return;
    mirrorWidth=width; mirrorHeight=height;
    gl.ActiveTexture(Texture0);
    glBindTexture(GL_TEXTURE_2D,mirrorTexture);
    glTexImage2D(GL_TEXTURE_2D,0,Rgba8,width,height,0,GL_RGBA,GL_UNSIGNED_BYTE,nullptr);
    filter(GL_LINEAR);
    gl.BindRenderbuffer(Renderbuffer,mirrorDepth);
    gl.RenderbufferStorage(Renderbuffer,DepthComponent24,width,height);
    gl.BindFramebuffer(Framebuffer,mirrorFbo);
    gl.FramebufferTexture2D(Framebuffer,ColorAttachment0,GL_TEXTURE_2D,mirrorTexture,0);
    gl.FramebufferRenderbuffer(Framebuffer,DepthAttachment,Renderbuffer,mirrorDepth);
    glDrawBuffer(ColorAttachment0);
    if (gl.CheckFramebufferStatus(Framebuffer)!=FbComplete)
        throw std::runtime_error("Cannot initialize the reflecting pool buffer.");
    gl.BindFramebuffer(Framebuffer,0);
}

void Renderer::resizeScreen(int w,int h,int samples) {
    if (w==screenWidth && h==screenHeight && samples==requestedSamples) return;
    screenWidth=w; screenHeight=h;
    requestedSamples=samples;
    screenSamples=1;
    if (!screenFbo || samples<=1) return;
    gl.BindFramebuffer(Framebuffer,screenFbo);
    gl.BindRenderbuffer(Renderbuffer,screenColor);
    gl.RenderbufferStorageMultisample(Renderbuffer,samples,Rgba8,w,h);
    gl.FramebufferRenderbuffer(Framebuffer,ColorAttachment0,Renderbuffer,screenColor);
    gl.BindRenderbuffer(Renderbuffer,screenDepth);
    gl.RenderbufferStorageMultisample(Renderbuffer,samples,DepthComponent24,w,h);
    gl.FramebufferRenderbuffer(Framebuffer,DepthAttachment,Renderbuffer,screenDepth);
    glDrawBuffer(ColorAttachment0);
    // 显存或驱动限制时允许直接绘制到窗口。缩放窗口或切换画质时重试。
    if (gl.CheckFramebufferStatus(Framebuffer)==FbComplete) {
        constexpr GLenum SampleCount=0x80A9; // GL_SAMPLES
        GLint active=0;
        glGetIntegerv(SampleCount,&active);
        screenSamples=std::max(1,int(active));
    }
    gl.BindFramebuffer(Framebuffer,0);
}

void Renderer::cacheLabelOccluders(const Scene& scene) {
    std::vector<Mat4> transforms(scene.nodes.size());
    activeLayers.resize(1,true);
    for (size_t i=0;i<scene.nodes.size();++i) {
        const Node& node=scene.nodes[i];
        const Mat4 world=node.parent<0 ? node.local : transforms[node.parent]*node.local;
        transforms[i]=world;
        if (node.layer>=int(activeLayers.size())) activeLayers.resize(node.layer+1);
        if (node.moving || node.geometry!=Cube || scene.materials[node.material].surface!=Matte) continue;

        const Vec3 x{world.m[0],world.m[1],world.m[2]}, y{world.m[4],world.m[5],world.m[6]};
        const Vec3 z{world.m[8],world.m[9],world.m[10]};
        const Vec3 scale{length(x),length(y),length(z)};
        Bounds local=meshes[node.geometry].bounds;
        // 只用有足够厚度的原始墙体或楼体作为遮挡体，室内薄片和合批不参与。
        if (scale.x*local.half.x<.65f || scale.y*local.half.y<.50f || scale.z*local.half.z<.65f)
            continue;
        Mat4 inverse;
        if (!inverseAffine(world,inverse)) continue;
        local.half=local.half-Vec3{.08f/scale.x,.08f/scale.y,.08f/scale.z};
        labelOccluders.push_back({local,transformBounds(local,world),inverse,node.layer,node.material});
    }
}

void Renderer::prepareVisibility(const Scene& scene,const ViewFrustum& frustum,bool openBridge) {
    frameItems.clear();
    frameItems.reserve(scene.drawItems.size());
    std::fill(activeLayers.begin(),activeLayers.end(),false);
    for (const DrawItem& item:scene.drawItems) {
        const GpuShape& shape=meshes[item.geometry];
        if (shape.count==0) continue;
        frameItems.push_back({&item,transformBounds(shape.bounds,item.world)});
        activeLayers[item.layer]=true;
    }

    activeOccluders.clear();
    const bool gymSection=scene.exhibitActive(Exhibit::GymSection);
    for (const LabelOccluder& box:labelOccluders) {
        if (activeLayers[box.layer] && !(openBridge && box.material==BridgeRoof) &&
            !(gymSection && box.material==GymRoof) && frustum.intersects(box.world))
            activeOccluders.push_back(&box);
    }
}

bool Renderer::labelOccluded(const Camera& camera,Vec3 anchor) const {
    const Vec3 ray=anchor-camera.eye;
    const float distance=length(ray);
    if (distance<2.f) return false;
    // 缩短射线末端，标签仍可标注其所在的同一栋楼。
    const float endpointMargin=std::clamp(distance*.025f,.55f,2.2f);
    const Vec3 end=anchor-ray*(endpointMargin/distance);
    for (const LabelOccluder* box:activeOccluders) {
        const Vec3 gap=anchor-box->world.center;
        if (std::abs(gap.x)<=box->world.half.x && std::abs(gap.z)<=box->world.half.z &&
            gap.y>=-box->world.half.y) continue;
        if (!intersectsSegment(box->world,camera.eye,end)) continue;
        const Vec3 eye=transformPoint(box->inverse,camera.eye);
        if (!box->local.contains(eye) &&
            intersectsSegment(box->local,eye,transformPoint(box->inverse,end))) return true;
    }
    return false;
}

void Renderer::drawGeometry(int geometry) {
    const auto& shape=meshes[geometry];
    gl.BindVertexArray(shape.array);
    glDrawArrays(GL_TRIANGLES,0,shape.count);
}

void Renderer::depthPass(const Mat4& light,bool openBridge) {
    // 离屏深度通道以光源为观察点，供主片元着色器查阅遮挡关系。
    gl.BindFramebuffer(Framebuffer,depthFbo);
    glViewport(0,0,shadowSide,shadowSide);
    glClear(GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_CULL_FACE);
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1.4f,2.8f);
    depthProgram.use();
    depthProgram.set("uLightProjection",light);
    const GLint model=depthProgram.location("uModel");
    const ViewFrustum frustum(light);
    for(const BoundedItem& data:frameItems) {
        const DrawItem& item=*data.item;
        if (!item.shadow || (openBridge && item.material==BridgeRoof)) continue;
        if (!frustum.intersects(data.world)) {
            ++frameStats.shadowCulled;
            continue;
        }
        gl.UniformMatrix4fv(model,1,GL_FALSE,item.world.m);
        drawGeometry(item.geometry);
        ++frameStats.shadowDrawn;
    }
    glDisable(GL_POLYGON_OFFSET_FILL);
}

void Renderer::sky(const Camera& camera,float aspect,Vec3 sun,float time,float evening,bool mirror) {
    const Vec3 forward=normalize(camera.at-camera.eye);
    const Vec3 right=normalize(cross(forward,{0,1,0}));
    const Vec3 up=cross(right,forward);
    const Vec3 m{1,mirror ? -1.f : 1.f,1};
    const auto flip=[m](Vec3 p) { return Vec3{p.x,p.y*m.y,p.z}; };
    const float t=std::tan(camera.fov*.5f);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);
    skyProgram.use();
    skyProgram.set("uForward",flip(forward));
    skyProgram.set("uRight",flip(right));
    skyProgram.set("uUp",flip(up));
    skyProgram.set("uRayScale",Vec2{t*aspect,t});
    skyProgram.set("uSun",sun);
    skyProgram.set("uEvening",evening);
    skyProgram.set("uTime",time);
    gl.BindVertexArray(emptyArray);
    glDrawArrays(GL_TRIANGLES,0,3);
    glDepthMask(GL_TRUE);
    glDepthFunc(GL_LESS);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_CULL_FACE);
}

void Renderer::draw(const DrawItem& item,const Material& material,bool windEnabled) {
    sceneProgram.set("uModel",item.world);
    sceneProgram.set("uTint",material.tint);
    sceneProgram.set("uMaterial",material.roughness,material.metalness,material.emission,material.opacity);
    sceneProgram.set("uTiling",material.repeat);
    sceneProgram.set("uSurface",int(material.surface));
    sceneProgram.set("uToon",material.toon?1:0);
    if(material.toon)glDisable(GL_CULL_FACE);
    float detail=0.f;
    switch (item.material) {
        case Stone: case Paving: case RoofStone: case BaseStone: case MountainRock: detail=.092f; break;
        case Brick: case Road: case Bark: detail=.112f; break;
        case CourtWood: detail=.044f; break;
        case Concrete: detail=.035f; break;
        case Plaster: detail=.015f; break;
        default: break;
    }
    sceneProgram.set("uDetail",detail);
    // 草地和坪地启用世界空间双尺度混合消除平铺条纹；树冠/花丛启用微风顶点摆动；窗格在蓝调下点亮暖光。
    const int terrainBlend=(item.material==Grass || item.material==Lawn) ? 1 : 0;
    float wind=0.f;
    if (windEnabled) {
        if (item.material==LeafDeep || item.material==LeafMid || item.material==LeafLight) wind=0.065f;
        else if (item.material==AzaleaPink) wind=0.042f;
    }
    float windowGlow=0.f;
    if (item.material==WindowDark) windowGlow=0.92f;
    else if (item.material==WindowPale) windowGlow=0.75f;
    else if (item.material==GlassBlue) windowGlow=0.58f;
    sceneProgram.set("uTerrainBlend",terrainBlend);
    sceneProgram.set("uWind",wind);
    sceneProgram.set("uWindowGlow",windowGlow);
    glBindTexture(GL_TEXTURE_2D,images[material.texture]);
    drawGeometry(item.geometry);
    if(material.toon)glEnable(GL_CULL_FACE);
}

// 先绘不透明场景，再在远平面补天空：早深度测试跳过被场景遮住的昂贵云层着色。
// 透明玻璃仍在天空之后由远及近绘制，保持窗口与水面反射的背景正确。
void Renderer::viewPass(const Scene& scene,const Camera& camera,const Mat4& light,Vec3 sun,
                        int w,int h,float aspect,float time,float evening,bool mirror,bool openBridge,
                        const RenderConfig& config) {
    gl.BindFramebuffer(Framebuffer,mirror ? mirrorFbo : screenSamples>1 ? screenFbo : 0);
    glViewport(0,0,w,h);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
    glDepthFunc(GL_LESS);
    glEnable(GL_CULL_FACE);
    glDisable(GL_BLEND);
    glClear(GL_DEPTH_BUFFER_BIT|GL_COLOR_BUFFER_BIT);
    const bool wire=!mirror && config.wireframe;
    if (wire) glPolygonMode(GL_FRONT_AND_BACK,GL_LINE);

    // 将所有反射坐标变换到 y = waterHeight 的镜面另一侧。
    const Mat4 reflection=translation({0,2*Scene::waterHeight,0})*scaling({1,-1,1});
    const Mat4 vp=perspective(camera.fov,aspect,camera.nearPlane(),Camera::farPlane)*
                  camera.view()*(mirror ? reflection : identity());
    const Vec3 eye=mirror ? transformPoint(reflection,camera.eye) : camera.eye;
    glFrontFace(mirror ? GL_CW : GL_CCW);
    sceneProgram.use();
    sceneProgram.set("uViewProjection",vp);
    sceneProgram.set("uLightProjection",light);
    sceneProgram.set("uEye",eye);
    sceneProgram.set("uSun",sun);
    sceneProgram.set("uTime",time);
    sceneProgram.set("uEvening",evening);
    sceneProgram.set("uGallery",scene.galleryPower());
    sceneProgram.set("uGalleryPosition",scene.galleryPosition());
    sceneProgram.set("uLobbyLightPosition",scene.lobbyLightPosition());
    sceneProgram.set("uViewport",Vec2{float(w),float(h)});
    sceneProgram.set("uCutY",mirror ? Scene::waterHeight+.002f : -200.f);
    sceneProgram.set("uQuality",mirror ? std::min(qualityLevel,1) : qualityLevel);
    sceneProgram.set("uNearDetail",mirror ? 0 : 1);
    sceneProgram.set("uUsePbr",config.usePbr ? 1 : 0);
    sceneProgram.set("uUseShadow",config.shadows ? 1 : 0);
    sceneProgram.set("uUseMirror",(!mirror && config.reflection) ? 1 : 0);
    gl.ActiveTexture(Texture0+1);
    glBindTexture(GL_TEXTURE_2D,depthTexture);
    gl.ActiveTexture(Texture0+2);
    glBindTexture(GL_TEXTURE_2D,mirror ? 0 : mirrorTexture);
    gl.ActiveTexture(Texture0);

    glassSections.clear();
    const ViewFrustum frustum(vp);
    int& drawn=mirror ? frameStats.reflectionDrawn : frameStats.sceneDrawn;
    int& culled=mirror ? frameStats.reflectionCulled : frameStats.sceneCulled;
    for (const BoundedItem& data:frameItems) {
        const DrawItem& item=*data.item;
        if (openBridge && item.material==BridgeRoof) continue;
        const Material& material=scene.materials[item.material];
        if (mirror && material.surface==Water) continue;
        if (!frustum.intersects(data.world) ||
            (mirror && data.world.center.y+data.world.half.y<Scene::waterHeight+.002f)) {
            ++culled;
            continue;
        }
        if (material.surface==Glazing) glassSections.push_back(&item);
        else {
            draw(item,material,config.wind);
            ++drawn;
        }
    }
    if(wire)glPolygonMode(GL_FRONT_AND_BACK,GL_FILL);
    sky(camera,aspect,sun,time,evening,mirror);
    if(wire)glPolygonMode(GL_FRONT_AND_BACK,GL_LINE);
    sceneProgram.use();
    std::sort(glassSections.begin(),glassSections.end(),[this,eye](const DrawItem* a,const DrawItem* b) {
        const Vec3 d=transformPoint(a->world,meshes[a->geometry].bounds.center)-eye;
        const Vec3 e=transformPoint(b->world,meshes[b->geometry].bounds.center)-eye;
        return dot(d,d)>dot(e,e);
    });
    glEnable(GL_BLEND);
    glDisable(GL_CULL_FACE);
    glDepthMask(GL_FALSE);
    glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
    for (const DrawItem* item:glassSections) draw(*item,scene.materials[item->material],config.wind);
    drawn+=int(glassSections.size());
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glEnable(GL_CULL_FACE);
    glFrontFace(GL_CCW);
    if (wire) glPolygonMode(GL_FRONT_AND_BACK,GL_FILL);
}

void Renderer::render(const Scene& scene,const Camera& camera,int w,int h,float time,float evening,
                      bool openBridge,const RenderConfig& config) {
    // Skin once per frame; every rendering pass uses this same deformed mesh.
    for(int id:scene.dynamicShapes){
        const auto&vertices=scene.shapes[id];auto&mesh=meshes[id];
        gl.BindBuffer(ArrayBuffer,mesh.buffer);
        gl.BufferData(ArrayBuffer,std::ptrdiff_t(vertices.size()*sizeof(Vertex)),vertices.data(),StreamDraw);
        mesh.bounds=meshBounds(vertices);
    }
    const QualityProfile profile=highQuality;
    const int scaled=std::max(w,h)*profile.shadowPercent/100;
    const int quantized=((scaled+127)/128)*128;
    resizeShadow(std::min(maxTexture,std::clamp(quantized,profile.minimumShadow,profile.maximumShadow)));
    resizeScreen(w,h,std::min(profile.samples,maxSamples));
    frameStats={};
    frameStats.shadowSize=config.shadows ? shadowSide : 0;
    frameStats.samples=screenSamples;
    const Vec3 sun=normalize(Vec3{-.49f,.76f,.55f}*(1-evening)+Vec3{-.71f,.26f,.39f}*evening);
    const Mat4 light=shadowProjection(camera,sun,shadowSide);
    const float aspect=float(w)/h;
    const ViewFrustum visible(perspective(camera.fov,aspect,camera.nearPlane(),Camera::farPlane)*camera.view());
    prepareVisibility(scene,visible,openBridge);
    if (config.shadows) depthPass(light,openBridge);
    const bool waterVisible=config.reflection && std::any_of(frameItems.begin(),frameItems.end(),[&](const BoundedItem& data) {
        return scene.materials[data.item->material].surface==Water && visible.intersects(data.world);
    });
    if (waterVisible) {
        const float scale=std::min(profile.reflectionPercent*.01f,float(maxTexture)/std::max(w,h));
        resizeMirror(std::max(1,int(w*scale)),std::max(1,int(h*scale)));
        frameStats.reflectionWidth=mirrorWidth;
        frameStats.reflectionHeight=mirrorHeight;
        viewPass(scene,camera,light,sun,mirrorWidth,mirrorHeight,aspect,time,evening,true,openBridge,config);
    }
    viewPass(scene,camera,light,sun,w,h,aspect,time,evening,false,openBridge,config);
    if (screenSamples>1) {
        // 解析多重采样颜色，再由 HUD 在窗口帧缓冲上叠加文字。
        gl.BindFramebuffer(ReadFramebuffer,screenFbo);
        gl.BindFramebuffer(DrawFramebuffer,0);
        gl.BlitFramebuffer(0,0,w,h,0,0,w,h,GL_COLOR_BUFFER_BIT,GL_NEAREST);
        gl.BindFramebuffer(Framebuffer,0);
    }
}

} // namespace campus
