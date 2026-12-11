#pragma once
#include "gl_api.hpp"
#include "render_visibility.hpp"
#include "scene.hpp"

#include <filesystem>
#include <string_view>
#include <unordered_map>

namespace campus {

class Program {
public:
    Program() = default;
    Program(const Program&) = delete;
    Program& operator=(const Program&) = delete;
    ~Program();
    void load(const std::filesystem::path& directory, const char* stem);
    void use() const { gl.UseProgram(handle); }
    GLint location(const char* name) const;
    void set(const char* n, int v) const { gl.Uniform1i(location(n),v); }
    void set(const char* n, float v) const { gl.Uniform1f(location(n),v); }
    void set(const char* n, Vec2 v) const { gl.Uniform2f(location(n),v.x,v.y); }
    void set(const char* n, Vec3 v) const { gl.Uniform3f(location(n),v.x,v.y,v.z); }
    void set(const char* n, float a,float b,float c,float d) const { gl.Uniform4f(location(n),a,b,c,d); }
    void set(const char* n, const Mat4& v) const { gl.UniformMatrix4fv(location(n),1,GL_FALSE,v.m); }

private:
    GLuint handle{};
    mutable std::unordered_map<std::string_view,GLint> uniforms;
};

struct RenderStats {
    int sceneDrawn=0, sceneCulled=0, reflectionDrawn=0, reflectionCulled=0;
    int shadowDrawn=0, shadowCulled=0, shadowSize=0;
    int reflectionWidth=0, reflectionHeight=0, samples=1;
};

struct RenderConfig {
    bool usePbr=true;
    bool shadows=true;
    bool reflection=true;
    bool wind=true;
    bool wireframe=false;
};

class Renderer {
public:
    ~Renderer();
    void init(const std::filesystem::path& root,const Scene& scene);
    void render(const Scene& scene,const Camera& camera,int w,int h,float time,float evening,
                bool openBridge,const RenderConfig& config={});
    const RenderStats& stats() const { return frameStats; }
    bool labelOccluded(const Camera& camera,Vec3 anchor) const;

private:
    struct GpuShape { GLuint array{}, buffer{}; GLsizei count{}; Bounds bounds{}; };
    struct BoundedItem { const DrawItem* item; Bounds world; };
    struct LabelOccluder {
        Bounds local,world;
        Mat4 inverse;
        int layer,material;
    };
    std::vector<GpuShape> meshes;
    std::vector<GLuint> images;
    std::vector<BoundedItem> frameItems;
    std::vector<LabelOccluder> labelOccluders;
    std::vector<const LabelOccluder*> activeOccluders;
    std::vector<bool> activeLayers;
    Program sceneProgram, depthProgram, skyProgram;
    GLuint depthFbo{}, depthTexture{}, mirrorFbo{}, mirrorTexture{}, mirrorDepth{}, emptyArray{};
    GLuint screenFbo{}, screenColor{}, screenDepth{};
    int mirrorWidth=0, mirrorHeight=0, shadowSide=0;
    int screenWidth=0, screenHeight=0, screenSamples=1, requestedSamples=1;
    int maxSamples=1, maxTexture=1024;
    static constexpr int qualityLevel=2;
    RenderStats frameStats;
    std::vector<const DrawItem*> glassSections;

    void cacheLabelOccluders(const Scene& scene);
    void prepareVisibility(const Scene& scene,const ViewFrustum& frustum,bool openBridge);
    void resizeShadow(int side);
    void resizeMirror(int width,int height);
    void resizeScreen(int w,int h,int samples);
    void sky(const Camera& camera,float aspect,Vec3 sun,float time,float evening,bool mirror);
    void depthPass(const Mat4& light,bool openBridge);
    void viewPass(const Scene& scene,const Camera& camera,const Mat4& light,Vec3 sun,
                  int w,int h,float aspect,float time,float evening,bool mirror,bool openBridge,
                  const RenderConfig& config);
    void draw(const DrawItem& item,const Material& material,bool windEnabled);
    void drawGeometry(int geometry);
};

} // namespace campus
