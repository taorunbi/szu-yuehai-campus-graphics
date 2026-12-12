#pragma once
#include "scene.hpp"
#include "render_visibility.hpp"
#include <vector>
#include <map>

namespace campus {
struct CameraTriangle {Vec3 a,b,c;int geometry=0,layer=0;bool transparent=false;};
// Independent of rendering, previous camera frusta and GPU buffers.
class CameraObstacles {
public:
 void rebuild(const Scene& scene);
 void sync(const Scene& scene);
 void setTriangles(std::vector<CameraTriangle> fixed,std::vector<CameraTriangle> moving);
 void addSolidBox(const Mat4&world,int layer=0,int material=-1,int kind=Cube);
 bool staticBlocked(Vec3 a,Vec3 b,float radius) const;
 bool blocked(Vec3 from,Vec3 to,float radius=0) const;
 bool safe(const Camera& camera,Vec3 root,float aspect) const;
 mutable unsigned tests=0;
 mutable CameraTriangle lastHit{};
 std::size_t triangleCount()const{return fixed.triangles.size()+moving.triangles.size();}
 std::size_t movingTriangleCount()const{return moving.triangles.size();}
private:
 struct Branch {Bounds box;int begin=0,end=0,left=-1,right=-1;};
 struct Tree {
  std::vector<CameraTriangle> triangles;std::vector<Branch> branches;
  void build(std::vector<CameraTriangle> input);
  int split(int begin,int end);
 } fixed,moving;
 std::vector<bool> activeGeometry,activeLayers;
 std::vector<bool> activeMaterials;
 struct Solid {Mat4 inverse;int layer,material,kind;};
 std::vector<Solid> solids;
 std::map<std::pair<int,int>,std::vector<int>> solidCells;
 std::vector<int> mobileNodes,dynamicWorldNodes;
 struct Instance {Bounds bounds;Mat4 inverse;int geometry;float radiusScale;bool transparent;};
 std::map<int,Tree> mobileMeshes;
 std::vector<Instance> instances;
 std::vector<Mat4> worlds;
 std::vector<CameraTriangle> mobileBuffer;
 bool intersects(const Tree& tree,int branch,Vec3 from,Vec3 to,float radius)const;
 struct ClipPlane {Vec3 normal;float offset;};
 bool volumeIntersects(const Tree&tree,int branch,const std::array<ClipPlane,5>&planes)const;
 bool silhouetteBlocked(Vec3 eye,Vec3 root,Vec3 right)const;
 bool occupied(Vec3 point,bool includeMobile=true)const;
 static bool collidable(const Scene& scene,int geometry,int material);
};
} // namespace campus
