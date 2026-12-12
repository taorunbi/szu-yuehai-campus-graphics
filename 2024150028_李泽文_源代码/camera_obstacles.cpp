#include "camera_obstacles.hpp"
#include <limits>

namespace campus {
namespace {
float axis(Vec3 p,int i){return i==0?p.x:i==1?p.y:p.z;}
Bounds triangleBounds(const CameraTriangle&t){
 Vec3 lo{std::min({t.a.x,t.b.x,t.c.x}),std::min({t.a.y,t.b.y,t.c.y}),std::min({t.a.z,t.b.z,t.c.z})};
 Vec3 hi{std::max({t.a.x,t.b.x,t.c.x}),std::max({t.a.y,t.b.y,t.c.y}),std::max({t.a.z,t.b.z,t.c.z})};return {(lo+hi)*.5f,(hi-lo)*.5f};
}
float pointTriangle(Vec3 p,const CameraTriangle&t){
 const Vec3 ab=t.b-t.a,ac=t.c-t.a,ap=p-t.a;
 const float d1=dot(ab,ap),d2=dot(ac,ap);
 if(d1<=0&&d2<=0)return dot(ap,ap);
 const Vec3 bp=p-t.b;const float d3=dot(ab,bp),d4=dot(ac,bp);
 if(d3>=0&&d4<=d3)return dot(bp,bp);
 const float vc=d1*d4-d3*d2;
 if(vc<=0&&d1>=0&&d3<=0){Vec3 d=p-(t.a+ab*(d1/(d1-d3)));return dot(d,d);}
 const Vec3 cp=p-t.c;const float d5=dot(ab,cp),d6=dot(ac,cp);
 if(d6>=0&&d5<=d6)return dot(cp,cp);
 const float vb=d5*d2-d1*d6;
 if(vb<=0&&d2>=0&&d6<=0){Vec3 d=p-(t.a+ac*(d2/(d2-d6)));return dot(d,d);}
 const float va=d3*d6-d5*d4;
 if(va<=0&&(d4-d3)>=0&&(d5-d6)>=0){Vec3 d=p-(t.b+(t.c-t.b)*((d4-d3)/((d4-d3)+(d5-d6))));return dot(d,d);}
 const float sum=va+vb+vc;if(std::abs(sum)<1e-15f)return std::min({dot(ap,ap),dot(bp,bp),dot(cp,cp)});
 Vec3 d=p-(t.a+ab*(vb/sum)+ac*(vc/sum));return dot(d,d);
}
float segmentDistance(Vec3 a,Vec3 b,Vec3 c,Vec3 d){
 const Vec3 u=b-a,v=d-c,w=a-c;const float uu=dot(u,u),vv=dot(v,v),uv=dot(u,v),uw=dot(u,w),vw=dot(v,w);
 float s=0,t=0;const float den=uu*vv-uv*uv;
 if(uu<1e-12f){t=vv>1e-12f?std::clamp(vw/vv,0.f,1.f):0;}
 else if(vv<1e-12f){s=std::clamp(-uw/uu,0.f,1.f);}
 else {s=den>1e-12f?std::clamp((uv*vw-vv*uw)/den,0.f,1.f):0;t=(uv*s+vw)/vv;if(t<0){t=0;s=std::clamp(-uw/uu,0.f,1.f);}else if(t>1){t=1;s=std::clamp((uv-uw)/uu,0.f,1.f);}}
 const Vec3 diff=w+u*s-v*t;return dot(diff,diff);
}
bool triangleHit(const CameraTriangle&t,Vec3 a,Vec3 b,float r){
 const Vec3 d=b-a,e1=t.b-t.a,e2=t.c-t.a,h=cross(d,e2);const float det=dot(e1,h);
 if(std::abs(det)>1e-9f){const float inv=1/det;const Vec3 s=a-t.a;const float u=dot(s,h)*inv;
  if(u>=0&&u<=1){const Vec3 q=cross(s,e1);const float v=dot(d,q)*inv,k=dot(e2,q)*inv;if(v>=0&&u+v<=1&&k>=0&&k<=1)return true;}}
 const float distance=std::min({pointTriangle(a,t),pointTriangle(b,t),segmentDistance(a,b,t.a,t.b),segmentDistance(a,b,t.b,t.c),segmentDistance(a,b,t.c,t.a)});
 return distance<=r*r+1e-10f;
}
void append(std::vector<CameraTriangle>& out,const Scene&s,int g,int layer,const Mat4&m,bool transparent=false){
 const auto&v=s.shapes[g];for(std::size_t i=0;i+2<v.size();i+=3){CameraTriangle t{transformPoint(m,v[i].p),transformPoint(m,v[i+1].p),transformPoint(m,v[i+2].p),g,layer,transparent};if(length(cross(t.b-t.a,t.c-t.a))>1e-9f)out.push_back(t);}
}
}
void CameraObstacles::Tree::build(std::vector<CameraTriangle> input){triangles=std::move(input);branches.clear();if(!triangles.empty())split(0,int(triangles.size()));}
int CameraObstacles::Tree::split(int begin,int end){
 Vec3 lo{1e20f,1e20f,1e20f},hi{-1e20f,-1e20f,-1e20f};
 for(int i=begin;i<end;++i){auto b=triangleBounds(triangles[i]);auto a=b.center-b.half,c=b.center+b.half;lo={std::min(lo.x,a.x),std::min(lo.y,a.y),std::min(lo.z,a.z)};hi={std::max(hi.x,c.x),std::max(hi.y,c.y),std::max(hi.z,c.z)};}
 const int n=int(branches.size());branches.push_back({{(lo+hi)*.5f,(hi-lo)*.5f},begin,end});
 if(end-begin>8){const Vec3 size=hi-lo;const int dimension=size.x>size.y?(size.x>size.z?0:2):(size.y>size.z?1:2),mid=(begin+end)/2;
  std::nth_element(triangles.begin()+begin,triangles.begin()+mid,triangles.begin()+end,[dimension](const auto&a,const auto&b){return axis(a.a+a.b+a.c,dimension)<axis(b.a+b.b+b.c,dimension);});
  const int left=split(begin,mid),right=split(mid,end);branches[n].left=left;branches[n].right=right;}
 return n;
}
void CameraObstacles::setTriangles(std::vector<CameraTriangle>a,std::vector<CameraTriangle>b){fixed.build(std::move(a));moving.build(std::move(b));instances.clear();mobileMeshes.clear();activeGeometry.clear();activeLayers.clear();activeMaterials.clear();solids.clear();solidCells.clear();}
void CameraObstacles::addSolidBox(const Mat4&world,int layer,int material,int kind){
 Mat4 inverse;if(!inverseAffine(world,inverse))return;const int id=int(solids.size());solids.push_back({inverse,layer,material,kind});
 const Bounds b=transformBounds({{},{.5f,.5f,.5f}},world);const Vec3 lo=b.center-b.half,hi=b.center+b.half;
 for(int x=int(std::floor(lo.x/8));x<=int(std::floor(hi.x/8));++x)for(int z=int(std::floor(lo.z/8));z<=int(std::floor(hi.z/8));++z)solidCells[{x,z}].push_back(id);
}
bool CameraObstacles::collidable(const Scene&s,int g,int m){
 if(g<0||m<0||m>=int(s.materials.size())||g>=int(s.shapes.size())||m>=Paint::Count)return false;
 if(std::find(s.dynamicShapes.begin(),s.dynamicShapes.end(),g)!=s.dynamicShapes.end())return false;
 const auto&mat=s.materials[m];
 return mat.surface!=Water&&mat.surface!=Decal&&m!=LeafDeep&&m!=LeafMid&&m!=LeafLight&&m!=AzaleaPink&&m!=Light&&m!=GardenBorder;
}
void CameraObstacles::rebuild(const Scene&s){
 std::vector<CameraTriangle> ts;for(const auto&i:s.cameraStaticItems())if(collidable(s,i.geometry,i.material))append(ts,s,i.geometry,i.layer,i.world,s.materials[i.material].surface==Glazing);
 fixed.build(std::move(ts));mobileNodes.clear();mobileMeshes.clear();
 for(int i=0;i<int(s.nodes.size());++i){const auto&n=s.nodes[i];if(n.moving&&collidable(s,n.geometry,n.material)){
  mobileNodes.push_back(i);if(!mobileMeshes.count(n.geometry)){std::vector<CameraTriangle> vertices;append(vertices,s,n.geometry,0,identity());mobileMeshes[n.geometry].build(std::move(vertices));}
 }}
 dynamicWorldNodes.clear();std::vector<bool> needWorld(s.nodes.size(),false);
 for(int idx:mobileNodes)for(int p=idx;p>=0&&!needWorld[p];p=s.nodes[p].parent)needWorld[p]=true;
 for(std::size_t i=0;i<s.nodes.size();++i)if(needWorld[i])dynamicWorldNodes.push_back(int(i));
 worlds.resize(s.nodes.size());solids.clear();solidCells.clear();
 for(std::size_t i=0;i<s.nodes.size();++i){const auto&n=s.nodes[i];worlds[i]=n.parent<0?n.local:worlds[n.parent]*n.local;
  if(!n.moving&&(n.geometry==Cube||n.geometry==Cylinder||n.geometry==Frustum||n.geometry==Ball)&&collidable(s,n.geometry,n.material))addSolidBox(worlds[i],n.layer,n.material,n.geometry);
 }sync(s);
}
void CameraObstacles::sync(const Scene&s){
 activeGeometry.assign(s.shapes.size(),false);activeLayers.assign(16,false);
 activeMaterials.assign(s.materials.size(),false);
 for(const auto&i:s.drawItems){activeGeometry[i.geometry]=true;activeMaterials[i.material]=true;if(i.layer>=int(activeLayers.size()))activeLayers.resize(i.layer+1);activeLayers[i.layer]=true;}
 if(worlds.size()!=s.nodes.size()){worlds.resize(s.nodes.size());for(std::size_t i=0;i<s.nodes.size();++i){const auto&n=s.nodes[i];worlds[i]=n.parent<0?n.local:worlds[n.parent]*n.local;}}
 else {for(int i:dynamicWorldNodes){const auto&n=s.nodes[i];worlds[i]=n.parent<0?n.local:worlds[n.parent]*n.local;}}
 instances.clear();for(int index:mobileNodes){const auto&n=s.nodes[index];if(n.layer>=int(activeLayers.size())||!activeLayers[n.layer])continue;
  const auto&tree=mobileMeshes[n.geometry];if(tree.branches.empty())continue;Mat4 inverse;if(!inverseAffine(worlds[index],inverse))continue;
  // Frobenius norm bounds the operator norm for non-uniform scale/shear: swept radius stays conservative.
  float sum=0;for(int c=0;c<3;++c)for(int row=0;row<3;++row)sum+=inverse.m[c*4+row]*inverse.m[c*4+row];
  instances.push_back({transformBounds(tree.branches[0].box,worlds[index]),inverse,n.geometry,std::sqrt(sum),s.materials[n.material].surface==Glazing});
 }
}
bool CameraObstacles::intersects(const Tree&t,int index,Vec3 a,Vec3 b,float r)const{
 if(index<0)return false;const auto&node=t.branches[index];Bounds expanded=node.box;expanded.half=expanded.half+Vec3{r,r,r};if(!intersectsSegment(expanded,a,b))return false;
 if(node.left>=0)return intersects(t,node.left,a,b,r)||intersects(t,node.right,a,b,r);
 for(int i=node.begin;i<node.end;++i){const auto&tri=t.triangles[i];
  if(!activeGeometry.empty()&&(tri.geometry>=int(activeGeometry.size())||!activeGeometry[tri.geometry]||tri.layer>=int(activeLayers.size())||!activeLayers[tri.layer]))continue;
  if(tri.transparent&&r<.1f)continue;
  ++tests;if(triangleHit(tri,a,b,r)){lastHit=tri;return true;}}
 return false;
}
bool CameraObstacles::blocked(Vec3 a,Vec3 b,float r)const{
 if((!fixed.branches.empty()&&intersects(fixed,0,a,b,r))||(!moving.branches.empty()&&intersects(moving,0,a,b,r)))return true;
 for(const auto&i:instances){if(i.transparent&&r<.1f)continue;Bounds bounds=i.bounds;bounds.half=bounds.half+Vec3{r,r,r};if(!intersectsSegment(bounds,a,b))continue;
  const auto&tree=mobileMeshes.at(i.geometry);if(intersects(tree,0,transformPoint(i.inverse,a),transformPoint(i.inverse,b),r*i.radiusScale))return true;
 }return false;
}
bool CameraObstacles::volumeIntersects(const Tree&t,int index,const std::array<ClipPlane,5>&planes)const{
 const auto&node=t.branches[index];
 for(const auto&p:planes){const Vec3 magnitude{std::abs(p.normal.x),std::abs(p.normal.y),std::abs(p.normal.z)};
  if(dot(p.normal,node.box.center)+p.offset+dot(magnitude,node.box.half)<-1e-5f)return false;}
 if(node.left>=0)return volumeIntersects(t,node.left,planes)||volumeIntersects(t,node.right,planes);
 for(int i=node.begin;i<node.end;++i){const auto&tri=t.triangles[i];if(tri.transparent)continue;
  if(!activeGeometry.empty()&&(tri.geometry>=int(activeGeometry.size())||!activeGeometry[tri.geometry]||tri.layer>=int(activeLayers.size())||!activeLayers[tri.layer]))continue;
  ++tests;std::array<Vec3,12>a{},b{};a[0]=tri.a;a[1]=tri.b;a[2]=tri.c;int count=3;
  for(const auto&p:planes){int out=0;for(int k=0;k<count;++k){const Vec3 v=a[k],w=a[(k+1)%count];const float dv=dot(p.normal,v)+p.offset,dw=dot(p.normal,w)+p.offset;
    const bool inside=dv>=-1e-5f,next=dw>=-1e-5f;
    if(inside)b[out++]=v;
    if(inside!=next)b[out++]=v+(w-v)*std::clamp(dv/(dv-dw),0.f,1.f);}
   count=out;if(!count)break;a=b;
  }
  if(count){lastHit=tri;return true;}
 }return false;
}
bool CameraObstacles::silhouetteBlocked(Vec3 eye,Vec3 root,Vec3 right)const{
 Vec3 forward=root-eye;forward.y=0;forward=normalize(forward);
 const Vec3 base=root-forward*.08f;
 const auto planesFor=[](const std::array<Vec3,5>&p){
  std::array<ClipPlane,5> out{};const Vec3 inside=(p[0]+(p[1]+p[2]+p[3]+p[4])*.25f)*.5f;
  for(int i=0;i<5;++i){const Vec3 a=i<4?p[0]:p[1],b=i<4?p[i+1]:p[2],c=i<4?p[(i+1)%4+1]:p[3];
   Vec3 n=normalize(cross(b-a,c-a));float d=-dot(n,a);if(dot(n,inside)+d<0){n=n*-1;d=-d;}out[i]={n,d};}
  return out;
 };
 // Taper the feet and head: an oversized rectangular poster incorrectly treats the ground beside feet as a body occluder.
 for(const auto&band:std::array<Vec3,3>{{{.09f,.66f,.22f},{.64f,1.43f,.43f},{1.41f,1.76f,.30f}}}){
  const std::array<Vec3,5> points={eye,base+Vec3{0,band.x,0}-right*band.z,base+Vec3{0,band.x,0}+right*band.z,
                                    base+Vec3{0,band.y,0}+right*band.z,base+Vec3{0,band.y,0}-right*band.z};
  const auto planes=planesFor(points);
  if(!fixed.branches.empty()&&volumeIntersects(fixed,0,planes))return true;
  if(!moving.branches.empty()&&volumeIntersects(moving,0,planes))return true;
  for(const auto&i:instances){if(i.transparent)continue;bool overlaps=true;
   for(const auto&p:planes){Vec3 n{std::abs(p.normal.x),std::abs(p.normal.y),std::abs(p.normal.z)};if(dot(p.normal,i.bounds.center)+p.offset+dot(n,i.bounds.half)<0){overlaps=false;break;}}
   if(!overlaps)continue;std::array<Vec3,5> local{};for(int k=0;k<5;++k)local[k]=transformPoint(i.inverse,points[k]);
   if(volumeIntersects(mobileMeshes.at(i.geometry),0,planesFor(local)))return true;
  }
 }return false;
}
bool CameraObstacles::safe(const Camera&c,Vec3 root,float aspect)const{
 const Vec3 f=normalize(c.at-c.eye),right=normalize(cross(f,{0,1,0})),up=cross(right,f);
 if(length(c.at-c.eye)<.75f||occupied(c.eye)||occupied(root+Vec3{0,.85f,0})||blocked(c.eye,c.eye,.20f))return false;
 const float slope=std::tan(c.fov*.5f),near=c.nearPlane()+.08f;
 std::array<Vec3,9> samples{};int n=0;
 for(float side:{0.f,-.34f,.34f})for(float y:{.85f,.13f,1.68f}){
  const Vec3 p=root+Vec3{0,y,0}+right*side,d=p-c.eye;const float z=dot(d,f);
  if(z<near||std::abs(dot(d,right))>z*slope*aspect*.88f||std::abs(dot(d,up))>z*slope*.90f)return false;
  samples[n++]=p;
 }
 for(int i=0;i<n;++i)if(blocked(c.eye,samples[i],.018f))return false;
 return !silhouetteBlocked(c.eye,root,right);
}
bool CameraObstacles::staticBlocked(Vec3 a,Vec3 b,float radius)const{
 return occupied(a,false)||occupied(b,false)||(!fixed.branches.empty()&&intersects(fixed,0,a,b,radius));
}
bool CameraObstacles::occupied(Vec3 p,bool includeMobile)const{
 const auto inside=[](Vec3 v,int kind){
  if(std::abs(v.y)>=.4999f)return false;
  if(kind==Ball)return dot(v,v)<.2499f;
  if(kind==Cylinder||kind==Frustum){const float radius=kind==Cylinder?.5f:.5f-.3f*(v.y+.5f);return v.x*v.x+v.z*v.z<radius*radius-1e-5f;}
  return kind==Cube&&std::abs(v.x)<.4999f&&std::abs(v.z)<.4999f;
 };
 const auto cell=solidCells.find({int(std::floor(p.x/8)),int(std::floor(p.z/8))});
 if(cell!=solidCells.end())for(int id:cell->second){const auto&s=solids[id];
  if(!activeLayers.empty()&&(s.layer>=int(activeLayers.size())||!activeLayers[s.layer]))continue;
  if(s.material>=0&&!activeMaterials.empty()&&!activeMaterials[s.material])continue;
  if(inside(transformPoint(s.inverse,p),s.kind))return true;
 }
 if(includeMobile)for(const auto&i:instances)if(i.bounds.contains(p)&&inside(transformPoint(i.inverse,p),i.geometry))return true;
 return false;
}
} // namespace campus
