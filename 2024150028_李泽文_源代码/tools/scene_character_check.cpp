#include "scene.hpp"
#include <cassert>
#include <iostream>
int main(int argc,char**argv){using namespace campus;assert(argc==2);Scene scene(std::filesystem::u8path(argv[1]));
 int people=0,ceiling=-1,floor=-1;
 for(int i=0;i<int(scene.nodes.size());++i){auto&n=scene.nodes[i];if(n.name.find("骨骼蒙皮 / ")==0)++people;if(n.name=="遮蔽段上部暖木吊顶")ceiling=i;if(n.name=="遮蔽段深灰石砖走道")floor=i;}
 assert(people>65&&ceiling>=0&&floor>=0);
 auto world=[&](int i){auto m=scene.nodes[i].local;for(int p=scene.nodes[i].parent;p>=0;p=scene.nodes[p].parent)m=scene.nodes[p].local*m;return m;};
 float clearance=transformPoint(world(ceiling),{0,-.5f,0}).y-transformPoint(world(floor),{0,.5f,0}).y;
 assert(clearance>=2.05f);
 assert(!scene.dynamicShapes.empty());for(int id:scene.dynamicShapes)for(auto&v:scene.shapes[id])assert(std::isfinite(v.p.x)&&std::isfinite(v.n.y));
 scene.setSportsFloor(2);scene.compose();auto geometry=scene.shapes[scene.dynamicShapes.front()];scene.update(.2f,0,0);scene.compose();assert(!geometry.empty());
 // Check the actual guide mesh, not just bone coordinates: knees/feet must visibly move.
 const auto before=scene.shapes;for(int i=0;i<12;++i)scene.update(1.f/60,1,0,true);scene.compose();
 float legMotion=0,armMotion=0;
 for(const auto&node:scene.nodes)if(node.name.rfind("骨骼蒙皮 / nilou_",0)==0&&node.parent>=0&&scene.nodes[node.parent].name=="长发长裙校园导览女生"){
   const auto&a=before[node.geometry];const auto&b=scene.shapes[node.geometry];
   for(std::size_t i=0;i<a.size();++i){const float d=length(a[i].p-b[i].p);if(a[i].p.y<.65f)legMotion=std::max(legMotion,d);else if(a[i].p.y<1.3f)armMotion=std::max(armMotion,d);}
 }
 if(std::filesystem::exists(std::filesystem::u8path(argv[1])/"nilou.skin")){assert(legMotion>.03f);assert(armMotion>.03f);}
 // Sports pause must freeze sports skin geometry exactly (guide & campus walkers have separate clocks).
 if(!scene.sportsPlaying())scene.toggleSports();scene.update(.2f,0,0);scene.toggleSports();scene.compose();std::vector<int> ids=scene.dynamicShapes;auto frozen=scene.shapes;scene.update(.3f,0,0);scene.compose();
 for(int id:ids){bool sportsMesh=false;for(const auto&n:scene.nodes)if(n.geometry==id&&n.parent>=0&&(scene.nodes[n.parent].name.find("乒乓")!=std::string::npos||scene.nodes[n.parent].name.find("网球")!=std::string::npos||scene.nodes[n.parent].name.find("舞者")!=std::string::npos))sportsMesh=true;
   if(sportsMesh){assert(frozen[id].size()==scene.shapes[id].size());for(std::size_t k=0;k<frozen[id].size();++k)assert(length(frozen[id][k].p-scene.shapes[id][k].p)<1e-6f);}}
 std::cout<<"Guide leg deformation "<<legMotion<<"m, arm deformation "<<armMotion<<"m; paused sports vertices frozen.\n";
 if(!std::filesystem::exists(std::filesystem::u8path(argv[1])/"nilou.skin")){
   int shoe=-1;for(const auto&n:scene.nodes)if(n.name.find("shoes")!=std::string::npos&&n.parent>=0&&scene.nodes[n.parent].name=="长发长裙校园导览女生")shoe=n.geometry;
   assert(shoe>=0);int moved=0;
   for(int step=0;step<100;++step){auto old=scene.shapes[shoe];scene.update(.02f,1,0);scene.compose();float delta=0;
     for(std::size_t k=0;k<old.size();++k)delta=std::max(delta,length(old[k].p-scene.shapes[shoe][k].p));if(delta>.0001f)++moved;}
   assert(moved>90);std::cout<<"Fallback shoes move on "<<moved<<"/100 frames, including negative gait phases.\n";
 }
 std::cout<<people<<" imported skin parts; passage clearance "<<clearance<<"; finite posed geometry passed.\n";
}
