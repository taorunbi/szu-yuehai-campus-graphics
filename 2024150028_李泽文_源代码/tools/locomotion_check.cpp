#include "character.hpp"
#include <cassert>
#include <iostream>
int main(int argc,char**argv){using namespace campus;assert(argc==2);auto asset=CharacterAsset::load(std::filesystem::u8path(argv[1]));
 assert(asset->clips.size()>=3);CharacterPose pose(asset),reference(asset);
 pose.locomotion(.3f,.7f,0.f,0.f);reference.sample("idle_breathe",.7f);
 assert(length(pose.position("head")-reference.position("head"))<1e-5f);
 pose.locomotion(.99999f,.7f,1.f,.6f);auto foot=pose.position("foot_l");pose.locomotion(.00001f,.7f,1.f,.6f);assert(length(foot-pose.position("foot_l"))<.001f);
 auto vertices=pose.skin(0,1);std::vector<CharacterVertex>stream;pose.skinInto(0,1,stream);assert(vertices.size()==stream.size());
 for(std::size_t i=0;i<stream.size();++i)assert(length(vertices[i].p-stream[i].p)<1e-6f);
 float maxStep=0;Vec3 previous=pose.position("foot_l");
 for(int i=1;i<=300;++i){const float run=std::clamp((i-60)/120.f,0.f,1.f);pose.locomotion(i/100.f,i/60.f,1,run);Vec3 p=pose.position("foot_l");if(i>1)maxStep=std::max(maxStep,length(p-previous));previous=p;}
 assert(maxStep<.15f);std::cout<<"Synchronized blends, idle equivalence, loop seam and streaming skin verified; max step "<<maxStep<<"m.\n";
}
