#include "character.hpp"
#include <cassert>
#include <iostream>
#include <filesystem>
int main(int argc,char**argv){
 using namespace campus;assert(argc==2);auto a=CharacterAsset::load(std::filesystem::u8path(argv[1]));
 assert(a->bones.size()>20 && a->parts.size()>5 && a->height()>1.f);
 CharacterPose pose(a);pose.reset();auto rest=pose.skin(0,0);assert(rest.size()==a->parts[0].indices.size());
 for(std::size_t i=0;i<rest.size();++i){const auto&v=a->parts[0].vertices[a->parts[0].indices[i]];assert(length(rest[i].p-v.p)<.0001f);assert(std::isfinite(rest[i].n.x));}
 pose.sample("walk",.23f);auto walking=pose.skin(0,0);float motion=0;for(std::size_t i=0;i<rest.size();++i)motion+=length(rest[i].p-walking[i].p);assert(motion>.1f);
 auto saved=walking;pose.sample("walk",.23f);auto paused=pose.skin(0,0);for(std::size_t i=0;i<saved.size();++i)assert(length(saved[i].p-paused[i].p)<1e-7f);
 auto shoulder=pose.position("upperarm_l"),hand=pose.position("hand_l");auto target=hand+Vec3{0,.06f,.03f};pose.solveLimb("upperarm_l","lowerarm_l","hand_l",target,{1,-.5f,.2f});assert(length(pose.position("hand_l")-target)<.005f);
 bool failed=false;try{CharacterAsset::load("missing-person.skin");}catch(const std::exception&){failed=true;}assert(failed);
 std::cout<<"Bind pose, weights, walk motion, frozen time, arm IK and missing file passed.\n";
}
