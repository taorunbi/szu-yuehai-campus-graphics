#pragma once
#include "math3d.hpp"
#include <array>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>
#include <unordered_map>

namespace campus {
struct CharacterVertex { Vec3 p,n; Vec2 uv; };
struct WeightedVertex { Vec3 p,n;Vec2 uv;std::array<std::uint16_t,4> joints;std::array<float,4> weights; };
struct BoneTransform {Vec3 t;std::array<float,4> q;Vec3 s;};
struct CharacterBone {std::string name;int parent;BoneTransform rest;Mat4 inverseBind;};
struct CharacterPart {
    std::string name,texture;Vec3 tint;float roughness;bool alphaCut=false;unsigned cloth=0;
    std::vector<WeightedVertex> vertices;std::vector<std::uint32_t> indices;
};
struct CharacterClip {std::string name;float fps;unsigned frameCount;float stride=0,contact=.6f;std::vector<BoneTransform> frames;};
struct CharacterSole {int bone=-1;Vec3 heel{},toe{};};
struct CharacterAsset {
    std::vector<CharacterBone>bones;std::vector<CharacterPart>parts;std::vector<CharacterClip>clips;
    float floor=0,top=1;
    std::array<CharacterSole,2>soles;
    float height()const{return top-floor;}
    static std::shared_ptr<const CharacterAsset>load(const std::filesystem::path&file);
};

// CPU linear-blend skinning: one deformation shared by main view, shadow and reflection.
class CharacterPose {
public:
    explicit CharacterPose(std::shared_ptr<const CharacterAsset>resource);
    std::shared_ptr<const CharacterAsset>asset;
    std::vector<Mat4>world;
    void reset();
    void sample(const std::string&clip,float time);
    void locomotion(float phase,float idleTime,float moving,float running);
    int bone(const std::string&name)const;
    Vec3 position(const std::string&name)const;
    void transformSubtree(const std::string&name,const Mat4&matrix);
    void solveLimb(const std::string&upper,const std::string&lower,const std::string&end,Vec3 target,Vec3 pole,bool preserveEndRotation=false);
    std::vector<CharacterVertex>skin(std::size_t part,float clothTime)const;
    void skinInto(std::size_t part,float clothTime,std::vector<CharacterVertex>&output)const;
private:
    std::unordered_map<std::string,int>boneLookup;
    std::vector<std::vector<int>>descendants;
    std::vector<BoneTransform>sampleA,sampleB,sampleC,blended;
    mutable std::vector<Mat4>skinMatrices;
    mutable std::vector<CharacterVertex>scratchVertices;
    mutable bool skinDirty=true;
    void interpolate(const std::string&clip,float time,bool normalized,std::vector<BoneTransform>&output)const;
    void compose(const std::vector<BoneTransform>&local);
    void aim(int joint,int child,Vec3 target);
    void transformSubtree(int joint,const Mat4&matrix);
};
}
