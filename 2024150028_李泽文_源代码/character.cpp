#include "character.hpp"
#include <fstream>
#include <limits>
#include <stdexcept>
#include <cstring>

namespace campus {
namespace {
static_assert(sizeof(WeightedVertex)==56 && sizeof(BoneTransform)==40,"Serialized layout mismatch");
struct Reader {
    std::ifstream input;std::uint64_t remaining;
    explicit Reader(const std::filesystem::path&file):input(file,std::ios::binary),remaining(0){
        if(!input)throw std::runtime_error("Missing character asset: "+file.u8string());
        input.seekg(0,std::ios::end);auto n=input.tellg();if(n<28||n>128*1024*1024)throw std::runtime_error("Invalid character size");
        remaining=std::uint64_t(n);input.seekg(0);
    }
    void bytes(void*p,std::size_t n){if(n>remaining||!input.read(static_cast<char*>(p),std::streamsize(n)))throw std::runtime_error("Truncated character asset");remaining-=n;}
    template<class T>T value(){T v{};bytes(&v,sizeof(v));return v;}
    unsigned count(unsigned limit){unsigned n=value<unsigned>();if(n>limit)throw std::runtime_error("Character count exceeds limit");return n;}
    std::string string(){std::string s(count(512),'\0');bytes(s.data(),s.size());return s;}
    template<class T>void array(std::vector<T>&v,unsigned count){if(std::uint64_t(count)*sizeof(T)>remaining)throw std::runtime_error("Invalid character array");v.resize(count);bytes(v.data(),v.size()*sizeof(T));}
};
bool finite(float f){return std::isfinite(f);}
Vec3 vector(const Mat4&m,Vec3 p){return {m.m[0]*p.x+m.m[4]*p.y+m.m[8]*p.z,m.m[1]*p.x+m.m[5]*p.y+m.m[9]*p.z,m.m[2]*p.x+m.m[6]*p.y+m.m[10]*p.z};}
Mat4 matrix(BoneTransform p){
    auto q=p.q;float length=0;for(float v:q)length+=v*v;length=std::sqrt(length);if(length<1e-6f)throw std::runtime_error("Invalid bone quaternion");for(float&v:q)v/=length;
    const float x=q[0],y=q[1],z=q[2],w=q[3];Mat4 m=identity();
    m.m[0]=(1-2*y*y-2*z*z)*p.s.x;m.m[1]=(2*x*y+2*z*w)*p.s.x;m.m[2]=(2*x*z-2*y*w)*p.s.x;
    m.m[4]=(2*x*y-2*z*w)*p.s.y;m.m[5]=(1-2*x*x-2*z*z)*p.s.y;m.m[6]=(2*y*z+2*x*w)*p.s.y;
    m.m[8]=(2*x*z+2*y*w)*p.s.z;m.m[9]=(2*y*z-2*x*w)*p.s.z;m.m[10]=(1-2*x*x-2*y*y)*p.s.z;
    m.m[12]=p.t.x;m.m[13]=p.t.y;m.m[14]=p.t.z;return m;
}
Mat4 between(Vec3 a,Vec3 b){
    a=normalize(a);b=normalize(b);const float c=std::clamp(dot(a,b),-1.f,1.f);if(c>.999999f)return identity();
    Vec3 axis=cross(a,b);if(c<-.9999f)axis=normalize(cross(a,std::abs(a.x)<.8f?Vec3{1,0,0}:Vec3{0,1,0}));else axis=normalize(axis);
    const float s=std::sqrt(std::max(0.f,1-c*c)),t=1-c,x=axis.x,y=axis.y,z=axis.z;Mat4 m=identity();
    m.m[0]=t*x*x+c;m.m[4]=t*x*y-s*z;m.m[8]=t*x*z+s*y;
    m.m[1]=t*x*y+s*z;m.m[5]=t*y*y+c;m.m[9]=t*y*z-s*x;
    m.m[2]=t*x*z-s*y;m.m[6]=t*y*z+s*x;m.m[10]=t*z*z+c;return m;
}
Vec3 origin(const Mat4&m){return {m.m[12],m.m[13],m.m[14]};}
}

std::shared_ptr<const CharacterAsset>CharacterAsset::load(const std::filesystem::path&file){
    Reader r(file);char magic[8];r.bytes(magic,8);const bool v3=std::memcmp(magic,"SZUSKIN3",8)==0;if(!v3&&std::memcmp(magic,"SZUSKIN2",8))throw std::runtime_error("Unsupported character asset format");
    const unsigned bones=r.count(1024),parts=r.count(64),clips=r.count(32);if(bones==0||parts==0)throw std::runtime_error("Empty character asset");
    auto a=std::make_shared<CharacterAsset>();a->floor=r.value<float>();a->top=r.value<float>();if(!finite(a->floor)||!finite(a->top)||a->height()<.1f||a->height()>10.f)throw std::runtime_error("Invalid character height");
    for(unsigned i=0;i<bones;++i){CharacterBone b;b.name=r.string();b.parent=r.value<int>();b.rest=r.value<BoneTransform>();b.inverseBind=r.value<Mat4>();
        if(b.parent< -1||b.parent>=int(i))throw std::runtime_error("Character skeleton is not topologically ordered");
        const float*values=reinterpret_cast<const float*>(&b.rest);for(int k=0;k<10;++k)if(!finite(values[k]))throw std::runtime_error("Nonfinite bone transform");
        {float q2=0;for(int k=0;k<4;++k)q2+=b.rest.q[k]*b.rest.q[k];if(q2<1e-12f)throw std::runtime_error("Invalid rest bone quaternion");}
        for(float v:b.inverseBind.m)if(!finite(v))throw std::runtime_error("Nonfinite inverse bind matrix");
        if(std::abs(b.inverseBind.m[15])<1e-6f)throw std::runtime_error("Singular inverse bind matrix");
        a->bones.push_back(std::move(b));}
    for(unsigned i=0;i<parts;++i){CharacterPart p;p.name=r.string();p.texture=r.string();
        if(p.texture.find("..")!=std::string::npos||(!p.texture.empty()&&p.texture.rfind("characters/textures/",0)!=0&&p.texture.rfind("characters/local_nilou/",0)!=0))throw std::runtime_error("Unsafe character texture path");
        p.tint=r.value<Vec3>();p.roughness=r.value<float>();
        if(!finite(p.tint.x)||!finite(p.tint.y)||!finite(p.tint.z)||!finite(p.roughness))throw std::runtime_error("Nonfinite character material");
        p.roughness=std::clamp(p.roughness,0.f,1.f);
        p.alphaCut=r.value<unsigned>()!=0;p.cloth=r.value<unsigned>();const unsigned n=r.count(150000),indices=r.count(600000);
        if(n==0||indices%3)throw std::runtime_error("Invalid character triangle mesh");r.array(p.vertices,n);r.array(p.indices,indices);
        for(auto&v:p.vertices){float sum=0;for(int k=0;k<4;++k){if(v.joints[k]>=bones||!finite(v.weights[k])||v.weights[k]<0)throw std::runtime_error("Invalid skin weight");sum+=v.weights[k];}if(sum<1e-5f)throw std::runtime_error("Zero skin weights");for(float&w:v.weights)w/=sum;
            const float*data=reinterpret_cast<const float*>(&v);for(int k=0;k<8;++k)if(!finite(data[k]))throw std::runtime_error("Nonfinite character vertex");}
        for(unsigned index:p.indices)if(index>=n)throw std::runtime_error("Character index out of range");a->parts.push_back(std::move(p));}
    for(unsigned i=0;i<clips;++i){CharacterClip c;c.name=r.string();c.fps=r.value<float>();c.frameCount=r.count(2000);if(v3){c.stride=r.value<float>();c.contact=r.value<float>();}
        if(!finite(c.stride)||c.stride<0||c.stride>10||!finite(c.contact)||c.contact<=0||c.contact>1)throw std::runtime_error("Invalid locomotion metadata");
        if(!finite(c.fps)||c.fps<1||c.fps>240||c.frameCount<2)throw std::runtime_error("Invalid character animation");r.array(c.frames,c.frameCount*bones);
        for(auto&f:c.frames){const float*data=reinterpret_cast<const float*>(&f);for(int k=0;k<10;++k)if(!finite(data[k]))throw std::runtime_error("Nonfinite animation key");
            float q2=0;for(int k=0;k<4;++k)q2+=f.q[k]*f.q[k];if(q2<1e-12f)throw std::runtime_error("Invalid animation key quaternion");}a->clips.push_back(std::move(c));}
    if(r.remaining!=0)throw std::runtime_error("Unexpected trailing character data");
    // Contact points come from the weighted shoe soles, never the skirt/body minimum.
    for(int side=0;side<2;++side){auto&sole=a->soles[side];const std::string name=side==0?"foot_l":"foot_r";
        for(int i=0;i<int(a->bones.size());++i)if(a->bones[i].name==name)sole.bone=i;
        if(sole.bone<0)continue;
        std::vector<Vec3>points;float low=std::numeric_limits<float>::max();
        for(const auto&part:a->parts)for(const auto&v:part.vertices){float weight=0;
            for(int k=0;k<4;++k){int j=v.joints[k];while(j>=0&&j!=sole.bone)j=a->bones[j].parent;if(j==sole.bone)weight+=v.weights[k];}
            if(weight>.45f){low=std::min(low,v.p.y);points.push_back(v.p);}}
        float front=-1e6f,back=1e6f;for(Vec3 p:points)if(p.y<low+.015f*a->height()){front=std::max(front,p.z);back=std::min(back,p.z);}
        Vec3 heel{},toe{};int nh=0,nt=0;
        for(Vec3 p:points)if(p.y<low+.015f*a->height()){
            if(p.z<back+.025f*a->height()){heel=heel+p;++nh;}if(p.z>front-.025f*a->height()){toe=toe+p;++nt;}}
        if(nh&&nt){sole.heel=transformPoint(a->bones[sole.bone].inverseBind,heel/float(nh));sole.toe=transformPoint(a->bones[sole.bone].inverseBind,toe/float(nt));}
    }
    return a;
}

CharacterPose::CharacterPose(std::shared_ptr<const CharacterAsset>a):asset(std::move(a)){
    if(!asset)throw std::runtime_error("Null character asset");descendants.resize(asset->bones.size());
    for(int i=0;i<int(asset->bones.size());++i){boneLookup.emplace(asset->bones[i].name,i);for(int p=i;p>=0;p=asset->bones[p].parent)descendants[p].push_back(i);}reset();
}
void CharacterPose::compose(const std::vector<BoneTransform>&local){world.resize(local.size());for(std::size_t i=0;i<local.size();++i){world[i]=matrix(local[i]);int p=asset->bones[i].parent;if(p>=0)world[i]=world[p]*world[i];}skinDirty=true;}
void CharacterPose::reset(){sampleA.resize(asset->bones.size());for(std::size_t i=0;i<sampleA.size();++i)sampleA[i]=asset->bones[i].rest;compose(sampleA);}
void CharacterPose::interpolate(const std::string&name,float time,bool normalized,std::vector<BoneTransform>&local)const{
    if(!finite(time))throw std::runtime_error("Nonfinite animation time");
    local.resize(asset->bones.size());
    const auto it=std::find_if(asset->clips.begin(),asset->clips.end(),[&](const auto&c){return c.name==name;});if(it==asset->clips.end()){for(std::size_t i=0;i<local.size();++i)local[i]=asset->bones[i].rest;return;}
    const auto&c=*it;const float span=float(c.frameCount-1);float f=std::fmod(std::max(0.f,time)*(normalized?span:c.fps),span);unsigned lo=unsigned(f),hi=std::min(c.frameCount-1,lo+1);float t=f-lo;
    for(std::size_t i=0;i<local.size();++i){auto a=c.frames[lo*local.size()+i],b=c.frames[hi*local.size()+i];auto&v=local[i];v.t=a.t*(1-t)+b.t*t;v.s=a.s*(1-t)+b.s*t;float d=0;for(int k=0;k<4;++k)d+=a.q[k]*b.q[k];float qlen=0;for(int k=0;k<4;++k){v.q[k]=a.q[k]*(1-t)+b.q[k]*t*(d<0?-1.f:1.f);qlen+=v.q[k]*v.q[k];}for(float&q:v.q)q/=std::sqrt(std::max(qlen,1e-12f));}
}
void CharacterPose::sample(const std::string&name,float time){interpolate(name,time,false,sampleA);compose(sampleA);}
void CharacterPose::locomotion(float phase,float idleTime,float moving,float running){
    if(!finite(phase)||!finite(idleTime)||!finite(moving)||!finite(running))throw std::runtime_error("Nonfinite locomotion state");
    phase=phase-std::floor(phase);moving=std::clamp(moving,0.f,1.f);running=std::clamp(running,0.f,1.f);
    interpolate("idle_breathe",idleTime,false,sampleA);interpolate("walk",phase,true,sampleB);interpolate("run",phase,true,sampleC);blended.resize(asset->bones.size());
    const float wa=1-moving,wb=moving*(1-running),wc=moving*running;
    for(std::size_t i=0;i<blended.size();++i){auto&a=sampleA[i];auto&b=sampleB[i];auto&c=sampleC[i];auto&v=blended[i];v.t=a.t*wa+b.t*wb+c.t*wc;v.s=a.s*wa+b.s*wb+c.s*wc;
        const auto&ref=(wa>=wb&&wa>=wc)?a:(wb>=wc?b:c);
        float sa=0,sb=0,sc=0;for(int k=0;k<4;++k){sa+=ref.q[k]*a.q[k];sb+=ref.q[k]*b.q[k];sc+=ref.q[k]*c.q[k];}float n=0;
        for(int k=0;k<4;++k){v.q[k]=a.q[k]*wa*(sa<0?-1.f:1.f)+b.q[k]*wb*(sb<0?-1.f:1.f)+c.q[k]*wc*(sc<0?-1.f:1.f);n+=v.q[k]*v.q[k];}
        if(n<1e-10f){for(int k=0;k<4;++k)v.q[k]=ref.q[k];}else{const float inv=1.f/std::sqrt(n);for(float&q:v.q)q*=inv;}}
    compose(blended);
}
int CharacterPose::bone(const std::string&name)const{auto found=boneLookup.find(name);if(found!=boneLookup.end())return found->second;throw std::runtime_error("Missing character bone: "+name);}
Vec3 CharacterPose::position(const std::string&name)const{return origin(world[bone(name)]);}
void CharacterPose::transformSubtree(int joint,const Mat4&m){for(int i:descendants[joint])world[i]=m*world[i];skinDirty=true;}
void CharacterPose::transformSubtree(const std::string&name,const Mat4&m){transformSubtree(bone(name),m);}
void CharacterPose::aim(int joint,int child,Vec3 target){Vec3 p=origin(world[joint]);Mat4 r=between(origin(world[child])-p,target-p);transformSubtree(joint,translation(p)*r*translation(p*-1));}
void CharacterPose::solveLimb(const std::string&upper,const std::string&lower,const std::string&end,Vec3 target,Vec3 pole,bool preserveEndRotation){
    int a=bone(upper),b=bone(lower),c=bone(end);Vec3 start=origin(world[a]);float l1=length(origin(world[b])-start),l2=length(origin(world[c])-origin(world[b]));
    const Mat4 endBefore=world[c];
    Vec3 delta=target-start;const float minR=std::abs(l1-l2)+.001f,maxR=std::max(minR,l1+l2-.001f);
    float reach=std::clamp(length(delta),minR,maxR);Vec3 direction=normalize(delta);target=start+direction*reach;
    float along=(l1*l1-l2*l2+reach*reach)/(2*reach),height=std::sqrt(std::max(0.f,l1*l1-along*along));
    Vec3 bend=pole-direction*dot(pole,direction);
    if(length(bend)<.001f){const Vec3 fallback=std::abs(direction.z)<.9f?Vec3{0,0,1}:Vec3{1,0,0};bend=fallback-direction*dot(fallback,direction);}
    Vec3 elbow=start+direction*along+normalize(bend)*height;aim(a,b,elbow);aim(b,c,target);
    if(preserveEndRotation){Mat4 inverse=identity(),desired=endBefore;for(int row=0;row<3;++row)for(int col=0;col<3;++col)inverse.m[col*4+row]=world[c].m[row*4+col];desired.m[12]=desired.m[13]=desired.m[14]=0;Vec3 p=origin(world[c]);transformSubtree(c,translation(p)*desired*inverse*translation(p*-1));}
}
std::vector<CharacterVertex>CharacterPose::skin(std::size_t partIndex,float clothTime)const{
    std::vector<CharacterVertex>output;skinInto(partIndex,clothTime,output);return output;
}
void CharacterPose::skinInto(std::size_t partIndex,float clothTime,std::vector<CharacterVertex>&output)const{
    const auto&part=asset->parts.at(partIndex);if(skinDirty){skinMatrices.resize(world.size());for(std::size_t i=0;i<world.size();++i)skinMatrices[i]=world[i]*asset->bones[i].inverseBind;skinDirty=false;}
    scratchVertices.resize(part.vertices.size());for(std::size_t i=0;i<scratchVertices.size();++i){const auto&v=part.vertices[i];Vec3 p{},n{};for(int k=0;k<4;++k){if(v.weights[k]<.00001f)continue;const auto&m=skinMatrices[v.joints[k]];p=p+transformPoint(m,v.p)*v.weights[k];n=n+vector(m,v.n)*v.weights[k];}
        // Small secondary motion, not a cloth-simulation claim. No clock advance when paused.
        if(part.cloth&1){float hem=std::clamp((.86f-v.p.y)/.75f,0.f,1.f);float wave=std::sin(clothTime*3.4f+v.p.x*6.f+v.p.z*4.f)*.024f*hem*hem;p.x+=wave;p.z+=std::sin(clothTime*2.6f+v.p.x*8.f)*.018f*hem;}
        if(part.cloth&2){float tip=std::clamp((1.5f-v.p.y)*2.5f,0.f,1.f);p.z+=std::sin(clothTime*3.2f+v.p.x*7.f)*.013f*tip;}
        scratchVertices[i]={p,normalize(n),v.uv};}
    output.resize(part.indices.size());for(std::size_t i=0;i<part.indices.size();++i)output[i]=scratchVertices[part.indices[i]];
}
}
