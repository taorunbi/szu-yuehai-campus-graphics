"""Import selected CC0 MakeHuman GLBs into the documented SZUSKIN2 runtime format.

Keeps mesh weights, a shared humanoid hierarchy and sampled source clips.  Runtime
needs no Python, Blender, network, or external DLL. This is independently written
format conversion code; no upstream generator/application code is incorporated.
"""
from pathlib import Path
import hashlib, io, json, math, struct
import numpy as np
from PIL import Image

ROOT=Path(__file__).resolve().parents[1]
DEST=ROOT/'assets/characters'
SRC=DEST/'source'

def read_glb_bytes(b):
    if len(b)<20 or b[:4]!=b'glTF':raise ValueError('Invalid GLB header')
    _,version,total=struct.unpack_from('<III',b)
    if version!=2 or total!=len(b):raise ValueError('Invalid GLB version or length')
    chunks={};at=12
    while at+8<=len(b):
        size,kind=struct.unpack_from('<II',b,at);at+=8
        if at+size>len(b):raise ValueError('Truncated GLB chunk')
        chunks[kind]=b[at:at+size];at+=size
    if 0x4e4f534a not in chunks or 0x004e4942 not in chunks:raise ValueError('GLB needs JSON and BIN')
    return json.loads(chunks[0x4e4f534a]),chunks[0x004e4942]

def quat_matrix(q):
    x,y,z,w=q/np.linalg.norm(q)
    return np.array([[1-2*y*y-2*z*z,2*x*y-2*z*w,2*x*z+2*y*w],
                     [2*x*y+2*z*w,1-2*x*x-2*z*z,2*y*z-2*x*w],
                     [2*x*z-2*y*w,2*y*z+2*x*w,1-2*x*x-2*y*y]])

def matrix_quat(m):
    # Stable conversion using the eigenvector of the symmetric Davenport matrix.
    r=m[:3,:3];a=np.array([[r[0,0]-r[1,1]-r[2,2],r[1,0]+r[0,1],r[2,0]+r[0,2],r[2,1]-r[1,2]],
      [r[1,0]+r[0,1],r[1,1]-r[0,0]-r[2,2],r[2,1]+r[1,2],r[0,2]-r[2,0]],
      [r[2,0]+r[0,2],r[2,1]+r[1,2],r[2,2]-r[0,0]-r[1,1],r[1,0]-r[0,1]],
      [r[2,1]-r[1,2],r[0,2]-r[2,0],r[1,0]-r[0,1],np.trace(r)]])/3
    q=np.linalg.eigh(a)[1][:,-1]
    return q if q[3]>=0 else -q

def trs(node):
    m=np.eye(4);q=np.array(node.get('rotation',[0,0,0,1]),float)
    m[:3,:3]=quat_matrix(q)@np.diag(node.get('scale',[1,1,1]));m[:3,3]=node.get('translation',[0,0,0])
    return np.array(node['matrix']).reshape(4,4,order='F') if 'matrix'in node else m

def skin_points(p,joints,weights,matrices):
    out=np.zeros_like(p,dtype=float);h=np.c_[p,np.ones(len(p))]
    for k in range(4):out+=np.einsum('nij,nj->ni',np.asarray(matrices)[joints[:,k]],h)[:,:3]*weights[:,k,None]
    return out

class Glb:
    def __init__(self,path):
        self.path=Path(path);self.j,self.bin=read_glb_bytes(self.path.read_bytes())
        self.parents={c:i for i,n in enumerate(self.j['nodes'])for c in n.get('children',[])}
        self.world={}
    def accessor(self,i):
        a=self.j['accessors'][i]
        dt=np.dtype({5120:'i1',5121:'u1',5122:'<i2',5123:'<u2',5125:'<u4',5126:'<f4'}[a['componentType']])
        n={'SCALAR':1,'VEC2':2,'VEC3':3,'VEC4':4,'MAT4':16}[a['type']]
        out=np.zeros((a['count'],n),dtype=dt)
        if 'bufferView'in a:
            v=self.j['bufferViews'][a['bufferView']]
            offset=v.get('byteOffset',0)+a.get('byteOffset',0);stride=v.get('byteStride',n*dt.itemsize)
            out=np.ndarray((a['count'],n),dtype=dt,buffer=self.bin,offset=offset,strides=(stride,dt.itemsize)).copy()
        if 'sparse'in a:
            s=a['sparse'];i=s['indices'];v=s['values']
            iv=self.j['bufferViews'][i['bufferView']];vv=self.j['bufferViews'][v['bufferView']]
            ids=np.frombuffer(self.bin,dtype={5121:'u1',5123:'<u2',5125:'<u4'}[i['componentType']],count=s['count'],offset=iv.get('byteOffset',0)+i.get('byteOffset',0))
            values=np.frombuffer(self.bin,dtype=dt,count=s['count']*n,offset=vv.get('byteOffset',0)+v.get('byteOffset',0)).reshape(-1,n)
            out[ids]=values
        if a.get('normalized')and dt.kind in 'iu':out=out.astype(float)/np.iinfo(dt).max
        return out[:,0]if n==1 else out
    def global_matrix(self,i):
        if i not in self.world:self.world[i]=(self.global_matrix(self.parents[i])if i in self.parents else np.eye(4))@trs(self.j['nodes'][i])
        return self.world[i]
    def texture(self,material):
        pbr=material.get('pbrMetallicRoughness',{});tex=pbr.get('baseColorTexture')
        if not tex:return ''
        image=self.j['images'][self.j['textures'][tex['index']]['source']]
        v=self.j['bufferViews'][image['bufferView']];raw=self.bin[v.get('byteOffset',0):v.get('byteOffset',0)+v['byteLength']]
        im=Image.open(io.BytesIO(raw)).convert('RGBA');im.thumbnail((1024,1024))
        gain=material.get('extras',{}).get('tint',{}).get('gain',1.)
        a=np.array(im);a[:,:,:3]=np.minimum(255,a[:,:,:3].astype(float)*gain).astype('u1');im=Image.fromarray(a)
        digest=hashlib.sha256(im.tobytes()).hexdigest()[:16];name='characters/textures/'+digest+'.tga'
        path=ROOT/'assets'/name;path.parent.mkdir(parents=True,exist_ok=True)
        if not path.exists():im.save(path)
        return name

def mix_quat(a,b,t):
    if np.dot(a,b)<0:b=-b
    q=a*(1-t)+b*t;return q/np.linalg.norm(q)

def morph(g,mesh,primitive,key,gender):
    out=g.accessor(primitive['attributes'][key]).astype(float)
    names=mesh.get('extras',{}).get('targetNames',[])
    name='gender_'+gender
    if name in names:
        target=primitive.get('targets',[])[names.index(name)]
        if key in target:out+=g.accessor(target[key])
    return out

def build(role,gender,clothes,hair):
    body=Glb(SRC/'base_body.glb');anim=Glb(SRC/'base_body_anim.glb')
    joints=body.j['skins'][0]['joints'];names=[body.j['nodes'][i]['name']for i in joints];lookup={n:i for i,n in enumerate(names)}
    parents=[joints.index(body.parents[i])if body.parents.get(i)in joints else -1 for i in joints]
    assert all(p<i for i,p in enumerate(parents))
    sidecar=json.loads((SRC/'base_body.joints.json').read_text())
    delta=sidecar['morphs']['gender_'+gender]
    bind=[body.global_matrix(i).copy()for i in joints]
    for i,n in enumerate(names):bind[i][:3,3]+=delta.get(n,[0,0,0])
    locals=[np.linalg.inv(bind[p])@bind[i]if p>=0 else bind[i]for i,p in enumerate(parents)]
    rest=np.array([np.r_[m[:3,3],matrix_quat(m),np.ones(3)]for m in locals])
    parts=[];body_hide=0;catalog=json.loads((SRC/'clothing.json').read_text())
    for item in catalog['items']:
        if item['id']in clothes:
            for zone in item.get('hidesBodyZones',[]):body_hide|=catalog['bodyZones'][zone]
    for filename in ['base_body.glb']+['clothing_'+x+'.glb'for x in clothes]+['hair_'+hair+'.glb']:
        g=body if filename=='base_body.glb'else Glb(SRC/filename)
        for node in g.j['nodes']:
            if 'mesh'not in node:continue
            mesh=g.j['meshes'][node['mesh']];skin=g.j['skins'][node['skin']]
            mapping=np.array([lookup[g.j['nodes'][x]['name']]for x in skin['joints']],dtype='u2')
            for prim in mesh['primitives']:
                if prim.get('mode',4)!=4:raise ValueError('Expected triangle lists')
                attr=prim['attributes'];pos=morph(g,mesh,prim,'POSITION',gender);normal=morph(g,mesh,prim,'NORMAL',gender)
                uv=g.accessor(attr['TEXCOORD_0']).copy();uv[:,1]=1-uv[:,1];joint=mapping[g.accessor(attr['JOINTS_0']).astype(int)]
                weights=g.accessor(attr['WEIGHTS_0']).astype(float);weights/=weights.sum(axis=1,keepdims=True)
                index=g.accessor(prim['indices']).astype('u4').reshape(-1,3)
                if filename=='base_body.glb'and mesh['name']=='base':
                    if '_CCZONE'in attr:
                        zones=g.accessor(attr['_CCZONE']).astype('u4');index=index[~np.all((zones[index]&body_hide)!=0,axis=1)]
                    # Explicitly cover all body below a long skirt; shoes remain separate.
                    if role=='guide_dress':index=index[~np.all(pos[index,1]<.88,axis=1)]
                flags=0
                if filename=='clothing_dress.glb'and role=='guide_dress':
                    bottom=pos[:,1].min();waist=.91;mask=pos[:,1]<waist
                    t=np.clip((waist-pos[:,1])/(waist-bottom),0,1)
                    pos[mask,1]=waist-t[mask]*(waist-.10)
                    pos[mask,0]*=1+.38*t[mask];pos[mask,2]*=1+.45*t[mask]
                    joint[mask]=lookup['pelvis'];weights[mask]=[1,0,0,0];flags=1
                    # Recompute normals after extending the skirt.
                    normal=np.zeros_like(pos);face=np.cross(pos[index[:,1]]-pos[index[:,0]],pos[index[:,2]]-pos[index[:,0]])
                    for k in range(3):np.add.at(normal,index[:,k],face)
                if filename.startswith('hair_'):flags=2
                normal/=np.maximum(np.linalg.norm(normal,axis=1,keepdims=True),1e-8)
                mat=g.j.get('materials',[])[prim.get('material',0)];pbr=mat.get('pbrMetallicRoughness',{})
                color=np.array(pbr.get('baseColorFactor',[1,1,1,1])[:3])**(1/2.2)
                if filename.startswith('clothing_'):
                    if role=='guide_dress'and 'dress'in filename:color=np.array([.83,.76,.94])
                    elif 'hoodie'in filename:color=np.array([.24,.36,.52])
                    elif 'jacket'in filename:color=np.array([.58,.46,.34])
                    elif 'shirt'in filename and 'tshirt' not in filename:color=np.array([.74,.84,.92])
                    elif 'skirt'in filename:color=np.array([.26,.28,.38])
                    elif 'boots'in filename:color=np.array([.22,.17,.14])
                    elif 'tshirt'in filename:
                        if role=='student_jacket_f':color=np.array([.92,.91,.88])
                        elif role=='student_skirt_f':color=np.array([.88,.58,.52])
                        else:color=np.array([.69,.14,.21]if gender=='male'else[.18,.40,.68])
                    elif role=='dancer':color=np.array([.18,.16,.26])
                    elif role.startswith('swimmer'):color=np.array([.08,.22,.45]if gender=='male'else[.43,.12,.30])
                    elif 'shorts'in filename:color=np.array([.16,.19,.25])
                    elif 'jeans'in filename:color=np.array([.22,.30,.44])
                if flags==2:color=np.array([.10,.065,.045]if gender=='male'else[.065,.042,.035])
                alpha=mat.get('alphaMode')in ['MASK','BLEND']and mat.get('name')!='Cornea'
                if mat.get('name')=='Cornea':continue # avoid opaque cornea in the simple forward material pipeline
                parts.append((mesh['name'],g.texture(mat),color,pbr.get('roughnessFactor',.7),int(alpha),flags,pos,normal,uv,joint,weights,index.reshape(-1)))
    clips=[]
    for a in anim.j.get('animations',[]):
        if a['name']not in ['idle','walk','idle_breathe']:continue
        duration=max(float(anim.accessor(s['input'])[-1])for s in a['samplers']);count=round(duration*30)+1
        frames=np.tile(rest,(count,1,1))
        for ch in a['channels']:
            bone=anim.j['nodes'][ch['target']['node']]['name'];path=ch['target']['path']
            if bone not in lookup or path not in ['rotation','translation','scale']:continue
            s=a['samplers'][ch['sampler']];times=anim.accessor(s['input']);values=anim.accessor(s['output']);slot=lookup[bone]
            if s.get('interpolation','LINEAR')!='LINEAR':raise ValueError('Only LINEAR source clips selected')
            for f in range(count):
                t=min(duration,f/30);hi=min(len(times)-1,int(np.searchsorted(times,t,side='right')));lo=max(0,hi-1)
                weight=0 if hi==lo else float((t-times[lo])/(times[hi]-times[lo]))
                v=mix_quat(values[lo],values[hi],weight)if path=='rotation'else values[lo]*(1-weight)+values[hi]*weight
                if path=='rotation':frames[f,slot,3:7]=v
                elif path=='scale':frames[f,slot,7:10]=v
                # Selected clips rotate bones; preserve morphed bind translation.
        clips.append((a['name'],frames))
    allpos=np.concatenate([x[6]for x in parts]);floor=float(allpos[:,1].min());top=float(allpos[:,1].max())
    f=DEST/(role+'.skin')
    with f.open('wb')as out:
        def u(v):out.write(struct.pack('<I',v))
        def text(v):b=v.encode();u(len(b));out.write(b)
        def floats(v):out.write(np.asarray(v,dtype='<f4').tobytes())
        out.write(b'SZUSKIN2');u(len(names));u(len(parts));u(len(clips));floats([floor,top])
        for i,n in enumerate(names):
            text(n);out.write(struct.pack('<i',parents[i]));floats(rest[i]);floats(np.linalg.inv(bind[i]).T)
        for name,tex,color,rough,alpha,flags,pos,normal,uv,joint,weights,index in parts:
            text(name);text(tex);floats([*color,rough]);u(alpha);u(flags);u(len(pos));u(len(index))
            dtype=np.dtype([('p','<f4',3),('n','<f4',3),('uv','<f4',2),('j','<u2',4),('w','<f4',4)])
            vertices=np.zeros(len(pos),dtype=dtype);vertices['p']=pos;vertices['n']=normal;vertices['uv']=uv;vertices['j']=joint;vertices['w']=weights
            out.write(vertices.tobytes());out.write(index.astype('<u4').tobytes())
        for name,frames in clips:text(name);floats([30]);u(len(frames));floats(frames)
    print(role,len(parts),'parts',sum(len(x[6])for x in parts),'vertices',round(top-floor,3),'bind height',flush=True)

def main():
    DEST.mkdir(exist_ok=True,parents=True)
    for args in [('guide_dress','female',['dress','shoes'],'long01'),
                 ('athlete_male','male',['tshirt','shorts','shoes'],'short04'),
                 ('athlete_female','female',['tshirt','shorts','shoes'],'ponytail01'),
                 ('dancer','female',['tshirt','jeans','shoes'],'ponytail01'),
                 ('swimmer_male','male',['briefs'],'short04'),
                 ('swimmer_female','female',['panties','bra'],'ponytail01'),
                 ('student_hoodie_m','male',['hoodie','jeans','shoes'],'short02'),
                 ('student_jacket_f','female',['jacket','tshirt','jeans','boots'],'bob02'),
                 ('student_shirt_m','male',['shirt','jeans','shoes'],'short04'),
                 ('student_skirt_f','female',['tshirt','skirt','shoes'],'braid01')]:build(*args)
    manifest={f.name:hashlib.sha256(f.read_bytes()).hexdigest()for f in SRC.iterdir()if f.is_file()}
    (DEST/'source-sha256.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
    motion=SRC/'locomotion/UAL1_Standard.glb'
    if motion.exists():
        from retarget_locomotion import bake
        for target in ['guide_dress','athlete_male','athlete_female','dancer',
                       'student_hoodie_m','student_jacket_f','student_shirt_m','student_skirt_f']:
            bake(DEST/(target+'.skin'),motion)

if __name__=='__main__':main()
