"""Convert the user's locally downloaded official Nilou PMX, never redistribute it.
Usage: python tools/prepare_nilou.py OFFICIAL_ZIP [--output assets/characters]
Dependencies: numpy, Pillow. Original model: miHoYo; MMD adaptation: 观海.
PMX SDEF is approximated by linear blend skinning; physics/morphs are not imported.
"""
from pathlib import Path
import argparse, hashlib, json, struct, zipfile
import numpy as np
from PIL import Image
import io

class Pmx:
    def __init__(self, data): self.data=data; self.offset=0
    def read(self, fmt):
        fmt='<'+fmt; out=struct.unpack_from(fmt,self.data,self.offset); self.offset+=struct.calcsize(fmt)
        return out[0] if len(out)==1 else out
    def text(self):
        n=self.read('i'); b=self.data[self.offset:self.offset+n]; self.offset+=n
        return b.decode(self.encoding)
    def index(self, size, unsigned=False): return self.read({1:'B' if unsigned else 'b',2:'H' if unsigned else 'h',4:'I' if unsigned else 'i'}[size])
    def parse(self):
        assert self.data[:4]==b'PMX '; self.offset=4; version=self.read('f'); assert 2<=version<2.2
        n=self.read('B'); header=self.read('B'*n)
        self.encoding='utf-16-le' if header[0]==0 else 'utf-8'
        extra,vi,ti,mi,bi,mo,ri=header[1:8]
        self.title,self.english,self.comment,self.english_comment=[self.text() for _ in range(4)]
        verts=[]
        for _ in range(self.read('i')):
            p=self.read('3f'); normal=self.read('3f'); uv=self.read('2f'); self.offset+=16*extra; mode=self.read('B')
            if mode==0: joints=[self.index(bi)]; weights=[1.]
            elif mode in (1,3):
                joints=[self.index(bi) for _ in range(2)]; w=self.read('f'); weights=[w,1-w]
                if mode==3:self.offset+=36
            elif mode in (2,4): joints=[self.index(bi) for _ in range(4)]; weights=list(self.read('4f'))
            else:raise ValueError('Unknown PMX weight type')
            self.read('f'); verts.append((p,normal,uv,joints+[0]*(4-len(joints)),weights+[0.]*(4-len(weights))))
        indices=np.array([self.index(vi,True) for _ in range(self.read('i'))],dtype=np.uint32).reshape(-1,3)
        textures=[self.text() for _ in range(self.read('i'))]; materials=[]
        for _ in range(self.read('i')):
            name,en=self.text(),self.text(); diffuse=self.read('4f'); self.read('3f'); self.read('f'); self.read('3f')
            flags=self.read('B'); self.read('4f'); self.read('f'); tex=self.index(ti); self.index(ti); self.read('B')
            shared=self.read('B'); self.read('B') if shared else self.index(ti)
            memo=self.text(); count=self.read('i'); materials.append((name,diffuse,flags,tex,count))
        bones=[]
        for _ in range(self.read('i')):
            name,en=self.text(),self.text(); position=self.read('3f'); parent=self.index(bi); self.read('i'); flags=self.read('H')
            self.index(bi) if flags&1 else self.read('3f')
            if flags&0x300:self.index(bi);self.read('f')
            if flags&0x400:self.read('3f')
            if flags&0x800:self.read('3f');self.read('3f')
            if flags&0x2000:self.read('i')
            if flags&0x20:
                self.index(bi);self.read('i');self.read('f')
                for __ in range(self.read('i')):
                    self.index(bi)
                    if self.read('B'):self.read('3f');self.read('3f')
            bones.append((name,en,position,parent))
        return verts,indices,textures,materials,bones

ALIASES={'下半身':'pelvis','上半身':'spine_01','上半身2':'spine_02','上半身3':'spine_03','首':'neck_01','頭':'head',
 '左腕':'upperarm_l','左ひじ':'lowerarm_l','左手首':'hand_l','右腕':'upperarm_r','右ひじ':'lowerarm_r','右手首':'hand_r',
 '左足':'thigh_l','左ひざ':'calf_l','左足首':'foot_l','右足':'thigh_r','右ひざ':'calf_r','右足首':'foot_r'}

def convert(archive,output):
    output=Path(output); output.mkdir(parents=True,exist_ok=True)
    with zipfile.ZipFile(archive) as z:
        pmx_name=next(n for n in z.namelist() if n.lower().endswith('.pmx'))
        pmx=Pmx(z.read(pmx_name)); vertices,indices,textures,materials,bones=pmx.parse()
        p=np.array([v[0] for v in vertices]); normal=np.array([v[1] for v in vertices]); uv=np.array([v[2] for v in vertices])
        uv[:,1]=1-uv[:,1] # PMX top-left UV -> OpenGL bottom-left texture origin.
        joint=np.array([v[3] for v in vertices]); weights=np.array([v[4] for v in vertices])
        floor=p[:,1].min(); factor=1.70/(p[:,1].max()-floor)
        def positions(x):
            x=np.array(x,dtype=float); x[...,1]-=floor; x*=factor; x[...,2]*=-1; return x
        p=positions(p); normal[:,2]*=-1; indices=indices[:,[0,2,1]]
        # MMD's character faces -Z; this conversion makes her face +Z like the campus guide.
        order=[]; visiting=set()
        def visit(i):
            if i in order:return
            if i in visiting:raise ValueError('Cyclic skeleton')
            visiting.add(i); parent=bones[i][3]
            if parent>=0:visit(parent)
            order.append(i); visiting.remove(i)
        for i in range(len(bones)):visit(i)
        mapping={old:new for new,old in enumerate(order)}; joint=np.vectorize(lambda i:mapping.get(int(i),0))(joint)
        world=positions([bones[i][2] for i in order]); parents=[mapping.get(bones[i][3],-1) for i in order]
        aliases=dict(ALIASES)
        # Semi-standard MMD rigs skin the legs to the *D deformation chain*,
        # while the similarly named original chain controls PMX append rotation.
        # This renderer authors IK directly, so target the weighted chain.
        original_names={b[0] for b in bones}
        for side in ('左','右'):
            for part in ('足','ひざ','足首'):
                control=side+part; deform=control+'D'
                if deform in original_names:aliases[deform]=aliases.pop(control)
        names=[aliases.get(bones[i][0],bones[i][0] or 'bone_'+str(i)) for i in order]
        for slot,old in enumerate(order):
            name=bones[old][0]
            if name.startswith('Q_1_') or 'D_0_1' in name:names[slot]='cloth_root::'+name
            elif 'CF_0_1' in name or 'CB_0_1' in name:names[slot]='hair_root::'+name
        assert len(set(names))==len(names)
        missing=set(ALIASES.values())-set(names)-{'spine_03'}
        if missing:raise ValueError('Missing mapped bones: '+str(missing))
        parts=[]; start=0; tex_cache={}
        for name,diffuse,flags,tex,count in materials:
            faces=indices.reshape(-1)[start:start+count]; start+=count
            if not count or diffuse[3]<.05:continue
            used,inverse=np.unique(faces,return_inverse=True); texture=''
            if tex>=0:
                source=textures[tex].replace('\\','/'); matches=[n for n in z.namelist() if n.replace('\\','/').endswith(source)]
                if not matches:raise ValueError('Missing texture '+source)
                if source not in tex_cache:
                    im=Image.open(io.BytesIO(z.read(matches[0]))).convert('RGBA'); im.thumbnail((2048,2048))
                    texture='characters/local_nilou/tex_'+hashlib.sha256(im.tobytes()).hexdigest()[:16]+'.tga'
                    target=output/Path(texture).relative_to('characters'); target.parent.mkdir(parents=True,exist_ok=True); im.save(target)
                    tex_cache[source]=texture
                texture=tex_cache[source]
            cloth=8
            if any(s in name for s in ('髪','发','髮')):cloth|=2
            if any(s in name for s in ('裙','前摆','前擺','新規')):cloth|=1
            # Preserve the author's skeleton/weights, including complete costume and ribbons.
            partname='nilou_'+name
            if any(s in name for s in ('足','靴','脚','鞋')):partname+=' shoes'
            parts.append((partname,texture,diffuse[:3],cloth,p[used],normal[used],uv[used],joint[used],weights[used],inverse))
        with (output/'nilou.skin').open('wb') as f:
            def u(x):f.write(struct.pack('<I',x))
            def text(x):b=x.encode();u(len(b));f.write(b)
            def floats(x):f.write(np.asarray(x,dtype='<f4').tobytes())
            f.write(b'SZUSKIN2');u(len(order));u(len(parts));u(0);floats([0,1.7])
            for i,name in enumerate(names):
                text(name);f.write(struct.pack('<i',parents[i]));local=world[i]-(world[parents[i]] if parents[i]>=0 else 0)
                floats([*local,0,0,0,1,1,1,1]);inv=np.eye(4);inv[:3,3]=-world[i];floats(inv.T)
            dtype=np.dtype([('p','<f4',3),('n','<f4',3),('uv','<f4',2),('j','<u2',4),('w','<f4',4)])
            for name,texture,color,cloth,pp,nn,uu,jj,ww,ii in parts:
                text(name);text(texture);floats([*color,.8]);u(1);u(cloth);u(len(pp));u(len(ii))
                data=np.zeros(len(pp),dtype=dtype);data['p']=pp;data['n']=nn;data['uv']=uu;data['j']=jj;data['w']=ww
                f.write(data.tobytes());f.write(np.asarray(ii,dtype='<u4').tobytes())
        (output/'local_nilou').mkdir(exist_ok=True)
        readme=next(z.read(n).decode('utf-8-sig') for n in z.namelist() if n.lower().endswith('.txt'))
        (output/'local_nilou'/'ORIGINAL-README.txt').write_text(readme,encoding='utf-8')
        (output/'local_nilou'/'provenance.json').write_text(json.dumps({'title':pmx.title,'model':'miHoYo','adaptation':'观海','official_page':'https://www.bilibili.com/blackboard/activity-Fgh0dzKDrr.html','download':'https://activity.hdslb.com/blackboard/static/20220926/c84ef0977c17fb1198f6887261fea35f/UKro3x2Pg0.zip','sha256':hashlib.sha256(Path(archive).read_bytes()).hexdigest(),'redistribution':False,'bones':len(bones),'parts':len(parts)},ensure_ascii=False,indent=2),encoding='utf-8')
        print('Nilou:',len(bones),'bones,',len(parts),'materials,',len(p),'vertices; normalized height 1.70m')
        print('Material names:',json.dumps([m[0] for m in materials],ensure_ascii=True))
        motion=Path(__file__).resolve().parents[1]/'assets/characters/source/locomotion/UAL1_Standard.glb'
        if motion.exists():
            from retarget_locomotion import bake
            bake(output/'nilou.skin',motion)

if __name__=='__main__':
    args=argparse.ArgumentParser();args.add_argument('archive');args.add_argument('--output',default=Path(__file__).resolve().parents[1]/'assets/characters')
    a=args.parse_args();convert(a.archive,a.output)
