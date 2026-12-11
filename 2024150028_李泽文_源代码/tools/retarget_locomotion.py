"""Offline retarget of Quaternius CC0 locomotion onto an existing complete rig.

No source mesh is transplanted. A/T-pose axis offsets are solved in world space,
then converted back to the target's local transforms. MMD's weighted D leg chain
is addressed through the aliases established by prepare_nilou.py.
"""
from pathlib import Path
import json, math, struct, unicodedata
import numpy as np
from prepare_characters import Glb, quat_matrix, matrix_quat, mix_quat, trs

def between(a,b):
    a=np.array(a,dtype=float);b=np.array(b,dtype=float);a/=np.linalg.norm(a);b/=np.linalg.norm(b)
    c=np.clip(np.dot(a,b),-1,1)
    if c>1-1e-8:return np.eye(3)
    axis=np.cross(a,b)
    if c<-1+1e-8:
        axis=np.cross(a,[1,0,0] if abs(a[0])<.8 else [0,1,0]);axis/=np.linalg.norm(axis)
        return 2*np.outer(axis,axis)-np.eye(3)
    axis/=np.linalg.norm(axis);x,y,z=axis;k=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    return np.eye(3)+k*np.sqrt(1-c*c)+(k@k)*(1-c)

def matrix(t):
    m=np.eye(4);m[:3,:3]=quat_matrix(t[3:7])@np.diag(t[7:10]);m[:3,3]=t[:3];return m

def compose(frame,parents):
    out=[]
    for i,t in enumerate(frame):out.append((out[parents[i]] if parents[i]>=0 else np.eye(4))@matrix(t))
    return out

def read_skin(path):
    data=Path(path).read_bytes();offset=8;version=data[:8]
    if version not in (b'SZUSKIN2',b'SZUSKIN3'):raise ValueError('Unsupported skin version')
    def u():
        nonlocal offset
        v=struct.unpack_from('<I',data,offset)[0];offset+=4;return v
    def text():
        nonlocal offset
        n=u();s=data[offset:offset+n].decode();offset+=n;return s
    nb,np_,nc=u(),u(),u();floor,top=struct.unpack_from('<2f',data,offset);offset+=8
    names=[];parents=[];rest=[]
    for _ in range(nb):
        names.append(text());parents.append(struct.unpack_from('<i',data,offset)[0]);offset+=4
        rest.append(np.frombuffer(data,dtype='<f4',count=10,offset=offset).copy());offset+=40+64
    parts=[]
    dtype=np.dtype([('p','<f4',3),('n','<f4',3),('uv','<f4',2),('j','<u2',4),('w','<f4',4)])
    for _ in range(np_):
        name,texture=text(),text();offset+=16;alpha,flags,nv,ni=u(),u(),u(),u()
        vertices=np.frombuffer(data,dtype=dtype,count=nv,offset=offset);offset+=nv*56+ni*4
        parts.append((name,vertices))
    body_end=offset;clips={};metadata={}
    for _ in range(nc):
        name=text();fps=struct.unpack_from('<f',data,offset)[0];offset+=4;nf=u();stride,contact=0.,.6
        if version==b'SZUSKIN3':stride,contact=struct.unpack_from('<2f',data,offset);offset+=8
        clips[name]=np.frombuffer(data,dtype='<f4',count=nf*nb*10,offset=offset).reshape(nf,nb,10).copy();offset+=nf*nb*40
        metadata[name]={'fps':fps,'stride':stride,'contact':contact}
    if offset!=len(data):raise ValueError('Invalid skin byte count')
    return dict(data=data,body_end=body_end,names=names,parents=parents,rest=np.array(rest),parts=parts,clips=clips,metadata=metadata,floor=floor,top=top)

def source_frames(g,name,fps=60):
    animation=next(a for a in g.j['animations'] if a['name']==name)
    duration=max(float(g.accessor(s['input'])[-1])for s in animation['samplers']);count=round(duration*fps)
    channels=[]
    for c in animation['channels']:
        sampler=animation['samplers'][c['sampler']]
        if sampler.get('interpolation','LINEAR')!='LINEAR':raise ValueError('Unsupported source interpolation')
        channels.append((c['target']['node'],c['target']['path'],g.accessor(sampler['input']),g.accessor(sampler['output'])))
    all_world=[]
    for f in range(count):
        time=f*duration/count;nodes=[dict(n)for n in g.j['nodes']]
        for i,path,times,values in channels:
            hi=min(len(times)-1,int(np.searchsorted(times,time,side='right')));lo=max(0,hi-1)
            t=0 if hi==lo else (time-times[lo])/(times[hi]-times[lo])
            value=mix_quat(values[lo],values[hi],t)if path=='rotation'else values[lo]*(1-t)+values[hi]*t
            nodes[i][path]=value
        world={}
        def get(i):
            if i not in world:world[i]=(get(g.parents[i])if i in g.parents else np.eye(4))@trs(nodes[i])
            return world[i]
        all_world.append([get(i)for i in range(len(nodes))])
    return np.array(all_world),duration

def rotation(m):
    r=m[:3,:3];return r/np.linalg.norm(r,axis=0)

def bindings(a,g):
    target={n:i for i,n in enumerate(a['names'])};source={n['name'].lower():i for i,n in enumerate(g.j['nodes'])if 'name'in n}
    pairs={n:n for n in ['pelvis','spine_01','spine_02','spine_03','neck_01','head']}
    for side in ('l','r'):
        for bone in ('upperarm','lowerarm','hand','thigh','calf','foot'):pairs[bone+'_'+side]=bone+'_'+side
        pairs['clavicle_'+side]='clavicle_'+side
    pmx='腰'in target
    if pmx:
        pairs.pop('pelvis');pairs['腰']='pelvis'
        # MMD's 上半身3 lies below 上半身2 in this particular published rig.
        pairs['spine_03']='spine_02';pairs['spine_02']='spine_03'
        for side,jp in (('l','左'),('r','右')):
            pairs[jp+'肩']='clavicle_'+side
            for finger,label in [('thumb','親指'),('index','人指'),('middle','中指'),('ring','薬指'),('pinky','小指')]:
                for k in range(3):
                    key=jp+label+str(k if finger=='thumb'else k+1)
                    actual=next((n for n in target if unicodedata.normalize('NFKC',n)==key),None)
                    if actual:pairs[actual]=f'{finger}_{k+1:02}_{side}'
    else:
        for side in ('l','r'):
            for finger in ('thumb','index','middle','ring','pinky'):
                for k in range(1,4):pairs[f'{finger}_{k:02}_{side}']=f'{finger}_{k:02}_{side}'
    mapping={target[t]:source[s.lower()]for t,s in pairs.items()if t in target and s.lower()in source}
    target_bind=compose(a['rest'],a['parents']);align={i:np.eye(3)for i in mapping}
    child_names={}
    for side in ('l','r'):
        for upper,lower in [('upperarm','lowerarm'),('lowerarm','hand'),('thigh','calf'),('calf','foot')]:child_names[upper+'_'+side]=lower+'_'+side
        child_names['hand_'+side]=next((n for n in target if unicodedata.normalize('NFKC',n)==('左'if side=='l'else'右')+'中指1'),'middle_01_'+side)
        child_names['foot_'+side]=next((n for n in target if n==('左'if side=='l'else'右')+'足先EX'),'ball_'+side)
    for ti,si in mapping.items():
        tname=a['names'][ti];sname=g.j['nodes'][si]['name'].lower()
        child=target.get(child_names.get(tname,''));schild=None
        if sname.startswith('hand_'):schild=source.get('middle_01_'+sname[-1])
        elif sname.startswith('foot_'):schild=source.get('ball_'+sname[-1])
        elif child is not None:schild=mapping.get(child)
        if child is None and any(f in sname for f in ['thumb_','index_','middle_','ring_','pinky_']):
            children=[i for i,p in enumerate(a['parents'])if p==ti]
            if children:child=children[0]
            source_children=g.j['nodes'][si].get('children',[])
            if source_children:schild=source_children[0]
        if child is not None and schild is not None:
            tv=target_bind[child][:3,3]-target_bind[ti][:3,3];sv=g.global_matrix(schild)[:3,3]-g.global_matrix(si)[:3,3]
            if np.linalg.norm(tv)>.001 and np.linalg.norm(sv)>.001:align[ti]=between(tv,sv)
    ratio=[]
    for side in ('l','r'):
        names=['thigh_'+side,'calf_'+side,'foot_'+side]
        tl=sum(np.linalg.norm(target_bind[target[names[i+1]]][:3,3]-target_bind[target[names[i]]][:3,3])for i in (0,1))
        sl=sum(np.linalg.norm(g.global_matrix(source[names[i+1]])[:3,3]-g.global_matrix(source[names[i]])[:3,3])for i in (0,1))
        ratio.append(tl/sl)
    return mapping,align,target_bind,float(np.mean(ratio)),target,source,('腰' if pmx else 'pelvis')

def longest_contact(mask):
    n=len(mask);runs=[]
    for i in range(n):
        if mask[i] and not mask[(i-1)%n]:
            length=0
            while length<n and mask[(i+length)%n]:length+=1
            runs.append((length,i))
    return max(runs) if runs else (n//2,0)

def bake(path,source_path):
    a=read_skin(path);g=Glb(source_path);mapping,align,bind,ratio,target,source,hip_name=bindings(a,g)
    source_bind={i:g.global_matrix(i)for i in mapping.values()};hip=target[hip_name];sp=source['pelvis'];clips=[];meta={}
    for name,original in [('idle_breathe','Idle_Loop'),('walk','Walk_Loop'),('run','Jog_Fwd_Loop')]:
        worlds,duration=source_frames(g,original);count=len(worlds);offset=0;contact=.6;stride=0.
        if name!='idle_breathe':
            left=worlds[:,source['foot_l'],:3,3];velocity=(np.roll(left,-1,axis=0)-np.roll(left,1,axis=0))/(2*duration/count)
            mask=(left[:,1]<left[:,1].min()+(.04 if name=='walk'else .065))&(velocity[:,2]<-.05)
            length,offset=longest_contact(mask);contact=float(np.clip(length/count,.25,.7))
            selected=velocity[mask,2];speed=-float(np.median(selected))if len(selected) else (1.1 if name=='walk'else 2.8)
            stride=speed*duration*ratio
            # Avoid an implausible cycle length from noisy near-contact derivatives.
            stride=float(np.clip(stride,.75 if name=='walk'else 1.4,1.8 if name=='walk'else 3.4))
        frames=[];mean_hip=float(worlds[:,sp,1,3].mean())
        for f in range(count):
            sw=worlds[(f+offset)%count];local=a['rest'].copy();world=[]
            for i,t in enumerate(local):
                p=a['parents'][i];parent=world[p]if p>=0 else np.eye(4)
                if i in mapping:
                    s=mapping[i];delta=rotation(sw[s])@rotation(source_bind[s]).T
                    desired=delta@align[i]@rotation(bind[i]);relative=rotation(parent).T@desired
                    local[i,3:7]=matrix_quat(relative)
                if i==hip:
                    shift=(sw[sp][:3,3]-g.global_matrix(sp)[:3,3])*ratio
                    if name=='run':shift[1]=((mean_hip-g.global_matrix(sp)[1,3])+(sw[sp][1,3]-mean_hip)*.55)*ratio
                    local[i,:3]+=rotation(parent).T@shift
                world.append(parent@matrix(local[i]))
            frames.append(local)
        frames=np.array(frames,dtype=float)
        # Periodic low-pass of local curves removes 30-Hz export tangent corners,
        # including the loop join; positions and unit quaternions stay in rig space.
        for _ in range(3 if name=='run' else 1):
            result=np.zeros_like(frames)
            for delta,weight in [(-2,1),(-1,4),(0,6),(1,4),(2,1)]:
                neighbour=np.roll(frames,delta,axis=0).copy()
                sign=np.sum(neighbour[:,:,3:7]*frames[:,:,3:7],axis=2)<0
                neighbour[sign,3:7]*=-1
                result+=neighbour*(weight/16.)
            result[:,:,3:7]/=np.linalg.norm(result[:,:,3:7],axis=2,keepdims=True)
            frames=result
        frames=np.concatenate([frames,frames[:1]],axis=0)
        # Keep quaternion signs continuous so diagnostics and interpolation see the short arc.
        for f in range(1,len(frames)):
            dots=np.sum(frames[f,:,3:7]*frames[f-1,:,3:7],axis=1);frames[f,dots<0,3:7]*=-1
        if np.max(np.abs(frames[-1,:,3:7]-frames[0,:,3:7]))>1:
            raise ValueError('Quaternion loop winds unexpectedly')
        frames[-1]=frames[0]
        clips.append((name,60.,stride,contact,frames));meta[name]=dict(source=original,fps=60,frames=len(frames),duration=duration,stride=stride,contact=contact,phase_offset=offset/count)
    data=bytearray(a['data'][:a['body_end']]);data[:8]=b'SZUSKIN3';struct.pack_into('<I',data,16,len(clips))
    for name,fps,stride,contact,frames in clips:
        b=name.encode();data.extend(struct.pack('<I',len(b)));data.extend(b);data.extend(struct.pack('<fIff',fps,len(frames),stride,contact));data.extend(frames.astype('<f4').tobytes())
    Path(path).write_bytes(data)
    destination=Path(path).parent/('local_nilou' if Path(path).stem=='nilou' else 'locomotion')
    destination.mkdir(exist_ok=True);(destination/'animation-retarget.json').write_text(json.dumps({'author':'Quaternius','license':'CC0-1.0','source':'https://quaternius.com/packs/universalanimationlibrary.html','target':Path(path).name,'leg_scale':ratio,'mapped_bones':len(mapping),'clips':meta},indent=2),encoding='utf-8')
    print('Retargeted',Path(path).name,len(mapping),'mapped bones:',json.dumps(meta),flush=True)
    return meta

if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser();p.add_argument('skin');p.add_argument('source');args=p.parse_args();bake(args.skin,args.source)
