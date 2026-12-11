"""Regression: canonical leg aliases must point at bones that actually skin the mesh.
Skips when the locally installed restricted model is absent from the shareable package.
"""
import unittest, struct
from pathlib import Path
import numpy as np

class NilouRig(unittest.TestCase):
    def test_weighted_leg_chain(self):
        path=Path(__file__).resolve().parents[1]/'assets/characters/nilou.skin'
        if not path.exists():self.skipTest('Optional local Nilou model is not installed')
        with path.open('rb') as f:
            def u():return struct.unpack('<I',f.read(4))[0]
            def text():return f.read(u()).decode()
            self.assertIn(f.read(8),(b'SZUSKIN2',b'SZUSKIN3'));nb,np_,nc=u(),u(),u();f.read(8);names=[]
            for _ in range(nb):names.append(text());f.read(4+40+64)
            dtype=np.dtype([('p','<f4',3),('n','<f4',3),('uv','<f4',2),('j','<u2',4),('w','<f4',4)])
            influence=np.zeros(nb,dtype=int)
            for _ in range(np_):
                text();text();f.read(16);u();u();nv,ni=u(),u();v=np.frombuffer(f.read(nv*56),dtype=dtype)
                for k in range(4):np.add.at(influence,v['j'][:,k],v['w'][:,k]>.1)
                f.read(ni*4)
            for side in ('l','r'):
                for part in ('thigh','calf','foot'):
                    name=part+'_'+side
                    self.assertGreater(influence[names.index(name)],100,name+' must deform the visible mesh')

if __name__=='__main__':unittest.main()
