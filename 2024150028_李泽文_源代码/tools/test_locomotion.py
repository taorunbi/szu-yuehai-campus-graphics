"""Checks authored clips, retargeted limb geometry and loop continuity, not only 'bones move'."""
import unittest
from pathlib import Path
import numpy as np
import retarget_locomotion as motion

ROOT=Path(__file__).resolve().parents[1]
class Locomotion(unittest.TestCase):
    def test_between_parallel_and_opposite_vectors(self):
        for b in ([0,1,0],[0,-1,0],[1,0,0]):
            m=motion.between(np.array([0.,1.,0.]),np.array(b,dtype=float))
            np.testing.assert_allclose(m@np.array([0.,1.,0.]),b,atol=1e-6)
            np.testing.assert_allclose(m.T@m,np.eye(3),atol=1e-6)

    def test_local_nilou_has_authored_locomotion(self):
        path=ROOT/'assets/characters/nilou.skin'
        if not path.exists():self.skipTest('Optional local model absent')
        a=motion.read_skin(path)
        self.assertTrue({'idle_breathe','walk','run'}.issubset(a['clips']))
        for name,frames in a['clips'].items():
            self.assertTrue(np.isfinite(frames).all())
            self.assertGreater(len(frames),30)
            np.testing.assert_allclose(frames[0],frames[-1],atol=2e-4,err_msg=name+' loop seam')
            joints={n:i for i,n in enumerate(a['names'])}
            for side in ('l','r'):
                foot=[]
                for f in frames:foot.append(motion.compose(f,a['parents'])[joints['foot_'+side]][:3,3])
                foot=np.array(foot)
                # Swing feet can reach ~9 m/s, but loop seams must not introduce a velocity snap.
                self.assertLess(np.linalg.norm(np.diff(foot,axis=0),axis=1).max(),.15,name+' implausible foot displacement at 60 Hz')
                seam=(foot[-1]-foot[-2])-(foot[1]-foot[0])
                self.assertLess(np.linalg.norm(seam),.025,name+' loop velocity discontinuity')
            if name!='idle_breathe':
                moving=[joints[n] for n in ('spine_01','upperarm_l','lowerarm_l','thigh_l','calf_l','foot_l')]
                self.assertGreater(np.max(np.std(frames[:,moving,3:7],axis=0)),.04,name+' must contain coordinated joint rotations')

if __name__=='__main__':unittest.main()
