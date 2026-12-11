"""只验证人物资产准备，不启动或重跑校园其他场景。"""
import unittest
from pathlib import Path
import numpy as np
import prepare_characters as prep

class Assets(unittest.TestCase):
    def test_bad_header_rejected(self):
        with self.assertRaises(ValueError): prep.read_glb_bytes(b'not a glb')

    def test_bind_pose_identity(self):
        p=np.array([[0.,1.,0.],[.2,.6,.1]])
        bone=np.eye(4);bone[:3,3]=[.1,.7,0]
        result=prep.skin_points(p,np.array([[0,0,0,0]]*2),np.array([[1.,0,0,0]]*2),[bone@np.linalg.inv(bone)])
        np.testing.assert_allclose(result,p,atol=1e-6)

    def test_real_assets_have_rig_and_clips(self):
        root=Path(__file__).resolve().parents[1]/'assets/characters/source'
        data=prep.Glb(root/'base_body_anim.glb')
        self.assertGreater(len(data.j['skins'][0]['joints']),20)
        self.assertIn('walk',[a['name']for a in data.j['animations']])
        self.assertTrue(np.isfinite(data.accessor(0)).all())

    def test_sparse_morph_normals(self):
        root=Path(__file__).resolve().parents[1]/'assets/characters/source'
        data=prep.Glb(root/'base_body.glb');mesh=data.j['meshes'][0]
        normals=prep.morph(data,mesh,mesh['primitives'][0],'NORMAL','female')
        self.assertTrue(np.isfinite(normals).all())

if __name__=='__main__':unittest.main()
