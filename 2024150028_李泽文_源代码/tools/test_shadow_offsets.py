"""The optimized PCF must preserve all original sample locations, including reflections."""
from pathlib import Path
import unittest,re,math

class ShadowOffsets(unittest.TestCase):
    def test_vogel_rotation_equivalence(self):
        source=(Path(__file__).resolve().parents[1]/'shaders/scene.frag').read_text(encoding='utf-8')
        table=re.search(r'VOGEL_DISK\[16\].*?\((.*?)\);',source,re.S)
        self.assertIsNotNone(table,'Precomputed Vogel samples are missing')
        points=[tuple(map(float,p))for p in re.findall(r'vec2\(\s*([-\d.]+)\s*,\s*([-\d.]+)\s*\)',table.group(1))]
        self.assertEqual(len(points),16)
        for taps in (6,16):
            for n in range(128):
                angle=n*.137;co,si=math.cos(angle),math.sin(angle)
                for i,(x,y)in enumerate(points[:taps]):
                    original=(math.cos(i*2.39996323+angle)*math.sqrt((i+.5)/taps),math.sin(i*2.39996323+angle)*math.sqrt((i+.5)/taps))
                    actual=((co*x-si*y)*math.sqrt(16/taps),(si*x+co*y)*math.sqrt(16/taps))
                    self.assertLess(math.dist(original,actual),2e-7)

if __name__=='__main__':unittest.main()
