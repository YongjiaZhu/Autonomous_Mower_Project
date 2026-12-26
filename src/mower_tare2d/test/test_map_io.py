import os
import tempfile
import unittest
import numpy as np
from types import SimpleNamespace
from mower_tare2d.map_io import save_map

class ExportTests(unittest.TestCase):
    def test_export_orientation_and_unknown(self):
        o=SimpleNamespace(position=SimpleNamespace(x=-2.0,y=3.0),
                          orientation=SimpleNamespace(w=1.,x=0.,y=0.,z=0.))
        info=SimpleNamespace(width=3,height=2,resolution=.05,origin=o)
        msg=SimpleNamespace(info=info,data=[-1,0,100,0,70,10])
        with tempfile.TemporaryDirectory() as tmp:
            pgm,yml=save_map(msg,os.path.join(tmp,'garden'))
            self.assertTrue(os.path.exists(yml))
            with open(yml,encoding='utf-8') as f:
                self.assertIn('resolution: 0.050000000',f.read())
            with open(pgm,'rb') as f:
                p=f.read()
            self.assertTrue(p.startswith(b'P5\n3 2\n255\n'))
            self.assertEqual(list(p[-6:]),[254,0,254,205,254,0])

if __name__=='__main__':unittest.main()
