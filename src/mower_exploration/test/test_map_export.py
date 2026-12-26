"""Roundtrip checks of map image orientation, metadata, and progress ROI."""
import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace
import unittest
import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mower_exploration.map_export import save_map, known_metrics


def pose(x=0, y=0):
    return SimpleNamespace(position=SimpleNamespace(x=x, y=y),
                           orientation=SimpleNamespace(x=0.,y=0.,z=0.,w=1.))


class MapExportTests(unittest.TestCase):
    def message(self):
        arr = np.asarray([[0, -1, 100], [100, 0, -1]], dtype=np.int16)
        info = SimpleNamespace(width=3, height=2, resolution=.5, origin=pose())
        return SimpleNamespace(info=info, data=arr.flatten().tolist())

    def test_pgm_and_yaml(self):
        with tempfile.TemporaryDirectory() as folder:
            pgm, yml = save_map(self.message(), Path(folder)/'garden_slam_auto_latest')
            self.assertEqual(Path(pgm).read_bytes(),
                             b'P5\n3 2\n255\n' + bytes([0, 254, 205, 254, 205, 0]))
            with open(yml, encoding='utf-8') as fp:
                meta = yaml.safe_load(fp)
            self.assertEqual(meta['image'], 'garden_slam_auto_latest.pgm')
            self.assertEqual(meta['mode'], 'trinary')
            self.assertEqual(meta['resolution'], .5)
            self.assertEqual(meta['origin'], [0.,0.,0.])

    def test_roi_observed(self):
        m = self.message()
        stats = known_metrics(m, roi=(0,1.5,0,1.0))
        self.assertEqual(stats['known_m2'], 1.0)
        self.assertAlmostEqual(stats['roi_percent'], 66.7, places=1)


if __name__ == '__main__':
    unittest.main()
