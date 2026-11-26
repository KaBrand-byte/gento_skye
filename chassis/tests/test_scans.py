"""Every lidar snapshot of a chassis job is kept (dock.py save_scan) and a run's snapshots render to images
(client/scan_view.py) - 2026-11-26: 'save the inputs of every run with its log'."""
import io
import json
import os
import shutil
import sys
import tempfile
import time
import unittest
from contextlib import redirect_stdout

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'client'))
from test_dock_ref import grid, load_dock  # noqa: E402


class SaveScanTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.ns = load_dock(self.tmp)
        self.ns['SCAN_ROOT'] = os.path.join(self.tmp, 'scans')
        self.ns['SCAN'].update(dir=None, n=0, threads=[])

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_snapshots_are_kept_with_what_they_were_for(self):
        a = np.array([[1.2345, -0.5, 0.8], [3.0, 2.0, 1.5]])
        with redirect_stdout(io.StringIO()):
            self.ns['log']('PLAN start: straight path')
            self.ns['log']('LIDAR scan start')                  # not the label: the step before it is
            self.ns['save_scan'](a, 6)
            self.ns['log']('PLAN start: turn towards the destination')
            self.ns['save_scan'](a * 2, 5)
        self.ns['flush_scans']()
        d = self.ns['SCAN']['dir']
        metas = sorted((json.loads(line) for line in open(os.path.join(d, 'index.jsonl'))), key=lambda m: m['i'])
        self.assertEqual([m['file'] for m in metas], ['000.npy', '001.npy'])
        self.assertEqual(metas[0]['step'], 'PLAN start: straight path')
        self.assertEqual(metas[1]['step'], 'PLAN start: turn towards the destination')
        self.assertEqual((metas[0]['points'], metas[0]['frames']), (2, 6))
        mm = np.load(os.path.join(d, '000.npy'))
        self.assertEqual(mm.dtype, np.int16); self.assertEqual(mm.tolist(), [[1234, -500, 800], [3000, 2000, 1500]])

    def test_oldest_job_folders_are_removed_beyond_the_limit(self):
        root = self.ns['SCAN_ROOT']
        for name in ('20260101-000000-dock_D', '20260101-000100-undock'):
            os.makedirs(os.path.join(root, name))
            np.save(os.path.join(root, name, '000.npy'), np.zeros((300000, 3), np.int16))   # ~1.8 MB
        with redirect_stdout(io.StringIO()):
            self.ns['save_scan'](np.zeros((10, 3)), 6)                                   # the current job
        self.ns['flush_scans']()
        self.ns['prune_scans'](keep_mb=2)
        left = sorted(os.listdir(root))
        self.assertNotIn('20260101-000000-dock_D', left); self.assertIn('20260101-000100-undock', left)
        self.assertIn(os.path.basename(self.ns['SCAN']['dir']), left)


class ScanViewTest(unittest.TestCase):
    def test_a_run_renders_to_images_and_a_page(self):
        try:
            import matplotlib  # noqa: F401
        except ImportError:
            self.skipTest('matplotlib not installed')
        import scan_view
        tmp = tempfile.mkdtemp()
        try:
            job = os.path.join(tmp, 'scans', '20261126-101500-dock_D')
            os.makedirs(job)
            belt = grid(0.8, 1.4, -0.6, 0.6, 0.8, 0.8, step=0.05)
            np.save(os.path.join(job, '000.npy'), np.round(belt * 1000).astype(np.int16))
            with open(os.path.join(job, 'index.jsonl'), 'w') as fh:
                fh.write(json.dumps(dict(i=0, file='000.npy', stamp='2026-03-31 19:30:00.000', frames=6,
                                         points=len(belt), pose=[1.0, 2.0, -95.0], step='PLAN start: straight path')) + '\n')
            json.dump({'shoulder_z': 1.45}, open(os.path.join(tmp, 'robot_model.json'), 'w'))
            with redirect_stdout(io.StringIO()) as out:
                self.assertEqual(scan_view.main([tmp]), 0)
            self.assertIn('1 snapshots rendered', out.getvalue())
            self.assertTrue(os.path.exists(os.path.join(tmp, 'img', '20261126-101500-dock_D-000.png')))
            page = open(os.path.join(tmp, 'index.html'), encoding='utf-8').read()
            self.assertIn('PLAN start: straight path', page); self.assertIn('img/20261126-101500-dock_D-000.png', page)
        finally:
            shutil.rmtree(tmp, ignore_errors=True)


if __name__ == '__main__':
    unittest.main()
