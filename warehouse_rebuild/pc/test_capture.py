"""Check the capture command sequence and output ledgers against commit 6b586f0."""
from io import BytesIO
import os
from pathlib import Path
import runpy
import subprocess
import sys
from tempfile import TemporaryDirectory
import types
import unittest
from unittest.mock import patch

import numpy as np
from PIL import Image

REPO = Path(__file__).resolve().parents[2]
CURRENT = REPO / 'act_map_exp/colmap_scripts/my_render_ue.py'


class CaptureTests(unittest.TestCase):
    def render(self, script, root, uniform=False, strict=False, x="-4.00000060020625"):
        image = Image.new('RGB', (640, 480), (0, 0, 0))
        if not uniform:
            image.putpixel((10, 10), (1, 2, 3))
        stream = BytesIO()
        image.save(stream, format='PNG')
        requests = []

        class Client:
            def __init__(self, endpoint):
                self.endpoint = endpoint

            def connect(self):
                pass

            def disconnect(self):
                pass

            def isconnected(self):
                return True

            def request(self, command):
                requests.append(command)
                return stream.getvalue() if command == 'vget /camera/0/lit png' else 'ok'

        poses = root / 'poses.txt'
        poses.write_text(f'0 {x} -16.3000017001774 1.99990028421436 5.542226665 -104.42169109 0\n')
        argv = [str(script), str(poses), '--save_dir', str(root / 'capture')]
        if strict:
            argv.append('--fail-on-uniform')
        error = None
        with patch.dict(sys.modules, unrealcv=types.SimpleNamespace(Client=Client)), \
                patch.object(sys, 'argv', argv), patch('time.sleep'), \
                patch.dict(os.environ, UNREALCV_HOST='localhost', UNREALCV_PORT='9000'):
            try:
                runpy.run_path(str(script), run_name='__main__')
            except RuntimeError as exc:
                error = exc
        files = {p.relative_to(root / 'capture').as_posix(): p.read_bytes()
                 for p in (root / 'capture').rglob('*') if p.is_file()}
        return requests, files, error

    def test_matches_original_commands_calibration_and_ground_truth(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            original = root / 'original.py'
            original.write_bytes(subprocess.check_output(
                ['git', '-C', str(REPO), 'show', '6b586f0:act_map_exp/colmap_scripts/my_render_ue.py']))
            old, new = root / 'old', root / 'new'
            old.mkdir()
            new.mkdir()
            before = self.render(original, old)
            after = self.render(CURRENT, new)
            self.assertEqual(before, after)
            self.assertEqual(after[0], [
                'vset /camera/0/location -400.000060020625 -1630.00017001774 199.990028421436',
                'vset /camera/0/rotation 5.54 -104.42 0.0',
                'vget /camera/0/lit png'])

    def test_diagonal_location_uses_lossless_plain_decimal(self):
        x = '-3.90944573349129e-07'
        with TemporaryDirectory() as temp:
            requests, _, error = self.render(CURRENT, Path(temp), x=x)
            self.assertIsNone(error)
            coordinate = requests[0].split()[2]
            self.assertNotIn("e", coordinate.lower())
            self.assertEqual(float(coordinate), float(x) * 100)

    def test_uniform_frame_is_saved_once_and_strict_mode_stops(self):
        with TemporaryDirectory() as temp:
            requests, files, error = self.render(CURRENT, Path(temp), uniform=True, strict=True)
            self.assertIsInstance(error, RuntimeError)
            self.assertIn('No retry performed', str(error))
            self.assertEqual(requests.count('vget /camera/0/lit png'), 1)
            self.assertEqual(set(files), {'images/00000.png', 'img_nm_to_colmap_cam.txt',
                                          'img_name_to_colmap_Tcw.txt'})
            self.assertTrue(files['img_name_to_colmap_Tcw.txt'].startswith(b'00000.png '))


if __name__ == '__main__':
    unittest.main()
