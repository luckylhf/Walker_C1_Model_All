import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


SCRIPT = Path(__file__).resolve().parents[1] / 'script/package_manifest.py'


class PackageManifestTest(unittest.TestCase):
    def test_checks_package_without_overwriting_manifest(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for name in ('robot.xml', 'mesh.stl', '.DS_Store', '.git/HEAD', '__pycache__/cached.pyc'):
                path = root / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(b'old')
            command = [sys.executable, str(SCRIPT), '--root', str(root)]
            target = root / 'docs/package_manifest.json'
            for bad_args in ([], ['verify'], ['--chec']):
                with self.subTest(args=bad_args):
                    result = subprocess.run(command + bad_args, capture_output=True)
                    self.assertEqual(result.returncode, 2)
                    self.assertFalse(target.exists())
            subprocess.run(command + ['--write'], check=True, capture_output=True)
            original = target.read_bytes()
            stat = target.stat()
            entries = json.loads(original)['files']
            self.assertEqual([row['path'] for row in entries], ['mesh.stl', 'robot.xml'])
            subprocess.run(command + ['--check'], check=True, capture_output=True)
            (root / 'robot.xml').write_bytes(b'new')
            (root / 'mesh.stl').rename(root / 'other.stl')
            result = subprocess.run(command + ['--check'], capture_output=True, text=True)
            self.assertEqual(result.returncode, 1)
            for line in ('Changed: robot.xml', 'Missing: mesh.stl', 'Unexpected: other.stl'):
                self.assertIn(line, result.stderr)
            stale_call = subprocess.run(command + ['verify'], capture_output=True)
            self.assertEqual(stale_call.returncode, 2)
            self.assertEqual(target.read_bytes(), original)
            self.assertEqual((target.stat().st_ino, target.stat().st_mtime_ns), (stat.st_ino, stat.st_mtime_ns))


if __name__ == '__main__':
    unittest.main()
