import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


SCRIPT = Path(__file__).resolve().parents[1] / 'script/package_manifest.py'


class PackageManifestTest(unittest.TestCase):
    def test_stages_the_live_version_directory_without_a_commit(self):
        with tempfile.TemporaryDirectory() as tmp:
            repo = Path(tmp) / 'checkout'
            root = repo / 'V2'
            root.mkdir(parents=True)
            subprocess.run(['git', 'init', '-q', str(repo)], check=True)
            (root / '.gitignore').write_text('local.png\n')
            (root / 'existing.xml').write_text('tracked')
            (root / 'deleted.xml').write_text('obsolete')
            subprocess.run(['git', '-C', str(repo), 'add', 'V2'], check=True)
            (root / 'deleted.xml').unlink()
            (root / 'existing.xml').write_text('working')
            (root / '脚部.stl').write_text('new')
            (root / 'local.png').write_text('ignored')
            (repo / 'other.txt').write_text('another package')

            dest = Path(tmp) / 'delivery V2'
            command = [sys.executable, str(SCRIPT), '--root', str(root), '--stage', str(dest)]
            subprocess.run(command, check=True, capture_output=True)
            entries = json.loads((dest / 'docs/package_manifest.json').read_text())['files']
            self.assertEqual([row['path'] for row in entries], ['.gitignore', 'existing.xml', '脚部.stl'])
            self.assertEqual((dest / 'existing.xml').read_text(), 'working')
            self.assertNotEqual(subprocess.run(command, capture_output=True).returncode, 0)
            subprocess.run([sys.executable, str(SCRIPT), '--root', str(dest), '--check'],
                           check=True, capture_output=True)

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
