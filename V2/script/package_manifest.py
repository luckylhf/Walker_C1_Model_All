#!/usr/bin/env python3
"""Write or verify the SHA-256 manifest of a staged delivery directory."""
import argparse
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

MANIFEST = Path('docs/package_manifest.json')
TEMP_PREFIX = '.package-manifest-'
IGNORED = {'.git', '__pycache__', '.DS_Store'}


def raise_walk_error(error):
    raise error


def scan_package(root):
    if not root.is_dir():
        raise ValueError(f'Package directory does not exist: {root}')
    files = []
    for directory, directories, names in os.walk(root, onerror=raise_walk_error):
        folder = Path(directory)
        directories[:] = [name for name in directories
                          if name not in IGNORED
                          and not (folder == root / MANIFEST.parent and name.startswith(TEMP_PREFIX))]
        for name in directories + names:
            path = folder / name
            relative = path.relative_to(root)
            if name in IGNORED or relative == MANIFEST:
                continue
            if path.is_symlink():
                raise ValueError(f'Symbolic link in delivery directory: {relative}')
            if name in directories:
                continue
            if not path.is_file():
                raise ValueError(f'Expected a regular file: {relative}')
            sha256 = hashlib.sha256()
            size = 0
            with path.open('rb') as source:
                for block in iter(lambda: source.read(1024 * 1024), b''):
                    sha256.update(block)
                    size += len(block)
            files.append({'path': relative.as_posix(), 'bytes': size, 'sha256': sha256.hexdigest()})
    files.sort(key=lambda row: row['path'])
    return {'files': files, 'count': len(files),
            'total_bytes_excluding_manifest': sum(row['bytes'] for row in files)}


def write_manifest(target, manifest):
    target.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=TEMP_PREFIX, dir=target.parent) as directory:
        staged = Path(directory) / target.name
        staged.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')
        staged.replace(target)


def stage_package(root, destination):
    if destination.exists() or destination.is_symlink():
        raise ValueError(f'Delivery directory already exists: {destination}')
    if destination.resolve().is_relative_to(root):
        raise ValueError('Delivery directory must be outside the source package')
    entries = subprocess.check_output(
        ['git', 'ls-files', '-z', '--cached', '--others', '--exclude-standard', '--', '.'],
        cwd=root,
    )
    paths = {Path(os.fsdecode(entry)) for entry in entries.split(b'\0') if entry}
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=TEMP_PREFIX, dir=destination.parent) as directory:
        staged = Path(directory) / 'package'
        staged.mkdir()
        for path in sorted(paths - {MANIFEST}):
            source = root / path
            if source.is_symlink():
                raise ValueError(f'Symbolic link in source package: {path}')
            if not source.exists():
                continue  # A tracked path deleted from the working tree.
            if not source.is_file():
                raise ValueError(f'Expected a regular source file: {path}')
            target = staged / path
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, target)
        manifest = scan_package(staged)
        if not manifest['count']:
            raise ValueError(f'No package files found: {root}')
        write_manifest(staged / MANIFEST, manifest)
        staged.rename(destination)
    return manifest


def check_manifest(saved, current):
    if not isinstance(saved, dict) or not isinstance(saved.get('files'), list):
        raise ValueError('Invalid manifest: expected a file list')
    previous = {}
    for row in saved['files']:
        if not isinstance(row, dict) or not isinstance(row.get('path'), str):
            raise ValueError('Invalid manifest: file entry is missing a path')
        if row['path'] in previous:
            raise ValueError(f"Invalid manifest: duplicate entry for {row['path']}")
        previous[row['path']] = row
    actual = {row['path']: row for row in current['files']}
    for path in sorted(previous.keys() - actual.keys()):
        print(f'Missing: {path}', file=sys.stderr)
    for path in sorted(actual.keys() - previous.keys()):
        print(f'Unexpected: {path}', file=sys.stderr)
    for path in sorted(previous.keys() & actual.keys()):
        if previous[path] != actual[path]:
            print(f'Changed: {path}', file=sys.stderr)
    if saved['files'] == current['files'] and saved != current:
        print('Manifest metadata differs', file=sys.stderr)
    elif previous == actual and saved != current:
        print('Manifest entries are not in canonical order or metadata differs', file=sys.stderr)
    return saved == current


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    actions = parser.add_mutually_exclusive_group(required=True)
    actions.add_argument('--write', action='store_true', help='Generate the manifest in the package directory')
    actions.add_argument('--check', action='store_true', help='Verify the manifest without writing files')
    actions.add_argument('--stage', type=Path, metavar='DESTINATION',
                         help='Export the working-tree package and its manifest to a new directory')
    parser.add_argument('--root', type=Path, default=Path(__file__).resolve().parents[1],
                        help='Root of the staged or extracted package (defaults to this script’s package)')
    args = parser.parse_args()
    root = args.root.resolve()
    target = root / MANIFEST
    try:
        if args.check:
            saved = json.loads(target.read_text(encoding='utf-8'))
        current = stage_package(root, args.stage) if args.stage is not None else scan_package(root)
        if args.check and not check_manifest(saved, current):
            return 1
        if args.write:
            write_manifest(target, current)
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        print(f'Manifest: {exc}', file=sys.stderr)
        return 1
    print(f'Manifest: {current["count"]} files, {current["total_bytes_excluding_manifest"]} bytes')
    return 0


if __name__ == '__main__':
    sys.exit(main())
