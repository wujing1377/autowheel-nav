import argparse
import hashlib
import os
import shutil
import tempfile
from pathlib import Path, PurePosixPath


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def manifest(path):
    entries = {}
    for line in path.read_text().splitlines():
        expected, name = line.split('  ', 1)
        relative = PurePosixPath(name)
        if relative.is_absolute() or '..' in relative.parts or any(
                part == '.git' or part.startswith('.env') for part in relative.parts):
            raise ValueError(f'Invalid manifest path: {name}')
        entries[name] = expected
    return entries


def copy_file(source, destination):
    destination.parent.mkdir(parents=True, exist_ok=True)
    handle, temporary = tempfile.mkstemp(prefix='.sync-', dir=destination.parent)
    os.close(handle)
    try:
        shutil.copy2(source, temporary)
        os.replace(temporary, destination)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def main():
    parser = argparse.ArgumentParser(description='Sync the verified WSL source and documentation to Windows.')
    parser.add_argument('--destination', type=Path,
                        default=Path('/mnt/c/Users/13775/source/repos/nav-car-sim'))
    parser.add_argument('--only', action='append', metavar='MANIFEST_PATH',
                        help='Sync only these manifest entries, preserving all other Windows files and checksums.')
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    destination = args.destination.resolve()
    if destination == root or root in destination.parents or destination in root.parents:
        parser.error('destination must be separate from the WSL project')
    entries = manifest(root / 'SHA256SUMS')
    if args.only:
        unknown = set(args.only) - entries.keys()
        if unknown:
            parser.error(f'Paths missing from SHA256SUMS: {sorted(unknown)}')
        entries = {name: entries[name] for name in sorted(set(args.only))}
    for name, expected in entries.items():
        source = root / name
        if not source.resolve().is_relative_to(root) or digest(source) != expected:
            raise RuntimeError(f'WSL checksum mismatch: {name}; update SHA256SUMS after reviewing changes')
    existing = {}
    if (destination / 'SHA256SUMS').exists():
        existing = manifest(destination / 'SHA256SUMS')
        for name, expected in existing.items():
            if args.only and name not in entries:
                continue
            target = destination / name
            if not target.is_file() or digest(target) != expected:
                raise RuntimeError(f'Windows file has local changes: {name}; reconcile before syncing')
    for name, expected in entries.items():
        target = destination / name
        if target.exists() and name not in existing and digest(target) != expected:
            raise RuntimeError(f'Untracked Windows file would be overwritten: {name}')
    extras = []
    if not args.only:
        extras = ['log/mapping_runs/visual-final-20261116.json']
        extras.extend(f'log/mapping_runs/visual-final-20261116/{name}' for name in
                      ['campus.pcd', 'campus.pgm', 'campus.yaml', 'car-visible.png'])
    for name in extras:
        source, target = root / name, destination / name
        if source.is_file() and target.exists() and digest(source) != digest(target):
            raise RuntimeError(f'Extra Windows file differs: {name}; reconcile before syncing')
    copied = 0
    for name, expected in entries.items():
        target = destination / name
        if not target.exists() or digest(target) != expected:
            copy_file(root / name, target)
            copied += 1
    for name in extras:
        source, target = root / name, destination / name
        if source.is_file() and not target.exists():
            copy_file(source, target)
            copied += 1
    if args.only:
        existing.update(entries)
        handle, temporary = tempfile.mkstemp(prefix='.sync-', dir=destination)
        try:
            with os.fdopen(handle, 'w') as output:
                output.write(''.join(f'{expected}  {name}\n' for name, expected in sorted(existing.items())))
            os.replace(temporary, destination / 'SHA256SUMS')
        finally:
            if os.path.exists(temporary):
                os.unlink(temporary)
    else:
        copy_file(root / 'SHA256SUMS', destination / 'SHA256SUMS')
    for name, expected in entries.items():
        if digest(destination / name) != expected:
            raise RuntimeError(f'Windows verification failed: {name}')
    print(f'Windows workspace: {destination}')
    print(f'Copied {copied} files; verified {len(entries)} manifest entries.')
    print('Scoped sync; unrelated files/checksums preserved.' if args.only else
          'README.md, TRANSFER.md and HANDOVER.md are synchronized.')
    print('Build/install, navigation bags and runtime logs remain in WSL; no Windows-only files were deleted.')


if __name__ == '__main__':
    main()
