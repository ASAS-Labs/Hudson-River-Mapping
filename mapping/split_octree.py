#!/usr/bin/env python3
"""Split a Potree 2.0 octree into parts small enough for GitHub (< 100 MiB each).

GitHub refuses files over 100 MiB, and a full-resolution octree.bin is larger
(this map's is 454 MB). The viewer (index.html, window.potreeFetchRange) reads
parts.json and stitches byte ranges across the parts, so the split changes
nothing the viewer draws: the concatenated parts are byte-identical to the
original, which this script checks by SHA-256.

Usage:
    python3 split_octree.py --src <PotreeConverter output dir> \
                            --dst ../pointclouds/run2_clean3 [--chunk-mib 96]

--src must hold metadata.json, hierarchy.bin and octree.bin (a ".png" suffix
on the two .bin files, as used on Hugging Face, is accepted).
"""
import argparse, hashlib, json, os, shutil, sys


def pick(src, name):
    for cand in (name, name + '.png'):
        p = os.path.join(src, cand)
        if os.path.exists(p):
            return p
    sys.exit(f'missing {name} in {src}')


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--src', required=True)
    ap.add_argument('--dst', required=True)
    ap.add_argument('--chunk-mib', type=int, default=96,
                    help='part size in MiB; must stay under GitHub\'s 100 MiB limit')
    a = ap.parse_args()
    if not 1 <= a.chunk_mib < 100:
        sys.exit('--chunk-mib must be between 1 and 99')
    chunk = a.chunk_mib * 1024 * 1024
    os.makedirs(a.dst, exist_ok=True)

    octree = pick(a.src, 'octree.bin')
    size = os.path.getsize(octree)
    files, h_src, h_parts = [], hashlib.sha256(), hashlib.sha256()
    with open(octree, 'rb') as f:
        i = 0
        while True:
            b = f.read(chunk)
            if not b:
                break
            h_src.update(b)
            name = f'octree.bin.{i}'
            with open(os.path.join(a.dst, name), 'wb') as o:
                o.write(b)
            files.append(name)
            i += 1
    for name in files:                         # re-read what was written
        with open(os.path.join(a.dst, name), 'rb') as f:
            for blk in iter(lambda: f.read(1 << 24), b''):
                h_parts.update(blk)
    if h_src.digest() != h_parts.digest():
        sys.exit('parts do not reassemble to the original octree')

    shutil.copyfile(pick(a.src, 'hierarchy.bin'), os.path.join(a.dst, 'hierarchy.bin'))
    shutil.copyfile(os.path.join(a.src, 'metadata.json'), os.path.join(a.dst, 'metadata.json'))
    hsize = os.path.getsize(os.path.join(a.dst, 'hierarchy.bin'))
    parts = {
        'note': "octree.bin split for GitHub's 100 MiB file limit; "
                'the viewer stitches byte ranges across parts',
        'octree': {'size': size, 'chunk': chunk, 'files': files, 'sha256': h_src.hexdigest()},
        'hierarchy': {'size': hsize, 'chunk': hsize, 'files': ['hierarchy.bin']},
    }
    with open(os.path.join(a.dst, 'parts.json'), 'w') as f:
        json.dump(parts, f, indent=1)
    for name in files:
        print(f'{name}  {os.path.getsize(os.path.join(a.dst, name)) / 1048576:6.1f} MiB')
    print(f'{len(files)} parts, sha256 verified: {h_src.hexdigest()[:16]}...')


if __name__ == '__main__':
    main()
