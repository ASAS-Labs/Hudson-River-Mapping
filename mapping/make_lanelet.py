#!/usr/bin/env python3
"""Generate a real lanelet2 corridor from the SLAM trajectory.

The stub shipped with the first pass was four nodes -- enough to stop
lanelet2_map_loader throwing (which would take pointcloud_map_loader down with
it, since they share a container) but not a lane anyone could plan on.

This resamples the driven trajectory at a fixed spacing, smooths it, offsets it
to left/right boundaries, and emits a chain of lanelets. It regenerates in
seconds whenever the SLAM changes, which hand-drawing in Vector Map Builder does
not -- that is 2-4 hours of clicking that has to be redone after every
re-render.

Nodes carry BOTH local_x/local_y and real lat/lon. Autoware's Local projector
reads the local tags; LocalCartesian reads lat/lon. Emitting both means the same
file is valid either way.
"""
import argparse
import math
import os
import sys

import numpy as np
from scipy.signal import savgol_filter

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hudson_paths as H                 # noqa: E402
sys.path.insert(0, H.ROOT)               # paths: see hudson_paths.py

A = 6378137.0
F = 1.0 / 298.257223563
E2 = F * (2.0 - F)


def enu_to_geodetic(e, n, u, lat0, lon0, h0):
    """Inverse of the ENU projection used by gnss_to_enu_odom."""
    la0, lo0 = math.radians(lat0), math.radians(lon0)
    R = np.array([
        [-math.sin(lo0), math.cos(lo0), 0.0],
        [-math.sin(la0) * math.cos(lo0), -math.sin(la0) * math.sin(lo0), math.cos(la0)],
        [math.cos(la0) * math.cos(lo0), math.cos(la0) * math.sin(lo0), math.sin(la0)]])
    n0 = A / math.sqrt(1.0 - E2 * math.sin(la0) ** 2)
    ecef0 = np.array([(n0 + h0) * math.cos(la0) * math.cos(lo0),
                      (n0 + h0) * math.cos(la0) * math.sin(lo0),
                      (n0 * (1.0 - E2) + h0) * math.sin(la0)])
    p = np.stack([e, n, u], axis=-1) @ R + ecef0
    x, y, z = p[:, 0], p[:, 1], p[:, 2]
    lon = np.arctan2(y, x)
    r = np.hypot(x, y)
    lat = np.arctan2(z, r * (1 - E2))
    for _ in range(6):                      # Bowring iteration
        nn = A / np.sqrt(1 - E2 * np.sin(lat) ** 2)
        h = r / np.cos(lat) - nn
        lat = np.arctan2(z, r * (1 - E2 * nn / (nn + h)))
    nn = A / np.sqrt(1 - E2 * np.sin(lat) ** 2)
    h = r / np.cos(lat) - nn
    return np.degrees(lat), np.degrees(lon), h


def resample(path, spacing):
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1))]
    keep = np.r_[True, np.diff(d) > 1e-6]
    d, path = d[keep], path[keep]
    s = np.arange(0, d[-1], spacing)
    return np.stack([np.interp(s, d, path[:, i]) for i in range(3)], axis=1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--poses', required=True, help='transformations.pcd')
    ap.add_argument('--out', required=True)
    ap.add_argument('--origin', default=os.path.join(H.ROOT, 'enu_origin.yaml'))
    ap.add_argument('--spacing', type=float, default=2.0)
    ap.add_argument('--half-width', type=float, default=2.0)
    ap.add_argument('--per-lanelet', type=int, default=25,
                    help='nodes per lanelet before starting a new one')
    a = ap.parse_args()

    import yaml
    from rerender import load_keyframe_poses
    o = yaml.safe_load(open(a.origin))
    _, kxyz, _ = load_keyframe_poses(a.poses)

    p = resample(kxyz, a.spacing)
    win = min(31, len(p) - (len(p) + 1) % 2)          # odd, <= len
    if win >= 5:
        for i in range(3):
            p[:, i] = savgol_filter(p[:, i], win, 3)

    # left/right boundaries along the local normal
    t = np.gradient(p[:, :2], axis=0)
    t /= np.linalg.norm(t, axis=1, keepdims=True) + 1e-9
    nrm = np.stack([-t[:, 1], t[:, 0]], axis=1)
    L = p[:, :2] + nrm * a.half_width
    R = p[:, :2] - nrm * a.half_width
    z = p[:, 2]

    lat_l, lon_l, _ = enu_to_geodetic(L[:, 0], L[:, 1], z,
                                      o['latitude'], o['longitude'], o['altitude'])
    lat_r, lon_r, _ = enu_to_geodetic(R[:, 0], R[:, 1], z,
                                      o['latitude'], o['longitude'], o['altitude'])

    out = ['<?xml version="1.0" encoding="UTF-8"?>',
           '<osm generator="hudson-map-build" version="0.6">',
           '  <MetaInfo format_version="1" map_version="1"/>']
    nid = 1
    lids, rids = [], []
    for arr, la, lo, store in ((L, lat_l, lon_l, lids), (R, lat_r, lon_r, rids)):
        for i in range(len(arr)):
            out.append(f'  <node id="{nid}" lat="{la[i]:.10f}" lon="{lo[i]:.10f}" version="1">')
            out.append(f'    <tag k="local_x" v="{arr[i,0]:.4f}"/>'
                       f'<tag k="local_y" v="{arr[i,1]:.4f}"/>'
                       f'<tag k="ele" v="{z[i]:.4f}"/>')
            out.append('  </node>')
            store.append(nid)
            nid += 1

    wid, rid = 10000, 20000
    n_ll = 0
    step = a.per_lanelet
    for s in range(0, len(L) - 1, step):
        e = min(s + step, len(L) - 1)
        if e - s < 2:
            continue
        for ids, w in ((lids, wid), (rids, wid + 1)):
            out.append(f'  <way id="{w}" version="1">')
            out += [f'    <nd ref="{ids[k]}"/>' for k in range(s, e + 1)]
            out.append('    <tag k="type" v="line_thin"/><tag k="subtype" v="solid"/>')
            out.append('  </way>')
        out.append(f'  <relation id="{rid}" version="1">')
        out.append(f'    <member type="way" ref="{wid}" role="left"/>')
        out.append(f'    <member type="way" ref="{wid+1}" role="right"/>')
        out.append('    <tag k="type" v="lanelet"/><tag k="subtype" v="road"/>')
        out.append('    <tag k="location" v="urban"/><tag k="one_way" v="no"/>')
        out.append('    <tag k="speed_limit" v="5"/>')
        out.append('  </relation>')
        wid += 2
        rid += 1
        n_ll += 1
    out.append('</osm>')

    os.makedirs(os.path.dirname(a.out) or '.', exist_ok=True)
    open(a.out, 'w').write('\n'.join(out) + '\n')
    length = np.sum(np.linalg.norm(np.diff(p[:, :2], axis=0), axis=1))
    print(f'{a.out}: {len(L)*2} nodes, {n_ll} lanelets, '
          f'{length:.0f} m corridor, {2*a.half_width:.1f} m wide')


if __name__ == '__main__':
    main()
