#!/usr/bin/env python3
"""Re-render a dense map from raw scans using LIO-SAM's optimised poses.

Why this exists
---------------
LIO-SAM's GlobalMap.pcd is a LOAM *feature* map, not a point cloud map.
featureExtraction's markOccludedPoints discards most grazing-incidence ground
returns and the surf features are pre-voxelised at odometrySurfLeafSize. The
Brooklyn Commons map works out at ~3,521 points per keyframe from raw scans that
carry ~86,000 valid points -- roughly 85% of the data thrown away.

Same poses, same trajectory, ~5x the map: replay the bag, deskew each scan
against the optimised trajectory, transform into the map frame, and accumulate
into a voxel grid.

It also writes the range-image cache that the visibility-based dynamic-object
removal needs, so that pass never has to touch the bag again.

Deskewing
---------
Rather than integrating the gyro, each point is placed using the *optimised*
trajectory at its own timestamp (header stamp + the per-point `t` field). The
scan is split into TIME_BINS sub-intervals and a pose is interpolated per bin --
at 64 bins that is 1.6 ms of residual, i.e. ~1 mm of translation at 0.8 m/s and
~3 cm at 30 m range for 0.35 rad/s of yaw. Well under the 0.1 m voxel.

Outputs (per run, under <out>/):
    cloud.npy         float32 (N,3) map-frame points, voxel-deduplicated
    intensity.npy     uint8   (N,)  reflectivity, carried through for viewing
    ranges.u16        memmap  (S,128,1024) uint16 centimetres -- range images
    scan_meta.npz     scan stamps, per-scan 4x4 poses, beam angle tables
"""
import argparse
import json
import os
import sys
import time

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp

TIME_BINS = 64
VOXEL = 0.1
BATCH_SCANS = 150
ROWS, COLS = 128, 1024
COMPACT_AT = 40_000_000          # re-dedup the accumulator past this many points


# ---------------------------------------------------------------- poses ----
def load_keyframe_poses(pcd):
    """transformations.pcd -> (t, xyz, quat). LIO-SAM's cloudKeyPoses6D.

    Fields are x y z intensity roll pitch yaw time, so 7 float32 + 1 float64.
    These are post-loop-closure and in the same frame as GlobalMap.pcd.
    """
    try:
        d = open(pcd, 'rb').read()
    except FileNotFoundError as e:
        from hudson_paths import trajectory_help    # names the variables to set
        raise FileNotFoundError(e.errno, trajectory_help(pcd), pcd) from None
    i = d.find(b'DATA binary\n') + len(b'DATA binary\n')
    body, rec = d[i:], 36
    n = len(body) // rec
    out = np.zeros((n, 8))
    for k in range(n):
        out[k] = np.frombuffer(body[k * rec:k * rec + 28], dtype=np.float32).tolist() + \
                 [np.frombuffer(body[k * rec + 28:k * rec + 36], dtype=np.float64)[0]]
    out = out[out[:, 7].argsort()]
    # Slerp requires strictly increasing times. LIO-SAM can emit keyframes with
    # identical stamps when it is throttled; drop the duplicates rather than
    # discover it as an exception after a 20-minute read.
    keep = np.r_[True, np.diff(out[:, 7]) > 1e-6]
    if (~keep).any():
        print(f'  dropped {int((~keep).sum())} duplicate-timestamp keyframes')
    out = out[keep]
    t = out[:, 7]
    xyz = out[:, 0:3]
    rpy = out[:, 4:7]                       # roll, pitch, yaw
    quat = Rotation.from_euler('xyz', rpy).as_quat()
    return t, xyz, quat


class Trajectory:
    def __init__(self, t, xyz, quat):
        self.t, self.xyz = t, xyz
        self.slerp = Slerp(t, Rotation.from_quat(quat))
        self.lo, self.hi = t[0], t[-1]

    def at(self, times):
        times = np.clip(times, self.lo, self.hi)
        pos = np.stack([np.interp(times, self.t, self.xyz[:, i]) for i in range(3)], 1)
        return pos, self.slerp(times).as_matrix()


# ----------------------------------------------------------------- bag -----
def bag_reader(path, topics):
    sid = 'mcap' if any(f.endswith('.mcap') for f in os.listdir(path)) else 'sqlite3'
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id=sid),
           rosbag2_py.ConverterOptions('', ''))
    types = {x.name: x.type for x in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    return r, types


def beam_angles(bag):
    """beam_altitude_angles from /ouster/metadata.

    Mandatory for the dynamic-removal projection: the OS-0-128's beam elevation
    is NOT uniformly spaced, and binning rows linearly by asin(z/r) misassigns
    them, which produces false positives everywhere.
    """
    r, types = bag_reader(bag, ['/ouster/metadata'])
    while r.has_next():
        _, data, _ = r.read_next()
        m = deserialize_message(data, get_message(types['/ouster/metadata']))
        j = json.loads(m.data)
        for key in ('beam_altitude_angles', 'beam_intrinsics'):
            if key in j:
                v = j[key]
                if isinstance(v, dict):
                    v = v.get('beam_altitude_angles')
                if v:
                    return np.asarray(v, dtype=np.float64)
    return None


# ---------------------------------------------------------------- voxel ----
def voxel_dedup(xyz, inten, voxel=VOXEL):
    """One point per occupied voxel. Keeps the first, which is cheap and
    unbiased -- averaging would blur across the very surfaces we want sharp."""
    keys = np.floor(xyz / voxel).astype(np.int64)
    keys -= keys.min(axis=0)
    k = (keys[:, 0].astype(np.int64) << 42) | \
        (keys[:, 1].astype(np.int64) << 21) | keys[:, 2].astype(np.int64)
    _, idx = np.unique(k, return_index=True)
    return xyz[idx], inten[idx]


# ----------------------------------------------------------- graded voxel ----
def parse_grade(spec):
    """'0.05:6,0.10:20,0.20:inf' -> ([0.05,0.10,0.20], [6.0,20.0,inf]).

    Bands are (leaf, outer edge) and must be given with increasing edges. The
    last edge is normally inf so every point lands in some band.
    """
    leaves, edges = [], []
    for part in spec.split(','):
        leaf, edge = part.split(':')
        leaves.append(float(leaf))
        edges.append(float('inf') if edge.strip() == 'inf' else float(edge))
    if any(b <= a for a, b in zip(edges, edges[1:])):
        raise ValueError(f'grade edges must increase: {edges}')
    if edges[-1] != float('inf'):
        raise ValueError('last grade band must end at inf, else points are dropped')
    return leaves, edges


def densify_path(xy, step=0.25):
    """Resample a trajectory polyline to ~`step` spacing.

    Distance-to-nearest-keyframe is not distance-to-path: LIO-SAM keyframes sit
    ~0.6 m apart here, so a point abeam the midpoint of two of them reads up to
    0.3 m too far. Irrelevant against a 6 m band, but the resampling is cheap
    and makes the band edge mean what it says.
    """
    seg = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    s = np.r_[0.0, np.cumsum(seg)]
    if s[-1] <= 0:
        return xy
    q = np.arange(0.0, s[-1], step)
    return np.stack([np.interp(q, s, xy[:, 0]), np.interp(q, s, xy[:, 1])], axis=1)


class GradedVoxel:
    """Per-point leaf size keyed on horizontal distance to the driven path.

    A flat leaf V caps a planar surface at 1/V^2 points/m^2 -- 100 pts/m^2 at
    0.1 m, which is exactly where the Hudson map was measuring (96-164) while
    Brooklyn Commons, never voxelised at all, reached 461 near its path. Grading
    spends the resolution where it is looked at and keeps the total bounded: a
    flat 0.05 m would cost ~100-120 M points for detail nobody inspects at 40 m.

    Distance is horizontal (2D) on purpose, so railings, curbs and facades
    beside the path get the fine leaf too -- not just the ground under it.

    The tier of a point depends only on its position, never on which batch it
    arrived in, so batch-wise dedup composes with the final full-cloud pass.
    """

    def __init__(self, traj_xy, spec):
        """`traj_xy` is one (N,2) polyline, or a list of them for a merge.

        Each polyline is densified separately and only then pooled: densifying
        a concatenation would interpolate straight through the gap between
        run 1's last pose and run 2's first, laying ~4,000 phantom path samples
        across 1 km of map that was never driven there.
        """
        self.leaves, self.edges = parse_grade(spec)
        paths = traj_xy if isinstance(traj_xy, (list, tuple)) else [traj_xy]
        self.tree = cKDTree(np.concatenate([densify_path(np.asarray(p))
                                            for p in paths]))

    def tiers(self, xyz):
        d, _ = self.tree.query(np.ascontiguousarray(xyz[:, :2]), workers=-1)
        return np.searchsorted(np.asarray(self.edges), d, side='left')

    def __call__(self, xyz, inten):
        t = self.tiers(xyz)
        xs, ns = [], []
        for i, leaf in enumerate(self.leaves):
            m = t == i
            if not m.any():
                continue
            x, n = voxel_dedup(xyz[m], inten[m], leaf)
            xs.append(x)
            ns.append(n)
        if not xs:
            return xyz[:0], inten[:0]
        return np.concatenate(xs), np.concatenate(ns)

    def describe(self):
        lo = 0.0
        out = []
        for leaf, edge in zip(self.leaves, self.edges):
            span = f'{lo:g}-{edge:g} m' if edge != float('inf') else f'>{lo:g} m'
            out.append(f'{span}: {leaf} m ({1/leaf**2:.0f} pts/m2 ceiling)')
            lo = edge
        return '  |  '.join(out)


# ----------------------------------------------------------------- main ----
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bag', required=True)
    ap.add_argument('--poses', required=True, help='transformations.pcd')
    ap.add_argument('--out', required=True)
    ap.add_argument('--voxel', type=float, default=VOXEL)
    ap.add_argument('--grade', default=None,
                    help='per-point leaf by distance to path, e.g. '
                         '"0.05:6,0.10:20,0.20:inf". Overrides --voxel.')
    ap.add_argument('--max-scans', type=int, default=0,
                    help='stop after N scans (0 = all). For tile-sized trials.')
    ap.add_argument('--max-range', type=float, default=60.0)
    ap.add_argument('--min-range', type=float, default=1.0)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    kt, kxyz, kq = load_keyframe_poses(a.poses)
    traj = Trajectory(kt, kxyz, kq)
    print(f'{len(kt)} keyframes, {kt[-1]-kt[0]:.1f} s span', flush=True)

    if a.grade:
        grader = GradedVoxel(kxyz[:, :2], a.grade)
        dedup = grader
        compact_at = 90_000_000     # graded output runs 34-45 M; 40 M would
        print(f'graded voxel: {grader.describe()}', flush=True)
    else:
        def dedup(x, n):
            return voxel_dedup(x, n, a.voxel)
        compact_at = COMPACT_AT     # thrash the accumulator for no gain

    ba = beam_angles(a.bag)
    print('beam_altitude_angles:', 'found' if ba is not None else 'NOT FOUND', flush=True)

    r, types = bag_reader(a.bag, ['/ouster/points'])
    msg_t = get_message(types['/ouster/points'])

    n_scans = 0
    acc_xyz, acc_int = [], []
    kept_xyz = np.zeros((0, 3), np.float32)
    kept_int = np.zeros((0,), np.uint8)
    stamps, poses = [], []
    rng_path = os.path.join(a.out, 'ranges.u16')
    rng_f = open(rng_path, 'wb')
    t_start = time.time()

    while r.has_next():
        _, data, _ = r.read_next()
        m = deserialize_message(data, msg_t)
        ts = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if ts < traj.lo - 0.5 or ts > traj.hi + 0.5:
            continue

        off = {f.name: f.offset for f in m.fields}
        n = m.width * m.height
        raw = np.frombuffer(m.data, dtype=np.uint8).reshape(n, m.point_step)

        rng_mm = raw[:, off['range']:off['range'] + 4].copy().view(np.uint32).reshape(-1)
        # range image cache, centimetres (uint16 caps at 655 m; OS-0 max is 200)
        rng_f.write(np.minimum(rng_mm // 10, 65535).astype(np.uint16).tobytes())

        valid = rng_mm != 0
        if not valid.any():
            continue
        xyz = raw[:, off['x']:off['x'] + 12].copy().view(np.float32).reshape(n, 3)[valid]
        tof = raw[:, off['t']:off['t'] + 4].copy().view(np.uint32).reshape(-1)[valid]
        inten = raw[:, off['reflectivity']:off['reflectivity'] + 2].copy() \
                   .view(np.uint16).reshape(-1)[valid]

        d = np.linalg.norm(xyz, axis=1)
        keep = (d >= a.min_range) & (d <= a.max_range)
        xyz, tof, inten = xyz[keep], tof[keep], inten[keep]
        if len(xyz) == 0:
            continue

        # deskew: place each point using the optimised pose at its own time
        pt_t = ts + tof * 1e-9
        edges = np.linspace(pt_t.min(), pt_t.max(), TIME_BINS + 1)
        centres = 0.5 * (edges[:-1] + edges[1:])
        pos_b, rot_b = traj.at(centres)
        b = np.clip(np.searchsorted(edges, pt_t) - 1, 0, TIME_BINS - 1)
        world = np.einsum('nij,nj->ni', rot_b[b], xyz.astype(np.float64)) + pos_b[b]

        acc_xyz.append(world.astype(np.float32))
        acc_int.append(np.clip(inten, 0, 255).astype(np.uint8))

        p0, r0 = traj.at(np.array([ts]))
        T = np.eye(4); T[:3, :3] = r0[0]; T[:3, 3] = p0[0]
        stamps.append(ts); poses.append(T)
        n_scans += 1

        if n_scans % BATCH_SCANS == 0:
            bx = np.concatenate(acc_xyz); bi = np.concatenate(acc_int)
            bx, bi = dedup(bx, bi)
            kept_xyz = np.concatenate([kept_xyz, bx])
            kept_int = np.concatenate([kept_int, bi])
            if len(kept_xyz) > compact_at:
                kept_xyz, kept_int = dedup(kept_xyz, kept_int)
            acc_xyz, acc_int = [], []
            el = time.time() - t_start
            print(f'  {n_scans} scans  {len(kept_xyz)/1e6:.2f} M pts  '
                  f'{el:.0f}s  ({n_scans/max(el,1):.1f} scan/s)', flush=True)

        if a.max_scans and n_scans >= a.max_scans:
            print(f'  stopping at --max-scans {a.max_scans}', flush=True)
            break

    if acc_xyz:
        bx = np.concatenate(acc_xyz); bi = np.concatenate(acc_int)
        bx, bi = dedup(bx, bi)
        kept_xyz = np.concatenate([kept_xyz, bx])
        kept_int = np.concatenate([kept_int, bi])
    rng_f.close()

    kept_xyz, kept_int = dedup(kept_xyz, kept_int)
    np.save(os.path.join(a.out, 'cloud.npy'), kept_xyz)
    np.save(os.path.join(a.out, 'intensity.npy'), kept_int)
    np.savez(os.path.join(a.out, 'scan_meta.npz'),
             stamps=np.array(stamps), poses=np.array(poses),
             beam_altitude_angles=(ba if ba is not None else np.array([])),
             rows=ROWS, cols=COLS, n_scans=n_scans)
    how = f'graded [{a.grade}]' if a.grade else f'{a.voxel} m'
    print(f'\n{n_scans} scans -> {len(kept_xyz):,} points at {how}')
    print('wrote', a.out, flush=True)


if __name__ == '__main__':
    sys.exit(main())
