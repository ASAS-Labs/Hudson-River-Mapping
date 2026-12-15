"""Where the Hudson pipeline reads its inputs and writes its outputs.

Every script used to hard-code these. They now come from here, and each one can
be overridden with an environment variable. With none set, the defaults are
relative to the folder this file is in: DATA is that folder and ROOT its
parent. For the copies in ~/hudson/present on the workstation that is exactly
what the scripts hard-coded before. A copy in a repository checkout resolves
inside the checkout instead; there,  export HUDSON_DATA=~/hudson/present  alone
restores the workstation layout (ROOT becomes ~/hudson, with runs/ and liosam/).

The desktop app (app/ in this repository) sets these per job, so a job reads
the recording it was given and writes only inside its own job folder.

    HUDSON_DATA            folder relative paths resolve against (was HERE)
    HUDSON_ROOT            parent of runs/ and liosam/       (default: DATA/..)
    HUDSON_RUNS            metrics, figures, videos          (default: ROOT/runs)
    HUDSON_LIOSAM          LIO-SAM outputs, <run>_gps/       (default: ROOT/liosam)
    HUDSON_BAGS            folder of the original recordings
    HUDSON_BAG_<RUN>       one recording: a folder of .mcap files or one .mcap
    HUDSON_TRAJ_<RUN>      that recording's transformations.pcd
    HUDSON_CALIB           extrinsic_solved.json
    HUDSON_PY              the pipeline's Python (default: DATA/splatenv/bin/python
                           if it exists, else the Python running the script)
    HUDSON_POTREE          PotreeConverter binary
    HUDSON_VIEWER          map viewer folder the octree is installed into
                           (default: DATA/viewer; set it too when you set HUDSON_DATA)
    HUDSON_CAMERA_TOPIC    default /camera/color/image_raw
    HUDSON_LIDAR_TOPIC     default /ouster/points

<RUN> is the run name upper-cased with anything not A-Z/0-9 turned into _,
so run "pier-2027a" reads HUDSON_BAG_PIER_2027A.
"""
import glob
import os
import re
import sys


def _env(key, default):
    v = os.environ.get(key)
    return v if v else default


def _dir(key, default):
    """A folder: ~ expanded, absolute, no trailing slash. With 'present/' the
    slash would make ROOT == DATA instead of its parent."""
    return os.path.normpath(os.path.abspath(os.path.expanduser(_env(key, default))))


CODE = os.path.dirname(os.path.abspath(__file__))
DATA = _dir('HUDSON_DATA', CODE)
ROOT = _dir('HUDSON_ROOT', os.path.dirname(DATA))
RUNS = _dir('HUDSON_RUNS', os.path.join(ROOT, 'runs'))
LIOSAM = _dir('HUDSON_LIOSAM', os.path.join(ROOT, 'liosam'))
BAGS = _dir('HUDSON_BAGS',
            '/media/asas_labs/One Touch/bags/Hudson Piers Data Collection/08152026')
CALIB = _env('HUDSON_CALIB', os.path.join(DATA, 'extrinsic_solved.json'))
# splatenv next to the data, as on the workstation; elsewhere (a checkout, or a
# data folder without one) the Python running this script, which the README
# says is splatenv
_SPLATENV = os.path.join(DATA, 'splatenv', 'bin', 'python')
PY = _env('HUDSON_PY', _SPLATENV if os.path.exists(_SPLATENV) else sys.executable)
POTREE = _env('HUDSON_POTREE', os.path.expanduser(
    '~/potree_build/PotreeConverter/build/PotreeConverter'))
VIEWER = _dir('HUDSON_VIEWER', os.path.join(DATA, 'viewer'))
CAMERA_TOPIC = _env('HUDSON_CAMERA_TOPIC', '/camera/color/image_raw')
LIDAR_TOPIC = _env('HUDSON_LIDAR_TOPIC', '/ouster/points')

# The two recordings of 2026-08-14, as the scripts named them before.
KNOWN_BAGS = {
    'run1': 'lot_run_1_20260814_075753/lot_run_1_20260814_075753_0.mcap',
    'run2': 'lot_run_2_20260814_113703/lot_run_2_20260814_113703_0.mcap',
}


def run_key(run):
    """'pier-2027a' -> 'PIER_2027A' (the suffix of its environment variables)."""
    return re.sub(r'[^A-Z0-9]', '_', run.upper())


def bag(run):
    """The recording for `run`: a folder of .mcap files or a single .mcap."""
    v = os.environ.get('HUDSON_BAG_' + run_key(run))
    if v:
        return v
    if run in KNOWN_BAGS:
        return os.path.join(BAGS, KNOWN_BAGS[run])
    raise SystemExit(f"no recording known for run '{run}': set "
                     f"HUDSON_BAG_{run_key(run)} to its folder or .mcap file")


def bag_files(run):
    """The .mcap files of `run`, in recording order."""
    p = bag(run)
    if os.path.isdir(p):
        files = sorted(glob.glob(os.path.join(p, '*.mcap')),
                       key=lambda f: [int(t) if t.isdigit() else t
                                      for t in re.split(r'(\d+)', os.path.basename(f))])
        if not files:
            raise SystemExit(f'no .mcap files in {p}')
        return files
    if not os.path.exists(p):
        raise SystemExit(f'recording not found: {p} (is the drive plugged in?)')
    return [p]


def trajectory(run):
    """LIO-SAM's transformations.pcd for `run`."""
    return _env('HUDSON_TRAJ_' + run_key(run),
                os.path.join(LIOSAM, f'{run}_gps', 'transformations.pcd'))


class BagReader:
    """One mcap reader over all files of a recording.

    For a single file this is exactly make_reader(f): iter_messages is passed
    straight through. rosbag2 splits a long recording into consecutive files,
    so for several files the readers are chained in order, which keeps the
    messages in time order.
    """

    def __init__(self, run):
        self.files = bag_files(run)
        self._fh = []
        self._readers = []

    def __enter__(self):
        from mcap.reader import make_reader
        for p in self.files:
            f = open(p, 'rb')
            self._fh.append(f)
            self._readers.append(make_reader(f))
        return self

    def __exit__(self, *exc):
        for f in self._fh:
            f.close()
        return False

    def name(self):
        b = os.path.basename(self.files[0])
        return b if len(self.files) == 1 else f'{b} (+{len(self.files) - 1} more)'

    def span(self):
        """(first, last) message time in ns over every file."""
        t0, t1 = [], []
        for r in self._readers:
            ci = r.get_summary().chunk_indexes
            t0.append(min(c.message_start_time for c in ci))
            t1.append(max(c.message_end_time for c in ci))
        return min(t0), max(t1)

    def iter_messages(self, **kw):
        if len(self._readers) == 1:
            yield from self._readers[0].iter_messages(**kw)
            return
        for r in self._readers:
            yield from r.iter_messages(**kw)
