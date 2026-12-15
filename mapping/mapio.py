#!/usr/bin/env python3
"""PCD read/write and Autoware map-package assembly.

Autoware's pointcloud_map_loader wants a binary PCD with fields x y z intensity
as float32 -- exactly what the Brooklyn Commons map ships (7,497,016 points,
119,952,448 bytes = 16 B/point + header). We mirror that layout so the result
drops into the same workflow.
"""
import os
import re

import numpy as np

HEADER = """# .PCD v0.7 - Point Cloud Data file format
VERSION 0.7
FIELDS x y z intensity
SIZE 4 4 4 4
TYPE F F F F
COUNT 1 1 1 1
WIDTH {n}
HEIGHT 1
VIEWPOINT 0 0 0 1 0 0 0
POINTS {n}
DATA binary
"""


def write_pcd(path, xyz, intensity=None):
    """Binary XYZI PCD. intensity may be uint8/uint16/float; stored as float32."""
    xyz = np.asarray(xyz, dtype=np.float32).reshape(-1, 3)
    n = len(xyz)
    if intensity is None:
        intensity = np.zeros(n, np.float32)
    inten = np.asarray(intensity, dtype=np.float32).reshape(-1)
    assert len(inten) == n, f'intensity {len(inten)} != points {n}'
    buf = np.empty((n, 4), dtype=np.float32)
    buf[:, :3] = xyz
    buf[:, 3] = inten
    os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
    with open(path, 'wb') as f:
        f.write(HEADER.format(n=n).encode())
        f.write(buf.tobytes())
    return n


def read_pcd_xyzi(path):
    """Read a binary XYZI PCD written by us or by PCL."""
    with open(path, 'rb') as f:
        head = b''
        while b'DATA' not in head:
            head += f.read(1)
        head += f.readline()
        n = int(re.search(rb'POINTS (\d+)', head).group(1))
        if b'DATA binary' not in head:
            raise ValueError('only binary PCD supported: ' + path)
        raw = np.frombuffer(f.read(n * 16), dtype=np.float32).reshape(-1, 4)
    return raw[:, :3].copy(), raw[:, 3].copy()


# --------------------------------------------------------------------------
LANELET_STUB = """<?xml version="1.0" encoding="UTF-8"?>
<osm generator="hudson-map-build" version="0.6">
  <MetaInfo format_version="1" map_version="1"/>
  <node id="1" lat="" lon="" version="1">
    <tag k="local_x" v="{x0:.4f}"/><tag k="local_y" v="{y0:.4f}"/><tag k="ele" v="{z:.4f}"/>
  </node>
  <node id="2" lat="" lon="" version="1">
    <tag k="local_x" v="{x1:.4f}"/><tag k="local_y" v="{y1:.4f}"/><tag k="ele" v="{z:.4f}"/>
  </node>
  <node id="3" lat="" lon="" version="1">
    <tag k="local_x" v="{x2:.4f}"/><tag k="local_y" v="{y2:.4f}"/><tag k="ele" v="{z:.4f}"/>
  </node>
  <node id="4" lat="" lon="" version="1">
    <tag k="local_x" v="{x3:.4f}"/><tag k="local_y" v="{y3:.4f}"/><tag k="ele" v="{z:.4f}"/>
  </node>
  <way id="10" version="1">
    <nd ref="1"/><nd ref="2"/>
    <tag k="type" v="line_thin"/><tag k="subtype" v="solid"/>
  </way>
  <way id="11" version="1">
    <nd ref="3"/><nd ref="4"/>
    <tag k="type" v="line_thin"/><tag k="subtype" v="solid"/>
  </way>
  <relation id="100" version="1">
    <member type="way" ref="10" role="left"/>
    <member type="way" ref="11" role="right"/>
    <tag k="type" v="lanelet"/><tag k="subtype" v="road"/>
    <tag k="location" v="urban"/><tag k="one_way" v="no"/>
  </relation>
</osm>
"""


def write_lanelet_stub(path, traj_xy, z=0.0, half_width=1.5):
    """Minimal valid lanelet2: one lanelet spanning the trajectory.

    Autoware's map component starts lanelet2_map_loader in the same container as
    pointcloud_map_loader -- if the lanelet loader throws, the pointcloud map
    goes with it. So even a pointcloud-only deliverable needs a valid .osm.
    Written with empty lat/lon and local_x/local_y tags, which is exactly what
    the Commons map does under projector_type: Local.
    """
    p0, p1 = np.asarray(traj_xy[0]), np.asarray(traj_xy[-1])
    d = p1 - p0
    nrm = np.array([-d[1], d[0]])
    nrm = nrm / (np.linalg.norm(nrm) + 1e-9) * half_width
    os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
    open(path, 'w').write(LANELET_STUB.format(
        x0=p0[0] + nrm[0], y0=p0[1] + nrm[1],
        x1=p1[0] + nrm[0], y1=p1[1] + nrm[1],
        x2=p0[0] - nrm[0], y2=p0[1] - nrm[1],
        x3=p1[0] - nrm[0], y3=p1[1] - nrm[1], z=z))


def write_projector_local(path):
    os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
    open(path, 'w').write('projector_type: Local\n')


def write_projector_localcartesian(path, lat, lon, alt):
    """LocalCartesian with a WGS84 vertical datum.

    NOT "LocalCartesianWGS84" -- that string does not exist in this Autoware.
    autoware_map_msgs/MapProjectorInfo defines exactly:
    Local, LocalCartesian, LocalCartesianUTM, MGRS, TransverseMercator.
    """
    os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
    open(path, 'w').write(
        'projector_type: LocalCartesian\n'
        'vertical_datum: WGS84\n'
        'map_origin:\n'
        f'  latitude: {lat:.10f}\n'
        f'  longitude: {lon:.10f}\n'
        f'  altitude: {alt:.4f}\n')


def make_package(out_dir, xyz, intensity, traj_xy, origin=None, view_voxel=0.3):
    """Assemble a complete Autoware map package."""
    os.makedirs(out_dir, exist_ok=True)
    n = write_pcd(os.path.join(out_dir, 'pointcloud_map.pcd'), xyz, intensity)

    # decimated copy for on-vehicle / low-VRAM viewing
    keys = np.floor(np.asarray(xyz) / view_voxel).astype(np.int64)
    keys -= keys.min(axis=0)
    k = (keys[:, 0] << 42) | (keys[:, 1] << 21) | keys[:, 2]
    _, idx = np.unique(k, return_index=True)
    nv = write_pcd(os.path.join(out_dir, 'pointcloud_map_view.pcd'),
                   np.asarray(xyz)[idx], np.asarray(intensity)[idx])

    z0 = float(np.percentile(np.asarray(xyz)[:, 2], 5))
    write_lanelet_stub(os.path.join(out_dir, 'lanelet2_map.osm'), traj_xy, z=z0)
    if origin is None:
        write_projector_local(os.path.join(out_dir, 'map_projector_info.yaml'))
    else:
        write_projector_localcartesian(
            os.path.join(out_dir, 'map_projector_info.yaml'), *origin)
    return n, nv
