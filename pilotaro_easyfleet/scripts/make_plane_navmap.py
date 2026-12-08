#!/usr/bin/env python3
# Copyright 2026 Juan S. Cely G.
# Copyright 2026 Intelligent Robotics Lab, Universidad Rey Juan Carlos
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Make the NavMap of the low altitude transit: a horizontal plane at height z.

The drone flies a plane of constant height, so its NavMap is that plane, a little below the
cruise altitude: what the lidar sees above it is an obstacle, what is below it (the ground,
low roofs) is not. launch/drone_capabilities_easynav.launch.py runs it when it starts, with
z = cruise altitude - clearance, so the plane always follows the cruise altitude.

Three steps:
  1. The plane as an organized point cloud (.pcd, a grid of the given spacing over
     [x0, x1] x [y0, y1]).
  2. navmap_tools' pointcloud_to_navmap meshes it (a grid is meshed by its indices, no gaps).
  3. The frame of the map and of its surfaces is set: pointcloud_to_navmap only sets the
     header, and leaves the surfaces in "map". EasyNav's NavMap filters work in the frame
     of the surfaces, which has to be the map frame of EasyNav (the odometry frame).
     The .navmap file is the NavMap message serialized (CDR) after a header (magic, version,
     codec, raw and stored size), optionally zlib-compressed.

usage: make_plane_navmap.py --output map.navmap --z 12.1 --frame x500/odom
                            [--bounds x0 y0 x1 y1] [--spacing 1.0]
"""

import argparse
import math
import os
import struct
import subprocess
import sys
import tempfile
import zlib

from ament_index_python.packages import get_package_prefix
from navmap_ros_interfaces.msg import NavMap
from rclpy.serialization import deserialize_message, serialize_message

MAGIC = b'NAVMAP\0\0'
HEADER = struct.Struct('<8sIIQQ')  # magic, version, codec, raw size, stored size
CODEC_ZLIB = 1


def write_plane_cloud(path, x0, y0, x1, y1, z, step):
    nx = int(math.floor((x1 - x0) / step + 1e-9)) + 1
    ny = int(math.floor((y1 - y0) / step + 1e-9)) + 1
    with open(path, 'w') as f:
        f.write('# .PCD v0.7 - Point Cloud Data file format\n')
        f.write('VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n')
        f.write(f'WIDTH {nx}\nHEIGHT {ny}\nVIEWPOINT 0 0 0 1 0 0 0\n')
        f.write(f'POINTS {nx * ny}\nDATA ascii\n')
        for j in range(ny):
            y = y0 + j * step
            f.write(''.join(f'{x0 + i * step:.3f} {y:.3f} {z:.3f}\n' for i in range(nx)))


def set_frame(path, frame):
    data = open(path, 'rb').read()
    magic, version, codec, raw_size, stored_size = HEADER.unpack_from(data)
    if magic != MAGIC:
        raise RuntimeError(f'{path} is not a .navmap file')
    payload = data[HEADER.size:HEADER.size + stored_size]
    raw = zlib.decompress(payload) if codec == CODEC_ZLIB else payload
    msg = deserialize_message(raw[:raw_size], NavMap)
    msg.header.frame_id = frame
    for surface in msg.surfaces:
        surface.frame_id = frame
    raw = serialize_message(msg)
    payload = zlib.compress(raw) if codec == CODEC_ZLIB else raw
    with open(path, 'wb') as f:
        f.write(HEADER.pack(MAGIC, version, codec, len(raw), len(payload)))
        f.write(payload)


def make_plane_navmap(output, z, frame, bounds=(-180.0, 780.0, 20.0, 1020.0), spacing=1.0):
    tool = os.path.join(get_package_prefix('navmap_tools'), 'lib', 'navmap_tools',
                        'pointcloud_to_navmap')
    os.makedirs(os.path.dirname(os.path.abspath(output)), exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        cloud = os.path.join(tmp, 'plane.pcd')
        write_plane_cloud(cloud, *bounds, z, spacing)
        # Written next to the output and renamed: a launch never reads half a map
        partial = output + '.partial'
        subprocess.run([tool, '--input', cloud, '--output', partial,
                        '--resolution', str(spacing), '--frame-id', frame],
                       check=True, stdout=subprocess.DEVNULL)
        set_frame(partial, frame)
        os.replace(partial, output)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--output', required=True)
    parser.add_argument('--z', type=float, required=True, help='height of the plane [m]')
    parser.add_argument('--frame', required=True, help='map frame of EasyNav')
    parser.add_argument('--bounds', type=float, nargs=4, default=[-180.0, 780.0, 20.0, 1020.0],
                        metavar=('X0', 'Y0', 'X1', 'Y1'))
    parser.add_argument('--spacing', type=float, default=1.0, help='grid spacing [m]')
    args = parser.parse_args()
    make_plane_navmap(args.output, args.z, args.frame, args.bounds, args.spacing)
    print(f'{args.output}: plane at z = {args.z} in {args.frame}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
