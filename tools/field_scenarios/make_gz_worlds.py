#!/usr/bin/env python3
"""Gazebo (gz sim 8, image ubts-steer-sim) worlds of the 11/20 orchard rows and the 11/19 corridor, built from the same
files as the 2D T1-rig worlds (tools/field_scenarios/data), so that the Embree LiDAR of the stack sees the 2D raster in
its scan plane.

자리값 기반 SIM 세계 (placeholder-based SIM world). Not physical truth; not field validation.

Outputs, one folder per world under <out>/<world id>/ (--out or UBTS_FIELD_WORLDS_DIR: a build folder OUTSIDE the
repository; the files are generated on demand and never committed). compose.field_scenarios.yaml mounts that folder
read-only at /field_worlds in the sim container, so every mesh / texture URI in the SDF is an absolute
/field_worlds/<world id>/... path (--mount changes the container path):
  meshes/*.obj                 Wavefront OBJ (LF), at most 60,000 vertices each
  textures/*.jpg               tiled ground textures (procedural)
  <id>_<ground>.models.sdf     fragment: <sdf><world> with the static orchard models (+ <scene>); gz_splice.py puts it
                               into the steered-rover scene that gz_assemble builds (w0_force base, rover kept)
  <id>.cameras.sdf             fragment: fixed camera models for the closed-loop stack (rendered only when subscribed)
  <id>_<ground>.world.sdf      stand-alone preview world (no rover) for syntax checks and the gz GUI
  MANIFEST.json                provenance of every element, parameters, files (sha256), counts, triangles, checks

Scan-plane rule (the core of the LiDAR equivalence): the stack LiDAR (cpu_lidar.py, pinned) intersects every static
VISUAL triangle. Inside the band z = BAND (0.25-0.90 m; LiDAR 0.55 m in the measured profile, 0.57 m documented in the
field) the only geometry is the 2D raster itself: every reflecting 5 cm cell (hard or foliage) is a prism over the band
(cells merged into rectangles per material). Everything else (canopy, posts, stakes, wires, trunks, overhead trellis,
bags, buildings, forest) is drawn only below BAND[0] or above BAND[1], except far scenery that stays more than CLEAR_M
from every reachable vehicle position (beyond the 30 m LiDAR range). Hard-cell extrusions that cover the whole band
(corridor walls, crisp structures) are equivalent too. The check (--check, default on) re-rasterises the written band
meshes (cell-exact closure), verifies that no other triangle enters the band, and casts 3,200-ray scans against all
visual triangles (numpy Moller-Trumbore, the cpu_lidar rule) and against the T1 rig raster LiDAR (RasterLidarCaster).

Provenance tags (MANIFEST 'provenance'): measured_tape, field_derived (method named in the spec), documented, assumed.

usage (repository root): python -I -B tools/field_scenarios/make_gz_worlds.py --out <build folder> [apple] [pear]
       [corridor] [--mount /field_worlds] [--no-check] [--rough-preset w1]
"""
import argparse
import hashlib
import io
import json
import math
import os
import sys
import time
import types
import xml.etree.ElementTree as E

import numpy as np

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import field_data as FD  # noqa: E402

REPO = FD.REPO                                                 # the repository root (closed_loop for the ray check)
OUT_ENV = 'UBTS_FIELD_WORLDS_DIR'
OUT_ROOT = None                                                # the build folder of this process (main / build_world)
SCHEMA = 'ubts.field_gz_world.v1'
LABEL_KO = '자리값 기반 SIM 세계 · 11/20 현장 LiDAR 누적(사과·배) / 11/19 녹화 스캔(복도)에서 유도 · 3D 모양은 가정 · 물리적 참값 아님'
MOUNT = '/field_worlds'
RES = .05
BAND = (.25, .90)                     # scan-plane band [m]: only raster geometry inside
LIDAR_Z = dict(stack_profile_m=.55, field_documented_m=.57)
MAX_RANGE = 30.                       # rover.yaml lidar max_m (pinned)
CLEAR_M = 32.                         # band-crossing scenery stays this far from the reachable area
VERT_LIMIT = 60000
SEED = 1127
TEX_TILE_M = 4.                       # ground texture repeat [m]
IDS = {'apple': 'apple_row2', 'pear': 'pear_row1', 'corridor': 'corridor_1119'}
FREE, UNCERTAIN, UNOBSERVED, OCCUPIED, ADDED_HARD, ADDED_BRANCH, UNCERTAIN_OCC = range(7)
REFLECT = (OCCUPIED, ADDED_HARD, ADDED_BRANCH)

# Ground variants. mu: SDF ODE friction of the ground (DART uses min(wheel, ground); wheels 0.9 in the profile).
GENTLE = dict(bump_m=.02, micro_m=.006, rut_depth_m=.02, rut_offset_m=.70, rut_width_m=.18, grid_m=.2,
              provenance='assumed: gentle variant (about half of the W1 generator defaults); slope, ruts and bumps of '
                         'the 11/20 rows were not recorded')
W1_ROUGH = dict(bump_m=.045, micro_m=.01, rut_depth_m=.035, rut_offset_m=.72, rut_width_m=.18, grid_m=.2,
                provenance='assumed: the existing W1 Gazebo generator defaults (spec ground.optional_roughness)')
GROUNDS = {
    'flat': dict(mu=1.0, rough=None, provenance='assumed: flat (spec ground.slope model flat); mu 1.0 = profile '
                                                'ground_mu (W0, field1010)'),
    'lowmu': dict(mu=.6, rough=None, provenance='assumed: flat, ground mu 0.6 (grass with leaf litter / smooth tile; '
                                                'not measured) for slip runs'),
    'rough': dict(mu=.6, rough='gentle', provenance='assumed: gentle roughness in the aisle (parameters below) and '
                                                    'ground mu 0.6; not measured'),
    'closed': dict(mu=1.0, rough=None, provenance='assumed: flat, mu 1.0; MEDIA variant of the corridor: door panels '
                                                  'also inside the scan-plane band (extra LiDAR returns where the raster '
                                                  'has none: see checks.rays_closed)'),
}
VARIANTS = {'apple': ('flat', 'lowmu', 'rough'), 'pear': ('flat', 'lowmu', 'rough'),
            'corridor': ('flat', 'lowmu', 'closed')}

# Materials (SIM_ASSUMED colours; camera_rows.jpg qualitative). spec = specular grey level.
MAT = {
    'leaf_a': (.13, .25, .08), 'leaf_b': (.22, .36, .11), 'leaf_c': (.42, .40, .15), 'leaf_d': (.55, .32, .12),
    'pear_y': (.70, .60, .17), 'pear_g': (.45, .50, .17), 'pear_d': (.25, .35, .12),
    'stem': (.23, .18, .13), 'bark': (.30, .23, .16), 'post': (.66, .66, .64), 'stake': (.58, .57, .50),
    'wire': (.50, .50, .52), 'pipe': (.72, .72, .74), 'struct_veg': (.30, .33, .17), 'struct_solid': (.58, .56, .52),
    'bag': (.92, .92, .90), 'bldg_wall': (.84, .83, .80), 'bldg_grey': (.66, .66, .66), 'bldg_roof': (.42, .40, .38),
    'bldg_band': (.80, .45, .18), 'window': (.15, .18, .22), 'forest_a': (.20, .30, .12), 'forest_b': (.55, .38, .15),
    'forest_c': (.40, .42, .16), 'wall': (.86, .85, .80), 'baseboard': (.36, .34, .31), 'object': (.50, .45, .40),
    'ground': (1., 1., 1.),
}


# ===================================================================================================================
# small helpers
# ===================================================================================================================
def sha_bytes(raw):
    return hashlib.sha256(raw).hexdigest()


def sha_file(path):
    with open(path, 'rb') as fh:
        return sha_bytes(fh.read())


def write_bytes(path, raw):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'wb') as fh:
        fh.write(raw)


def write_json(path, obj):
    write_bytes(path, (json.dumps(obj, ensure_ascii=False, indent=1, allow_nan=False) + '\n').encode('utf-8'))


def read_json(path):
    with open(path, 'rb') as fh:
        return json.loads(fh.read().decode('utf-8'))


def num(v):
    s = '%.5f' % float(v)
    s = s.rstrip('0').rstrip('.') if '.' in s else s
    return '0' if s in ('-0', '') else s


def parse_pgm(raw):
    pos, tokens = 0, []
    while len(tokens) < 4:
        while raw[pos:pos + 1] in (b' ', b'\n', b'\r', b'\t'):
            pos += 1
        if raw[pos:pos + 1] == b'#':
            pos = raw.index(b'\n', pos) + 1
            continue
        end = pos
        while raw[end:end + 1] not in (b' ', b'\n', b'\r', b'\t'):
            end += 1
        tokens.append(raw[pos:end])
        pos = end
    if tokens[0] != b'P5':
        raise ValueError('not a binary PGM')
    w, h = int(tokens[1]), int(tokens[2])
    img = np.frombuffer(raw[pos + 1:pos + 1 + w * h], dtype=np.uint8).reshape(h, w)
    return img[::-1].copy()                      # row 0 = lowest y


def rng_of(*keys):
    return np.random.default_rng([SEED] + [int(k) for k in keys])


# ===================================================================================================================
# mesh primitives (numpy)
# ===================================================================================================================
def _unit_box():
    corners = np.array([[x, y, z] for x in (0., 1.) for y in (0., 1.) for z in (0., 1.)])
    faces = [((1, 0, 0), (4, 6, 7, 5)), ((-1, 0, 0), (0, 1, 3, 2)), ((0, 1, 0), (2, 3, 7, 6)),
             ((0, -1, 0), (0, 4, 5, 1)), ((0, 0, 1), (1, 5, 7, 3)), ((0, 0, -1), (0, 2, 6, 4))]
    V, N, F = [], [], []
    for n, quad in faces:
        base = len(V)
        for q in quad:
            V.append(corners[q])
            N.append(n)
        for tri in ((0, 1, 2), (0, 2, 3)):
            a, b, c = (base + t for t in tri)
            nrm = np.cross(np.array(V[b]) - V[a], np.array(V[c]) - V[a])
            F.append((a, b, c) if np.dot(nrm, n) > 0 else (a, c, b))
    return np.array(V, float), np.array(N, float), np.array(F, np.int64)


BOX_V, BOX_N, BOX_F = _unit_box()


def boxes(lo, hi, yaw=None):
    """Axis-aligned (or yawed about the box centre) boxes: lo, hi (n, 3). Returns V, N, F."""
    lo, hi = np.atleast_2d(lo).astype(float), np.atleast_2d(hi).astype(float)
    n = len(lo)
    V = lo[:, None, :] + BOX_V[None] * (hi - lo)[:, None, :]
    N = np.broadcast_to(BOX_N, (n, 24, 3)).copy()
    if yaw is not None:
        yaw = np.broadcast_to(np.asarray(yaw, float), (n,))
        c, s = np.cos(yaw), np.sin(yaw)
        ctr = (lo + hi) / 2.
        rel = V - ctr[:, None, :]
        V = np.stack([ctr[:, None, 0] + c[:, None] * rel[..., 0] - s[:, None] * rel[..., 1],
                      ctr[:, None, 1] + s[:, None] * rel[..., 0] + c[:, None] * rel[..., 1], V[..., 2]], -1)
        N = np.stack([c[:, None] * N[..., 0] - s[:, None] * N[..., 1], s[:, None] * N[..., 0] + c[:, None] * N[..., 1],
                      N[..., 2]], -1)
    F = BOX_F[None] + (np.arange(n) * 24)[:, None, None]
    return V.reshape(-1, 3), N.reshape(-1, 3), F.reshape(-1, 3)


def seg_box(p0, p1, w, h):
    """A thin box from p0 to p1 (xy segment at constant z = p0[2]), width w, height h."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    L = float(np.hypot(*(p1[:2] - p0[:2])))
    ctr = (p0 + p1) / 2.
    yaw = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
    lo = ctr - np.array([L / 2., w / 2., h / 2.])
    hi = ctr + np.array([L / 2., w / 2., h / 2.])
    return boxes(lo[None], hi[None], [yaw])


def prism(cx, cy, z0, z1, r, sides=7, caps=True, phase=0.):
    """Vertical n-gon prism (cylinder approximation) with smooth side normals."""
    a = phase + np.arange(sides) * 2 * math.pi / sides
    ring = np.column_stack([cx + r * np.cos(a), cy + r * np.sin(a)])
    nrm = np.column_stack([np.cos(a), np.sin(a), np.zeros(sides)])
    V = np.vstack([np.column_stack([ring, np.full(sides, z0)]), np.column_stack([ring, np.full(sides, z1)])])
    N = np.vstack([nrm, nrm])
    F = []
    for i in range(sides):
        j = (i + 1) % sides
        F += [(i, j, sides + j), (i, sides + j, sides + i)]
    V, N, F = [V], [N], [np.array(F)]
    if caps:
        base = 2 * sides
        top = np.column_stack([ring, np.full(sides, z1)])
        V.append(np.vstack([top, [[cx, cy, z1]]]))
        N.append(np.tile([0., 0., 1.], (sides + 1, 1)))
        F.append(np.array([(base + i, base + (i + 1) % sides, base + sides) for i in range(sides)]))
    return np.vstack(V), np.vstack(N), np.vstack(F)


def tube(p0, p1, r0, r1, sides=5):
    """Tube between two 3D points (branches), no caps."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    ax = p1 - p0
    L = float(np.linalg.norm(ax))
    ax = ax / max(L, 1e-9)
    ref = np.array([0., 0., 1.]) if abs(ax[2]) < .9 else np.array([1., 0., 0.])
    u = np.cross(ax, ref)
    u /= np.linalg.norm(u)
    v = np.cross(ax, u)
    a = np.arange(sides) * 2 * math.pi / sides
    dirs = np.cos(a)[:, None] * u + np.sin(a)[:, None] * v
    V = np.vstack([p0 + r0 * dirs, p1 + r1 * dirs])
    N = np.vstack([dirs, dirs])
    F = []
    for i in range(sides):
        j = (i + 1) % sides
        F += [(i, sides + j, j), (i, sides + i, sides + j)]
    F = np.array(F)
    # orient outward
    tri = V[F]
    nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    out = tri.mean(1) - (p0 + p1) / 2.
    out -= (out @ ax)[:, None] * ax
    flip = np.einsum('ij,ij->i', nrm, out) < 0
    F[flip] = F[flip][:, [0, 2, 1]]
    return V, N, F


_ICO = {}


def icosphere(subdiv):
    if subdiv in _ICO:
        return _ICO[subdiv]
    t = (1. + 5 ** .5) / 2.
    V = [(-1, t, 0), (1, t, 0), (-1, -t, 0), (1, -t, 0), (0, -1, t), (0, 1, t), (0, -1, -t), (0, 1, -t), (t, 0, -1),
         (t, 0, 1), (-t, 0, -1), (-t, 0, 1)]
    V = [np.array(v, float) / np.linalg.norm(v) for v in V]
    F = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4), (11, 10, 2), (10, 7, 6),
         (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9), (4, 9, 5), (2, 4, 11), (6, 2, 10),
         (8, 6, 7), (9, 8, 1)]
    for _ in range(subdiv):
        cache, nf = {}, []

        def mid(i, j):
            key = (min(i, j), max(i, j))
            if key not in cache:
                m = V[i] + V[j]
                V.append(m / np.linalg.norm(m))
                cache[key] = len(V) - 1
            return cache[key]
        for a, b, c in F:
            ab, bc, ca = mid(a, b), mid(b, c), mid(c, a)
            nf += [(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)]
        F = nf
    V, F = np.array(V), np.array(F, np.int64)
    tri = V[F]
    nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    flip = np.einsum('ij,ij->i', nrm, tri.mean(1)) < 0
    F[flip] = F[flip][:, [0, 2, 1]]
    _ICO[subdiv] = (V, F)
    return V, F


def vertex_normals(V, F):
    tri = V[F]
    fn = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    N = np.zeros_like(V)
    for k in range(3):
        np.add.at(N, F[:, k], fn)
    ln = np.linalg.norm(N, axis=1, keepdims=True)
    ln[ln < 1e-12] = 1.
    return N / ln


def blob(c, radii, rng, subdiv=1, rough=.18, yaw=0.):
    """Leafy clump: displaced icosphere; its extent is at most radii x (1 + rough)."""
    U, F = icosphere(subdiv)
    disp = 1. + rough * rng.uniform(-1., 1., len(U))
    P = U * disp[:, None] * np.asarray(radii, float)
    if yaw:
        cy, sy = math.cos(yaw), math.sin(yaw)
        P = np.column_stack([cy * P[:, 0] - sy * P[:, 1], sy * P[:, 0] + cy * P[:, 1], P[:, 2]])
    V = P + np.asarray(c, float)
    return V, vertex_normals(V, F), F.copy()


def grid_surface(xs, ys, H, tile=TEX_TILE_M):
    """Height-field surface z = H[i, j] at (xs[i], ys[j]); tiled UV; normals up."""
    X, Y = np.meshgrid(xs, ys, indexing='ij')
    V = np.column_stack([X.ravel(), Y.ravel(), H.ravel()])
    T = np.column_stack([X.ravel() / tile, Y.ravel() / tile])
    nx, ny = len(xs), len(ys)
    i, j = np.meshgrid(np.arange(nx - 1), np.arange(ny - 1), indexing='ij')
    a = (i * ny + j).ravel()
    b = ((i + 1) * ny + j).ravel()
    c = ((i + 1) * ny + j + 1).ravel()
    d = (i * ny + j + 1).ravel()
    F = np.vstack([np.column_stack([a, b, c]), np.column_stack([a, c, d])])
    return V, vertex_normals(V, F), F, T


# ===================================================================================================================
# mesh sets and OBJ files
# ===================================================================================================================
class MeshSet:
    """Parts grouped by file key (chunk name); each key has one material and one category."""

    def __init__(self):
        self.parts = {}
        self.info = {}

    def add(self, key, material, category, V, N, F, T=None, only=None):
        """only: None (every variant) or the set of variant names whose fragment uses this key."""
        if len(F) == 0:
            return
        if key not in self.parts:
            self.parts[key] = []
            self.info[key] = dict(material=material, category=category, textured=T is not None,
                                  only=None if only is None else sorted(only))
        elif self.info[key]['material'] != material or self.info[key]['category'] != category:
            raise ValueError('mesh key %s: one material and one category per key' % key)
        self.parts[key].append((np.asarray(V, float), np.asarray(N, float), np.asarray(F, np.int64),
                                None if T is None else np.asarray(T, float)))

    def write(self, folder, uri_root, world_id):
        out = []
        for key in sorted(self.parts):
            parts = self.parts[key]
            chunks, cur, nv = [], [], 0
            for p in parts:
                if cur and nv + len(p[0]) > VERT_LIMIT:
                    chunks.append(cur)
                    cur, nv = [], 0
                cur.append(p)
                nv += len(p[0])
            if cur:
                chunks.append(cur)
            for k, chunk in enumerate(chunks):
                V, N, F, T, off = [], [], [], [], 0
                for v, n, f, t in chunk:
                    V.append(v)
                    N.append(n)
                    F.append(f + off)
                    T.append(t)
                    off += len(v)
                V, N, F = np.vstack(V), np.vstack(N), np.vstack(F)
                T = None if not self.info[key]['textured'] else np.vstack(T)
                name = '%s_%02d.obj' % (key, k) if len(chunks) > 1 else '%s.obj' % key
                raw = obj_bytes(V, N, F, T, '%s %s (%s); %s' % (world_id, key, self.info[key]['category'],
                                                                  'SIM world, not physical truth'))
                path = os.path.join(folder, name)
                write_bytes(path, raw)
                out.append(dict(key=key, file='meshes/' + name, uri='%s/meshes/%s' % (uri_root, name),
                                material=self.info[key]['material'], category=self.info[key]['category'],
                                only=self.info[key]['only'],
                                vertices=int(len(V)), triangles=int(len(F)), bytes=len(raw), sha256=sha_bytes(raw),
                                bbox=[[round(float(x), 3) for x in V.min(0)], [round(float(x), 3) for x in V.max(0)]],
                                z_range=[round(float(V[:, 2].min()), 4), round(float(V[:, 2].max()), 4)]))
        return out


def obj_bytes(V, N, F, T=None, header=''):
    """OBJ text in the style of orchard_gazebo.meshes.write_obj (the W1 meshes that gz sim and cpu_lidar's trimesh
    already load in the stack): one normal (and uv) per vertex with the same index, 'f a//a' or 'f a/a/a'."""
    buf = io.BytesIO()
    buf.write(('# %s\n' % header).encode('ascii', 'replace'))
    np.savetxt(buf, V, fmt='v %.3f %.3f %.3f')
    if T is not None:
        np.savetxt(buf, T, fmt='vt %.4f %.4f')
    np.savetxt(buf, np.round(N, 3) + 0., fmt='vn %.3f %.3f %.3f')
    f1 = F + 1
    if T is None:
        np.savetxt(buf, np.repeat(f1, 2, axis=1), fmt='f %d//%d %d//%d %d//%d')
    else:
        np.savetxt(buf, np.repeat(f1, 3, axis=1), fmt='f %d/%d/%d %d/%d/%d %d/%d/%d')
    return buf.getvalue().replace(b'\r\n', b'\n')


def read_obj(path):
    V, F = [], []
    with open(path, 'rb') as fh:
        for line in fh:
            if line.startswith(b'v '):
                V.append(line.split()[1:4])
            elif line.startswith(b'f '):
                F.append([int(t.split(b'/')[0]) for t in line.split()[1:4]])
    return np.array(V, float), np.array(F, np.int64) - 1


# ===================================================================================================================
# textures (procedural, tileable)
# ===================================================================================================================
def periodic_noise(n, sigma_px, rng):
    w = rng.standard_normal((n, n))
    f = np.fft.fftfreq(n)
    g = np.exp(-(f[:, None] ** 2 + f[None, :] ** 2) * (2 * math.pi * sigma_px) ** 2 / 2.)
    out = np.real(np.fft.ifft2(np.fft.fft2(w) * g))
    out -= out.mean()
    return out / (out.std() + 1e-12)


def texture_ground(kind, n=1024):
    rng = rng_of(900, {'apple': 1, 'pear': 2}[kind])
    big, mid, fine = periodic_noise(n, 40, rng), periodic_noise(n, 9, rng), rng.standard_normal((n, n))
    dark, light, dry = np.array([.17, .29, .09]), np.array([.33, .46, .15]), np.array([.47, .43, .22])
    t = np.clip(.5 + .28 * big + .18 * mid, 0, 1)[..., None]
    img = dark * (1 - t) + light * t
    dmix = np.clip(.15 + .25 * periodic_noise(n, 25, rng), 0, .6)[..., None]
    img = img * (1 - dmix) + dry * dmix
    img *= (1. + .07 * fine)[..., None]
    # fallen leaves: ellipses with wrap-around (apple fewer and browner, pear many and yellow; camera_rows.jpg)
    count = {'apple': 2600, 'pear': 7000}[kind]
    palette = {'apple': [((.62, .48, .18), .35), ((.50, .32, .14), .35), ((.70, .58, .22), .2), ((.40, .27, .12), .1)],
               'pear': [((.80, .66, .20), .45), ((.72, .55, .16), .25), ((.62, .44, .15), .2), ((.50, .34, .13), .1)]}
    cols = np.array([c for c, _ in palette[kind]])
    probs = np.array([p for _, p in palette[kind]])
    pick = rng.choice(len(cols), size=count, p=probs / probs.sum())
    yy, xx = np.mgrid[-12:13, -12:13]
    for k in range(count):
        L, W = rng.uniform(4., 10.), rng.uniform(2., 4.5)
        a = rng.uniform(0, math.pi)
        u = (xx * math.cos(a) + yy * math.sin(a)) / L
        v = (-xx * math.sin(a) + yy * math.cos(a)) / W
        m = (u * u + v * v) <= 1.
        cy, cx = rng.integers(0, n, 2)
        rr, cc = (yy[m] + cy) % n, (xx[m] + cx) % n
        shade = cols[pick[k]] * rng.uniform(.8, 1.15)
        img[rr, cc] = img[rr, cc] * .15 + shade * .85
    return np.clip(img, 0, 1)


def texture_tile(n=1024, tiles=4):
    rng = rng_of(901)
    px = n // tiles
    base = np.array([.80, .78, .72])
    img = np.empty((n, n, 3))
    for i in range(tiles):
        for j in range(tiles):
            img[i * px:(i + 1) * px, j * px:(j + 1) * px] = base * rng.uniform(.95, 1.04)
    img *= (1. + .025 * rng.standard_normal((n, n)) + .02 * periodic_noise(n, 6, rng))[..., None]
    g = 3
    for k in range(tiles):
        img[k * px:k * px + g, :] = (.55, .54, .50)
        img[:, k * px:k * px + g] = (.55, .54, .50)
    return np.clip(img, 0, 1)


def save_jpeg(path, img, quality=90):
    from PIL import Image
    arr = (np.clip(img, 0, 1) * 255 + .5).astype(np.uint8)
    buf = io.BytesIO()
    Image.fromarray(arr, 'RGB').save(buf, format='JPEG', quality=quality)
    raw = buf.getvalue()
    write_bytes(path, raw)
    return dict(bytes=len(raw), sha256=sha_bytes(raw), size_px=[int(arr.shape[1]), int(arr.shape[0])])


# ===================================================================================================================
# raster sources
# ===================================================================================================================
def orchard_raster(kind):
    """The published orchard raster again, drawn by rasterise.draw with a layer label per cell (which drawing layer
    wrote the cell last). Verified cell by cell against <id>_classes.pgm."""
    import rasterise as RZ
    wid = IDS[kind]
    meta = FD.orchard_meta(kind)
    spec_raw, spec = FD.orchard_spec_raw(kind)             # checked against the meta SHA-256
    cls_raw = FD.orchard_classes_raw(kind)                 # checked against the meta SHA-256
    published = parse_pgm(cls_raw)

    class TrackCanvas(RZ.Canvas):
        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            self.layer = np.full(self.cls.shape, -1, np.int32)
            self._snap = self.cls.copy()
            self._label = 0

        def flush(self):
            ch = self.cls != self._snap
            self.layer[ch] = self._label
            self._snap = self.cls.copy()

        def stream(self, layer):
            self.flush()
            self._label = int(layer)
            super().stream(layer)

    original = RZ.Canvas
    RZ.Canvas = TrackCanvas
    try:
        cv, counts, params = RZ.draw(spec, seed=int(meta['drawing']['seed']))
    finally:
        RZ.Canvas = original
    cv.flush()
    if cv.cls.shape != published.shape or not np.array_equal(cv.cls, published):
        raise ValueError('%s: the re-drawn raster differs from %s' % (wid, meta['files']['classes']))
    return dict(kind=kind, id=wid, spec=spec, meta=meta, cls=cv.cls, layer=cv.layer, x0=float(cv.s_min),
                y0=float(cv.d_min), sources={'data/' + meta['files']['classes'] + '.gz': meta['sha256']['classes'],
                                             'data/' + meta['files']['spec']: meta['sha256']['spec']},
                rz=RZ, counts=counts)


def corridor_raster():
    raw, yraw = FD.corridor_raw()                          # the PGM is checked against corridor_1119_map.json
    doc = {}
    for line in yraw.decode('utf-8').splitlines():
        if ':' in line:
            k, v = line.split(':', 1)
            doc[k.strip()] = v.strip()
    origin = [float(t) for t in doc['origin'].strip('[]').split(',')]
    occ, free = float(doc['occupied_thresh']), float(doc['free_thresh'])
    pix = parse_pgm(raw)
    p = (255. - pix) / 255.
    cls = np.where(p > occ, OCCUPIED, np.where(p < free, FREE, np.where(p >= .5, UNCERTAIN_OCC, UNCERTAIN))).astype(
        np.uint8)
    cls[pix == 128] = UNOBSERVED                   # raster_corridor.class_lut rule
    cls[[0, -1], :] = UNOBSERVED                   # corridor_sim.corridor_map border ring
    cls[:, [0, -1]] = UNOBSERVED
    mapj = FD.corridor_map()
    starts = mapj['starts']
    return dict(kind='corridor', id='corridor_1119', cls=cls, layer=np.zeros(cls.shape, np.int32), x0=origin[0],
                y0=origin[1], map=mapj, starts=starts,
                sources={'data/corridor_1119.pgm.gz': sha_bytes(raw),
                         'data/corridor_1119.yaml': sha_bytes(yraw),
                         'data/corridor_1119_map.json': sha_bytes(FD.read_bytes('corridor_1119_map.json'))})


# ===================================================================================================================
# band geometry: raster cells -> merged prisms
# ===================================================================================================================
def merge_rects(group):
    """Rectangles (r0, r1, c0, c1, g) of equal group id (>= 0): runs along columns, then identical runs of
    consecutive rows merged."""
    ny = group.shape[0]
    rects, open_ = [], {}
    for r in range(ny):
        row = group[r]
        idx = np.flatnonzero(row >= 0)
        runs = set()
        if len(idx):
            g = row[idx]
            brk = np.flatnonzero((np.diff(idx) != 1) | (np.diff(g) != 0)) + 1
            st = np.concatenate([[0], brk])
            en = np.concatenate([brk, [len(idx)]])
            for a, b in zip(st, en):
                runs.add((int(idx[a]), int(idx[b - 1]), int(g[a])))
        nxt = {}
        for key, r0 in open_.items():
            if key in runs:
                nxt[key] = r0
            else:
                rects.append((r0, r - 1) + key)
        for key in runs:
            if key not in nxt:
                nxt[key] = r
        open_ = nxt
    for key, r0 in open_.items():
        rects.append((r0, ny - 1) + key)
    return rects


def band_from_groups(R, group, table, ms, chunk_m=None):
    """Prisms of every merged rectangle; table[g] = dict(name, slabs=[(material, z0, z1)], category).
    Each group's slabs must cover the whole band (checked)."""
    for g in table:
        z = sorted((a, b) for _, a, b in g['slabs'])
        cov = BAND[0]
        for a, b in z:
            if a <= cov + 1e-9:
                cov = max(cov, b)
        if cov < BAND[1] - 1e-9:
            raise ValueError('group %s does not cover the band' % g['name'])
    rects = merge_rects(group)
    x0, y0 = R['x0'], R['y0']
    by = {}
    for r0, r1, c0, c1, g in rects:
        by.setdefault(g, []).append((x0 + c0 * RES, x0 + (c1 + 1) * RES, y0 + r0 * RES, y0 + (r1 + 1) * RES))
    counts = {}
    for g, lst in by.items():
        a = np.array(lst)
        spec = table[g]
        for k, (mat, z0, z1) in enumerate(spec['slabs']):
            chunk = np.floor((a[:, 0] - x0) / chunk_m).astype(int) if chunk_m else np.zeros(len(a), int)
            for ch in np.unique(chunk):
                m = chunk == ch
                lo = np.column_stack([a[m, 0], a[m, 2], np.full(m.sum(), z0)])
                hi = np.column_stack([a[m, 1], a[m, 3], np.full(m.sum(), z1)])
                V, N, F = boxes(lo, hi)
                ms.add('band_%s_%d_c%02d' % (spec['name'], k, ch), mat, 'band:' + spec['category'], V, N, F)
        counts[spec['name']] = dict(rectangles=len(lst), cells=int((group == g).sum()))
    return rects, counts


# ===================================================================================================================
# scenery helpers (all outside the band)
# ===================================================================================================================
def out_of_band(z0, z1):
    """[(a, b)] parts of [z0, z1] outside the band."""
    parts = []
    if z0 < BAND[0]:
        parts.append((z0, min(z1, BAND[0])))
    if z1 > BAND[1]:
        parts.append((max(z0, BAND[1]), z1))
    return [(a, b) for a, b in parts if b - a > 1e-6]


def add_pole(ms, key, mat, cat, x, y, z0, z1, r, sides=7, clear=False):
    """A vertical pole; clear=True: far scenery that may cross the band (checked against the reachable area)."""
    spans = [(z0, z1)] if clear else out_of_band(z0, z1)
    for a, b in spans:
        V, N, F = prism(x, y, a, b, r, sides, caps=b >= z1 - 1e-9)
        ms.add(key, mat, cat, V, N, F)


def above_band_blob(ms, key, mat, cat, c, radii, rng, subdiv=1, rough=.18, yaw=0.):
    """A clump kept above the band (centre raised if needed)."""
    rz = radii[2] * (1. + rough)
    c = (c[0], c[1], max(c[2], BAND[1] + .02 + rz))
    V, N, F = blob(c, radii, rng, subdiv, rough, yaw)
    ms.add(key, mat, cat, V, N, F)


def below_band_blob(ms, key, mat, cat, c, radii, rng, subdiv=0, rough=.15, yaw=0.):
    rz = radii[2] * (1. + rough)
    top = BAND[0] - .02
    c = (c[0], c[1], min(c[2], top - rz))
    V, N, F = blob(c, radii, rng, subdiv, rough, yaw)
    ms.add(key, mat, cat, V, N, F)


def pick(rng, weights):
    names = list(weights)
    p = np.array([weights[k] for k in names], float)
    return names[int(rng.choice(len(names), p=p / p.sum()))]


def forest(ms, rng, s_lo, s_hi, d_lo, d_hi, step, key='forest'):
    """Background trees on the band of [s_lo, s_hi] x [d_lo, d_hi] (decor, assumed; beyond the LiDAR reach)."""
    s = s_lo
    n = 0
    while s <= s_hi:
        d = rng.uniform(d_lo, d_hi)
        x = s + rng.uniform(-.3, .3) * step
        h = rng.uniform(3.5, 6.5)
        r = rng.uniform(.12, .25)
        add_pole(ms, key + '_trunk', 'bark', 'decor:far', x, d, 0., h, r, 7, clear=True)
        for _ in range(int(rng.integers(3, 6))):
            rr = rng.uniform(1.2, 2.4)
            c = (x + rng.uniform(-1, 1), d + rng.uniform(-1, 1), h + rng.uniform(-.5, 1.8))
            mat = pick(rng, {'forest_a': .45, 'forest_b': .3, 'forest_c': .25})
            V, N, F = blob(c, (rr, rr, rr * rng.uniform(.7, 1.)), rng, 0, .22)
            ms.add('%s_%s' % (key, mat), mat, 'decor:far', V, N, F)
        s += step * rng.uniform(.7, 1.3)
        n += 1
    return n


def building(ms, key, s0, s1, d0, d1, h, wall='bldg_wall', band_colour=True):
    """A plain block with a roof slab, a coloured band and window strips on the -s facade (decor, assumed)."""
    V, N, F = boxes([[s0, d0, 0.]], [[s1, d1, h]])
    ms.add(key + '_wall', wall, 'decor:far', V, N, F)
    V, N, F = boxes([[s0 - .2, d0 - .2, h]], [[s1 + .2, d1 + .2, h + .3]])
    ms.add(key + '_roof', 'bldg_roof', 'decor:far', V, N, F)
    if band_colour:
        V, N, F = boxes([[s0 - .03, d0 - .03, h - 1.0]], [[s1 + .03, d1 + .03, h - .6]])
        ms.add(key + '_band', 'bldg_band', 'decor:far', V, N, F)
    lo, hi = [], []
    for z in np.arange(1.0, h - 1.2, 1.6):
        for d in np.arange(d0 + 1., d1 - 1.5, 2.6):
            lo.append([s0 - .03, d, z])
            hi.append([s0, d + 1.4, z + .9])
    if lo:
        V, N, F = boxes(lo, hi)
        ms.add(key + '_win', 'window', 'decor:far', V, N, F)


# ===================================================================================================================
# apple row 2
# ===================================================================================================================
def axis_fn(L, RZ):
    s_ax, d_ax = RZ.axis_of(L)
    return lambda s: np.interp(s, s_ax, d_ax)


def apple_groups(R):
    spec, cls, layer = R['spec'], R['cls'], R['layer']
    table = [dict(name='post', slabs=[('post', BAND[0], BAND[1])], category='hard_post'),
             dict(name='axis', slabs=[('stem', BAND[0], BAND[1])], category='hard_line'),
             dict(name='leaf_a', slabs=[('leaf_a', BAND[0], BAND[1])], category='foliage'),
             dict(name='leaf_b', slabs=[('leaf_b', BAND[0], BAND[1])], category='foliage'),
             dict(name='leaf_c', slabs=[('leaf_c', BAND[0], BAND[1])], category='foliage'),
             dict(name='leaf_d', slabs=[('leaf_d', BAND[0], BAND[1])], category='foliage'),
             dict(name='struct_veg', slabs=[('struct_veg', BAND[0], BAND[1])], category='structure_diffuse')]
    group = np.full(cls.shape, -1, np.int16)
    refl = np.isin(cls, REFLECT)
    group[refl & (layer == 0)] = 0
    hedge = refl & (layer >= 1) & (layer < 1000)
    group[hedge & (cls == OCCUPIED)] = 1
    fol = hedge & (cls == ADDED_BRANCH)
    rng = rng_of(10)
    ny, nx = cls.shape
    block = rng.choice(4, size=(ny // 2 + 1, nx // 6 + 1), p=[.42, .33, .15, .10])
    rr, cc = np.nonzero(fol)
    shade = block[rr // 2, cc // 6]
    rnd = rng.random(len(rr)) < .2
    shade[rnd] = rng.choice(4, size=int(rnd.sum()), p=[.42, .33, .15, .10])
    group[rr, cc] = 2 + shade
    add_structure_groups(spec, cls, layer, group, table, 6)
    return group, table


def add_structure_groups(spec, cls, layer, group, table, veg_index):
    refl = np.isin(cls, REFLECT)
    for k, it in enumerate(spec['structures']['rows']):
        m = refl & (layer == 1000 + k)
        if not m.any():
            continue
        h = float(it['height_range_m']['value'][1])
        if it.get('appearance', '').startswith('crisp'):
            table.append(dict(name='struct_solid_%d' % k, slabs=[('struct_solid', 0., h)], category='structure_crisp'))
            group[m] = len(table) - 1
        else:
            group[m] = veg_index


def hedge_envelope(L, axis):
    """env(s) -> (d_aisle, d_far) of the near-line hedge segments (0.25 m); 'open' segments use axis -+ 0.2 m."""
    cols = L['hedge_segments']['columns']
    rows = L['hedge_segments']['rows']
    i0, i1, ia, ifar, isrc, icells = (cols.index(k) for k in ('s0', 's1', 'd_aisle_edge', 'd_far_edge',
                                                               'far_edge_source', 'cells'))
    table = {}
    for r in rows:
        if r[isrc] == 'open' or r[icells] < 2:
            continue
        table[int(round(r[i0] / .25))] = (float(r[ia]), float(r[ifar]))

    def env(s):
        k = int(math.floor(s / .25))
        if k in table:
            return table[k]
        a = float(axis(s))
        sign = 1. if a > 0 else -1.
        return a - sign * .2, a + sign * .2
    return env


def in_ranges(s, ranges):
    return any(a <= s <= b for a, b in ranges)


def hedge_line(ms, rng, name, s_a, s_b, env, axis, *, sparse=(), near=True, decor=False, chunk_m=40.,
               posts=True, step=None, subdiv=None):
    """3D hedge of one trellis line outside the band: canopy clumps (above), low skirt and trunks (below), stakes,
    posts and wires (both sides of the band). env(s) -> (d_aisle, d_far); axis(s) -> d of the line."""
    cat = 'decor:outer_row' if decor else ('scenery:near_line' if near else 'scenery:neighbour_line')
    step = step or (.45 if near else (.5 if not decor else .6))
    subdiv = (1 if near else 0) if subdiv is None else subdiv
    weights = {'leaf_a': .42, 'leaf_b': .33, 'leaf_c': .15, 'leaf_d': .10}
    s = s_a + step / 2.
    n_clumps = 0
    while s < s_b:
        x = s + rng.uniform(-.25, .25) * step
        keep = .55 if in_ranges(x, sparse) else 1.
        if rng.random() < keep:
            da, df = env(x)
            sg = 1. if da > 0 else -1.
            inner, outer = da - sg * .05, df + sg * .35          # assumed: canopy a little wider than at 0.57 m
            mid, hw = (inner + outer) / 2., min(.7, max(.25, abs(outer - inner) / 2.))
            top = rng.uniform(2.45, 3.0)
            z = BAND[1] + .02
            while True:
                rz = rng.uniform(.20, .28)
                zc = z + rz * 1.18 + rng.uniform(0., .06)
                if zc + rz > top + .15:
                    break
                mat = pick(rng, weights)
                ck = int(math.floor(x / chunk_m)) + 1
                above_band_blob(ms, '%s_canopy_%s_c%02d' % (name, mat, ck), mat, cat,
                                (x, mid + rng.uniform(-.25, .25) * hw, zc),
                                (rng.uniform(.20, .30) * step / .35, hw * rng.uniform(.9, 1.25), rz), rng, subdiv)
                n_clumps += 1
                z = zc + rz * .9
        s += step
    if not decor:
        # trunks and low skirt below the band (assumed tree spacing 0.9 m; not observable inside the hedge)
        for x in np.arange(s_a + .45, s_b, .9):
            d = float(axis(x))
            add_pole(ms, '%s_trunks' % name, 'bark', cat, x, d, 0., BAND[0] - .005, .035, 6)
            add_pole(ms, '%s_stakes' % name, 'stake', cat, x - .45, d, 0., rng.uniform(2.8, 3.2), .012, 5)
            if near and rng.random() < .75:
                da, df = env(x)
                mat = pick(rng, {'leaf_a': .6, 'leaf_b': .4})
                below_band_blob(ms, '%s_skirt_%s' % (name, mat), mat, cat,
                                (x, (da + df) / 2., .12), (.25, max(.1, abs(df - da) / 2.), .09), rng, 0)
    if posts and not decor:
        for x in np.arange(s_a + 4., s_b - 1., 8.):             # interior posts: assumed every 8 m (not resolved)
            add_pole(ms, '%s_posts' % name, 'post', cat, x, float(axis(x)), 0., 3.6, .045, 8)
        for z in (1.25, 1.95, 2.65, 3.35):                       # wires above the band (assumed heights)
            for x in np.arange(s_a, s_b, 4.):
                x1 = min(s_b, x + 4.)
                V, N, F = seg_box((x, float(axis(x)), z), (x1, float(axis(x1)), z), .008, .008)
                ms.add('%s_wires' % name, 'wire', cat, V, N, F)
    return n_clumps


def build_apple(R, ms, report):
    spec, RZ = R['spec'], R['rz']
    lines = spec['lines']
    axes = {side: axis_fn(lines[side], RZ) for side in ('left', 'right')}
    envs = {side: hedge_envelope(lines[side], axes[side]) for side in ('left', 'right')}
    sparse = {side: [tuple(r) for r in lines[side]['sparse_stretches']['rows']] for side in ('left', 'right')}
    rng = rng_of(20)
    rows = []
    for side in ('left', 'right'):
        e = lines[side]['extent']
        n = hedge_line(ms, rng, 'near_' + side, e['s_first'], e['s_last'], envs[side], axes[side],
                       sparse=sparse[side], near=True)
        for s, d, r, what in lines[side]['posts']['rows']:            # anchor posts at the observed wire ends
            add_pole(ms, 'near_%s_anchor' % side, 'post', 'scenery:near_line', s, d, 0., 3.6, r, 8)
        rows.append(dict(role='near_' + side, s=[e['s_first'], e['s_last']], clumps=n, provenance='field_derived '
                         'axis, extent, hedge envelope, sparse stretches; assumed heights 0.9-3.0 m, tree spacing '
                         '0.9 m, posts every 8 m, wires at 1.25/1.95/2.65/3.35 m'))
    near_med = {side: float(np.median(RZ.axis_of(lines[side])[1])) for side in ('left', 'right')}
    for nb in spec['neighbour_lines']:
        side = 'left' if nb['axis_d_m'] > 0 else 'right'
        e = lines[side]['extent']
        move = nb['axis_d_m'] - near_med[side]
        span = e['s_last'] - e['s_first']
        env_near = envs[side]

        def env(s, env_near=env_near, move=move, e=e, span=span):
            src = e['s_first'] + ((s - 7.3 - e['s_first']) % span)
            a, b = env_near(src)
            return a + move, b + move
        s_a = min(nb['s_first'], -4.0)
        s_b = max(nb['s_last'], 101.)
        n = hedge_line(ms, rng, 'nb_' + nb['role'], s_a, s_b, env, (lambda s, d=nb['axis_d_m']: d + 0. * s),
                       near=False)
        rows.append(dict(role=nb['role'], axis_d_m=nb['axis_d_m'], s=[s_a, s_b], clumps=n,
                         provenance='field_derived axis (spec neighbour_lines); assumed: envelope = near-line pattern '
                                    'moved to the axis and shifted 7.3 m (as the raster), canopy over the assumed '
                                    'full row length %.1f..%.1f m (observed %.2f..%.2f m)'
                                    % (s_a, s_b, nb['s_first'], nb['s_last'])))
    # outer decor rows beyond the raster frame (canopy only, above the band): assumed row spacing 3.8 m
    for sign, last in ((1., 9.525), (-1., -9.925)):
        for k in (1, 2):
            d = last + sign * 3.8 * k
            n = hedge_line(ms, rng, 'outer_%s%d' % ('l' if sign > 0 else 'r', k), -4., 101., (
                lambda s, d=d: (d - .3, d + .3)), (lambda s, d=d: d + 0. * s), near=False, decor=True)
            rows.append(dict(role='outer_decor', axis_d_m=round(d, 3), clumps=n, provenance='assumed: decor rows beyond '
                             'the raster frame (|d| > 12.5 m), canopy only above the band, row spacing 3.8 m'))
    structure_scenery(spec, ms, rng)
    # far scenery beyond the LiDAR reach: forest on both sides and both ends, a low white building at the far end
    reach = reach_box('apple')
    nf = forest(ms, rng_of(21), reach[0] - CLEAR_M - 40., reach[1] + CLEAR_M + 40., reach[3] + CLEAR_M + 1.,
                reach[3] + CLEAR_M + 9., 5.5)
    nf += forest(ms, rng_of(22), reach[0] - CLEAR_M - 40., reach[1] + CLEAR_M + 40., reach[2] - CLEAR_M - 9.,
                 reach[2] - CLEAR_M - 1., 5.5)
    nf += forest(ms, rng_of(23), reach[0] - CLEAR_M - 10., reach[0] - CLEAR_M - 2., -30., 30., 4.)
    building(ms, 'bldg_far', reach[1] + CLEAR_M + 2., reach[1] + CLEAR_M + 9., -9., 5., 3.6, band_colour=False)
    report['rows'] = rows
    report['decor'] = dict(forest_trees=nf, buildings=1, note='assumed decor beyond %.0f m of the reachable area '
                                                              '(LiDAR max range %.0f m)' % (CLEAR_M, MAX_RANGE))


def structure_scenery(spec, ms, rng):
    """Diffuse structures (vegetation / bank / fence: nature unknown): clumps along the polyline above and below the
    band up to the assumed height; crisp ones are solid extrusions of their cells (band groups)."""
    for k, it in enumerate(spec['structures']['rows']):
        if not it.get('draw', True) or it.get('appearance', '').startswith('crisp'):
            continue
        poly = np.array(it['polyline'], float)
        if len(poly) < 2:
            continue
        h = float(it['height_range_m']['value'][1])
        t = max(.15, float(it.get('observed_thickness_m') or .3) / 2.)
        seg = np.hypot(*np.diff(poly, axis=0).T)
        cum = np.concatenate([[0.], np.cumsum(seg)])
        for u in np.arange(.2, cum[-1], .4):
            i = min(int(np.searchsorted(cum, u, 'right')) - 1, len(seg) - 1)
            f = (u - cum[i]) / max(seg[i], 1e-9)
            x, y = poly[i] + f * (poly[i + 1] - poly[i])
            if rng.random() < .85 and h > BAND[1] + .3:
                rz = min(.25, (h - BAND[1]) / 2.4)
                above_band_blob(ms, 'struct_veg_up', 'struct_veg', 'scenery:structure', (x, y, BAND[1] + .05 + rz * 1.2),
                                (.3, t, rz), rng, 0)
            if rng.random() < .7:
                below_band_blob(ms, 'struct_veg_low', 'struct_veg', 'scenery:structure', (x, y, .12), (.25, t, .09),
                                rng, 0)


# ===================================================================================================================
# pear row 1
# ===================================================================================================================
def pear_objects(spec, RZ):
    """Hard objects of the raster (centre, radius as drawn) with their line role."""
    cal = spec['sensor_calibration']
    off, scale = float(cal['trunk_face_offset_m']), float(cal['trunk_radius_scale'])
    objs = []
    for side, L in spec['lines'].items():
        sign = 1. if side == 'left' else -1.
        for kind_, s0, s1, d, r, face, *_ in L['trunks']['rows']:
            r2 = max(.03, r * scale)
            dc = sign * (face + off + r2)
            objs.append(dict(line='near_' + side, kind=kind_, s0=s0, s1=s1, d=dc, r=r2, source='field_derived'))
        ac = L['assumed_continuation']
        s_ax, d_ax = RZ.axis_of(L)
        for s in np.arange(ac['s_from'], ac['s_to'] - 1e-9, -ac['spacing_m']):
            objs.append(dict(line='near_' + side, kind='assumed_continuation', s0=float(s), s1=float(s),
                             d=float(np.interp(s, s_ax, d_ax)), r=ac['radius_m'] * scale, source='assumed'))
    for nb in spec['neighbour_lines']:
        for kind_, s0, s1, d, r, *_ in nb.get('trunks', {}).get('rows', []):
            objs.append(dict(line=nb['role'], kind=kind_, s0=s0, s1=s1, d=d, r=r, source='field_derived (blurred)'))
    return objs


def pear_tree(ms, rng, name, x, y, h_trunk, cat, subdiv=1, trunk=True, r_trunk=.05, chunk=0, aisle_clear=None):
    """name: mesh key prefix of this line. aisle_clear: keep |d| - extent >= this (near lines: the driven aisle centre
    stays open from above, so a top camera sees the car)."""
    """Trunk (outside the band), main branches up to the overhead trellis and flat leafy clumps above it."""
    if trunk:
        add_pole(ms, '%s_trunk' % name, 'bark', cat, x, y, 0., h_trunk, r_trunk, 7)
    z_t = h_trunk
    weights = {'pear_y': .42, 'pear_g': .38, 'pear_d': .20}
    nb = int(rng.integers(3, 6))
    ends = []
    for i in range(nb):
        a = rng.uniform(0, 2 * math.pi)
        R = rng.uniform(.6, 1.4)
        p0 = (x, y, z_t - .05)
        p1 = [x + R * math.cos(a), y + .7 * R * math.sin(a), rng.uniform(1.95, 2.25)]
        if aisle_clear is not None and abs(p1[1]) < aisle_clear + .2:
            p1[1] = math.copysign(aisle_clear + .2, y)
        V, N, F = tube(p0, p1, .035, .02, 5)
        ms.add('%s_branches' % name, 'bark', cat, V, N, F)
        ends.append(p1)
    for i in range(int(rng.integers(6, 11))):
        if ends and rng.random() < .6:
            ex, ey, ez = ends[int(rng.integers(len(ends)))]
            c = (ex + rng.uniform(-.4, .4), ey + rng.uniform(-.3, .3), ez + rng.uniform(.0, .3))
        else:
            a, R = rng.uniform(0, 2 * math.pi), rng.uniform(.2, 1.2)
            c = (x + R * math.cos(a), y + .7 * R * math.sin(a), rng.uniform(1.95, 2.45))
        mat = pick(rng, weights)
        radii = (rng.uniform(.35, .6), rng.uniform(.3, .5), rng.uniform(.16, .26))
        if aisle_clear is not None:
            ext = max(radii[:2]) * 1.25
            if abs(c[1]) - ext < aisle_clear:
                c = (c[0], math.copysign(aisle_clear + ext, y), c[2])
        above_band_blob(ms, '%s_leaf_%s_c%02d' % (name, mat, chunk), mat, cat, c, radii, rng, subdiv, .25,
                        rng.uniform(0, math.pi))


def build_pear(R, ms, report):
    spec, RZ = R['spec'], R['rz']
    objs = pear_objects(spec, RZ)
    rng = rng_of(30)
    rows = {}
    z_grid = 2.05
    for o in objs:
        rows.setdefault(o['line'], []).append(o)
    n_trees = 0
    poles = []
    for line, lst in rows.items():
        lst.sort(key=lambda o: o['s0'])
        near = line.startswith('near')
        cat = 'scenery:near_line' if near else 'scenery:neighbour_line'
        groups, cur = [], []
        for o in lst:
            if cur and o['s0'] - cur[-1]['s1'] > 1.0:
                groups.append(cur)
                cur = []
            cur.append(o)
        if cur:
            groups.append(cur)
        for g in groups:
            main = max(g, key=lambda o: o['r'])
            h = rng.uniform(1.55, 1.85)
            for o in g:
                rv = o['r'] if near else min(o['r'], .08)
                for s in sorted({o['s0'], o['s1']}):
                    add_pole(ms, '%s_trunks' % line, 'bark', cat, s, o['d'], 0., h if o is main else
                             rng.uniform(1.0, 1.5), rv, 7)
            pear_tree(ms, rng, line, (main['s0'] + main['s1']) / 2., main['d'], h, cat,
                      1 if near else 0, trunk=False, chunk=int(main['s0'] // 20) + 2,
                      aisle_clear=.75 if near else None)
            n_trees += 1
        # poles of the overhead grid: at trunk objects every ~12 m (hidden in the trunk cells in the band)
        for target in np.arange(41.0, -22.5, -12.):
            best = min(lst, key=lambda o: abs(o['s0'] - target))
            if abs(best['s0'] - target) < 1.5:
                add_pole(ms, 'grid_poles', 'pipe', 'scenery:trellis', best['s0'], best['d'], 0., z_grid + .05, .035, 7)
                poles.append([round(best['s0'], 2), round(best['d'], 3)])
    # decor rows beyond the frame: canopy on the grid only (no trunks in the band)
    for d in (13.825, 17.825, -13.875, -17.875):
        s = -21.
        while s < 41.:
            pear_tree(ms, rng, 'outer_%s' % ('l' if d > 0 else 'r'), s, d, 1.6, 'decor:outer_row', 0, trunk=False,
                      chunk=0)
            s += rng.uniform(2.2, 2.9)
            n_trees += 1
    # overhead grid trellis (assumed 2.05 m, cross members every 4 m, wires every 1 m)
    lines_d = sorted({round(float(np.median([o['d'] for o in lst])), 3) for lst in rows.values()} |
                     {13.825, 17.825, -13.875, -17.875})
    s_lo, s_hi = -22., 41.
    for d in lines_d:
        for x in np.arange(s_lo, s_hi, 4.):
            V, N, F = seg_box((x, d, z_grid), (min(s_hi, x + 4.), d, z_grid), .045, .045)
            ms.add('grid_pipes', 'pipe', 'scenery:trellis', V, N, F)
    for x in np.arange(s_hi, s_lo - 1e-9, -4.):
        V, N, F = seg_box((x, -19.8, z_grid + .045), (x, 19.8, z_grid + .045), .04, .04)
        ms.add('grid_pipes', 'pipe', 'scenery:trellis', V, N, F)
    for d in np.arange(-19.5, 19.6, 1.0):
        V, N, F = seg_box((s_lo, d, z_grid + .09), (s_hi, d, z_grid + .09), .007, .007)
        ms.add('grid_wires', 'wire', 'scenery:trellis', V, N, F)
    for x in np.arange(s_hi - 2., s_lo, -2.):
        V, N, F = seg_box((x, -19.5, z_grid + .1), (x, 19.5, z_grid + .1), .007, .007)
        ms.add('grid_wires', 'wire', 'scenery:trellis', V, N, F)
    # white bags on the ground in the neighbour aisles (camera_rows.jpg, assumed places)
    nbag = 0
    for line, lst in rows.items():
        if line.startswith('near'):
            continue
        for o in lst:
            if rng.random() < .3:
                d = o['d'] - math.copysign(.45, o['d'])
                below_band_blob(ms, 'bags', 'bag', 'decor:ground', (o['s0'] + rng.uniform(-.3, .3), d, .08),
                                (.32, .22, .08), rng, 1, .1, rng.uniform(0, math.pi))
                nbag += 1
    structure_scenery(spec, ms, rng)
    reach = reach_box('pear')
    nf = forest(ms, rng_of(31), reach[0] - CLEAR_M - 30., reach[1] + CLEAR_M + 20., reach[3] + CLEAR_M + 1.,
                reach[3] + CLEAR_M + 9., 5.)
    nf += forest(ms, rng_of(32), reach[0] - CLEAR_M - 30., reach[1] + CLEAR_M + 20., reach[2] - CLEAR_M - 9.,
                 reach[2] - CLEAR_M - 1., 5.)
    nf += forest(ms, rng_of(33), reach[0] - CLEAR_M - 10., reach[0] - CLEAR_M - 2., -30., 30., 4.)
    b0 = reach[1] + CLEAR_M + 1.
    building(ms, 'bldg_a', b0, b0 + 9., -24., 9., 4.8)
    building(ms, 'bldg_b', b0 + 3., b0 + 16., 11., 27., 7.5, wall='bldg_grey', band_colour=False)
    building(ms, 'bldg_c', b0 + 2., b0 + 8., -38., -26., 3.2, band_colour=False)
    report['rows'] = [dict(role=line, objects=len(lst)) for line, lst in sorted(rows.items())]
    report['trees'] = n_trees
    report['grid'] = dict(z_m=z_grid, s=[s_lo, s_hi], cross_every_m=4., wires_every_m=1., poles=poles,
                          provenance='assumed: overhead grid trellis (camera_rows.jpg, qualitative); height, member '
                                     'spacing and pole places are not measured; poles stand at trunk objects so the '
                                     'band keeps only the raster cells')
    report['decor'] = dict(forest_trees=nf, buildings=3, bags=nbag,
                           note='assumed decor; buildings and forest beyond %.0f m of the reachable area' % CLEAR_M)


# ===================================================================================================================
# corridor 11/19
# ===================================================================================================================
WALL_H, BASE_H, OBJECT_H = 2.6, .10, 1.0


def corridor_groups(R):
    from scipy import ndimage
    cls = R['cls']
    occ = cls == OCCUPIED
    lab, n = ndimage.label(occ, structure=np.ones((3, 3), bool))
    sizes = np.bincount(lab.ravel())
    table = [dict(name='wall', slabs=[('baseboard', 0., BASE_H), ('wall', BASE_H, WALL_H)], category='wall'),
             dict(name='object', slabs=[('object', 0., OBJECT_H)], category='object')]
    group = np.full(cls.shape, -1, np.int16)
    big = sizes >= 30
    big[0] = False
    group[occ & big[lab]] = 0
    group[occ & ~big[lab]] = 1
    R['components'] = dict(total=int(n), walls=int(big.sum()), objects=int(n - big.sum()))
    return group, table


def corridor_doors(R, ms):
    """Door / recess panels where the wall strips have no occupied cell (the field LiDAR got no persistent return
    there: doors, dark or glossy faces). Default variants: panels only outside the band (0-0.25 m and 0.90-2.6 m), so
    the scan plane stays the raster; 'closed' (media): the same panels over the full height."""
    cls = R['cls']
    occ = cls == OCCUPIED
    x0, y0 = R['x0'], R['y0']
    xs = x0 + (np.arange(cls.shape[1]) + .5) * RES
    ys = y0 + (np.arange(cls.shape[0]) + .5) * RES
    panels = []
    for side, (ya, yb), yface in (('left', (1.40, 2.10), 1.72), ('right', (-2.0, -1.45), -1.74)):
        rows = (ys >= ya) & (ys <= yb)
        cols = (xs >= 1.05) & (xs <= 23.1)
        gap = cols & ~occ[rows].any(axis=0)
        idx = np.flatnonzero(gap)
        if not len(idx):
            continue
        brk = np.flatnonzero(np.diff(idx) != 1) + 1
        for a, b in zip(np.concatenate([[0], brk]), np.concatenate([brk, [len(idx)]])):
            c0, c1 = idx[a], idx[b - 1]
            if c1 - c0 + 1 < 2:
                continue
            panels.append((side, x0 + c0 * RES, x0 + (c1 + 1) * RES, yface))
    for side, xa, xb, yf in panels:
        lo_y, hi_y = (yf, yf + .05) if yf > 0 else (yf - .05, yf)
        for (za, zb), mat in (((0., BAND[0] - .005), 'baseboard'), ((BAND[1] + .005, 2.1), 'object'),
                              ((2.1, WALL_H), 'wall')):
            V, N, F = boxes([[xa, lo_y, za]], [[xb, hi_y, zb]])
            ms.add('door_slot_%s' % mat, mat, 'scenery:door_slot', V, N, F, only={'flat', 'lowmu'})
        V, N, F = boxes([[xa, lo_y, 0.]], [[xb, hi_y, 2.1]])
        ms.add('door_closed', 'object', 'scenery:door_closed', V, N, F, only={'closed'})
        V, N, F = boxes([[xa, lo_y, 2.1]], [[xb, hi_y, WALL_H]])
        ms.add('door_closed_top', 'wall', 'scenery:door_closed', V, N, F, only={'closed'})
    return [dict(side=p[0], x=[round(p[1], 2), round(p[2], 2)], y_face=p[3]) for p in panels]


def build_corridor(R, ms, report):
    report['doors'] = dict(panels=corridor_doors(R, ms), provenance='field_derived places (wall strips without an '
                           'occupied cell, x 1.05-23.1 m); assumed: panel set back to y 1.72 / -1.74, door 2.1 m, '
                           'outside the band only except in the media variant closed')
    reach = reach_box('corridor')
    nf = forest(ms, rng_of(41), reach[0] - CLEAR_M - 20., reach[1] + CLEAR_M + 20., reach[3] + CLEAR_M + 1.,
                reach[3] + CLEAR_M + 6., 6.)
    report['decor'] = dict(forest_trees=nf, note='assumed: a few trees beyond %.0f m (outdoor background); the corridor '
                                                 'has no ceiling so that top views work' % CLEAR_M)
    report['heights'] = dict(wall_m=WALL_H, baseboard_m=BASE_H, object_m=OBJECT_H, ceiling=None,
                             provenance='assumed: only the LiDAR plane was observed')


# ===================================================================================================================
# ground
# ===================================================================================================================
def reach_box(kind):
    """(s_min, s_max, d_min, d_max) of every position the vehicle may take in the planned runs (start pad to the
    row end, turned starts included)."""
    return {'apple': (-3., 102.5, -1.6, 1.6), 'pear': (-3., 41.5, -1.6, 1.6),
            'corridor': (-2., 23.5, -1.6, 1.6)}[kind]


def ground_extent(kind):
    return {'apple': (-90., 190., -60., 60.), 'pear': (-90., 120., -60., 60.),
            'corridor': (-60., 70., -50., 50.)}[kind]


def rough_heights(kind, P, xs, ys):
    """Gentle aisle roughness: bumps + micro + two ruts, tapered to 0 at |d| 1.3-1.7 m and over the start pad."""
    rng = rng_of(50, {'apple': 1, 'pear': 2, 'corridor': 3}[kind])
    X, Y = np.meshgrid(xs, ys, indexing='ij')

    def waves(sd, lam_lo, lam_hi, k=24):
        h = np.zeros_like(X)
        for _ in range(k):
            lam = rng.uniform(lam_lo, lam_hi)
            a = rng.uniform(0, math.pi)
            ph = rng.uniform(0, 2 * math.pi)
            h += np.sin(2 * math.pi * (X * math.cos(a) + Y * math.sin(a)) / lam + ph)
        return h * sd / math.sqrt(k / 2.)
    h = waves(P['bump_m'] / 2., .8, 3.0) + waves(P['micro_m'] / 2., .4, .8)
    ph = rng.uniform(0, 2 * math.pi)
    mod = .7 + .3 * np.sin(2 * math.pi * X / 7.3 + ph)
    for sgn in (1., -1.):
        h -= P['rut_depth_m'] * mod * np.exp(-((Y - sgn * P['rut_offset_m']) / P['rut_width_m']) ** 2)
    ad = np.abs(Y)
    tap_d = np.clip((1.7 - ad) / .4, 0, 1)
    s_lo, s_hi = reach_box(kind)[0], reach_box(kind)[1]
    tap_s = np.clip((X - 1.) / 3., 0, 1) * np.clip((s_hi + 2. - X) / 3., 0, 1)
    tap = (.5 - .5 * np.cos(math.pi * tap_d)) * (.5 - .5 * np.cos(math.pi * tap_s))
    return h * tap


def ground_meshes(kind, variant, ms):
    """Ground visual meshes (tiled texture) and the collision description (boxes, or the rough strip mesh)."""
    x0, x1, y0, y1 = ground_extent(kind)
    G = GROUNDS[variant]
    mat = 'ground'
    cols = []
    info = dict(variant=variant, mu=G['mu'], extent=[x0, x1, y0, y1], provenance=G['provenance'])
    only = {variant}
    if G['rough'] is None:
        V, N, F, T = grid_surface(np.array([x0, x1]), np.array([y0, y1]), np.zeros((2, 2)))
        ms.add('ground_%s' % variant, mat, 'ground', V, N, F, T, only=only)
        cols.append(dict(kind='box', lo=[x0, y0, -.2], hi=[x1, y1, 0.]))
        info.update(max_z_m=0., spawn_z_m=0.)
        return cols, info
    P = dict(GENTLE if G['rough'] == 'gentle' else W1_ROUGH)
    s_lo, s_hi = reach_box(kind)[0] - 5., reach_box(kind)[1] + 5.
    dr = 1.8
    xs = np.arange(s_lo, s_hi + 1e-9, P['grid_m'])
    ys = np.arange(-dr, dr + 1e-9, P['grid_m'])
    H = rough_heights(kind, P, xs, ys)
    H[[0, -1], :] = 0.
    H[:, [0, -1]] = 0.
    V, N, F, T = grid_surface(xs, ys, H)
    ms.add('ground_%s_strip' % variant, mat, 'ground', V, N, F, T, only=only)
    strip_tris = int(len(F))
    xa, xb, ya, yb = float(xs[0]), float(xs[-1]), float(ys[0]), float(ys[-1])
    for (a0, a1, b0, b1) in ((x0, xa, y0, y1), (xb, x1, y0, y1), (xa, xb, y0, ya), (xa, xb, yb, y1)):
        V, N, F, T = grid_surface(np.array([a0, a1]), np.array([b0, b1]), np.zeros((2, 2)))
        ms.add('ground_%s_outer' % variant, mat, 'ground', V, N, F, T, only=only)
        cols.append(dict(kind='box', lo=[a0, b0, -.2], hi=[a1, b1, 0.]))
    cols.append(dict(kind='mesh', key='ground_%s_strip' % variant))
    info.update(roughness=P, strip=dict(s=[xa, xb], d=[ya, yb], grid_m=P['grid_m'], triangles=strip_tris),
                max_z_m=round(float(H.max()), 4), min_z_m=round(float(H.min()), 4),
                sd_full_m=round(float(H[(xs >= 4.) & (xs <= s_hi - 8.)][:, np.abs(ys) <= 1.3].std()), 4), spawn_z_m=0.,
                note='flat start pad s <= 1 m; full roughness from s 4 m; |d| <= 1.3 m full, 0 from 1.7 m (hedge bases '
                     'stay at z 0)')
    return cols, info


# ===================================================================================================================
# SDF
# ===================================================================================================================
def sub(parent, tag, text=None, **attrs):
    el = E.SubElement(parent, tag, attrs)
    if text is not None:
        el.text = str(text)
    return el


def material_el(parent, name, tex_uri=None):
    rgb = MAT[name]
    m = sub(parent, 'material')
    col = '%s %s %s 1' % tuple(num(v) for v in rgb)
    sub(m, 'ambient', col)
    sub(m, 'diffuse', col)
    sub(m, 'specular', '0.03 0.03 0.03 1')
    if tex_uri:
        pbr = sub(sub(m, 'pbr'), 'metal')
        sub(pbr, 'albedo_map', tex_uri)
        sub(pbr, 'roughness', '0.95')
        sub(pbr, 'metalness', '0')
    return m


def static_model(world, name):
    m = sub(world, 'model', name=name)
    sub(m, 'static', 'true')
    sub(m, 'pose', '0 0 0 0 0 0')
    link = sub(m, 'link', name='link')
    return m, link


def surface_el(col, mu):
    f = sub(sub(sub(col, 'surface'), 'friction'), 'ode')
    sub(f, 'mu', num(mu))
    sub(f, 'mu2', num(mu))


def fragment_sdf(world_id, files, ground_cols, ground_info, hard_cols, tex_uri, scene, variant):
    root = E.Element('sdf', version='1.9')
    world = sub(root, 'world', name='field_fragment_%s' % world_id)
    sc = sub(world, 'scene')
    sub(sc, 'ambient', scene['ambient'])
    sub(sc, 'background', scene['background'])
    sub(sc, 'shadows', 'false')
    models = {}

    def link_of(cat):
        key = cat.split(':')[0]
        if key not in models:
            models[key] = static_model(world, 'field_%s_%s' % (key, world_id))[1]
        return models[key]
    counts = dict(visuals=0, collisions=0)
    for f in files:
        if f['only'] is not None and variant not in f['only']:
            continue
        link = link_of('ground' if f['category'] == 'ground' else f['category'])
        v = sub(link, 'visual', name=os.path.basename(f['file'])[:-4])
        sub(v, 'cast_shadows', 'false')
        sub(sub(sub(v, 'geometry'), 'mesh'), 'uri', f['uri'])
        material_el(v, f['material'], tex_uri if f['category'] == 'ground' else None)
        counts['visuals'] += 1
    glink = link_of('ground')
    for k, c in enumerate(ground_cols):
        col = sub(glink, 'collision', name='ground_collision_%d' % k)
        if c['kind'] == 'box':
            lo, hi = np.array(c['lo']), np.array(c['hi'])
            sub(col, 'pose', '%s %s %s 0 0 0' % tuple(num(v) for v in (lo + hi) / 2.))
            sub(sub(sub(col, 'geometry'), 'box'), 'size', '%s %s %s' % tuple(num(v) for v in hi - lo))
        else:
            uri = [f['uri'] for f in files if f['key'] == c['key']]
            if len(uri) != 1:
                raise ValueError('rough ground strip must be one mesh file (%d)' % len(uri))
            sub(sub(sub(col, 'geometry'), 'mesh'), 'uri', uri[0])
        surface_el(col, ground_info['mu'])
        counts['collisions'] += 1
    if hard_cols:
        hm, hl = static_model(world, 'field_hard_collision_%s' % world_id)
        for k, c in enumerate(hard_cols):
            col = sub(hl, 'collision', name='hard_%d' % k)
            if c['kind'] == 'cyl':
                sub(col, 'pose', '%s %s %s 0 0 0' % (num(c['x']), num(c['y']), num(c['h'] / 2.)))
                cy = sub(sub(col, 'geometry'), 'cylinder')
                sub(cy, 'radius', num(c['r']))
                sub(cy, 'length', num(c['h']))
            else:
                sub(col, 'pose', '%s %s %s 0 0 %s' % (num(c['x']), num(c['y']), num(c['h'] / 2.), num(c['yaw'])))
                sub(sub(sub(col, 'geometry'), 'box'), 'size', '%s %s %s' % (num(c['L']), num(c['w']), num(c['h'])))
            counts['collisions'] += 1
    E.indent(root)
    return root, counts


def preview_world(fragment_root, name):
    """Stand-alone world (no rover): the base world's systems (generate_world style), physics 120 Hz, the fragment."""
    root = E.Element('sdf', version='1.9')
    w = sub(root, 'world', name='ubts_orchard')
    ph = sub(w, 'physics', name='1ms', type='ignored')
    sub(ph, 'max_step_size', repr(1. / 120.))
    sub(ph, 'real_time_factor', '1.0')
    sub(ph, 'real_time_update_rate', '120.0')
    sub(w, 'gravity', '0 0 -9.80665')
    for short, fname in (('Physics', 'physics'), ('UserCommands', 'user-commands'),
                         ('SceneBroadcaster', 'scene-broadcaster'), ('Sensors', 'sensors')):
        p = sub(w, 'plugin', filename='gz-sim-%s-system' % fname, name='gz::sim::systems::%s' % short)
        if short == 'Sensors':
            sub(p, 'render_engine', 'ogre')
    fw = fragment_root.find('world')
    w.append(fw.find('scene'))
    sun = sub(w, 'light', name='sun', type='directional')
    sub(sun, 'pose', '0 0 10 0 0 0')
    sub(sun, 'direction', '-.5 .1 -1')
    sub(sun, 'diffuse', '.9 .9 .9 1')
    sub(sun, 'cast_shadows', 'false')
    for m in fw.findall('model'):
        w.append(m)
    E.indent(root)
    return root


CAMERA_TOPIC = '/field/camera/%s'                  # gz topics of the fixed cameras (gz_cam_grab.py)


def camera_model(world, name, pose, hfov_deg, size=(960, 540), hz=10.):
    m = sub(world, 'model', name='field_cam_%s' % name)
    sub(m, 'static', 'true')
    sub(m, 'pose', ' '.join(num(v) for v in pose))
    link = sub(m, 'link', name='link')
    s = sub(link, 'sensor', name='camera', type='camera')
    sub(s, 'always_on', 'true')
    sub(s, 'update_rate', num(hz))
    sub(s, 'topic', CAMERA_TOPIC % name)
    c = sub(s, 'camera')
    sub(c, 'horizontal_fov', num(math.radians(hfov_deg)))
    im = sub(c, 'image')
    sub(im, 'width', str(size[0]))
    sub(im, 'height', str(size[1]))
    sub(im, 'format', 'R8G8B8')
    cl = sub(c, 'clip')
    sub(cl, 'near', '0.05')
    sub(cl, 'far', '300')
    return m


def look_pose(cam, target):
    dx, dy, dz = (target[i] - cam[i] for i in range(3))
    return (cam[0], cam[1], cam[2], 0., math.atan2(-dz, math.hypot(dx, dy)), math.atan2(dy, dx))


def cameras_sdf(kind, world_id):
    """Fixed cameras of the closed-loop runs (10 Hz, 960x540; gz renders a camera only while it has a subscriber)."""
    root = E.Element('sdf', version='1.9')
    w = sub(root, 'world', name='field_cameras_%s' % world_id)
    cams = []
    if kind == 'corridor':
        spec = [('top', (6., 0., 14., 0., math.pi / 2., math.pi / 2.), 62.),
                ('start', look_pose((-1.0, 0., 1.9), (8., 0., .3)), 70.),
                ('side', look_pose((4., -1.45, 2.4), (4., .4, .2)), 80.)]
    else:
        spec = [('top', (6., 0., 18., 0., math.pi / 2., math.pi / 2.), 62.),
                ('start', look_pose((-2.8, .0, 2.3), (8., 0., .35)), 70.),
                ('side', look_pose((5., 4.0, 4.2), (5., 0., .3)), 75.)]
    for name, pose, hfov in spec:
        camera_model(w, name, pose, hfov)
        cams.append(dict(name=name, topic=CAMERA_TOPIC % name, pose=[round(v, 4) for v in pose],
                         hfov_deg=hfov, size=[960, 540], hz=10.))
    E.indent(root)
    return root, cams


def sdf_text(root):
    return (E.tostring(root, encoding='unicode') + '\n').encode('utf-8')


# ===================================================================================================================
# collision of hard elements near the path
# ===================================================================================================================
def hard_collisions(R, kind):
    cols = []
    if kind == 'apple':
        spec, RZ = R['spec'], R['rz']
        for side in ('left', 'right'):
            L = spec['lines'][side]
            ax = axis_fn(L, RZ)
            e = L['extent']
            for x in np.arange(e['s_first'], e['s_last'], 2.):
                x1 = min(e['s_last'], x + 2.)
                y0, y1 = float(ax(x)), float(ax(x1))
                cols.append(dict(kind='box', x=(x + x1) / 2., y=(y0 + y1) / 2., h=1.2, L=x1 - x, w=.1,
                                 yaw=math.atan2(y1 - y0, x1 - x)))
            for s, d, r, _ in L['posts']['rows']:
                cols.append(dict(kind='cyl', x=s, y=d, r=r, h=3.6))
        note = ('hard trellis line of both near lines (0.10 m wide, 1.2 m high, 2 m pieces along the field-derived axis) '
                'and the anchor posts; foliage has no collision (soft branch contact in the T1 rig)')
    elif kind == 'pear':
        for o in pear_objects(R['spec'], R['rz']):
            if o['line'].startswith('near'):
                for s in sorted({o['s0'], o['s1']}):
                    cols.append(dict(kind='cyl', x=s, y=o['d'], r=o['r'], h=1.8))
        note = 'near-line trunk objects (raster centres and radii) as cylinders 1.8 m high'
    else:
        group, table = corridor_groups(R)
        rects = merge_rects(np.where(group >= 0, 0, -1).astype(np.int16))
        for r0, r1, c0, c1, _ in rects:
            xa, xb = R['x0'] + c0 * RES, R['x0'] + (c1 + 1) * RES
            ya, yb = R['y0'] + r0 * RES, R['y0'] + (r1 + 1) * RES
            if xb < -3. or xa > 25. or yb < -3.5 or ya > 3.5:
                continue
            cols.append(dict(kind='box', x=(xa + xb) / 2., y=(ya + yb) / 2., h=1.2, L=xb - xa, w=yb - ya, yaw=0.))
        note = 'occupied cells within x -3..25 m, |y| <= 3.5 m (merged), 1.2 m high'
    return cols, note


# ===================================================================================================================
# checks
# ===================================================================================================================
def local_path(uri, mount, root=None):
    """Host path of a mesh / texture URI: <root>/<world id>/... for <mount>/<world id>/... (root: the build folder,
    default OUT_ROOT of this process)."""
    root = root or OUT_ROOT
    if root is None:
        raise ValueError('no build folder (OUT_ROOT) to resolve %s' % uri)
    if uri.startswith('file://'):
        uri = uri[7:]
    if not uri.startswith(mount + '/'):
        raise ValueError('URI outside the mount: %s' % uri)
    return os.path.join(root, *uri[len(mount) + 1:].split('/'))


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])


def pose_of(el):
    T = np.eye(4)
    p = el.find('pose')
    if p is None:
        return T
    v = [float(t) for t in p.text.split()]
    T[:3, :3] = rpy_matrix(*v[3:6])
    T[:3, 3] = v[:3]
    return T


def load_visual_triangles(sdf_path, mount, exclude=('ubts_rover',)):
    """All static visual triangles of a world file, as cpu_lidar.mesh_raycast would load them (boxes, meshes; cylinder
    96 sections; sphere subdiv 4). Returns (tris (m,3,3), per-visual list, problems)."""
    root = E.parse(sdf_path).getroot()
    world = root.find('world')
    tris, info, problems = [], [], []
    for tag in ('include', 'frame', 'actor'):
        if world.findall(tag):
            problems.append('world has <%s>' % tag)
    cache = {}

    def model(m, T0, inherited):
        name = m.get('name')
        static = inherited or (m.findtext('static', 'false').strip().lower() in ('1', 'true'))
        if not static:
            if name not in exclude:
                problems.append('dynamic model %s' % name)
            return
        T = T0 @ pose_of(m)
        for link in m.findall('link'):
            TL = T @ pose_of(link)
            for v in link.findall('visual'):
                g = v.find('geometry')
                if g is None or len(g) != 1:
                    problems.append('ambiguous geometry %s' % v.get('name'))
                    continue
                shape = g[0]
                TV = TL @ pose_of(v)
                if shape.tag == 'mesh':
                    path = local_path(shape.findtext('uri'), mount)
                    if path not in cache:
                        if not os.path.isfile(path):
                            problems.append('missing mesh %s' % path)
                            continue
                        cache[path] = read_obj(path)
                    Vm, Fm = cache[path]
                elif shape.tag == 'box':
                    sz = np.array([float(t) for t in shape.findtext('size').split()])
                    Vm, _, Fm = boxes([-sz / 2.], [sz / 2.])
                elif shape.tag == 'cylinder':
                    r, L = float(shape.findtext('radius')), float(shape.findtext('length'))
                    Vm, _, Fm = prism(0., 0., -L / 2., L / 2., r, 96, caps=True)
                    problems.append('primitive cylinder visual (cpu_lidar uses 96 sections): %s' % v.get('name'))
                else:
                    problems.append('unsupported visual geometry %s' % shape.tag)
                    continue
                W = Vm @ TV[:3, :3].T + TV[:3, 3]
                tris.append(W[Fm])
                info.append(dict(model=name, visual=v.get('name'), triangles=int(len(Fm))))
        for child in m.findall('model'):
            model(child, T, static)
    for m in world.findall('model'):
        model(m, np.eye(4), False)
    return (np.concatenate(tris) if tris else np.zeros((0, 3, 3))), info, problems


def cast3d(tris, origin, Rm, n=3200, maxr=MAX_RANGE, minr=.05):
    """First-hit ranges of n planar rays (sensor frame angles -pi + k 2pi/n) against triangles: the cpu_lidar rule."""
    L = (tris - origin) @ Rm                          # to the sensor frame
    z = L[:, :, 2]
    sel = (z.min(1) <= 1e-9) & (z.max(1) >= -1e-9)
    bx0, bx1 = L[:, :, 0].min(1), L[:, :, 0].max(1)  # 2D bounding-box distance (long triangles: ground, wires)
    by0, by1 = L[:, :, 1].min(1), L[:, :, 1].max(1)
    gx = np.maximum(0., np.maximum(bx0, -bx1))
    gy = np.maximum(0., np.maximum(by0, -by1))
    sel &= np.hypot(gx, gy) <= maxr + 1.
    T = L[sel]
    out = np.full(n, np.inf)
    if not len(T):
        return out
    az = np.arctan2(T[:, :, 1], T[:, :, 0])
    a0 = az[:, 0]
    w1 = (az[:, 1] - a0 + math.pi) % (2 * math.pi) - math.pi
    w2 = (az[:, 2] - a0 + math.pi) % (2 * math.pi) - math.pi
    lo = a0 + np.minimum(0, np.minimum(w1, w2))
    hi = a0 + np.maximum(0, np.maximum(w1, w2))
    # the origin inside the triangle's projection: every azimuth (else the wrapped interval is exact, span < pi)
    c0 = T[:, 0, 0] * T[:, 1, 1] - T[:, 0, 1] * T[:, 1, 0]
    c1 = T[:, 1, 0] * T[:, 2, 1] - T[:, 1, 1] * T[:, 2, 0]
    c2 = T[:, 2, 0] * T[:, 0, 1] - T[:, 2, 1] * T[:, 0, 0]
    full = ((c0 >= 0) & (c1 >= 0) & (c2 >= 0)) | ((c0 <= 0) & (c1 <= 0) & (c2 <= 0)) | (hi - lo > math.pi - 1e-6)
    step = 2 * math.pi / n
    klo = np.ceil((lo + math.pi) / step - 1e-7).astype(np.int64)
    khi = np.floor((hi + math.pi) / step + 1e-7).astype(np.int64)
    cnt = np.clip(khi - klo + 1, 0, n)
    klo[full], cnt[full] = 0, n
    idx = np.repeat(np.arange(len(T)), cnt)
    offs = np.arange(int(cnt.sum())) - np.repeat(np.cumsum(cnt) - cnt, cnt)
    k = (klo[idx] + offs) % n
    ang = -math.pi + k * step
    for a in range(0, len(idx), 400000):
        ii, kk, aa = idx[a:a + 400000], k[a:a + 400000], ang[a:a + 400000]
        A, B, C = T[ii, 0], T[ii, 1], T[ii, 2]
        d = np.column_stack([np.cos(aa), np.sin(aa), np.zeros(len(aa))])
        e1, e2 = B - A, C - A
        p = np.cross(d, e2)
        det = np.einsum('ij,ij->i', e1, p)
        ok = np.abs(det) > 1e-14
        inv = np.where(ok, 1. / np.where(ok, det, 1.), 0.)
        tv = -A
        u = np.einsum('ij,ij->i', tv, p) * inv
        q = np.cross(tv, e1)
        v = np.einsum('ij,ij->i', d, q) * inv
        t = np.einsum('ij,ij->i', e2, q) * inv
        hit = ok & (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9) & (t > 1e-9)
        np.minimum.at(out, kk[hit], t[hit])
    out[out > maxr] = np.inf
    out[np.isfinite(out)] = np.maximum(out[np.isfinite(out)], minr)
    return out


def raster_caster(R, unobserved_free=False):
    for p in (os.path.join(REPO, 'tools', 'row_executor'), os.path.join(REPO, 'tools'), os.path.join(REPO, 'sim', 'ubts')):
        if p not in sys.path:
            sys.path.insert(0, p)
    from closed_loop import raster_corridor as RC
    cls = R['cls'].copy()
    if unobserved_free:
        cls[cls == UNOBSERVED] = FREE
        cls[[0, -1], :] = UNOBSERVED
        cls[:, [0, -1]] = UNOBSERVED
    rmap = RC.RasterMap(cls, RES, dict(source='make_gz_worlds check'), origin_xy=(0., 0.))
    world = types.SimpleNamespace(map=rmap, exact_box=(0., 0., cls.shape[1] * RES, cls.shape[0] * RES))
    return RC.RasterLidarCaster(world)


def check_poses(kind):
    if kind == 'apple':
        ss = [.5, 5., 12., 23.5, 30., 50.5, 70., 90., 98.]
    elif kind == 'pear':
        ss = [.5, 5., 12., 22.5, 33., 38.]
    else:
        ss = [.5, 4., 9., 14., 19.]
    poses = []
    for s in ss:
        for d, yaw in ((0., 0.), (.35, 20.6), (-.25, -16.6)):
            poses.append((s, d, yaw, 0., 0.))
    for s in ss[1::3]:
        for pitch, roll in ((1., 0.), (-1., 0.), (2., 0.), (-2., 0.), (0., 2.)):
            poses.append((s, 0., 0., pitch, roll))
    return poses


def ray_check(R, sdf_path, mount, z=LIDAR_Z['stack_profile_m']):
    tris, _, problems = load_visual_triangles(sdf_path, mount)
    cr = raster_caster(R)
    cr_free = raster_caster(R, unobserved_free=True)
    rows = []
    t0 = time.perf_counter()
    def compare(s, d, yaw, Rm, shift=(0., 0.)):
        g = cast3d(tris, np.array([s + shift[0], d + shift[1], z]), Rm)
        ref = cr.cast(s + shift[0] - R['x0'], d + shift[1] - R['y0'], math.radians(yaw))
        fg, fr = np.isfinite(g), np.isfinite(ref)
        diff = np.where(fg & fr, np.abs(np.where(fg & fr, g, 0.) - np.where(fg & fr, ref, 0.)), 0.)
        bad = (fg != fr) | (diff > .01)
        return g, ref, fg, fr, diff, bad
    for s, d, yaw, pitch, roll in check_poses(R['kind']):
        Rm = rpy_matrix(math.radians(roll), math.radians(pitch), math.radians(yaw))
        g, ref, fg, fr, diff, bad = compare(s, d, yaw, Rm)
        grazing = np.zeros_like(bad)
        if bad.any():
            # a ray exactly along cell edges (yaw 0 from a cell boundary) is a tie case: shift the origin 20-30 um
            _, _, _, _, _, bad2 = compare(s, d, yaw, Rm, (2.3e-5, 3.1e-5))
            grazing = bad & ~bad2
        ref_free = cr_free.cast(s - R['x0'], d - R['y0'], math.radians(yaw))
        both = fg & fr
        only3d = fg & ~fr
        explained = only3d & np.isfinite(ref_free) & (np.abs(np.where(only3d, g, 0) - np.where(only3d, ref_free, 0))
                                                     <= .02)
        dd = diff[both]
        rows.append(dict(s=s, d=d, yaw_deg=yaw, pitch_deg=pitch, roll_deg=roll, rays=int(len(g)), both=int(both.sum()),
                         only_3d=int(only3d.sum()), only_3d_behind_unobserved=int(explained.sum()),
                         only_raster=int((fr & ~fg).sum()), diff_gt_1cm=int((dd > .01).sum()),
                         diff_gt_5cm=int((dd > .05).sum()), grazing=int(grazing.sum()),
                         mismatch_not_grazing=int((bad & ~grazing).sum()),
                         diff_p99_m=round(float(np.percentile(dd, 99)), 4) if len(dd) else None))
    level = [r for r in rows if r['pitch_deg'] == 0 and r['roll_deg'] == 0]
    tilted = [r for r in rows if r['pitch_deg'] != 0 or r['roll_deg'] != 0]

    def agg(rs):
        n = sum(r['rays'] for r in rs)
        return dict(scans=len(rs), rays=n, both_return=sum(r['both'] for r in rs),
                    only_3d=sum(r['only_3d'] for r in rs),
                    only_3d_behind_unobserved=sum(r['only_3d_behind_unobserved'] for r in rs),
                    only_raster=sum(r['only_raster'] for r in rs), range_diff_gt_1cm=sum(r['diff_gt_1cm'] for r in rs),
                    range_diff_gt_5cm=sum(r['diff_gt_5cm'] for r in rs),
                    return_mismatch_fraction=round(sum(r['only_3d'] + r['only_raster'] for r in rs) / max(n, 1), 6),
                    grazing_tie_rays=sum(r['grazing'] for r in rs),
                    mismatch_not_grazing=sum(r['mismatch_not_grazing'] for r in rs),
                    mismatch_not_grazing_fraction=round(sum(r['mismatch_not_grazing'] for r in rs) / max(n, 1), 6),
                    mismatch_not_unobserved_fraction=round(sum(r['only_3d'] - r['only_3d_behind_unobserved'] +
                                                               r['only_raster'] for r in rs) / max(n, 1), 6))
    return dict(lidar_z_m=z, triangles_loaded=int(len(tris)), problems=problems, seconds=round(time.perf_counter() - t0, 1),
                level=agg(level), tilted=agg(tilted), rows=rows,
                rule='3D: first hit of every static visual triangle (numpy Moller-Trumbore, the cpu_lidar rule, rover '
                     'excluded, min range 0.05, max 30 m, no noise); reference: closed_loop.raster_corridor.'
                     'RasterLidarCaster on the same raster (the T1 rig LiDAR, no noise). only_3d_behind_unobserved: a '
                     '3D return that the raster ends without return at an UNOBSERVED cell (the stack has no clip node '
                     'in this route), same range within 2 cm as the raster with UNOBSERVED made free. grazing: a '
                     'mismatching ray (return differs or range > 1 cm) that agrees when the origin moves 23/31 um (rays '
                     'exactly along cell edges, a tie of the two exact casters). Tilted scans show where the band ends: '
                     'canopy above, ground and low scenery below (a real LiDAR sees them too; the 2D raster does not).')


def closure_check(R, files):
    """Re-rasterise the written band meshes (24 vertices per box) and compare with the reflecting raster cells; also
    find any non-band triangle inside the band (except far decor beyond CLEAR_M, checked separately)."""
    cls = R['cls']
    cover = np.zeros(cls.shape, bool)
    nb = 0
    files = [f for f in files if f['only'] is None or 'flat' in f['only']]
    for f in files:
        if not f['category'].startswith('band:'):
            continue
        V, F = read_obj(os.path.join(R['out'], f['file']))
        bx = V.reshape(-1, 24, 3)
        lo, hi = bx.min(1), bx.max(1)
        if np.any(lo[:, 2] > BAND[0] + 1e-6) or np.any(hi[:, 2] < BAND[1] - 1e-6):
            # slabs of full-height groups: only those covering the band count
            keep = (lo[:, 2] <= BAND[0] + 1e-6) & (hi[:, 2] >= BAND[1] - 1e-6)
            if not np.any(keep):
                continue
            lo, hi = lo[keep], hi[keep]
        c0 = np.round((lo[:, 0] - R['x0']) / RES).astype(int)
        c1 = np.round((hi[:, 0] - R['x0']) / RES).astype(int)
        r0 = np.round((lo[:, 1] - R['y0']) / RES).astype(int)
        r1 = np.round((hi[:, 1] - R['y0']) / RES).astype(int)
        for a, b, c, d in zip(r0, r1, c0, c1):
            cover[a:b, c:d] = True
        nb += len(lo)
    refl = np.isin(cls, REFLECT)
    missing = int((refl & ~cover).sum())
    extra = int((cover & ~refl).sum())
    reach = reach_box(R['kind'])
    intruders, far_ok, far_bad = 0, 0, 0
    for f in files:
        if f['category'].startswith('band:') or f['category'] == 'ground':
            continue
        V, F = read_obj(os.path.join(R['out'], f['file']))
        T = V[F]
        zlo, zhi = T[:, :, 2].min(1), T[:, :, 2].max(1)
        inside = (zhi > BAND[0] + 1e-6) & (zlo < BAND[1] - 1e-6)
        if not inside.any():
            continue
        if f['category'] == 'decor:far':
            c = T[inside].mean(1)
            dx = np.maximum(0, np.maximum(reach[0] - c[:, 0], c[:, 0] - reach[1]))
            dy = np.maximum(0, np.maximum(reach[2] - c[:, 1], c[:, 1] - reach[3]))
            dist = np.hypot(dx, dy)
            far_ok += int((dist >= CLEAR_M - 1.).sum())
            far_bad += int((dist < CLEAR_M - 1.).sum())
        else:
            intruders += int(inside.sum())
    gmax = 0.
    for f in files:
        if f['category'] == 'ground':
            V, _ = read_obj(os.path.join(R['out'], f['file']))
            gmax = max(gmax, float(V[:, 2].max()))
    return dict(band_boxes=nb, reflecting_cells=int(refl.sum()), missing_cells=missing, extra_cells=extra,
                non_band_triangles_in_band=intruders, far_decor_triangles_in_band=far_ok,
                far_decor_too_close=far_bad, ground_max_z_m=round(gmax, 4),
                ok=missing == 0 and extra == 0 and intruders == 0 and far_bad == 0 and gmax < BAND[0])


# ===================================================================================================================
# per world
# ===================================================================================================================
SCENES = {'apple': dict(ambient='0.52 0.52 0.52 1', background='0.74 0.81 0.88 1'),
          'pear': dict(ambient='0.52 0.52 0.52 1', background='0.78 0.83 0.88 1'),
          'corridor': dict(ambient='0.62 0.62 0.62 1', background='0.80 0.80 0.78 1')}


def build_world(kind, args):
    t0 = time.perf_counter()
    R = corridor_raster() if kind == 'corridor' else orchard_raster(kind)
    wid = R['id']
    out = os.path.join(args.out, wid)
    R['out'] = out
    uri_root = '%s/%s' % (args.mount, wid)
    ms = MeshSet()
    report = {}
    if kind == 'apple':
        group, table = apple_groups(R)
    elif kind == 'pear':
        group = np.full(R['cls'].shape, -1, np.int16)
        table = [dict(name='bark', slabs=[('bark', BAND[0], BAND[1])], category='hard_trunk'),
                 dict(name='struct_veg', slabs=[('struct_veg', BAND[0], BAND[1])], category='structure_diffuse')]
        refl = np.isin(R['cls'], REFLECT)
        group[refl & (R['layer'] == 0)] = 0
        add_structure_groups(R['spec'], R['cls'], R['layer'], group, table, 1)
    else:
        group, table = corridor_groups(R)
    leftover = np.isin(R['cls'], REFLECT) & (group < 0)
    if leftover.any():
        raise ValueError('%s: %d reflecting cells without a band group' % (wid, int(leftover.sum())))
    rects, band_counts = band_from_groups(R, group, table, ms, chunk_m=None if kind == 'corridor' else 25.)
    if kind == 'apple':
        build_apple(R, ms, report)
    elif kind == 'pear':
        build_pear(R, ms, report)
    else:
        build_corridor(R, ms, report)
    grounds = list(VARIANTS[kind])
    if args.rough_preset == 'w1' and 'rough' in grounds:
        GROUNDS['rough'] = dict(GROUNDS['rough'], rough='w1')
    ginfo = {}
    gcols = {}
    for g in grounds:
        gcols[g], ginfo[g] = ground_meshes(kind, g, ms)
    # textures
    tex = {}
    tex_name = 'tile.jpg' if kind == 'corridor' else 'ground_%s.jpg' % kind
    tex[tex_name] = save_jpeg(os.path.join(out, 'textures', tex_name), texture_tile() if kind == 'corridor' else
                              texture_ground(kind))
    tex_uri = '%s/textures/%s' % (uri_root, tex_name)
    # meshes
    mesh_dir = os.path.join(out, 'meshes')
    if os.path.isdir(mesh_dir):
        for name in os.listdir(mesh_dir):
            if name.endswith('.obj'):
                os.remove(os.path.join(mesh_dir, name))
    files = ms.write(mesh_dir, uri_root, wid)
    hard, hard_note = hard_collisions(R, kind)
    sdfs = {}
    counts_by_ground = {}
    for g in grounds:
        frag, counts = fragment_sdf(wid, files, gcols[g], ginfo[g], hard, tex_uri, SCENES[kind], g)
        raw = sdf_text(frag)
        name = '%s_%s.models.sdf' % (wid, g)
        write_bytes(os.path.join(out, name), raw)
        prev = sdf_text(preview_world(E.fromstring(raw.decode('utf-8')), wid))
        pname = '%s_%s.world.sdf' % (wid, g)
        write_bytes(os.path.join(out, pname), prev)
        sdfs[name] = dict(bytes=len(raw), sha256=sha_bytes(raw))
        sdfs[pname] = dict(bytes=len(prev), sha256=sha_bytes(prev))
        counts_by_ground[g] = dict(counts, models=len(frag.find('world').findall('model')),
                                   triangles=int(sum(f['triangles'] for f in files if f['only'] is None or
                                                     g in f['only'])))
    cams_root, cams = cameras_sdf(kind, wid)
    raw = sdf_text(cams_root)
    write_bytes(os.path.join(out, '%s.cameras.sdf' % wid), raw)
    sdfs['%s.cameras.sdf' % wid] = dict(bytes=len(raw), sha256=sha_bytes(raw))
    tri_by_cat = {}
    for f in files:
        tri_by_cat[f['category']] = tri_by_cat.get(f['category'], 0) + f['triangles']
    spawn = dict(s_m=0., d_m=0., heading_deg=0., x_m=0., y_m=0., z_m=.003,
                 frame='world x = s (along the row / corridor), y = d (left +), z up; rover origin base_footprint '
                       '(footprint centre between the axles, ground level)',
                 note='turned starts: exec_run reset --lateral L --heading H (from this spawn), or gz_splice.py pose')
    if kind == 'corridor':
        spawn['field_starts_base_pose'] = {k: dict(x_m=v['base'][0], y_m=v['base'][1], yaw_deg=v['base_yaw_deg'])
                                           for k, v in R['starts'].items()}
    manifest = dict(
        schema=SCHEMA, id=wid, kind=kind, label=LABEL_KO, generator=dict(file='tools/field_scenarios/make_gz_worlds.py',
                                                                         sha256=sha_file(os.path.abspath(__file__))),
        sources=R['sources'], mount=args.mount, uri_root=uri_root, band_m=list(BAND), lidar_z=LIDAR_Z,
        clear_m=CLEAR_M, reach_box=dict(zip(('s_min', 's_max', 'd_min', 'd_max'), reach_box(kind))),
        seed=SEED, spawn=spawn, grounds=ginfo, hard_collision=dict(count=len(hard), note=hard_note),
        band=dict(groups=band_counts, rectangles=len(rects),
                  rule='every reflecting raster cell is a prism over the band (hard = OCCUPIED, foliage = ADDED_BRANCH '
                       'of the published raster, drawn once with its seed); full-height groups cover the band'),
        scenery=report, files=dict(meshes=files, textures=tex, sdf=sdfs),
        counts=dict(mesh_files=len(files), triangles_by_category=tri_by_cat, by_ground=counts_by_ground,
                    hard_collision_shapes=len(hard)),
        cameras=cams, provenance=provenance(kind, R), build_seconds=None)
    if kind == 'corridor':
        manifest['corridor_components'] = R['components']
    if args.check:
        manifest['checks'] = dict(closure=closure_check(R, files))
        manifest['checks']['rays'] = ray_check(R, os.path.join(out, '%s_flat.models.sdf' % wid), args.mount)
        if 'closed' in grounds:
            rc = ray_check(R, os.path.join(out, '%s_closed.models.sdf' % wid), args.mount)
            manifest['checks']['rays_closed'] = dict(level=rc['level'], tilted=rc['tilted'],
                                                     note='media variant: door panels inside the band')
        for g in grounds:
            _, _, problems = load_visual_triangles(os.path.join(out, '%s_%s.world.sdf' % (wid, g)), args.mount)
            manifest['checks']['load_%s' % g] = dict(problems=problems)
    manifest['build_seconds'] = round(time.perf_counter() - t0, 1)
    write_json(os.path.join(out, 'MANIFEST.json'), manifest)
    return manifest


def provenance(kind, R):
    if kind == 'apple':
        return [
            dict(item='scan-plane band 0.25-0.90 m: all raster cells (axis line, foliage, posts, structures)',
                 tag='field_derived', how='published raster data/apple_row2_classes.pgm.gz (5 runs, reflectance '
                                          'layer drawn once, seed 1120) as prisms; cell-exact'),
            dict(item='line axes, extents (left -1.5..101.25, right -1.5..99.25), hedge envelope per 0.25 m, sparse '
                      'stretches', tag='field_derived', how='spec lines.*'),
            dict(item='far edge where unseen', tag='assumed', how='mirrored about the axis (spec)'),
            dict(item='neighbour hedges', tag='field_derived axis / assumed pattern', how='spec neighbour_lines; near '
                 'pattern moved, shifted 7.3 m'),
            dict(item='canopy height 0.9-3.0 m, clump sizes, tree spacing 0.9 m, stakes, posts every 8 m, wire heights',
                 tag='assumed', how='only the 0.57 m plane is scanned; camera_rows.jpg qualitative'),
            dict(item='anchor posts r 0.06 at the observed wire ends', tag='assumed', how='spec lines.*.posts'),
            dict(item='structures: cells', tag='field_derived', how='spec structures cells_sdp drawn with p'),
            dict(item='structures: 3D shape and height 0-1.5 m, vegetation look', tag='assumed', how='nature unknown'),
            dict(item='outer rows beyond |d| 12.5 m, forest, far building', tag='assumed', how='decor; outer rows above '
                 'the band only, far scenery beyond %.0f m of the reachable area' % CLEAR_M),
            dict(item='ground: grass with leaf litter texture', tag='documented (qualitative)', how='camera_rows.jpg'),
            dict(item='ground flat / mu / roughness', tag='assumed', how='not recorded'),
            dict(item='row length / widths', tag='measured_tape', how='not used to place geometry; the spec tape check '
                 'compares (axis-to-axis minus tape -0.5 cm mean, RMS 3.1 cm)')]
    if kind == 'pear':
        return [
            dict(item='scan-plane band 0.25-0.90 m: trunk discs / capsules, assumed continuation discs, neighbour '
                      'blobs, structures', tag='field_derived (+ assumed continuation)',
                 how='published raster data/pear_row1_classes.pgm.gz as prisms; cell-exact'),
            dict(item='trunk centres, radii (upper bounds), gaps (left 32.3-36.3 m), line ends 39.88 / 40.22',
                 tag='field_derived', how='spec lines.*.trunks; calibration face +2 cm'),
            dict(item='trunk height 1.55-1.85 m, branches, canopy clumps 1.9-2.6 m', tag='assumed',
                 how='camera_rows.jpg qualitative; trunks drawn outside the band only'),
            dict(item='overhead grid trellis 2.05 m, members every 4 m, wires every 1 m, poles at trunk objects every '
                      '~12 m', tag='assumed', how='camera_rows.jpg qualitative'),
            dict(item='neighbour trunks (blurred blobs, radius cap 0.15 m in the band; 0.08 m outside)',
                 tag='field_derived / assumed', how='spec neighbour_lines.*.trunks'),
            dict(item='outer rows |d| 13.8 / 17.8 m (canopy only), bags, buildings beyond %.0f m, forest' % CLEAR_M,
                 tag='assumed', how='decor; camera_rows.jpg qualitative'),
            dict(item='ground: grass with many yellow leaves', tag='documented (qualitative)', how='camera_rows.jpg'),
            dict(item='ground flat / mu / roughness', tag='assumed', how='not recorded')]
    return [
        dict(item='walls, door recesses, end wall, small objects in the scan plane', tag='field_derived',
             how='data/corridor_1119.pgm.gz (one pass of the 02:33 run, scan-to-map ICP; corridor_1119_map.json); '
                 'occupied cells extruded over the full height (equivalent in the band)'),
        dict(item='wall height 2.6 m, baseboard 0.10 m, objects 1.0 m, no ceiling', tag='assumed',
             how='only the scan plane was observed'),
        dict(item='floor: tiles 0.6 m (texture)', tag='assumed', how='indoor tile floor (qualitative)'),
        dict(item='floor mu', tag='assumed', how='not measured'),
        dict(item='field start poses (corridor_1119_map.json starts)', tag='field_derived',
             how='map-localised start scans')]


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('kinds', nargs='*', default=['apple', 'pear', 'corridor'])
    p.add_argument('--out', default=None, help='build folder outside the repository (default $%s)' % OUT_ENV)
    p.add_argument('--mount', default=MOUNT, help='container path of the build folder (default %s)' % MOUNT)
    p.add_argument('--no-check', dest='check', action='store_false')
    p.add_argument('--rough-preset', choices=('gentle', 'w1'), default='gentle')
    args = p.parse_args(argv)
    sys.stdout.reconfigure(encoding='utf-8')
    if any(k not in IDS for k in args.kinds):
        p.error('worlds: apple, pear, corridor')
    global OUT_ROOT
    args.out = OUT_ROOT = FD.output_folder(args.out, OUT_ENV, 'the generated Gazebo worlds')
    summary = {}
    for kind in args.kinds:
        m = build_world(kind, args)
        c = m.get('checks', {})
        summary[m['id']] = dict(triangles=m['counts']['by_ground'], seconds=m['build_seconds'],
                                closure=c.get('closure'), rays_level=(c.get('rays') or {}).get('level'),
                                rays_tilted=(c.get('rays') or {}).get('tilted'))
        print(json.dumps({m['id']: summary[m['id']]}, ensure_ascii=False), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
