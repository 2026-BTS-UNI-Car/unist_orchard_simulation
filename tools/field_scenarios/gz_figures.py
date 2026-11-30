"""Check figures of the Gazebo worlds of make_gz_worlds.py (no Gazebo): top view of every visual triangle (whole
modelled extent, equal axes), a '상세' top view of the start area and cross sections (d-z) that show the scan-plane band.
Input: the build folder of make_gz_worlds.py (--worlds or UBTS_FIELD_WORLDS_DIR). Output (--out, outside the
repository): gz_<id>_top.png, gz_<id>_top_detail.png, gz_<id>_sections.png. 자리값 기반 SIM 세계.
usage: python -I -B tools/field_scenarios/gz_figures.py --worlds <build folder> --out <figure folder>
       [apple_row2 pear_row1 corridor_1119]
"""
import argparse
import os
import sys
import xml.etree.ElementTree as E

import numpy as np
import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.collections import PolyCollection  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import field_data as FD  # noqa: E402
import make_gz_worlds as G  # noqa: E402

FIGS = None                                    # the output folder (main)
plt.rcParams.update({'font.family': FD.korean_font(), 'axes.unicode_minus': False, 'font.size': 9,
                     'axes.edgecolor': '#52514e', 'axes.labelcolor': '#0b0b0b', 'xtick.color': '#52514e',
                     'ytick.color': '#52514e', 'figure.facecolor': '#fcfcfb', 'axes.facecolor': '#dfe3d2'})
NAME = {'apple_row2': '사과 2행', 'pear_row1': '배 1행', 'corridor_1119': '복도(11/19)'}
SRC = ('출처: SIM 세계(자리값 기반), make_gz_worlds.py · 띠 0.25-0.90 m 안 = 현장 유도 래스터 칸 그대로 '
       '[유도], 띠 밖 3D 모양(수관·기둥·덕·건물·숲) = 가정 · 물리적 참값 아님')
DETAIL = {'apple_row2': ((-8., 22.), (-8., 8.)), 'pear_row1': ((-12., 18.), (-11., 11.)),
          'corridor_1119': ((-4., 25.), (-5., 5.))}
SECTIONS = {'apple_row2': (5.5, 25.5, 50.5), 'pear_row1': (2.1, 14.0, 34.0), 'corridor_1119': (2.0, 9.2, 20.5)}


def coloured_triangles(world_id, ground='flat'):
    folder = os.path.join(G.OUT_ROOT, world_id)
    root = E.parse(os.path.join(folder, '%s_%s.models.sdf' % (world_id, ground))).getroot()
    tris, cols, cats = [], [], []
    cache = {}
    for m in root.find('world').findall('model'):
        for link in m.findall('link'):
            for v in link.findall('visual'):
                uri = v.find('geometry/mesh/uri').text
                path = G.local_path(uri, G.MOUNT)
                if path not in cache:
                    cache[path] = G.read_obj(path)
                V, F = cache[path]
                rgb = [float(t) for t in v.findtext('material/diffuse').split()[:3]]
                tris.append(V[F])
                cols.append(np.tile(rgb, (len(F), 1)))
                cats.append(np.full(len(F), 'ground' if 'ground' in v.get('name') else m.get('name')))
    return np.concatenate(tris), np.concatenate(cols), np.concatenate(cats)


def top(ax, T, C, cat, box, world_id=''):
    keep = cat != 'ground'
    T, C = T[keep], C[keep]
    (x0, x1), (y0, y1) = box
    c = T.mean(1)
    m = (c[:, 0] > x0 - 3) & (c[:, 0] < x1 + 3) & (c[:, 1] > y0 - 3) & (c[:, 1] < y1 + 3)
    T, C = T[m], C[m]
    order = np.argsort(T[:, :, 2].max(1))
    shade = np.clip(.55 + .45 * np.clip(T[:, :, 2].max(1) / 3., 0, 1), 0, 1)[:, None]
    pc = PolyCollection(T[order][:, :, :2], facecolors=np.clip(C[order] * shade[order], 0, 1), edgecolors='none',
                        antialiased=False)
    ax.add_collection(pc)
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    ax.set_aspect('equal')
    ax.set_xlabel('s [m] (열 방향, 0 = 11/20 출발점 중앙값)' if 'corridor' not in world_id else
                  's [m] (복도 방향, 0 = 02:33 run 출발점)')
    ax.set_ylabel('d [m] (왼쪽 +)')


def fig_top(world_id, T, C, cat, manifest):
    ext = manifest['grounds']['flat']['extent']
    x0, x1, y0, y1 = ext
    reach = manifest['reach_box']
    # whole modelled extent (all visuals), equal axes
    cT = T[cat != 'ground'].reshape(-1, 3)
    bx = (max(x0, float(cT[:, 0].min()) - 2.), min(x1, float(cT[:, 0].max()) + 2.))
    by = (max(y0, float(cT[:, 1].min()) - 2.), min(y1, float(cT[:, 1].max()) + 2.))
    w = 15.
    h = max(4., w * (by[1] - by[0]) / (bx[1] - bx[0]) + 1.6)
    fig, ax = plt.subplots(figsize=(w, h))
    top(ax, T, C, cat, (bx, by), world_id)
    ax.add_patch(plt.Rectangle((reach['s_min'], reach['d_min']), reach['s_max'] - reach['s_min'],
                               reach['d_max'] - reach['d_min'], fill=False, ec='#eb6834', lw=.8))
    ax.add_patch(plt.Rectangle((reach['s_min'] - G.CLEAR_M, reach['d_min'] - G.CLEAR_M),
                               reach['s_max'] - reach['s_min'] + 2 * G.CLEAR_M,
                               reach['d_max'] - reach['d_min'] + 2 * G.CLEAR_M, fill=False, ec='#eb6834', lw=.6,
                               ls='--'))
    ax.set_title('%s · Gazebo 세계 위에서 본 모든 visual 삼각형 · 전체 모형 범위 (주황 실선: 차가 갈 수 있는 곳, '
                 '점선: 그로부터 %.0f m)' % (NAME[world_id], G.CLEAR_M), loc='left', fontsize=10)
    fig.text(.01, .01, SRC, fontsize=7.5, color='#52514e')
    fig.tight_layout(rect=(0, .03, 1, 1))
    path = os.path.join(FIGS, 'gz_%s_top.png' % world_id)
    fig.savefig(path, dpi=130)
    plt.close(fig)
    # detail
    bx, by = DETAIL[world_id]
    fig, ax = plt.subplots(figsize=(13, 13 * (by[1] - by[0]) / (bx[1] - bx[0]) + 1.4))
    top(ax, T, C, cat, (bx, by), world_id)
    ax.set_title('상세 · %s · 출발 쪽 위에서 본 모습 (5 cm 띠 칸과 그 위 수관·기둥이 함께 보임)' % NAME[world_id],
                 loc='left', fontsize=10)
    fig.text(.01, .01, SRC, fontsize=7.5, color='#52514e')
    fig.tight_layout(rect=(0, .03, 1, 1))
    path2 = os.path.join(FIGS, 'gz_%s_top_detail.png' % world_id)
    fig.savefig(path2, dpi=130)
    plt.close(fig)
    return path, path2


def fig_sections(world_id, T, C, cat):
    secs = SECTIONS[world_id]
    span = (-12.5, 12.5) if 'corridor' not in world_id else (-4., 4.)
    fig, axes = plt.subplots(len(secs), 1, figsize=(14, 3.0 * len(secs) + .8))
    for ax, s0 in zip(axes, secs):
        cx = T[:, :, 0].mean(1)
        m = (np.abs(cx - s0) < .25) & (cat != 'ground')
        S, K = T[m], C[m]
        order = np.argsort(-np.abs(S[:, :, 0].mean(1) - s0))
        pc = PolyCollection(S[order][:, :, 1:3], facecolors=K[order], edgecolors=K[order] * .7, linewidths=.2)
        ax.add_collection(pc)
        for z, lab, col in ((G.BAND[0], '띠 아래 0.25 m', '#2a78d6'), (G.BAND[1], '띠 위 0.90 m', '#2a78d6'),
                            (.56, 'LiDAR 0.55 m(측정 프로필)·0.57 m(현장 문서)', '#eb6834')):
            ax.axhline(z, color=col, lw=.8, ls='--' if 'LiDAR' in lab else '-')
            ax.text(span[0] + .15, z + (.05 if z > .5 else -.2), lab, ha='right', fontsize=7, color=col)
        ax.set_xlim(*span)
        ax.set_ylim(-.1, 4.2)
        ax.set_aspect('equal')
        ax.set_ylabel('z [m]')
        ax.set_title('%s · 단면 s = %.1f m ± 0.25 m (가로 d, 왼쪽 +; 오른쪽이 d +가 되도록 그림)' % (NAME[world_id], s0),
                     loc='left', fontsize=9)
        ax.invert_xaxis()
    axes[-1].set_xlabel('d [m]')
    fig.text(.01, .01, SRC, fontsize=7.5, color='#52514e')
    fig.tight_layout(rect=(0, .03, 1, 1))
    path = os.path.join(FIGS, 'gz_%s_sections.png' % world_id)
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return path


def main(argv=None):
    global FIGS
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('ids', nargs='*', default=['apple_row2', 'pear_row1', 'corridor_1119'])
    p.add_argument('--worlds', default=None, help='build folder of make_gz_worlds.py (default $%s)' % G.OUT_ENV)
    p.add_argument('--out', required=True, help='figure folder outside the repository')
    args = p.parse_args(argv)
    sys.stdout.reconfigure(encoding='utf-8')
    G.OUT_ROOT = FD.output_folder(args.worlds, G.OUT_ENV, 'the generated Gazebo worlds')
    FIGS = FD.output_folder(args.out, 'UBTS_FIELD_FIGS_DIR', 'the figures')
    os.makedirs(FIGS, exist_ok=True)
    for wid in args.ids:
        manifest = G.read_json(os.path.join(G.OUT_ROOT, wid, 'MANIFEST.json'))
        T, C, cat = coloured_triangles(wid)
        print(wid, len(T), fig_top(wid, T, C, cat, manifest), fig_sections(wid, T, C, cat), flush=True)


if __name__ == '__main__':
    main()
