#!/usr/bin/env python3
"""Camera stills (and an optional short open-loop chase clip) of a field Gazebo world of make_gz_worlds.py (apple row 2,
pear row 1, corridor), rendered in the lockstep fixture of the repository's joint direct-drive demo
(steering.gz_direct_drive.run_demo, imported and not changed, the same route as steering.gz_views). 관절 직접 조종
시연: no safety chain, never for evaluation; 자리값 기반 SIM 결과.

Run inside a one-off container of the SIM image with the GPU render settings of gz_views (run_views.sh, README_KO.md):
  python3 -B /field_tools/gz_field_views.py --world apple_row2 --ground flat --spawn 0,0,0 --out /runs \
      --profile /opt/ubts/sim/ubts/steering/profiles/front_steer_v1_spec_20261116.yaml [--font /fonts/font.ttf]
      [--clip-s 12] [--camera-far 150]   (the build folder of make_gz_worlds.py mounted at /field_worlds)
Views (rover planar frame: x forward, y left, z up from base_footprint; they follow the rover):
  o_chase    behind and above, looking down the aisle      o_driver   a person's eye on the car (1.25 m)
  o_side     beside the car inside the aisle               o_top      straight down, 14 m
  o_overview high oblique across the rows                  rover      the vehicle camera sensor itself
Outputs: <out>/scene/base (gz_assemble w0_force), <out>/scene/demo_world.sdf + scene_manifest.json (demo block),
<out>/run/stills/<tag>_<view>.png (overlay) and _raw.png, <out>/run/run.json, optional MP4, <out>/VIEWS.json.
--build-only: only the scene (no gz; host test).
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as E

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import gz_splice as GS  # noqa: E402

VIEWS = {
    'o_chase': dict(kind='follow', offset=(-3.2, 0., 1.7), look=(4., 0., .5), hfov_deg=70.),
    'o_driver': dict(kind='follow', offset=(.05, 0., 1.25), look=(8., 0., .9), hfov_deg=80.),
    'o_side': dict(kind='follow', offset=(.3, 1.15, .85), look=(.3, -.6, .35), hfov_deg=75.),
    'o_top': dict(kind='top', point=(2., 0.), height=14., image_up='left', hfov_deg=50.),
    'o_overview': dict(kind='follow', offset=(-9., 7., 8.), look=(10., 0., 0.), hfov_deg=70.),
}
VIEW_KO = {'o_chase': '뒤 위에서 따라가는 시점', 'o_driver': '차 위 사람 눈높이', 'o_side': '통로 안 옆 시점',
           'o_top': '위에서 본 시점', 'o_overview': '높은 비스듬한 전경'}
WORLD_KO = {'apple_row2': '사과 2행 3D(11/20 유도+가정)', 'pear_row1': '배 1행 3D(11/20 유도+가정)',
            'corridor_1119': '복도 3D(11/19 유도+가정)'}
SCRIPT = 'field_views'


def install(dd, world_id, clip_s, duty):
    for name, spec in VIEWS.items():
        dd.VIEWS[name] = dict(spec)
        dd.VIEW_KO[name] = VIEW_KO[name]
        dd.VIEW_EN[name] = name
    dd.WORLD_KO['w0'] = WORLD_KO[world_id]          # overlay text of this process only (not a file change)
    dd.WORLD_EN['w0'] = world_id + ' 3D (field-derived raster + assumed 3D)'
    original = dd.make_script

    def make_script(name, ctx, **kwargs):
        if name != SCRIPT:
            return original(name, ctx, **kwargs)
        views = tuple(VIEWS) + (dd.ROVER_VIEW,)
        if clip_s <= 0:
            return dict(world='w0', duration_s=4., steer=lambda t: 0., duty=lambda t: 0.,
                        stills=[(3.0, 'parked', views)], video=None, hold=(1., 3.), name=name,
                        description='정지한 차(duty 0, 조향 0): 3D 세계 정지 사진', params=dict(duty=0.))
        d = ctx.duty_for_speed(.3) if duty is None else float(duty)
        t1 = 1.5 + clip_s
        return dict(world='w0', duration_s=t1 + 3., steer=lambda t: 0., duty=lambda t: d if 1.5 <= t < t1 else 0.,
                    stills=[(1.0, 'parked', views), (1.5 + .6 * clip_s, 'driving', views)],
                    video=dict(t0=1.6, t1=t1, main='o_chase', inset='o_top'), hold=(t1 + 1.5, t1 + 3.), name=name,
                    description='조향 0, duty %.2f로 %.0f s 곧게(개방 루프, 시연)' % (d, clip_s),
                    params=dict(duty=d, clip_s=clip_s))
    dd.make_script = make_script


def build_scene(dd, gz_assemble, out, world_id, ground, spawn, profile, profile_path, camera_far, root):
    scene = Path(out) / 'scene'
    base_dir = scene / 'base'
    gz_assemble.build_scene('w0_force', base_dir, profile=profile, profile_path=profile_path, camera=True)
    m = GS.splice_folder(base_dir, scene, world_id, ground, spawn, cameras=False, camera_far=camera_far, root=root,
                         gnss_lint=gz_assemble.gnss_lint)
    tree = E.parse(scene / m['sdf'])
    world = tree.getroot().find('world')
    rover = world.find("model[@name='%s']" % GS.ROVER)
    rover_sha = dd.model_sha256(rover)
    pose = [float(v) for v in rover.findtext('pose').split()]
    cameras = []
    for view, spec in VIEWS.items():
        p = dd.follow_pose(spec, pose[0], pose[1], pose[2], pose[5])
        world.append(dd.camera_model(view, dd.DEFAULT_SIZE, dd.DEFAULT_FPS, p, hfov_deg=spec['hfov_deg']))
        cameras.append(dict(view=view, model=dd.CAMERA_MODEL_PREFIX + view, topic=dd.CAMERA_TOPIC % view,
                            size=list(dd.DEFAULT_SIZE), fps=float(dd.DEFAULT_FPS), spec=spec, first_pose=list(p),
                            moves=spec['kind'] != 'fixed'))
    E.indent(tree.getroot())
    text = E.tostring(tree.getroot(), encoding='unicode') + '\n'
    if dd.model_sha256(E.fromstring(text).find("world/model[@name='%s']" % GS.ROVER)) != rover_sha:
        raise SystemExit('the rover model changed while adding the cameras')
    if gz_assemble.gnss_lint(text):
        raise SystemExit('GNSS fields in the demo world')
    raw = text.encode('utf-8')
    (scene / 'demo_world.sdf').write_bytes(raw)
    m['sdf'] = 'demo_world.sdf'
    m['sdf_sha256'] = hashlib.sha256(raw).hexdigest()
    m['demo'] = dict(schema=dd.SCHEMA, label=dd.LABEL_KO, label_en=dd.LABEL_EN, world='w0', evaluation_use=False,
                     safety_chain=False, base_scene_dir='base', rover_model_sha256=rover_sha,
                     rover_model_unchanged=True, rover_camera=True, spawn_pose=pose, cameras=cameras, ground_grid=None,
                     field_world=world_id, note='demo cameras follow the rover (set_world_pose_cmd, fixture)')
    (scene / 'scene_manifest.json').write_bytes((json.dumps(m, indent=1, ensure_ascii=False) + '\n').encode('utf-8'))
    return scene, m


def main(argv=None):
    p = argparse.ArgumentParser(prog='gz_field_views', description=__doc__.splitlines()[0])
    p.add_argument('--world', choices=GS.WORLD_IDS, required=True)
    p.add_argument('--ground', default='flat')
    p.add_argument('--spawn', default='0,0,0', help='"s,d,heading_deg" (world x = s, y = d)')
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--profile', default=None, help='vehicle profile YAML (default: the shipped v0.1 placeholder)')
    p.add_argument('--font', default=None)
    p.add_argument('--clip-s', type=float, default=0., help='> 0: also drive straight this long (open loop) with a '
                                                            'chase video (MP4 in the container, ffmpeg)')
    p.add_argument('--duty', type=float, default=None)
    p.add_argument('--camera-far', type=float, default=None, help='rover camera far clip [m] (default unchanged 40)')
    p.add_argument('--root', default=None, help='build folder of make_gz_worlds.py (default $FIELD_WORLDS_ROOT or '
                                                '/field_worlds)')
    p.add_argument('--build-only', action='store_true')
    args = p.parse_args(argv)
    try:
        sys.stdout.reconfigure(encoding='utf-8')
    except (AttributeError, ValueError):
        pass
    root = GS.sim_root()
    if root not in sys.path:
        sys.path.insert(0, root)
    from steering import gz_assemble
    from steering import gz_direct_drive as dd
    from steering.vehicle_profile import load_profile
    profile = load_profile(args.profile)
    install(dd, args.world, args.clip_s, args.duty)
    scene, manifest = build_scene(dd, gz_assemble, args.out, args.world, args.ground, GS.parse_spawn(args.spawn),
                                  profile, args.profile, args.camera_far, args.root)
    summary = dict(world=args.world, ground=args.ground, spawn=args.spawn, profile_id=profile.profile_id,
                   scene=str(scene), scene_sdf_sha256=manifest['sdf_sha256'],
                   label='관절 직접 조종 시연 틀의 사진 · 안전 사슬 없음 · 평가에 쓰지 않음 · 자리값 기반 SIM 결과')
    if args.build_only:
        print(json.dumps(summary, ensure_ascii=False), flush=True)
        return 0
    errors = []
    try:
        record = dd.run_demo(scene, SCRIPT, args.out / 'run', profile=profile, backend='l0', video=args.clip_s > 0,
                             font=args.font)
        summary.update(stills=record['frames']['stills'], video=record['frames'].get('video'),
                       run=record['run'])
        errors = record['run']['errors']
    except Exception as exc:                      # stills already written stay; report the failure
        errors = ['%s: %s' % (type(exc).__name__, exc)]
        stills = sorted(str(q) for q in (args.out / 'run' / 'stills').glob('*.png')) if \
            (args.out / 'run' / 'stills').is_dir() else []
        summary.update(stills=stills, errors=errors)
    (args.out / 'VIEWS.json').write_bytes((json.dumps(summary, indent=1, ensure_ascii=False, default=str) + '\n')
                                          .encode('utf-8'))
    print(json.dumps(dict(stills=len(summary.get('stills') or []), errors=len(errors))), flush=True)
    sys.stdout.flush()
    os._exit(0 if not errors else 1)                 # skip the rendering server teardown (as gz_views)


if __name__ == '__main__':
    main()
