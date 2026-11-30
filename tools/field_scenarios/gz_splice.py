#!/usr/bin/env python3
"""Put a world of make_gz_worlds.py (apple_row2, pear_row1, corridor_1119) into the steering stack scene without
changing any other repository file. 자리값 기반 SIM 결과 only; never field validation.

How (the pinned route stays as it is): the sim role of the stack accepts --reuse-scene, which takes an existing
scene folder (world.sdf + scene_manifest.json of the same scene name) instead of building one. This tool builds the
base scene w0_force with the repository's gz_assemble.build_scene (the steered rover of the profile, exactly as the
sim role does), removes the W0 floor and pillars, inserts the static field models of the fragment (and, if asked,
the fixed camera models), puts the rover at the spawn pose and rewrites world.sdf, scene_manifest.json (sdf_sha256
and a 'field_world' block) and world_metadata.json (spawn and spawn_yaw, so exec_run reset works). The rover model is
compared before / after (only its pose and, if asked, the camera far clip change).

Subcommands
  stack   in the sim container, as the compose command (compose.field_scenarios.yaml): build + splice into
          $UBTS_STEER_SCENE_DIR (default /runtime/steer/scene), then exec
          `python3 -B -m steering.supervisor_steer --role sim --reuse-scene`. Settings from the environment:
            FIELD_WORLD     apple_row2 | pear_row1 | corridor_1119 (default apple_row2)
            FIELD_GROUND    flat | lowmu | rough (orchards) | closed (corridor media variant)  (default flat)
            FIELD_SPAWN     "s,d,heading_deg" in the world frame (x = s, y = d; default "0,0,0")
            FIELD_CAMERAS   1 = add the fixed cameras /field/camera/{top,start,side} (default 1)
            FIELD_ROVER_CAMERA_FAR  far clip [m] of the rover camera (default: unchanged, 40 m in generate_world)
            FIELD_WORLDS_ROOT  container path of the make_gz_worlds.py build folder (default /field_worlds)
          and the stack's own UBTS_STEER_PROFILE, UBTS_STEER_NO_CAMERA.
  pose    in the sim container (docker exec ... /ros_entrypoint.sh python3 -B /field_tools/gz_splice.py pose
          --s S --d D --heading H): Gazebo set_pose of ubts_rover at world (s, d) turned by H (the car must stand).
  splice  host or container: --base <folder with world.sdf, scene_manifest.json, world_metadata.json> --out <folder>
          [--root <build folder>] (tests and the stills tool).
"""
import argparse
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as E

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
SCHEMA = 'ubts.field_gz_splice.v1'
ROVER = 'ubts_rover'
SPAWN_Z = .003                       # gz_assemble ROVER_SPAWN_Z_M (rover origin above a flat floor)
MOVED_DROP = .05                     # exec_run OFFSET_DROP_M
WORLD_IDS = ('apple_row2', 'pear_row1', 'corridor_1119')
DEFAULT_ROOT = '/field_worlds'
LABEL = '자리값 기반 SIM 세계 · 11/20 현장 LiDAR(사과·배) / 11/19 녹화 스캔(복도)에서 유도한 래스터 + 가정한 3D 모양 · 물리적 참값 아님'


def env(name, default):
    v = os.environ.get(name)
    return default if v is None or v == '' else v


def worlds_root():
    return Path(env('FIELD_WORLDS_ROOT', DEFAULT_ROOT))


def sim_root():
    """sim/ubts of the running code: UBTS_SIM_ROOT, else /opt/ubts/sim/ubts (image), else this repository's."""
    for c in (os.environ.get('UBTS_SIM_ROOT'), '/opt/ubts/sim/ubts',
              os.path.join(os.path.dirname(os.path.dirname(HERE)), 'sim', 'ubts')):
        if c and os.path.isdir(os.path.join(c, 'steering')):
            return c
    raise SystemExit('sim/ubts not found (set UBTS_SIM_ROOT)')


def parse_spawn(text):
    v = [float(t) for t in str(text).split(',')]
    if len(v) != 3:
        raise SystemExit('spawn must be "s,d,heading_deg"')
    return tuple(v)


def model_digest(model, drop_pose=True, drop_far=False):
    m = copy.deepcopy(model)
    if drop_pose:
        p = m.find('pose')
        if p is not None:
            m.remove(p)
    if drop_far:
        for far in m.iter('far'):
            far.text = None
    for el in m.iter():
        if el.text is not None and not el.text.strip():
            el.text = None
        el.tail = None
    return hashlib.sha256(E.tostring(m, encoding='unicode').encode('utf-8')).hexdigest()


def world_manifest(world_id, root=None):
    root = Path(root) if root else worlds_root()
    path = root / world_id / 'MANIFEST.json'
    if not path.is_file():
        raise SystemExit('no %s: generate the worlds first (make_gz_worlds.py --out <build folder>) and mount that '
                         'folder at %s' % (path, DEFAULT_ROOT))
    with open(path, 'rb') as fh:
        return json.loads(fh.read().decode('utf-8'))


def spawn_z(wm, ground, s, d, moved):
    """Rover origin z: flat (and the flat start pad of 'rough', s <= 1 m): 0.003; elsewhere on rough ground the
    highest ground point + 0.003; + 0.05 when the pose is moved (as exec_run reset)."""
    g = wm['grounds'][ground]
    base = 0.
    if g.get('roughness') and not (s <= 1. and abs(d) <= 1.8):
        base = float(g.get('max_z_m') or 0.)
    return base + SPAWN_Z + (MOVED_DROP if moved else 0.)


def splice(world, world_id, ground, spawn, cameras=True, camera_far=None, root=None):
    """Splice in place (the <world> element of a gz_assemble scene). Returns the summary dict."""
    root = Path(root) if root else worlds_root()
    folder = root / world_id
    frag_path = folder / ('%s_%s.models.sdf' % (world_id, ground))
    if not frag_path.is_file():
        raise SystemExit('no fragment %s (make_gz_worlds.py; grounds: see MANIFEST.json)' % frag_path)
    frag = E.parse(frag_path).getroot().find('world')
    rover = world.find("model[@name='%s']" % ROVER)
    if rover is None:
        raise SystemExit('the base scene has no %s' % ROVER)
    before = model_digest(rover, drop_far=camera_far is not None)
    removed = []
    for m in list(world.findall('model')):
        if m.get('name') != ROVER:
            world.remove(m)
            removed.append(m.get('name'))
    scene = world.find('scene')
    fscene = frag.find('scene')
    if scene is not None and fscene is not None:
        for tag in ('ambient', 'background', 'shadows'):
            src = fscene.find(tag)
            dst = scene.find(tag)
            if src is not None:
                if dst is None:
                    dst = E.SubElement(scene, tag)
                dst.text = src.text
    idx = list(world).index(rover)
    inserted = []
    for k, m in enumerate(frag.findall('model')):
        world.insert(idx + k, m)
        inserted.append(m.get('name'))
    cams = []
    if cameras:
        cpath = folder / ('%s.cameras.sdf' % world_id)
        for m in E.parse(cpath).getroot().find('world').findall('model'):
            world.append(m)
            cams.append(m.get('name'))
    wm = world_manifest(world_id, root)
    s, d, h = spawn
    z = spawn_z(wm, ground, s, d, moved=False)
    rover.find('pose').text = '%.5f %.5f %.5f 0 0 %.6f' % (s, d, z, math.radians(h))
    far_set = None
    if camera_far is not None:
        for sensor in rover.iter('sensor'):
            if sensor.get('type') == 'camera':
                far = sensor.find('camera/clip/far')
                if far is not None:
                    far_set = dict(sensor=sensor.get('name'), before=far.text, after=str(float(camera_far)))
                    far.text = str(float(camera_far))
    after = model_digest(rover, drop_far=camera_far is not None)
    if before != after:
        raise SystemExit('the rover model changed beyond its pose (refused)')
    return dict(schema=SCHEMA, label=LABEL, world_id=world_id, ground=ground,
                fragment='%s/%s' % (world_id, frag_path.name),
                fragment_sha256=hashlib.sha256(frag_path.read_bytes()).hexdigest(),
                world_manifest_generator_sha256=wm['generator']['sha256'], removed_models=removed,
                inserted_models=inserted, cameras=cams, camera_far=far_set,
                spawn=dict(s_m=s, d_m=d, heading_deg=h, x_m=s, y_m=d, z_m=z, yaw_rad=math.radians(h)),
                ground_info=dict((k, wm['grounds'][ground][k]) for k in ('mu', 'provenance', 'max_z_m')
                                 if k in wm['grounds'][ground]),
                rover_model_unchanged_except_pose=True, frame='world x = s, y = d (left +), z up; rover origin '
                                                           'base_footprint',
                result_kind='자리값 기반 SIM 결과')


def splice_folder(base_dir, out_dir, world_id, ground, spawn, cameras=True, camera_far=None, root=None,
                  gnss_lint=None):
    """Splice a gz_assemble scene folder (world.sdf, scene_manifest.json, world_metadata.json) into out_dir (may be
    the same folder). Returns the new manifest."""
    base_dir, out_dir = Path(base_dir), Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    manifest = json.loads((base_dir / 'scene_manifest.json').read_bytes().decode('utf-8'))
    metadata = json.loads((base_dir / 'world_metadata.json').read_bytes().decode('utf-8'))
    tree = E.parse(base_dir / manifest['sdf'])
    world = tree.getroot().find('world')
    summary = splice(world, world_id, ground, spawn, cameras, camera_far, root)
    E.indent(tree.getroot())
    text = E.tostring(tree.getroot(), encoding='unicode') + '\n'
    if gnss_lint is not None and gnss_lint(text):
        raise SystemExit('GNSS fields in the spliced world (refused)')
    raw = text.encode('utf-8')
    (out_dir / manifest['sdf']).write_bytes(raw)
    base_sha = manifest.get('sdf_sha256')
    manifest['sdf_sha256'] = hashlib.sha256(raw).hexdigest()
    manifest['field_world'] = dict(summary, base_scene=manifest.get('scene'), base_sdf_sha256=base_sha,
                                   note='scene name kept (w0_force) so that supervisor_steer --reuse-scene takes it; '
                                        'the W0 floor and pillars are replaced by the field models')
    manifest['world_summary'] = dict(source='field_gz_world', world_id=world_id, ground=ground,
                                     replaced=manifest.get('world_summary'))
    sp = summary['spawn']
    metadata['spawn'] = [sp['x_m'], sp['y_m'], sp['z_m']]
    metadata.setdefault('config', {})
    if isinstance(metadata['config'], dict):
        metadata['config']['spawn_yaw'] = sp['yaw_rad']
    metadata['field_world'] = dict(world_id=world_id, ground=ground, label=LABEL)
    (out_dir / 'scene_manifest.json').write_bytes((json.dumps(manifest, indent=1, ensure_ascii=False) + '\n')
                                                  .encode('utf-8'))
    (out_dir / 'world_metadata.json').write_bytes((json.dumps(metadata, indent=1, ensure_ascii=False) + '\n')
                                                  .encode('utf-8'))
    return manifest


def cmd_stack(args):
    root = sim_root()
    if root not in sys.path:
        sys.path.insert(0, root)
    from steering import gz_assemble
    from steering.vehicle_profile import load_profile
    world_id = env('FIELD_WORLD', 'apple_row2')
    ground = env('FIELD_GROUND', 'flat')
    spawn = parse_spawn(env('FIELD_SPAWN', '0,0,0'))
    cameras = env('FIELD_CAMERAS', '1') == '1'
    far = os.environ.get('FIELD_ROVER_CAMERA_FAR') or None
    if world_id not in WORLD_IDS:
        raise SystemExit('FIELD_WORLD must be one of %s' % ', '.join(WORLD_IDS))
    scene_dir = Path(args.scene_dir or env('UBTS_STEER_SCENE_DIR', '/runtime/steer/scene'))
    scene_dir.mkdir(parents=True, exist_ok=True)
    try:
        (scene_dir / 'READY').unlink()
    except FileNotFoundError:
        pass
    profile_path = os.environ.get('UBTS_STEER_PROFILE') or None
    profile = load_profile(profile_path)
    no_camera = os.environ.get('UBTS_STEER_NO_CAMERA') == '1'
    if env('UBTS_STEER_SCENE', 'w0_force') != 'w0_force':
        raise SystemExit('UBTS_STEER_SCENE must be w0_force for the field world splice (the sim role reuses that '
                         'scene)')
    gz_assemble.build_scene('w0_force', scene_dir, profile=profile, profile_path=profile_path, camera=not no_camera)
    m = splice_folder(scene_dir, scene_dir, world_id, ground, spawn, cameras, far, gnss_lint=gz_assemble.gnss_lint)
    print(json.dumps(dict(field_scene=str(scene_dir), world=world_id, ground=ground, spawn=list(spawn),
                          sdf_sha256=m['sdf_sha256'], cameras=m['field_world']['cameras'])), flush=True)
    if args.exec_supervisor:
        os.chdir(root)
        argv = [sys.executable, '-B', '-m', 'steering.supervisor_steer', '--role', 'sim', '--reuse-scene',
                '--scene-dir', str(scene_dir)]
        os.execv(sys.executable, argv)
    return 0


def cmd_pose(args):
    root = sim_root()
    if root not in sys.path:
        sys.path.insert(0, root)
    from steering import exec_run
    scene_dir = Path(args.scene_dir or env('UBTS_STEER_SCENE_DIR', '/runtime/steer/scene'))
    manifest = json.loads((scene_dir / 'scene_manifest.json').read_bytes().decode('utf-8'))
    fw = manifest.get('field_world')
    if not fw:
        raise SystemExit('the running scene is not a field world splice (no field_world block)')
    wm = world_manifest(fw['world_id'])
    z = spawn_z(wm, fw['ground'], args.s, args.d, moved=True)
    reply = exec_run.set_model_pose(args.s, args.d, z, math.radians(args.heading))
    print('set_pose %s: s %.3f d %.3f z %.3f heading %.2f deg -> %s (자리값 기반 SIM)' % (
        ROVER, args.s, args.d, z, args.heading, 'accepted' if reply['accepted'] else 'NOT accepted'), flush=True)
    return 0 if reply['accepted'] else 1


def cmd_splice(args):
    gl = None
    try:
        root = sim_root()
        if root not in sys.path:
            sys.path.insert(0, root)
        from steering import gz_assemble
        gl = gz_assemble.gnss_lint
    except SystemExit:
        pass
    if Path(args.base).resolve() != Path(args.out).resolve():
        Path(args.out).mkdir(parents=True, exist_ok=True)
    m = splice_folder(args.base, args.out, args.world, args.ground, parse_spawn(args.spawn), not args.no_cameras,
                      args.camera_far, args.root, gl)
    print(json.dumps(dict(out=str(args.out), sdf_sha256=m['sdf_sha256'], inserted=m['field_world']['inserted_models'],
                          cameras=m['field_world']['cameras'])), flush=True)
    return 0


def main(argv=None):
    p = argparse.ArgumentParser(prog='gz_splice', description=__doc__.splitlines()[0])
    sub = p.add_subparsers(dest='cmd', required=True)
    c = sub.add_parser('stack')
    c.add_argument('--scene-dir', default=None)
    c.add_argument('--exec-supervisor', action='store_true')
    c = sub.add_parser('pose')
    c.add_argument('--s', type=float, required=True)
    c.add_argument('--d', type=float, default=0.)
    c.add_argument('--heading', type=float, default=0.)
    c.add_argument('--scene-dir', default=None)
    c = sub.add_parser('splice')
    c.add_argument('--base', required=True)
    c.add_argument('--out', required=True)
    c.add_argument('--world', choices=WORLD_IDS, required=True)
    c.add_argument('--ground', default='flat')
    c.add_argument('--spawn', default='0,0,0')
    c.add_argument('--no-cameras', action='store_true')
    c.add_argument('--camera-far', type=float, default=None)
    c.add_argument('--root', default=None, help='the make_gz_worlds.py build folder (default $FIELD_WORLDS_ROOT or '
                                                '%s)' % DEFAULT_ROOT)
    args = p.parse_args(argv)
    try:
        sys.stdout.reconfigure(encoding='utf-8')
    except (AttributeError, ValueError):
        pass
    return {'stack': cmd_stack, 'pose': cmd_pose, 'splice': cmd_splice}[args.cmd](args)


if __name__ == '__main__':
    sys.exit(main())
