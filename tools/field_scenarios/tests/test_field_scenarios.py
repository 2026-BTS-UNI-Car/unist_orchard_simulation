"""Light tests of tools/field_scenarios (no Docker, no Gazebo, no native build): the data files against their SHA-256,
the raster redraw, the steering models on the base profile, the scenario conditions (keys and stream keys of the
11/27-29 study), the field worlds of the fast SIM, a corridor Gazebo world built into a temporary folder and spliced
into a host-built stack scene, and the hygiene of the folder (no absolute paths, no coordinate-like numbers).

Runs under pytest and plain unittest (python -B -m unittest discover -s tools/field_scenarios/tests).
자리값 기반 SIM 세계 / 결과; nothing here is field validation.
"""
import json
import math
import os
import re
import shutil
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
FOLDER = os.path.dirname(HERE)
if FOLDER not in sys.path:
    sys.path.insert(0, FOLDER)
import field_data as FD  # noqa: E402
import field_sim as FS  # noqa: E402  (adds sim/ubts, tools and tools/row_executor to sys.path)

REPO = FD.REPO


class DataTest(unittest.TestCase):
    def test_rasters_match_their_sha256(self):
        for kind in ('apple', 'pear'):
            meta = FD.orchard_meta(kind)
            self.assertEqual(FD.sha256(FD.orchard_classes_raw(kind)), meta['sha256']['classes'])
            raw, spec = FD.orchard_spec_raw(kind)
            self.assertEqual(FD.sha256(raw), meta['sha256']['spec'])
            self.assertEqual(spec['kind'], kind)
        pgm, yaml_raw = FD.corridor_raw()
        self.assertEqual(FD.sha256(pgm), FD.corridor_map()['raster']['pgm_sha256'])
        doc = FD.parse_map_yaml(yaml_raw)
        self.assertEqual(doc['resolution'], .05)

    def test_redraw_equals_published_raster(self):
        import rasterise
        for kind in ('pear', 'apple'):
            self.assertTrue(rasterise.check(kind)['same'], kind)

    def test_every_data_file_is_small(self):
        total = 0
        for name in os.listdir(FD.DATA):
            size = os.path.getsize(FD.data_path(name))
            total += size
            self.assertLess(size, 10 * 1000 * 1000, name)
        self.assertLess(total, 2 * 1000 * 1000)


class ModelTest(unittest.TestCase):
    def test_models_build_on_the_base_profile(self):
        sm = FD.steer_models()
        self.assertEqual(sorted(sm['models']), ['Pf', 'Pf_fast', 'Pf_slow', 'ground'])
        for model in sm['models']:
            for kind in ('apple', 'pear', 'corridor'):
                profile, ov = FS.make_profile(model, kind)
                self.assertEqual(ov['steer_zero_offset_deg'], 0.)
                self.assertIn('smooth_fw', ov)
        _, ov = FS.make_profile('Pf', 'pear')
        self.assertEqual((ov['steering_efficiency'], ov['pot_cal_residual_deg'], ov['steer_backlash_deg']),
                         (.8, -.7, 0.))
        _, ov = FS.make_profile('ground', 'corridor')
        self.assertEqual((ov['steering_efficiency'], ov['pot_cal_residual_deg'], ov['steer_backlash_deg']),
                         (.6, -3.5, 2.))
        self.assertEqual(FS.model_parts('Pf', 'apple')[4], .68)
        self.assertEqual(FS.model_parts('Pf_slow', 'pear')[4], .78)
        self.assertEqual(FS.model_parts('Pf', 'corridor')[4], 1.)

    def test_statements(self):
        text = json.dumps(FD.steer_models(), ensure_ascii=False)
        self.assertIn('자리값', text)
        self.assertIn('DC motor', text)
        self.assertNotIn('servo', text.lower())


class ScenarioTest(unittest.TestCase):
    def test_keys_follow_the_study(self):
        self.assertEqual(FS.orchard_cond('pear', 10., .5)['key'], 'P_h+10.0_l+0.50')
        self.assertEqual(FS.orchard_cond('apple', -20., 0., row_len_m=44.)['key'], 'A_h-20.0_l+0.00_R44')
        c = FS.corridor_cond('0233', 20., .3)
        self.assertEqual(c['key'], 'G_h+20_l+0.3')
        self.assertEqual(c['executor']['guard_heading_deg'], 30.)
        self.assertIsNone(c['row_len_m'])
        self.assertEqual(c['start_pose'], [0., .3, -20.])
        self.assertEqual(FS.corridor_cond('0133', row_len_m=0)['row_len_m'], None)
        self.assertEqual(FS.corridor_cond('0133')['duty_cap_pct'], 40.)
        f = FS.orchard_field_cond('16:35')
        self.assertEqual((f['key'], f['row_len_m'], f['start_pose']), ('F1635', 100., [0., -.039, -6.]))

    def test_grids(self):
        for kind in ('apple', 'pear'):
            g = FS.turned_grid(kind)
            self.assertEqual(len(g), 24)
            self.assertEqual(len({c['key'] for _, c in g}), 24)
            self.assertEqual([grp for grp, _ in g].count('field_like'), 2)
        self.assertEqual(len(FS.turned_grid('corridor')), 50)
        self.assertEqual(FS.grid_cond('apple', 'A_F1635_R44')['start_pose'], [0., -.039, -6.])
        self.assertEqual(FS.grid_cond('pear', 'P_F1708')['row_len_m'], 40.)
        with self.assertRaises(ValueError):
            FS.grid_cond('pear', 'no_such_start')

    def test_corridor_starts_are_the_map_localised_poses(self):
        sc = FD.scenarios()['corridor_1119']
        for key, run in sc['runs'].items():
            base = sc['start_scans'][key]['base']
            if run['direction'] == 'fwd':
                self.assertAlmostEqual(run['start_pose'][0], base[0], places=3)
                self.assertAlmostEqual(run['start_pose'][1], base[1], places=3)
                self.assertAlmostEqual(run['start_pose'][2], math.degrees(base[2]), places=2)

    def test_controllers(self):
        ctrl = FD.scenarios()['controllers']
        for fam in ('orchard', 'corridor'):
            base, final = ctrl[fam]['base'], ctrl[fam]['final']
            self.assertEqual((base['lookahead_base_m'], base['k_psi']), (2.5, 1.))
            self.assertEqual((final['lookahead_base_m'], final['lookahead_max_m'], final['k_psi'],
                              final['acquire_lookahead_m']), (1.5, 1.5, 2., 1.))
        self.assertNotIn('speed_window_s', ctrl['corridor']['base'])
        self.assertEqual(ctrl['orchard']['base']['speed_window_s'], 1.5)
        self.assertEqual(FS.controller_overrides('field', 'apple'), {})


class WorldTest(unittest.TestCase):
    def test_fast_sim_worlds(self):
        for kind in ('apple', 'pear'):
            config, world = FS.orchard_world(kind)
            x, y, yaw = world.pose_in_field(1., .2, .1)
            s, d, h = world.to_field(x, y, yaw)
            self.assertAlmostEqual(s, 1., places=6)
            self.assertAlmostEqual(d, .2, places=6)
        for direction in ('fwd', 'rev'):
            world = FS.corridor_world(direction)
            s, d, h = world.to_field(*world.pose_in_field(2., -.3, .05))
            self.assertAlmostEqual(d, -.3, places=6)

    def test_gazebo_world_and_splice(self):
        import gz_splice as GS
        import make_gz_worlds as G
        from steering import gz_assemble
        from steering.vehicle_profile import load_profile
        tmp = tempfile.mkdtemp(prefix='field_scenarios_')
        try:
            worlds = os.path.join(tmp, 'worlds')
            self.assertEqual(G.main(['--out', worlds, 'corridor', '--no-check']), 0)
            manifest = G.read_json(os.path.join(worlds, 'corridor_1119', 'MANIFEST.json'))
            self.assertEqual(manifest['counts']['by_ground']['flat']['triangles'], 13079)
            self.assertTrue(all(f['uri'].startswith('/field_worlds/corridor_1119/') for f in
                                manifest['files']['meshes']))
            path = os.path.join(REPO, 'sim', 'ubts', 'steering', 'profiles', 'front_steer_v1_spec_20261116.yaml')
            base = os.path.join(tmp, 'base')
            gz_assemble.build_scene('w0_force', base, profile=load_profile(path), profile_path=path, camera=True)
            m = GS.splice_folder(base, os.path.join(tmp, 'scene'), 'corridor_1119', 'flat', (0., .118, 19.),
                                 cameras=True, camera_far=150., root=worlds, gnss_lint=gz_assemble.gnss_lint)
            fw = m['field_world']
            self.assertEqual(fw['cameras'], ['field_cam_top', 'field_cam_start', 'field_cam_side'])
            self.assertTrue(fw['rover_model_unchanged_except_pose'])
            G.OUT_ROOT = worlds
            tris, _, problems = G.load_visual_triangles(os.path.join(tmp, 'scene', m['sdf']), G.MOUNT)
            self.assertEqual(problems, [])
            self.assertEqual(len(tris), 13079)
        finally:
            shutil.rmtree(tmp, ignore_errors=True)

    def test_outputs_outside_the_repository(self):
        with self.assertRaises(SystemExit):
            FD.output_folder(os.path.join(REPO, 'tools', 'out'), 'NO_SUCH_VARIABLE_FOR_TEST', 'test')


class HygieneTest(unittest.TestCase):
    # drive-letter paths and home folders (assembled from parts so that this file does not match itself)
    PATTERNS = (re.compile(r'(?<![A-Za-z])[A-Za-z]:[\\/](?!/)'),
                re.compile('|'.join(('/' + 'home/', '/' + 'Users/', r'\\' + r'Users\\'))))

    def _files(self):
        for root, dirs, files in os.walk(FOLDER):
            dirs[:] = [d for d in dirs if d != '__pycache__']
            for name in files:
                if name.endswith(('.py', '.md', '.sh', '.yaml', '.json')):
                    yield os.path.join(root, name)

    def test_no_absolute_paths_and_lf(self):
        for path in self._files():
            with open(path, 'rb') as fh:
                raw = fh.read()
            self.assertNotIn(b'\r', raw, path)
            text = raw.decode('utf-8')
            for pat in self.PATTERNS:
                hits = [m.group() for m in pat.finditer(text)]
                self.assertEqual(hits, [], '%s: %s' % (path, hits[:3]))

    def test_coordinate_lint(self):
        """A16 (sim/ubts/field_world/coord_lint.py) on the folder, strict pair rule judged too, no GNSS words."""
        from field_world import coord_lint
        report = coord_lint.lint_files([FOLDER], origin_tokens={'exact': set(), 'pairs': []}, strict=True)
        self.assertTrue(report['ok'], report['findings'])
        self.assertTrue(report['extra_ok'], report['findings'])


if __name__ == '__main__':
    unittest.main()
