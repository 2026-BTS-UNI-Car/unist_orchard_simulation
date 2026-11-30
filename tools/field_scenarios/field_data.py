"""Data of the field scenarios (tools/field_scenarios/data): the 11/19 indoor corridor and the 11/20 orchard rows
(apple row 2, 100 m; pear row 1, 40 m). 자리값 기반 SIM 세계와 자리값 (placeholder-based SIM worlds and values);
not physical truth, not field validation.

Files (data/, see README_KO.md):
  <world>_spec.json, <world>_meta.json       orchard world specification (what is measured, derived, assumed) and the
                                             raster meta (frame, SHA-256 of the rasters, RasterCorridorConfig fields)
  <world>_classes.pgm.gz                     the published 5 cm class raster (gzip of the PGM named in the meta)
  apple_row2_foliage_reflectance.pgm.gz      the field-derived foliage reflectance layer of the apple spec
  corridor_1119.pgm.gz, corridor_1119.yaml   the corridor raster rebuilt from the recorded 11/19 scans (map_server form)
  corridor_1119_map.json                     how that raster was made, its SHA-256, the map-localised field start poses
  steer_models.json                          fitted steering models (SIM placeholders) with their provenance
  scenarios.json                             field run conditions, field start poses, the turned-start grid, controllers
A '.gz' file is read as the bytes of the file without '.gz'; every raster is checked against the SHA-256 written in
its meta or map file before use.
"""
import gzip
import hashlib
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, 'data')
REPO = os.path.dirname(os.path.dirname(HERE))
WORLD_IDS = {'apple': 'apple_row2', 'pear': 'pear_row1', 'corridor': 'corridor_1119'}
KINDS = {v: k for k, v in WORLD_IDS.items()}
RESULT_KIND = '자리값 기반 SIM 결과'


def sha256(raw):
    return hashlib.sha256(raw).hexdigest()


def data_path(name):
    return os.path.join(DATA, name)


def read_bytes(name):
    """Bytes of data/<name>, or of data/<name>.gz decompressed when only the gzip file is there."""
    path = data_path(name)
    if os.path.isfile(path):
        with open(path, 'rb') as fh:
            return fh.read()
    if os.path.isfile(path + '.gz'):
        with open(path + '.gz', 'rb') as fh:
            return gzip.decompress(fh.read())
    raise FileNotFoundError('field scenario data file missing: %s (or %s.gz)' % (path, path))


def read_json(name):
    return json.loads(read_bytes(name).decode('utf-8'))


def checked_bytes(name, sha):
    """read_bytes(name) whose SHA-256 must equal sha."""
    raw = read_bytes(name)
    if sha256(raw) != sha:
        raise ValueError('%s differs from the SHA-256 in its meta / map file' % name)
    return raw


def world_id(kind_or_id):
    """'apple' | 'pear' | 'corridor' or the world id -> the world id."""
    if kind_or_id in WORLD_IDS:
        return WORLD_IDS[kind_or_id]
    if kind_or_id in KINDS:
        return kind_or_id
    raise ValueError('unknown world %r (one of %s)' % (kind_or_id, ', '.join(sorted(WORLD_IDS))))


def kind_of(kind_or_id):
    return KINDS[world_id(kind_or_id)]


def orchard_meta(kind):
    return read_json(world_id(kind) + '_meta.json')


def orchard_spec_raw(kind):
    """(spec bytes, spec dict) of an orchard world, checked against its meta."""
    meta = orchard_meta(kind)
    raw = checked_bytes(meta['files']['spec'], meta['sha256']['spec'])
    return raw, json.loads(raw.decode('utf-8'))


def orchard_classes_raw(kind):
    meta = orchard_meta(kind)
    return checked_bytes(meta['files']['classes'], meta['sha256']['classes'])


def corridor_map():
    return read_json('corridor_1119_map.json')


def corridor_raw():
    """(pgm bytes, yaml bytes) of the corridor raster; the PGM is checked against corridor_1119_map.json."""
    m = corridor_map()
    return checked_bytes(m['raster']['pgm'], m['raster']['pgm_sha256']), read_bytes(m['raster']['yaml'])


def parse_map_yaml(raw):
    """The few keys of a map_server YAML (image, resolution, origin, negate, thresholds) without a YAML library."""
    doc = {}
    for line in raw.decode('utf-8').splitlines():
        if ':' in line:
            k, v = line.split(':', 1)
            doc[k.strip()] = v.strip()
    out = dict(doc)
    out['resolution'] = float(doc['resolution'])
    out['origin'] = [float(t) for t in doc['origin'].strip('[]').split(',')]
    out['occupied_thresh'] = float(doc['occupied_thresh'])
    out['free_thresh'] = float(doc['free_thresh'])
    out['negate'] = int(doc.get('negate', 0))
    return out


def steer_models():
    return read_json('steer_models.json')


def scenarios():
    return read_json('scenarios.json')


def korean_font():
    """The first installed matplotlib font family with Hangul of a short list (DejaVu Sans when none is there: the
    Korean labels then show as boxes, the numbers stay readable)."""
    from matplotlib import font_manager
    names = {f.name for f in font_manager.fontManager.ttflist}
    for name in ('Malgun Gothic', 'NanumGothic', 'Noto Sans CJK KR', 'Noto Sans KR', 'AppleGothic'):
        if name in names:
            return name
    return 'DejaVu Sans'


def outside_repository(path):
    """True when path is not inside this repository (outputs and builds live outside)."""
    p = os.path.normcase(os.path.realpath(os.path.abspath(path)))
    r = os.path.normcase(os.path.realpath(REPO))
    return not (p == r or p.startswith(r + os.sep))


def output_folder(path, env_name, what):
    """An output folder: path, else the environment variable env_name; it must lie outside the repository."""
    folder = path or os.environ.get(env_name) or ''
    if not folder:
        raise SystemExit('give --out or set %s (a folder outside the repository for %s)' % (env_name, what))
    if not outside_repository(folder):
        raise SystemExit('%s lies inside the repository; use a folder outside it (%s)' % (folder, what))
    return os.path.abspath(folder)
