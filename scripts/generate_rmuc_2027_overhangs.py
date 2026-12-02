#!/usr/bin/env python3
"""Generate simulation-only multilayer collision assets from the R1 audit.

The official STL remains authoritative. Unbalanced columns retain their highest
surface (solid fallback) and are listed in the generated diagnostics.
No PGM or hand-authored tunnel rectangle is used to remove collision geometry.
"""

import argparse
import json
import re
import struct
import sys
from pathlib import Path

import numpy as np
import yaml
from PIL import Image

from generate_rmuc_2027_map import Rules, Z_BITS, Z_LEVELS, Z_PER_METRE, build_layers, iter_triangles, rasterize, sha256

ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / 'src/sim/ats_mujoco_sim'
sys.path.insert(0, str(SIM))
from ats_mujoco_sim.rmuc_overhangs import (partition_layers, perimeter_triangles, perimeter_walls,
                                           perimeter_xml, roof_xml)

# Rule book 4.1: 28 m x 15 m battlefield. The official STL spans y 0-16 m with a
# 0.5 m apron strip on each long side (uniform hfield rows outside y 0.5-15.5).
BATTLEFIELD_XY = (0.0, 28.0, 0.5, 15.5)


def read_obj_triangles(path):
    vertices, faces = [], []
    with open(path) as stream:
        for line in stream:
            if line.startswith('v '):
                vertices.append(line.split()[1:4])
            elif line.startswith('f '):
                faces.append([int(token.split('/')[0]) - 1 for token in line.split()[1:4]])
    return np.asarray(vertices, dtype=float)[np.asarray(faces)]


def write_binary_stl(path, triangles):
    triangles = np.asarray(triangles, dtype='<f4')
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12)
    record = np.zeros(len(triangles), dtype=[('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    record['n'], record['v'] = normals, triangles
    with open(path, 'wb') as stream:
        stream.write(b'RMUC2027_V1.0.0 decimated visual field + rule 4.1 barrier, metres'.ljust(80))
        stream.write(struct.pack('<I', len(record)))
        stream.write(record.tobytes())


def write_prior_pcd_barrier(path, floor_z, seed=2027):
    """Add the barrier's field-facing faces to the prior PCD at its own density.

    Points inside or on the barrier solid are dropped first, so a rerun is idempotent.
    """
    data = path.read_bytes()
    end = data.index(b'DATA binary\n') + len(b'DATA binary\n')
    cloud = np.frombuffer(data[end:], dtype='<f4').reshape(-1, 6)
    walls = perimeter_walls(BATTLEFIELD_XY)
    inside = np.zeros(len(cloud), bool)
    for x0, x1, y0, y1 in walls.values():
        inside |= ((cloud[:, 0] >= x0 - 1e-4) & (cloud[:, 0] <= x1 + 1e-4)
                   & (cloud[:, 1] >= y0 - 1e-4) & (cloud[:, 1] <= y1 + 1e-4))
    field = read_obj_triangles(SIM / 'models/meshes/rmuc_2027.obj')
    density = (~inside).sum() / (0.5 * np.linalg.norm(
        np.cross(field[:, 1] - field[:, 0], field[:, 2] - field[:, 0]), axis=1).sum())
    top = floor_z + 2.4
    x0, x1, y0, y1 = BATTLEFIELD_XY
    # (origin, u axis, v axis, normal): inner faces above the floor, then the top strips.
    faces = [((x0, y0, floor_z), (x1 - x0, 0, 0), (0, 0, top - floor_z), (0, 1, 0)),
             ((x0, y1, floor_z), (x1 - x0, 0, 0), (0, 0, top - floor_z), (0, -1, 0)),
             ((x0, y0, floor_z), (0, y1 - y0, 0), (0, 0, top - floor_z), (1, 0, 0)),
             ((x1, y0, floor_z), (0, y1 - y0, 0), (0, 0, top - floor_z), (-1, 0, 0))]
    faces += [((a, c, top), (b - a, 0, 0), (0, d - c, 0), (0, 0, 1)) for a, b, c, d in walls.values()]
    rng = np.random.default_rng(seed)
    added = []
    for origin, u, v, normal in faces:
        u, v = np.asarray(u, float), np.asarray(v, float)
        count = int(round(density * np.linalg.norm(np.cross(u, v))))
        st = rng.random((count, 2))
        points = np.asarray(origin) + st[:, :1] * u + st[:, 1:] * v
        added.append(np.hstack([points, np.broadcast_to(normal, points.shape)]))
    cloud = np.vstack([cloud[~inside], *added]).astype('<f4')
    header = data[:end].decode('ascii')
    header = re.sub(r'WIDTH \d+', f'WIDTH {len(cloud)}', header)
    header = re.sub(r'POINTS \d+', f'POINTS {len(cloud)}', header)
    path.write_bytes(header.encode('ascii') + cloud.tobytes())
    return dict(removed=int(inside.sum()), added=int(sum(len(a) for a in added)),
                density_points_per_m2=float(density), points=len(cloud))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--audit', type=Path, required=True)
    parser.add_argument('--prior-pcd', type=Path,
                        help='navigation prior PCD to update in place with the barrier faces')
    parser.add_argument('--mesh', type=Path, default=ROOT / '2027_map/RMUC2027_V1.0.0.STL')
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--ray-cache', type=Path, help='validated offline ray cache (not navigation input)')
    args = parser.parse_args()
    audit = json.loads(args.audit.read_text())
    if sha256(args.mesh) != audit['mesh_sha256']:
        raise ValueError('official mesh does not match audited input')
    for source in ('audit_rmuc_2027_overhangs.py', 'generate_rmuc_2027_map.py'):
        path = Path(__file__).with_name(source)
        if sha256(path) != audit['source_hashes'][str(path)]:
            raise ValueError(f'audit implementation changed: {source}; re-audit first')
    rules = Rules(**audit['rules'])
    width, height, step = rules.width_cells, rules.height_cells, rules.resolution
    if rules.supersample != 1:
        raise ValueError('expected audit at one ray per cell')
    all_cells = np.asarray(audit['cells'], dtype=float)[:, :4]
    valid = (all_cells[:, 3] > all_cells[:, 2]) & (all_cells[:, 2] > all_cells[:, 1])
    # Coincident opposite faces can produce a zero-thickness roof in R1.
    # They are explicitly unresolved, never converted to a zero-size/free geom.
    unresolved = all_cells[~valid].tolist()
    cells = all_cells[valid]
    # Rasterize all official faces, not the decimated visual mesh. Keep the
    # highest surface unless an independently bounded audited cavity proves a floor.
    cache_identity = json.dumps([audit['mesh_sha256'], audit['mesh_scale'], audit['rules'],
                                 sha256(Path(__file__).with_name('generate_rmuc_2027_map.py'))], sort_keys=True)
    if args.ray_cache and args.ray_cache.is_file():
        with np.load(args.ray_cache, allow_pickle=False) as cache:
            if str(cache['identity']) != cache_identity:
                raise ValueError('ray cache input/hash mismatch')
            keys = cache['keys']
    else:
        keys = rasterize(iter_triangles(args.mesh, audit['mesh_scale']), rules)
        if args.ray_cache:
            args.ray_cache.parent.mkdir(parents=True, exist_ok=True)
            np.savez_compressed(args.ray_cache, identity=cache_identity, keys=keys)
    # An unbalanced column need not invalidate a locally closed roof: e.g.
    # tunnel_B has an extra downward sheet BELOW its 1-mm floor plate. Winding
    # above the floor is still zero and the roof is a closed down/up pair.
    # Recover only that independently bounded interval; retain a full ledger.
    layers = build_layers(keys, rules, [])
    columns, heights = layers['column'], layers['z']
    existing = set(cells[:, 0].astype(int).tolist())
    recovered = []
    candidates = np.flatnonzero(layers['exposed'] & np.isfinite(layers['clearance'])
                               & (layers['clearance'] > rules.interface_gap))
    for i in candidates:
        column = int(columns[i])
        if column in existing:
            continue
        bottom = heights[i] + layers['clearance'][i]
        end = np.searchsorted(columns, column, side='right')
        tops = np.flatnonzero(layers['exposed'][i+1:end] & (heights[i+1:end] > bottom + rules.interface_gap)) + i + 1
        if len(tops):
            recovered.append([column, float(heights[i]), float(bottom), float(heights[tops[0]])])
            existing.add(column)
    if recovered:
        cells = np.vstack([cells, recovered])
    cells = cells[np.argsort(cells[:, 0])]
    plates = partition_layers(cells, width, step)
    up = keys[(keys & 1) != 0]
    missing_up = np.setdiff1d(np.arange(width * height), up >> (Z_BITS + 1))
    col = keys >> (Z_BITS + 1)
    z = ((keys >> 1) & (Z_LEVELS - 1)) / Z_PER_METRE
    missing_any = np.setdiff1d(np.arange(width * height), col)
    # The supplied official mesh has four true no-surface rays, confirmed by
    # independent exact-coordinate probes. Keep them explicitly unresolved;
    # zero is only the hfield's global lower datum, NOT evidence of free space
    # or verified support. This simulation asset is never a navigation map.
    coincident = (np.diff(keys) == 1) & ((keys[:-1] & 1) == 0)
    field = np.zeros(width * height)
    np.maximum.at(field, col, z)
    ids = cells[:, 0].astype(int)
    field[ids] = cells[:, 1]
    output = args.output_dir
    output.mkdir(parents=True, exist_ok=True)
    png = output / 'rmuc_2027_height.png'
    # MuJoCo samples PNG nodes including both edges. The scene half extents are
    # (N-1)*step/2, so audit cell centres and physical nodes coincide exactly.
    elevation = float(field.max())
    normalized = field.reshape(height, width) / elevation
    image = np.rint(normalized * 255).astype(np.uint8)
    Image.fromarray(np.flipud(image)).save(png)
    # PNG is a preview only: full-height 8-bit samples would quantize the field
    # by 15 mm. MuJoCo's native float hfield keeps sub-mm official elevations.
    binary = output / 'rmuc_2027_height.bin'
    binary.write_bytes(struct.pack('<ii', height, width) + normalized.astype('<f4').tobytes())
    roofs = output / 'rmuc_2027_roof_boxes.xml'
    roofs.write_text(roof_xml(plates))
    grid = field.reshape(height, width)
    edge_rows = [round(BATTLEFIELD_XY[2] / step), round(BATTLEFIELD_XY[3] / step) - 1]
    battlefield_floor_z = float(grid[edge_rows].min())
    perimeter = output / 'rmuc_2027_perimeter.xml'
    perimeter.write_text(perimeter_xml(BATTLEFIELD_XY, battlefield_floor_z))
    # Exchange copy of the decimated visual field (metres) with the same barrier.
    field_stl = output / 'rmuc_2027.stl'
    write_binary_stl(field_stl, np.vstack([read_obj_triangles(SIM / 'models/meshes/rmuc_2027.obj'),
                                           perimeter_triangles(BATTLEFIELD_XY, battlefield_floor_z)]))
    manifest = dict(schema_version=1, purpose='simulation_only_not_navigation_input',
                    mesh_sha256=audit['mesh_sha256'], audit_sha256=sha256(args.audit),
                    generator_sha256=sha256(Path(__file__)),
                    library_sha256=sha256(SIM / 'ats_mujoco_sim/rmuc_overhangs.py'),
                    resolution=step, width=width, height=height,
                    hfield_half_extents=[(width-1)*step/2, (height-1)*step/2],
                    hfield_elevation=elevation,
                    g_box=0., g_box_reason='No positive fill-equivalence bound established for complete robot; preserve every audited cavity, including D1 and D4.',
                    diagnostics=audit['diagnostics'],
                    columns_without_upward_surface=missing_up.tolist(),
                    columns_without_any_surface=missing_any.tolist(),
                    no_surface_policy='unresolved void at global lower datum; not verified support or free-space evidence',
                    coincident_opposite_face_columns=np.unique(col[:-1][coincident]).tolist(),
                    unresolved_layer_records=unresolved,
                    locally_closed_recovered_records=recovered,
                    unresolved_policy='highest official surface regardless of orientation; no-surface columns explicitly unresolved, never navigation free-space evidence',
                    battlefield_xy=list(BATTLEFIELD_XY), battlefield_floor_z=battlefield_floor_z,
                    cells_preserved=len(cells), boxes=len(plates),
                    single_cell_boxes=sum(p['cells'] == 1 for p in plates),
                    maximum_bottom_error_m=max(p['bottom_error_m'] for p in plates),
                    maximum_top_error_m=max(p['top_error_m'] for p in plates),
                    outputs={png.name:sha256(png), binary.name:sha256(binary), roofs.name:sha256(roofs),
                             perimeter.name:sha256(perimeter), field_stl.name:sha256(field_stl)},
                    plates=plates)
    (output / 'overhangs_2027.generated.yaml').write_text(yaml.safe_dump(manifest, sort_keys=False))
    print(json.dumps({k:v for k,v in manifest.items() if k not in ('plates', 'locally_closed_recovered_records')}, indent=2))
    print(f'locally closed recovered records: {len(recovered)}')
    if args.prior_pcd:
        print('prior PCD barrier:', write_prior_pcd_barrier(args.prior_pcd, battlefield_floor_z))


if __name__ == '__main__':
    main()
