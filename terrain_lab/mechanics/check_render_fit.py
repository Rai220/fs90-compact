"""Compare the released GLB links with their printable thighs and CAD screws in millimetres."""
import argparse
import hashlib
import json
import subprocess
import tempfile
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import cKDTree

from derive import LEGS, ROOT, read
from thigh import datum, installed, print_to_leg
from knee_lead import components


def check(mesh_dir):
    ms = read(mesh_dir)
    scene_path = ROOT / 'mechanics/assembly.glb'
    scene = trimesh.load_scene(scene_path, process=False)
    geometry = json.loads((ROOT / 'lab/src/geometry.json').read_text())
    forward_left_up_to_gltf = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]])
    legs = {}
    files = [scene_path, ROOT / 'mechanics/Waveshare_12DOF.step', ROOT / 'lab/src/geometry.json']
    for i, name in enumerate(('fl', 'fr', 'rl', 'rr')):
        side = 1 if i % 2 == 0 else -1
        stl = ROOT / ('mechanics/print/ST3215_Thigh_' + ('Left' if side == 1 else 'Right') + '.stl')
        frame_origin, axes = datum(ms, i, LEGS[i])
        printed = trimesh.load_mesh(stl)
        printed.apply_transform(print_to_leg(side))
        screws = installed(ms, i, LEGS[i])[1][1]
        expected = {'carrier': (np.einsum('ij,nj->ni', axes, printed.vertices), [193, 148, 83]),
                    'screws': (screws.vertices - frame_origin, [143, 149, 147])}
        for label, part, color in components():
            expected[label] = (np.einsum('ij,nj->ni', axes, part.vertices), color)
        transform, mesh_name = scene.graph[name + '_hip']
        mesh = scene.geometry[mesh_name]
        frame = geometry['legs'][i]
        hip = np.array(frame['roll']) + frame['hip'] + [0, 0, geometry['reference_body_height_m']]
        assert np.max(np.abs(transform[:3, :3] - forward_left_up_to_gltf)) < 1e-7
        pivot_error = np.linalg.norm(1000*(transform[:3, 3] - forward_left_up_to_gltf @ hip))
        assert pivot_error < .001
        row = {'pivot_error_mm': float(pivot_error)}
        for part, (reference, color) in expected.items():
            actual = mesh.vertices[(mesh.visual.vertex_colors[:, :3] == color).all(axis=1)] * 1000
            assert len(actual) > 0 and len(reference) > 0, (name, part)
            # Both directions catch misplaced vertices and missing portions of a carrier or screw.
            error = max(cKDTree(actual).query(reference)[0].max(), cKDTree(reference).query(actual)[0].max())
            assert error < .002, (name, part, error)
            row[part + '_max_error_mm'] = float(error)
        legs[name] = row
        files.append(stl)
    report = {'legs': legs, 'sha256': {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
                                       for p in files}}
    (ROOT / 'checks/render_fit.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(legs, indent=2))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('mesh_dir', nargs='?', type=Path)
    args = p.parse_args()
    if args.mesh_dir:
        check(args.mesh_dir)
    else:
        with tempfile.TemporaryDirectory() as directory:
            subprocess.run(['node', str(ROOT / 'lab/import-step.cjs'), directory], check=True)
            check(Path(directory))
