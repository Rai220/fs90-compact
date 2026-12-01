"""Compare the printed assembly's undeformed O-ring and the simulator sphere along observed ground normals."""
from pathlib import Path
import hashlib
import json
import numpy as np
import trimesh

ROOT=Path(__file__).resolve().parents[1]
def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def main():
    meshfile=ROOT/'mechanics/assembly.glb'
    geo=ROOT/'lab/src/geometry.json'
    report=ROOT/'checks/contact_loads.json'
    scene=trimesh.load_scene(meshfile)
    geom=json.loads(geo.read_text());source=json.loads(report.read_text())
    rings={};shapes={}
    for i,leg in enumerate(('fl','fr','rl','rr')):
        m=scene.geometry[leg+'_knee']
        rubber=m.vertices[np.all(m.visual.vertex_colors[:,:3]==[38,44,40],axis=1)]*1000
        assert len(rubber)==1440
        center=(rubber.max(axis=0)+rubber.min(axis=0))/2
        sphere=np.asarray(geom['legs'][i]['toe'])*1000
        offset=center-sphere
        _,dirs=np.linalg.eigh(np.cov(rubber.T))
        axis=dirs[:,0]
        relative=rubber-center
        axial=np.einsum('ij,j->i',relative,axis)
        radial=np.sqrt(np.maximum(0,np.sum(relative**2,axis=1)-axial**2))
        assert np.isfinite(radial).all() and max(abs(np.hypot(radial-6.1,axial)-1))<.002
        assert np.linalg.norm(offset)<.01
        rings['pad_'+leg]=(rubber-sphere,offset,axis)
        shapes[leg]=dict(points=len(rubber),center_offset_mm=offset.tolist(),axis=axis.tolist())
    results=[]
    for case in source['failures']:
        normals=case['control']['contact']['ring_directions']
        gaps=[];mesh_errors=[];steep=[]
        for c in normals:
            points,off,axis=rings[c['pad']];n=np.asarray(c['normal'])
            assert abs(np.linalg.norm(n)-1)<1e-7
            component=n@axis
            ring_reach=off@n+6.1*np.sqrt(max(0,1-component**2))+1
            gaps.append(ring_reach-7)
            mesh_errors.append(ring_reach-np.max(np.einsum('ij,j->i',points,n)))
            steep.append(np.rad2deg(np.arcsin(min(1,abs(component)))))
        assert gaps and min(mesh_errors)>-.0001 and max(mesh_errors)<.025
        results.append(dict(seed=case['config']['seed'],knee_cadence=case['config']['kneeCadence'],directions=len(gaps),
                            ring_minus_sphere_support_mm=[min(gaps),max(gaps)],max_angle_out_of_ring_plane_deg=max(steep),
                            maximum_cad_tessellation_error_mm=max(mesh_errors)))
    out=dict(physical_tests=0,sha256={str(f.relative_to(ROOT)):sha(f) for f in (meshfile,geo,report)},
             sphere_radius_mm=7,ring_major_mm=6.1,ring_tube_mm=1,leg_shapes=shapes,trials=results)
    (ROOT/'checks/contact_tread.json').write_text(json.dumps(out,indent=2)+'\n')
    print(results)
if __name__=='__main__':main()
