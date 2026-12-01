"""Verify printable scale from PDF pixels and neutral axes/foot against the independently placed GLB parts."""
import hashlib
import json
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

import numpy as np
from PIL import Image
import trimesh

ROOT=Path(__file__).resolve().parents[1]
PDF=ROOT/'mechanics/neutral_template.pdf'


def centre(segment):
    dark=np.flatnonzero(segment<140)
    assert 0<len(dark)<5,dark
    return (dark.min()+dark.max())/2


def main():
    assembly=trimesh.load_scene(ROOT/'mechanics/assembly.glb')
    frames=json.loads((ROOT/'lab/src/geometry.json').read_text())['legs']
    gltf_to_body=np.array([[1,0,0],[0,0,-1],[0,1,0]])
    report=dict(physical_tests=0,pages=[])
    with TemporaryDirectory() as tmp:
        subprocess.run(['pdftoppm','-r','127','-gray','-png',PDF,Path(tmp)/'page'],check=True)
        for leg,g,p in zip(('fl','fr','rl','rr'),frames,sorted(Path(tmp).glob('page-*.png'))):
            pix=np.asarray(Image.open(p).convert('L'))
            assert pix.shape[0] in (1485,1486) and pix.shape[1] in (1050,1051),pix.shape
            # 127 dpi = exactly 5 px/mm. Sample the caps just off the centre line.
            row=pix[round((297-11)*5)]
            bar_x=((285+centre(row[285:306]))-(35+centre(row[35:56])))/5
            col=pix[:,round(200*5)]
            bar_y=((1435+centre(col[1435:1456]))-(1335+centre(col[1335:1356])))/5
            assert abs(bar_x-50)<=.21 and abs(bar_y-20)<=.21,(bar_x,bar_y)
            model=[assembly.graph[leg+'_'+j][0][:3,3] for j in ('roll','hip','knee')]
            joints=(np.asarray(model)-model[0])@gltf_to_body.T*1000
            shin=assembly.geometry[leg+'_knee']
            faces=shin.faces[(shin.visual.face_colors[:,:3]==[38,44,40]).all(axis=1)]
            ring=shin.vertices[np.unique(faces)]*1000
            cad=np.vstack((joints,joints[-1]+(ring.max(0)+ring.min(0))/2))
            marks=np.cumsum([[0,0,0],g['hip'],g['knee'],g['toe']],axis=0)*1000
            error=np.linalg.norm(cad-marks,axis=1).max()
            assert error<.02,(leg,error)
            # Check the placement of each physical-scale marker in the final raster, from GLB axes.
            shoulder=trimesh.load_scene(ROOT/'mechanics/shoulder_fixture.glb').geometry[leg+'_roll']
            meshes=[shoulder,assembly.geometry[leg+'_hip'],shin]
            vertices=np.vstack([m.vertices*1000+b for m,b in zip(meshes,joints)])
            for axis,sign in [(0,-1 if leg.endswith('l') else 1),(1,-1)]:
                horizontal=vertices[:,axis]*sign
                x0=7-horizontal.min() if axis==0 else 203-horizontal.max()
                for point in cad:
                    x=round(5*(x0+point[axis]*sign))
                    y=round(5*(297-230-point[2]))
                    dy,dx=np.ogrid[-10:11,-10:11]
                    ring_mask=(abs(np.hypot(dx,dy)-8)<1.2)
                    assert (pix[y-10:y+11,x-10:x+11][ring_mask]<140).mean()>.32,(leg,axis,x,y)
            report['pages'].append(dict(leg=leg.upper(),horizontal_scale_mm=bar_x,vertical_scale_mm=bar_y,
                                        max_landmark_error_mm=round(float(error),4)))
        assert len(report['pages'])==len(list(Path(tmp).glob('page-*.png')))==4
    names=['mechanics/neutral_template.pdf','mechanics/neutral_template.py','mechanics/assembly.glb',
           'mechanics/shoulder_fixture.glb','lab/src/geometry.json','checks/check_neutral_template.py']
    report['hashes']={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in names}
    (ROOT/'checks/neutral_template.json').write_text(json.dumps(report,indent=2)+'\n')
    print(report['pages'])


if __name__=='__main__':main()
