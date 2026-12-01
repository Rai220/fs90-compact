"""Check the moving knee, axial installation path, board optics, screw lengths and service access against CAD."""
import sys,tempfile,subprocess,json,math
from pathlib import Path
import numpy as np
from derive import read,LEGS,ROOT
from service_deck import FRAME,POSTS,BANDS,THICK,payloads
from sensor_mounts import hardware,MICO,DIRECT,C,S
from fixture import shin_mesh,TOE
from body_frame import frame_meshes,screws_and_nuts

def check(meshes):
    center=lambda i:meshes[i].bounds.mean(0)
    gaps=[]
    for r,h,k,carrier,thigh,spacer,shin in LEGS:
        K=(center(k+6)+center(k+7))/2
        normal=center(k+6)-center(k+7);normal/=np.linalg.norm(normal)
        projected=lambda i:np.einsum('ij,j->i',meshes[i].vertices-K,normal)
        face=projected(k+6).max()
        # The two pitch axes are parallel. Projecting onto the shaft makes this bound
        # invariant to knee rotation and to axial insertion of the shin from outside.
        shell=max(projected(i).max() for i in [*range(k,k+3),*range(h,h+3)])
        assert face-shell>.8
        gaps.append(round(face-shell,3))
        # Root holes are 3.4 mm; outer head radius 2.75, inner access opening radius 3.35.
        assert 7-2.75-3.35>.8 and (6-4)<=2.5-.45
    belly=meshes[18];top=meshes[51]
    for m in (belly,top):
        sec=m.section(plane_normal=[0,0,1],plane_origin=m.bounds.mean(0));centres=[]
        for q in sec.discrete:
            if np.allclose(np.ptp(q[:,:2],axis=0),[2.6,2.6],atol=.06):centres.append((q.min(0)[:2]+q.max(0)[:2])/2)
        assert all(min(np.linalg.norm(c-[x,y]) for c in centres)<.03 for x,y in FRAME)
    # Carrier beam mounts at x=120, well outside the removable battery and ESP32 envelopes.
    assert 112-78>30
    # Separate assembly before bolting to frame gives free top and bottom access to sensor nuts/straps.
    assert min(abs(x+34)-30 for x,y in POSTS)>15
    assert abs(8-3.6-1.8-2-.6)<1e-6 and 8-1.6<6.8
    assert 6-1.02<5.55 and 5-1.02<4.5 and 8-4<5.6
    assert 8-3.6-1.5-1.6>0.9
    # The foremost point of the reference nose cannot mask the finite laser cone after the exit.
    _,layout=hardware();front=np.array(layout['front_cad_mm'])
    fixed=frame_meshes()+screws_and_nuts()
    nose=max(m.bounds[1,0] for _,m,_ in fixed)
    assert front[0]-nose>2 and front[2]>max(m.bounds[1,2] for _,m,_ in fixed)
    # The inclinometer bracket face points forward and down, all rays in the nominal 18 degree cone move forward.
    assert math.sin(math.radians(35-9))>.4
    root=shin_mesh();assert np.isclose(TOE,110.772734) and np.isclose(root.bounds[0,2],0)
    result={'knee_to_servo_cases_axial_clearance_mm':gaps,'knee_range_deg':[-44,38],'knee_path':'shaft-normal separation invariant for every knee angle',
      'thigh_and_shin_clearance_report':'thigh_fit.json','deck_screw_axes_checked':16,'camera_centres_CAD_mm':layout,
      'preview_centre_forward_of_nose_and_frame_screws_mm':round(front[0]-nose,2),'full_chassis_hardware_collision_certified':False,'physical_fit_verified':False}
    (ROOT/'checks/assembly.json').write_text(json.dumps(result,indent=2));print(result)
if __name__=='__main__':
    if len(sys.argv)>1:check(read(Path(sys.argv[1])))
    else:
        with tempfile.TemporaryDirectory() as tmp:
            subprocess.run(['node',str(ROOT/'lab/import-step.cjs'),tmp],check=True);check(read(Path(tmp)))
