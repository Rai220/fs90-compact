"""Derive joint frames, kinematics and rendering from the official assembled STEP."""
import sys,json,subprocess,tempfile,hashlib
from pathlib import Path
import numpy as np
import trimesh
from service_deck import payloads
from sensor_mounts import hardware
from fixture import shin_mesh
from inertia import derive_inertia
from thigh import installed as mounted_thigh, datum, END, BASE, TOP, BRIDGE
from knee_lead import components as jumper_parts
from body_frame import frame_meshes, screws_and_nuts
ROOT=Path(__file__).resolve().parents[1]
LEGS=[
 # left front, right front, left rear, right rear: roll, hip, knee servos and links
 (35,80,112,53,[12,13],5,123),(43,64,96,54,[10,11],3,122),
 (27,72,104,52,[15,16],4,121),(19,56,88,55,[14,17],2,120)]
palette={'chassis':[205,151,75],'link':[213,160,88],'case':[62,71,78],'horn':[148,156,161],'pad':[53,61,58]}
labels=['fl','fr','rl','rr']
def read(src):
    meshes=[]
    for i in range(126):
        obj=json.loads((src/f'mesh{i}.json').read_text())
        meshes.append(trimesh.Trimesh(np.array(obj['p']).reshape(-1,3),np.array(obj['t']).reshape(-1,3),process=True))
    return meshes
def derive(meshes):
    centre=lambda i:meshes[i].bounds.mean(0)
    shaft=lambda j:(centre(j+6)+centre(j+7))/2
    base=np.mean([shaft(leg[0]) for leg in LEGS],axis=0)
    groups={'chassis':[(i,'chassis') for i in [0,1,6,7,8,9,18,51,124,125]]}
    pivots={'chassis':base};legs=[];printed_shins={};thighs={};hornTransforms={}
    for ix,(r,h,k,w,thigh,pad,shin) in enumerate(LEGS):
        side=1 if ix%2==0 else -1
        R,H,K=map(shaft,(r,h,k));v=centre(h+6)-centre(h+7)
        tilt=np.arctan2(side*v[2]*np.sign(v[1]),abs(v[1]))
        axis=np.array([0,np.cos(tilt),side*np.sin(tilt)])
        downward=np.array([0,side*np.sin(tilt),-np.cos(tilt)])
        # The sphere is tangent to the lowest contour of the vendor shin.
        mesh=meshes[shin]; toeSurface=mesh.vertices[mesh.vertices[:,2]<mesh.bounds[0,2]+1]
        toe=toeSurface.mean(0);toe[2]=mesh.bounds[0,2]+7
        upper=K-H;lower=toe-K
        angle=lambda vec:np.arctan2(vec[0],vec@downward)
        # Plane through the roll axis, transverse origin referenced to each roll pivot.
        upperLength=np.hypot(upper[0],upper@downward);lowerLength=np.hypot(lower[0],lower@downward)
        leg=dict(roll=((R-base)/1000).tolist(),hip=((H-R)/1000).tolist(),knee=((K-H)/1000).tolist(),toe=(lower/1000).tolist(),
            axis=[0,-axis[1],-axis[2]],length_mm=[upperLength,lowerLength],
            lateral_mm=side*((toe-R)@axis),hip_drop_mm=(H-R)@downward,
            home_deg=np.rad2deg([tilt,angle(upper),angle(lower)-angle(upper)]).tolist())
        _,axes=datum(meshes,ix,LEGS[ix])
        def collision_box(origin,half):
            return dict(pos=(axes@np.asarray(origin)/1000).tolist(),xaxis=axes[:,0].tolist(),
                        yaxis=axes[:,1].tolist(),size=(np.array(half)/1000).tolist())
        leg['thigh_boxes']=[collision_box([sum(BRIDGE)/2,(BASE+TOP)/2,0],[(BRIDGE[1]-BRIDGE[0])/2,(TOP-BASE)/2,17.6])]
        for j,(_,_,seat,sign) in enumerate(END):
            x0,x1=((-11,56) if j==0 else (44,113))
            leg['thigh_boxes'].append(collision_box([(x0+x1)/2,-4,seat+sign*2.3],[(x1-x0)/2,17,1.3]))
        thighs[labels[ix]+'_hip']=mounted_thigh(meshes,ix,LEGS[ix])
        legs.append(leg)
        out=axis*side;normal_offset=np.max(np.einsum('ij,j->i',meshes[k+6].vertices-K,out))
        toe_dir=(lower-out*(lower@out));toe_dir/=np.linalg.norm(toe_dir)
        y_dir=np.cross(out,toe_dir);M=np.column_stack((toe_dir,y_dir,out))
        # Select the angular index of the driven horn before recording the assembled neutral angle.
        section=meshes[k+6].section(plane_normal=out,plane_origin=K+(normal_offset-1.)*out)
        centres=[]
        for ring in section.discrete:
            xy=np.einsum('ij,jk->ik',ring-K,M)[:,:2];span=np.ptp(xy,axis=0)
            if np.allclose(span,[2.5,2.5],atol=.05):centres.append((xy.max(0)+xy.min(0))/2)
        assert len(centres)==4
        angles=[np.arctan2(c[1],c[0]) for c in centres];adjust=-min(angles,key=abs)
        rot=trimesh.transformations.rotation_matrix(adjust,out,point=K);hornTransforms[k+6]=rot
        residual=[np.linalg.norm(c-np.eye(2)[np.argmax(abs(c))]*np.sign(c[np.argmax(abs(c))])*7) for c in
            (np.array(centres)@np.array([[np.cos(adjust),np.sin(adjust)],[-np.sin(adjust),np.cos(adjust)]]))]
        assert max(residual)<.2, residual

        arm=shin_mesh();arm.vertices=np.einsum('ij,kj->ik',arm.vertices,M)+K+normal_offset*out
        foot=trimesh.creation.torus(major_radius=6.1,minor_radius=1.0,major_sections=72,minor_sections=20)
        foot.vertices=np.einsum('ij,kj->ik',foot.vertices+[lowerLength,0,4.86],M)+K+normal_offset*out
        printed_shins[labels[ix]+'_knee']=[(arm,[207,154,81]),(foot,[38,44,40])]
        def servo_body(start):return [(j,'case') for j in range(start,start+6)]
        def horns(start):return [(start+6,'horn'),(start+7,'horn')]
        name=labels[ix]
        groups['chassis']+=horns(r)
        for key,parts,pivot in [('roll',servo_body(r)+[(w,'link')]+horns(h),R),
            ('hip',servo_body(h)+servo_body(k)+[(n,'link') for n in thigh],H),
            ('knee',horns(k)+[(pad,'horn'),(shin,'pad')],K)]:
            groups[name+'_'+key]=parts;pivots[name+'_'+key]=pivot
    ids=[i for parts in groups.values() for i,_ in parts]
    assert sorted(ids)==list(range(126)) and len(groups)==13
    # One mesh per rigid body. Remove fully enclosed motor internals from the renderer only.
    scene=trimesh.Scene();bounds={};render_to_sim=np.array([[1,0,0],[0,0,-1],[0,1,0]])
    floor=min(m.bounds[0,2] for m in meshes)
    sensors,layout=hardware()
    inline=payloads()+sensors+frame_meshes()+screws_and_nuts()
    for name,parts in groups.items():
        colored=[]
        for i,color in parts:
            m=meshes[i].copy()
            if i in hornTransforms:m.apply_transform(hornTransforms[i])
            m.vertices=(m.vertices-pivots[name])/1000
            m.visual.face_colors=palette[color]+[255]
            if i in [*range(19),51,120,121,122,123,124,125]:continue  # replaced frame, covers, shins and example switches
            if i not in {start+n for row in LEGS for start in row[:3] for n in [3,4,5]}:colored.append(m)
        if name in printed_shins:
            for part,color in printed_shins[name]:
                m=part.copy();m.vertices=(m.vertices-pivots[name])/1000;m.visual.face_colors=color+[255];colored.append(m)
        if name=='chassis' or name in thighs:
            for _,part,color in (inline if name=='chassis' else thighs[name]):
                m=part.copy();m.vertices=(m.vertices-pivots[name])/1000;m.visual.face_colors=color+[255];colored.append(m)
        full=trimesh.util.concatenate(colored);bounds[name]=full.bounds.round(5).tolist()
        # Keep rigid component bounds and the existing allowance for wiring in the dynamics.
        if name in thighs:
            ix=labels.index(name.split('_')[0])
            _,axes=datum(meshes,ix,LEGS[ix])
            for _,part,color in jumper_parts():
                part.vertices=np.einsum('ij,nj->ni',axes,part.vertices)/1000
                if np.linalg.det(axes)<0:part.faces=part.faces[:,::-1]
                part.visual.face_colors=color+[255]
                colored.append(part)
            full=trimesh.util.concatenate(colored)
        transform=np.eye(4);transform[:3,:3]=render_to_sim.T
        transform[:3,3]=render_to_sim.T@((pivots[name]-[base[0],base[1],floor])/1000)
        scene.add_geometry(full,node_name=name,geom_name=name,transform=transform)
    derive_inertia(meshes,groups,pivots,LEGS,printed_shins,inline,thighs)
    scene.export(ROOT/'mechanics/assembly.glb')
    geometry=dict(legs=legs,body_bounds=bounds,reference_body_height_m=(base[2]-floor)/1000,
      sensor_xyz_m={key.split('_')[0]:((np.asarray(pos)-base)/1000).tolist() for key,pos in layout.items()},
      source_sha256=hashlib.sha256((ROOT/'mechanics/Waveshare_12DOF.step').read_bytes()).hexdigest())
    (ROOT/'lab/src/geometry.json').write_text(json.dumps(geometry,indent=2)+'\n')
    lines=['#pragma once','// Generated from the output-shaft centres and foot contours of the STEP assembly.',
           'struct LegFrame {float originX, originY, a, b, offset, drop, roll, hip, knee;};','static const LegFrame LEG[4]={']
    for leg in legs:
        vals=[leg['roll'][0]*1000,leg['roll'][1]*1000,*leg['length_mm'],leg['lateral_mm'],leg['hip_drop_mm'],*leg['home_deg']]
        lines.append('  {'+', '.join(f'{v:.6f}f' for v in vals)+'},')
    delta=np.array(layout['front_cad_mm'])-np.array(layout['down_cad_mm'])
    front_z=geometry['sensor_xyz_m']['front'][2]*1000
    (ROOT/'controller/include/Geometry.h').write_text('\n'.join(lines+['};',f'static constexpr float PREVIEW_X_MM={delta[0]:.5f}f, PREVIEW_Z_MM={delta[2]:.5f}f;',f'static constexpr float FRONT_BODY_Z_MM={front_z:.5f}f;','']))
    for l in legs:print(l)
if __name__=='__main__':
    if len(sys.argv)>1:derive(read(Path(sys.argv[1])))
    else:
        with tempfile.TemporaryDirectory() as temp:
            subprocess.run(['node',str(ROOT/'lab/import-step.cjs'),temp],check=True);derive(read(Path(temp)))
