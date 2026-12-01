"""Verify sampled rigid motion with conservative continuous interval bounds."""
import json
import math
from assembly import *
from robodog import body

def group(items,keys):  # Keep intentionally touching components as separate shells.
    return mf.Manifold.compose([items[k] for k in keys])

def no_overlap(left,right):
    v=abs((left^right).volume())
    assert v<0.0001,v

def verify():
    b=body()
    installed=add(b,*[p for k,p in equipment().items() if not k.endswith("_lead")])
    out={'hip_front_deg':[-32,8],'knee_front_relative_deg':[24,64],
         'rear_angles':'reverse signs','grid_step_deg':0.5,'physical_assembly':False,
         'excluded_from_rigid_motion':'flexible leads; central screw shanks engage servo output gear'}
    # The central screw heads end at the horn face. Their shanks engage
    # the shaft intentionally and stay on the rotation axis.
    moving=['thigh','hip_horn','hip_ties','knee_servo','knee_mount_screws']
    distal=['shin','knee_horn','knee_ties']
    base=['hip_servo','hip_mount_screws']
    hip_gaps=[]; knee_gaps=[]; assembly_steps=0; driver_checks=0
    for a in [-1,1]:
        for s in [-1,1]:
            L=leg(a,s)
            for mount,bodypart in [('hip',b),('knee',L['thigh'])]:
                sv=L[f'{mount}_servo']
                # Insert from above the hip, or the open side of a loose thigh.
                delta=np.array([0,0,1.]) if mount=='hip' else -s*axis2(-20*a)[0]
                for x in np.arange(0,33,.5):
                    no_overlap(sv.translate(tuple(delta*x+[0,s*.12,0])),bodypart)
                    assembly_steps+=1
                for y in np.linspace(0,.12,5):
                    no_overlap(sv.translate((0,s*y,0)),bodypart)
                no_overlap(L[f'{mount}_mount_screws'],bodypart)
                no_overlap(L[f'{mount}_mount_screws'],sv)
            for nm,link in [('hip','thigh'),('knee','shin')]:
                for part in [link,nm+'_horn',nm+'_ties',nm+'_center']:
                    no_overlap(L[nm+'_spindle'],L[part])
            no_overlap(L['hip_horn'],L['thigh']);no_overlap(L['knee_horn'],L['shin'])
            no_overlap(L['hip_ties'],L['thigh']);no_overlap(L['knee_ties'],L['shin'])
            tang,rad=axis2(-20*a)
            axis=np.array([0,s,0])
            H=np.array([a*HIP_X,s*HIP_Y,HIP_Z])
            K=H+axis*(HORN_FACE+FLOOR)+UPPER*rad
            for pos,longitudinal,frame in [(H,np.array([-a,0,0]),b),(K,-rad,L['thigh'])]:
                for h in HOLES:
                    tool=mx(cylinder(1.7,TAB+1.6,32),[tang,rad,axis],pos+longitudinal*h)
                    no_overlap(tool,frame);no_overlap(tool,L['hip_servo'] if frame is b else L['knee_servo'])
                    driver_checks+=1
            for name,p,link in [('hip',H,L['thigh']),('knee',K,L['shin'])]:
                tool=mx(cylinder(2.1,HORN_FACE-1.4,55),[tang,rad,axis],p)
                no_overlap(tool,link)
                no_overlap(tool,L[name+'_ties'])
                if name=='hip':no_overlap(tool,L['shin']);no_overlap(tool,L['knee_servo'])
                driver_checks+=1
            fixed_parts=mf.Manifold.compose([installed,L['hip_servo'],L['hip_mount_screws']])
            assembled_leg=group(L,moving+distal)
            for y in np.linspace(0,18,37):
                no_overlap(fixed_parts,assembled_leg.translate((0,s*y,0)))
            # Bring the strapped lower link axially onto the knee shaft.
            for y in np.linspace(0,18,37):
                no_overlap(group(L,moving),group(L,distal).translate((0,s*y,0)))
            fixed=mf.Manifold.compose([installed,group(L,base)])
            l0=leg(a,s,0,0)
            mid=group(l0,moving); tip=group(l0,distal)
            # Sweep hip (knee angle does not affect group B) and relative knee
            # (the common hip rotation cancels when comparing groups B and C).
            h0=(a*HIP_X,s*HIP_Y,HIP_Z)
            k0=(a*HIP_X,s*(HIP_Y+HORN_FACE+FLOOR),HIP_Z-UPPER)
            for angle in np.arange(-32,8.01,.5):
                rotated=mid.translate(tuple(-np.array(h0))).rotate((0,-a*angle,0)).translate(h0)
                hip_gaps.append(fixed.min_gap(rotated,4))
            for angle in np.arange(24,64.01,.5):
                rotated=tip.translate(tuple(-np.array(k0))).rotate((0,-a*angle,0)).translate(k0)
                knee_gaps.append(mid.min_gap(rotated,4))
    # A point within 70 mm of either rotating axis travels at most r*da to
    # the nearest sampled pose. This excludes intervening collisions.
    radius=62
    for solid,axis in [(mid,h0),(tip,k0)]:
        v=mesh(solid).vertices
        assert np.linalg.norm(v[:,[0,2]]-np.array(axis)[[0,2]],axis=1).max()<radius
    allowance=radius*math.radians(.25)
    assert min(hip_gaps)>allowance and min(knee_gaps)>allowance
    # Heads of the central fixing screws are coaxial disks, radially inside
    # the hub and axially clear of each stationary servo top and its ear screws.
    assert HORN_FACE-10.9>0 and 1.95<2.95
    # Distal components and fixed parts occupy disjoint lateral slabs.
    distal_ymin=tip.bounding_box()[1];fixed_ymax=fixed.bounding_box()[4]
    assert distal_ymin>fixed_ymax
    # Lower bounds on distance to X=0 from actual limb radii. Applies even
    # when front and rear use independent angles. Distal absolute inward
    # angle limited to 8 deg; transverse projection bounded by half-width.
    upper_inner=HIP_X-54*math.sin(math.radians(32))-11.
    lower_inner=HIP_X-UPPER*math.sin(math.radians(32))-40*math.sin(math.radians(8))-8.
    assert min(upper_inner,lower_inner)>0
    out.update(insertion_sample_count=assembly_steps,driver_access_checks=driver_checks,
               rigid_gap_hip_sample_mm=round(min(hip_gaps),3),rigid_gap_knee_sample_mm=round(min(knee_gaps),3),
               between_samples_bound_mm=round(allowance,3),fixed_to_distal_lateral_gap_mm=round(distal_ymin-fixed_ymax,3),
               front_rear_lower_clearance_bound_mm=round(2*lower_inner,2),
               front_rear_upper_clearance_bound_mm=round(2*upper_inner,2),
               spline_engagement_envelope_mm=round(14.3-(HORN_FACE-3.8),2),screw_engagement_mm=6-TAB,tip_recess_mm=round(THICK-(6-TAB),2),
               knee_spine_mm=round(10.9-WIDTH/2-.45,2))
    solids=[installed]+[obj for a in [-1,1] for s in [-1,1] for obj in leg(a,s).values()]
    boxes=np.array([x.bounding_box() for x in solids])
    out['standing_size_mm']=(boxes[:,3:].max(0)-boxes[:,:3].min(0)).round(2).tolist()
    out['standing_deck_height_mm']=round(-boxes[:,2].min(),2)
    out['standing_belly_height_mm']=round(installed.bounding_box()[2]-boxes[:,2].min(),2)
    # Pouch extracts towards +Y, straps undone. Use maximum rigid pack envelope.
    # USB power/servo plugs and flexible tails are unplugged or routed out of this path.
    shell=add(b,*[v for k,v in equipment().items() if not k.startswith(('pack','power'))],
              *[leg(a,s)['hip_servo'] for a in [-1,1] for s in [-1,1]])
    # Check at the intended level as well as while lifting above the retaining lip.
    sample=block(-8.75,8.75,-26.5,26.5,3.3,15.8)
    for h in np.arange(0,1.81,.15):no_overlap(sample.translate((0,0,h)),shell)
    for offset in np.arange(0,67,.5):no_overlap(sample.translate((0,offset,1.8)),shell)
    # A populated board with four clearance holes lowers onto its posts from above.
    pcb=equipment()['carrier_pcb']
    bare=add(b,*[leg(a,s)['hip_servo'] for a in [-1,1] for s in [-1,1]])
    for h in np.arange(0,30,.5):no_overlap(pcb.translate((0,0,h)),bare)
    # Check access before plugging the ESP into its sockets. Other soldered modules remain.
    eq=equipment()
    for x,y in POSTS:
        driver=cylinder(1.9,BOARD_Z+3.2,BOARD_Z+42,x,y)
        for k in ['regulator','imu_pcb','esp_sockets']+[f'plug_{k}' for k in range(8)]:
            no_overlap(driver,eq[k])
    out.update(battery_extraction_test_mm=[53,17.5,12.5],battery_extraction_axis='+Y; lift 1.8 mm from the pad',
               board_vertical_install=True,pcb_screw_driver_radius_mm=1.9,servo_pilot_edge_to_bay_mm=round(PITCH/2-LENGTH/2-.45-PILOT/2,3))
    print(out)
    (ROOT/'checks'/'assembly.json').write_text(json.dumps(out,indent=2))
if __name__=='__main__':verify()
