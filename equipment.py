"""Installed nominal envelopes. Positive X is the nose. Units: mm."""
from functools import lru_cache
from robodog import *
def tube(pts,r):
    spheres=[mf.Manifold.sphere(r,12).translate(tuple(p)) for p in pts]
    return add(*[add(a,b).hull() for a,b in zip(spheres,spheres[1:])])
def cyl(x,y,r,z0,z1):return plate(disk(x,y,r),z0,z1)
def fastener(x,y,head,seat,tip):
    return add(cyl(x,y,1.85,head,head+1.45),cyl(x,y,.98,seat,head),cyl(x,y,PILOT/2,tip,seat))
def leg_lead(a,s,deg=-20):
    rad=np.array([np.sin(np.radians(a*deg)),0,-np.cos(np.radians(a*deg))])
    h=np.array([a*HIP_X,s*(HIP_Y+HORN_FACE+FLOOR),HIP_Z])
    def point(d,side):return tuple(h+rad*d+[0,-s*side,0])
    return tube([point(26,13),point(21,10),point(17,6),point(10,6),(a*30,s*32,12),
                 (a*19,s*27,16),(a*14,s*25,13),(a*15,s*21,8.5)],1.25)

@lru_cache(None)
def equipment():
    q={}
    q['power_pack']=block(-8.5,8.5,-22.5,22.5,3.3,15.3)
    q['pack_pad']=block(-8.4,8.4,-21,21,2.4,3.3)
    for y in [-12,12]:
        q['pack_band_'+str(y)]=add(block(-11.05,11.05,y-3,y+3,-.7,0),
          block(-11.05,-10.35,y-3,y+3,-.6,15.9),block(10.35,11.05,y-3,y+3,-.6,15.9),
          block(-11.05,11.05,y-3,y+3,15.3,16))
    q['carrier_pcb']=plate(box(-35,-25,35,25).buffer(-1).buffer(1),BOARD_Z,BOARD_Z+1.6)
    for x,y in POSTS:
        q['carrier_pcb']-=cyl(x,y,1.2,BOARD_Z-.2,BOARD_Z+2)
    q['carrier_screws']=add(*[fastener(x,y,BOARD_Z+1.6,BOARD_Z,BOARD_Z-4.4) for x,y in POSTS])
    # Perfboard sockets on 2.54 mm grid. USB end at the back, antenna at front.
    top=BOARD_Z+1.6; esp=top+10.5
    q['esp_sockets']=add(*[block(-24.1,24.1,y-1.25,y+1.25,top,esp) for y in [-22.86,2.54]])
    q['esp_pcb']=block(-24.13,24.13,-24.13,3.81,esp,esp+1.6)
    q['esp_antenna']=block(23.8,30.2,-19.4,-.9,esp,esp+2.5)
    q['esp_shield']=block(-1.5,18,-19,-1,esp+1.6,esp+5.0)
    q['esp_usb']=block(-25.5,-18,-14.2,-6.1,esp+1.6,esp+4.8)
    q['regulator']=block(16,33.8,5.4,25.7,top+2,top+10.8)
    q['imu_pcb']=block(-32,-12,6.4,22.4,top+2,top+5.8)
    for i in range(8):
        x=(i-3)*2.54
        q['plug_'+str(i)]=block(x-1.2,x+1.2,6.35,16.51,top,top+12)
    for a in [-1,1]:
        x=a*48.7;y=a*3.8
        bounds=sorted([a*33.4,a*51.2])
        plate_tof=block(*bounds,-6.35,6.35,-2.1,-1.08)-cyl(x,y,1.1,-3,0)
        q['range_pcb_'+str(a)]=plate_tof
        q['range_optic_'+str(a)]=block(a*43-1.7,a*43+1.7,-1.4,1.4,-3.3,-2.1)
        q['range_pad_'+str(a)]=block(a*38.4-2,a*38.4+2,2.2,4.4,-1.08,0)
        spacer=cyl(x,y,2.1,-1.08,0)-cyl(x,y,1.05,-2,1)
        q['range_spacer_'+str(a)]=spacer
        q['range_screw_'+str(a)]=add(cyl(x,y,1.85,-3.55,-2.10),cyl(x,y,.98,-2.1,0),cyl(x,y,PILOT/2,0,3.9))
    return q
