"""Hip-to-knee jumper carried on the same rigid thigh. Dimensions in the local thigh frame, mm."""
import numpy as np
import trimesh
from shapely.geometry import box, Point
from shapely.ops import unary_union

from service_deck import mesh, plate
from thigh import BASE, TOP, END, face_frame

WIRE_COLOR = [48, 151, 170]
PLUG_COLOR = [220, 228, 214]
TIE_COLOR = [56, 62, 62]
WIRE_RADIUS = 3.0
RAIL_X = 55.35
# Distances to the Bezier control points at the two plug exits.
PROFILES = {'short': (19.29, 16.8), 'standard': (33.27, 16.8)}
PORT_OFFSETS = [4.3, -4.3]


def exit_point(end, offset):
    near, far, seat, sign = end
    u = np.subtract(far, near)
    u /= np.linalg.norm(u)
    v = np.array([-u[1], u[0]])
    return np.r_[near + 5.7*u + offset*v, seat + sign*9.0]


def plug(end, offset):
    # Outer occupied envelope above the housing. Contacts inside the receptacle are excluded.
    place, _ = face_frame(end)
    seat, sign = end[2:]
    outline = place(box(3.1, offset-4., 8.3, offset+4.))
    return mesh(plate(outline, min(seat + sign*.1, seat + sign*9.), 8.9))


def centerline(profile='standard', resolution=64):
    u = np.linspace(0., 1., resolution+1)[:, None]
    def half(end, offset, lift):
        sign = end[3]
        normal = np.array([0., 0., sign])
        start = exit_point(end, offset)
        stop = np.array([RAIL_X, 12., sign*16.])
        return ((1-u)**3*start + 3*u*(1-u)**2*(start + lift*normal)
                + 3*u**2*(1-u)*(stop + 20.*normal) + u**3*stop)
    a, b = [half(end, offset, lift) for end, offset, lift in zip(END, PORT_OFFSETS, PROFILES[profile])]
    center = np.linspace(a[-1], b[-1], resolution+1)
    center[:, 1] -= (12. - 7.20)*(1 + np.cos(np.pi*center[:, 2]/16.))/2
    return np.vstack([a, center[1:-1], b[::-1]])


def jacket(points, radius=WIRE_RADIUS, sides=24):
    # Parallel transport avoids twisting the tube when it turns across the bridge.
    diff = np.diff(points, axis=0)
    diff /= np.linalg.norm(diff, axis=1)[:, None]
    tangent = np.vstack([diff[0], diff[:-1] + diff[1:], diff[-1]])
    tangent /= np.linalg.norm(tangent, axis=1)[:, None]
    radial = np.eye(3)[np.argmin(abs(tangent[0]))].copy()
    theta = 2*np.pi*np.arange(sides)/sides
    vertices = []
    for point, direction in zip(points, tangent):
        radial -= direction*(radial @ direction)
        radial /= np.linalg.norm(radial)
        vertices.extend(point + radius*(np.cos(theta)[:, None]*radial
                        + np.sin(theta)[:, None]*np.cross(direction, radial)))
    faces = []
    for j in range(len(points)-1):
        for i in range(sides):
            a, b = j*sides+i, j*sides+(i+1)%sides
            faces.extend([[a,b,a+sides], [b,b+sides,a+sides]])
    last = (len(points)-1)*sides
    for i in range(1,sides-1):
        faces.extend([[0,i+1,i], [last,last+i,last+i+1]])
    result = trimesh.Trimesh(vertices, faces)
    assert result.is_volume
    return result


def strap():
    # Feed the 2.5 mm tail through the existing bridge opening. Latch faces knee at bottom.
    inner = unary_union([box(53.8, BASE, 57., TOP),
                         Point(RAIL_X, 7.20).buffer(3.05)]).convex_hull
    strap_band = plate(inner.buffer(.85).difference(inner), -1.25, 2.5)
    head = plate(box(57.3, BASE+.5, 61.5, BASE+6.), -2.4, 4.8)
    return mesh(strap_band + head)


def components(profile='standard'):
    ends = [plug(e, s) for e, s in zip(END, PORT_OFFSETS)]
    ends.append(plug(END[0], -PORT_OFFSETS[0]))  # feed from shoulder, next to jumper
    return [('knee wire', jacket(centerline(profile)), WIRE_COLOR),
            ('plugs', trimesh.util.concatenate(ends), PLUG_COLOR),
            ('jumper tie', strap(), TIE_COLOR)]
