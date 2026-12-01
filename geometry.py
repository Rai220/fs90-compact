from pathlib import Path
import json
import numpy as np
import manifold3d as mf
import trimesh
from shapely.geometry import Point, Polygon, box
from shapely.ops import unary_union
from shapely.geometry.polygon import orient

def disk(x,y,r):
    return Point(x,y).buffer(r,quad_segs=12)

def hull(*items):
    return unary_union(items).convex_hull

def plate(poly,z0,z1):
    p=orient(poly,sign=1)
    rings=[np.asarray(r.coords)[:-1] for r in [p.exterior,*p.interiors]]
    return mf.CrossSection(rings).extrude(z1-z0).translate((0,0,z0))

def block(x0,x1,y0,y1,z0,z1):
    return mf.Manifold.cube((x1-x0,y1-y0,z1-z0)).translate((x0,y0,z0))

def add(*items):
    return mf.Manifold.batch_boolean(items,mf.OpType.Add)

def mx(m, axes, origin=(0,0,0)):
    return m.transform(np.column_stack([np.transpose(axes),origin]).astype(float))

def mesh(solid):
    assert solid.status()==mf.Error.NoError
    raw=solid.to_mesh()
    m=trimesh.Trimesh(np.asarray(raw.vert_properties)[:,:3],np.asarray(raw.tri_verts),process=True)
    m.update_faces(m.nondegenerate_faces(height=1e-7))
    m.remove_unreferenced_vertices()
    return m

