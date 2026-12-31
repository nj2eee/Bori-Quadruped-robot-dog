"""Run in Blender with the supplied scene open. Write packed triangle data beside this script."""
import bpy, numpy as np
from pathlib import Path
graph=bpy.context.evaluated_depsgraph_get()
chunks=[]
for source in bpy.context.scene.objects:
    if source.type not in ('MESH','CURVE','FONT') or source.hide_render or source.name=='Plane':continue
    obj=source.evaluated_get(graph)
    mesh=obj.to_mesh()
    mesh.calc_loop_triangles()
    count=len(mesh.loop_triangles)
    if not count:
        obj.to_mesh_clear()
        continue
    def field(items,name,dtype,n):
        a=np.empty(len(items)*n,dtype=dtype)
        items.foreach_get(name,a)
        return a.reshape((-1,n))
    loops=field(mesh.loop_triangles,'loops',np.int32,3).flatten()
    verts=field(mesh.loops,'vertex_index',np.int32,1).flatten()[loops]
    coords=field(mesh.vertices,'co',np.float32,3)[verts]
    normals=field(mesh.corner_normals,'vector',np.float32,3)[loops]
    transform=np.array(obj.matrix_world)
    coords=coords@transform[:3,:3].T+transform[:3,3]
    normals=normals@np.linalg.inv(transform[:3,:3])
    normals/=np.maximum(1e-8,np.linalg.norm(normals,axis=1,keepdims=True))
    palette=[]
    for mat in mesh.materials:
        rgb=[.12,.13,.14]
        if mat and mat.node_tree:
            for node in mat.node_tree.nodes:
                if node.type=='BSDF_PRINCIPLED':rgb=list(node.inputs[0].default_value[:3])
        palette.append(rgb)
    ids=field(mesh.loop_triangles,'material_index',np.int32,1).flatten()
    colors=np.repeat(np.array(palette or [[.12,.13,.14]])[ids],3,axis=0)
    chunks.append((coords,normals,colors))
    obj.to_mesh_clear()
xyz,norm,col=[np.concatenate(v) for v in zip(*chunks)]
print('Bounds',xyz.min(0),xyz.max(0),'faces',len(xyz)//3)
xyz-=(xyz.max(0)+xyz.min(0))*.5
xyz/=np.max(abs(xyz))
packed=np.empty((len(xyz),12),np.uint8)
packed[:,:6]=np.rint(xyz*32767).astype('<i2').view(np.uint8)
packed[:,6:9]=np.rint(norm*127).astype('i1').view(np.uint8)
packed[:,9:]=np.rint(np.clip(col,0,1)**(1/2.2)*255)
vertices, indices=np.unique(packed.view('V12').ravel(),return_inverse=True)
with Path(__file__).with_name('bori.mesh').open('wb') as out:
    np.array([len(vertices)],'<u4').tofile(out)
    vertices.tofile(out)
    indices.astype('<u4').tofile(out)
print('vertices',len(vertices))
