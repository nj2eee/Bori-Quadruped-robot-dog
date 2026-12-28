import bpy,json,sys
data={}
for o in bpy.data.objects:
 if o.type!='MESH':continue
 v=[list(o.matrix_world @ p.co) for p in o.data.vertices]
 if not v: continue
 print(o.name,[(round(min(a),3),round(max(a),3)) for a in zip(*v)])
 o.data.calc_loop_triangles()
 data[o.name]=(v,[list(f.vertices) for f in o.data.loop_triangles])
json.dump(data,open(sys.argv[-1],'w'))
