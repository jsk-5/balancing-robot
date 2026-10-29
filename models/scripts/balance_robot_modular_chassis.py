"""Build five modular chassis parts and a two-piece joint coupon from the source.

Blender --background --python models/scripts/balance_robot_modular_chassis.py
All dimensions are mm. The one-piece source remains unchanged.
"""
from pathlib import Path
import math
import struct
import json
import bpy
import bmesh
from mathutils import Vector, Matrix

ROOT = Path(__file__).resolve().parents[2]
OUTER_X = 80.5
INNER_X = 77.5
TAB_Y = (-19.0, 19.0)
TAB_WIDTH = 6.0
TAB_HEIGHT = 3.0
TAB_DEPTH = 2.0
TAB_CLEARANCE = .2  # per mating face, not total
BOLT_DIAMETER = 4.1
NUT_AF = 7.0
NUT_THICKNESS = 3.2
NUT_X = 64.0
HEAD_DIAMETER = 7.4  # 7 mm cylindrical head plus 0.2 mm radial clearance
HEAD_DEPTH = 4.2  # 4 mm head recessed by 0.2 mm
SHANK_LENGTH = 16.0
PANEL_BOSS_INNER_X = 73.5
PARTS = [('base', 0.0, 6.0, 1), ('middle', 72.5, 5.0, 1), ('top', 150.0, 5.0, -1)]


def mesh_object(name, vertices, faces):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(vertices, [], faces)
    bm = bmesh.new(); bm.from_mesh(mesh)
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    bm.to_mesh(mesh); bm.free()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.scene.collection.objects.link(obj)
    return obj


def box(name, bounds):
    low, high = bounds
    bpy.ops.mesh.primitive_cube_add(size=1, location=tuple((a+b)/2 for a,b in zip(low,high)))
    obj = bpy.context.object; obj.name = name
    obj.dimensions = tuple(b-a for a,b in zip(low,high))
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    return obj


def boolean(target, operand, operation='DIFFERENCE'):
    bpy.context.view_layer.objects.active = target
    modifier = target.modifiers.new(operation, 'BOOLEAN')
    modifier.operation = operation; modifier.solver = 'EXACT'; modifier.object = operand
    bpy.ops.object.modifier_apply(modifier=modifier.name)
    bpy.data.objects.remove(operand, do_unlink=True)


def copy_mesh(source, name):
    obj = bpy.data.objects.new(name, source.data.copy())
    bpy.context.scene.collection.objects.link(obj)
    obj.matrix_world = source.matrix_world.copy()
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)
    # Source meshes are converted to world coordinates explicitly.
    obj.data.transform(obj.matrix_world)
    obj.matrix_world.identity()
    return obj


def x_prism(name, sign, sections):
    vertices = [(sign*x, y, z) for x, ring in sections for y,z in ring]
    n = len(sections[0][1]); count = len(sections)
    faces = [tuple(reversed(range(n))), tuple(range((count-1)*n, count*n))]
    for k in range(count-1):
        faces += [(k*n+i,k*n+(i+1)%n,(k+1)*n+(i+1)%n,(k+1)*n+i) for i in range(n)]
    return mesh_object(name, vertices, faces)


def x_cylinder(name, sign, x0, x1, y, z, r0, r1=None, segments=64):
    if r1 is None: r1 = r0
    sections = [(x, [(y+r*math.cos(i*math.tau/segments), z+r*math.sin(i*math.tau/segments))
                     for i in range(segments)]) for x,r in ((x0,r0),(x1,r1))]
    return x_prism(name, sign, sections)


def signed_box(name, sign, xmin, xmax, ymin, ymax, zmin, zmax):
    a,b = sorted((sign*xmin,sign*xmax))
    return box(name, ((a,ymin,zmin),(b,ymax,zmax)))


def tab(sign, y, z):
    sections = []
    for x,w,h in ((INNER_X-.2,TAB_WIDTH,TAB_HEIGHT),
                  (INNER_X+TAB_DEPTH-.3,TAB_WIDTH,TAB_HEIGHT),
                  (INNER_X+TAB_DEPTH,TAB_WIDTH-.6,TAB_HEIGHT-.6)):
        sections.append((x,[(y-w/2,z-h/2),(y+w/2,z-h/2),(y+w/2,z+h/2),(y-w/2,z+h/2)]))
    return x_prism('Locating tab with lead-in',sign,sections)


def plate_joint(plate, sign, outer_z, thickness, direction):
    bolt_z = outer_z + direction*5
    tab_z = outer_z + direction*TAB_HEIGHT/2
    low,high = sorted((outer_z,outer_z+direction*11))
    boolean(plate,signed_box('Nut boss',sign,58,INNER_X,-6,6,low,high),'UNION')
    for y in TAB_Y:
        boolean(plate,tab(sign,y,tab_z),'UNION')
    boolean(plate,x_cylinder('M4 bolt bore',sign,57.5,81,0,bolt_z,BOLT_DIAMETER/2))
    radius = NUT_AF/math.sqrt(3)
    ring = [(radius*math.cos(math.pi/6+i*math.tau/6),
             bolt_z+radius*math.sin(math.pi/6+i*math.tau/6)) for i in range(6)]
    boolean(plate,x_prism('Hex nut seat',sign,[(NUT_X-NUT_THICKNESS/2,ring),(NUT_X+NUT_THICKNESS/2,ring)]))
    lo,hi = sorted((bolt_z, outer_z+direction*12))
    # Relief accepts the reinforced side panel; surrounding plate edges still seat at X=77.5.
    boolean(plate,signed_box('Counterbore boss clearance',sign,73.3,81,-6.2,6.2,low-.2,high+.2))
    boolean(plate,signed_box('Open nut loading channel',sign,NUT_X-NUT_THICKNESS/2,
                            NUT_X+NUT_THICKNESS/2,-NUT_AF/2,NUT_AF/2,lo,hi))


def panel_joint(panel, sign, outer_z, thickness, direction):
    bolt_z = outer_z + direction*5
    tab_z = outer_z + direction*TAB_HEIGHT/2
    lo,hi=sorted((outer_z,outer_z+direction*11))
    boolean(panel,signed_box('Counterbore reinforcement',sign,PANEL_BOSS_INNER_X,OUTER_X,-6,6,lo,hi),'UNION')
    for y in TAB_Y:
        boolean(panel,signed_box('Tab socket',sign,INNER_X-.01,INNER_X+TAB_DEPTH+TAB_CLEARANCE,
                                 y-TAB_WIDTH/2-TAB_CLEARANCE,y+TAB_WIDTH/2+TAB_CLEARANCE,
                                 tab_z-TAB_HEIGHT/2-TAB_CLEARANCE,tab_z+TAB_HEIGHT/2+TAB_CLEARANCE))
    boolean(panel,x_cylinder('Panel M4 bore',sign,73,81,0,bolt_z,BOLT_DIAMETER/2))
    boolean(panel,x_cylinder('Cylindrical head counterbore',sign,OUTER_X-HEAD_DEPTH,OUTER_X+.1,
                             0,bolt_z,HEAD_DIAMETER/2))


def battery_slot(x,y):
    ring=[]
    for cx,start in ((x+2.5,-math.pi/2),(x-2.5,math.pi/2)):
        ring.extend((cx+1.5*math.cos(start+i*math.pi/24),
                     y+1.5*math.sin(start+i*math.pi/24)) for i in range(25))
    n=len(ring)
    vertices=[(a,b,z) for z in (144,151) for a,b in ring]
    faces=[tuple(reversed(range(n))),tuple(range(n,2*n))]
    faces += [(i,(i+1)%n,(i+1)%n+n,i+n) for i in range(n)]
    return mesh_object('Battery tie slot 8x3 mm',vertices,faces)


def validate(obj):
    bm=bmesh.new(); bm.from_mesh(obj.data)
    assert all(e.is_manifold for e in bm.edges), f'{obj.name}: non-manifold edges'
    assert all(v.link_faces for v in bm.verts), f'{obj.name}: loose vertices'
    assert all(f.calc_area()>1e-9 for f in bm.faces), f'{obj.name}: zero-area faces'
    volume=bm.calc_volume(signed=True)
    assert volume>0, f'{obj.name}: reversed normals'
    remaining=set(bm.verts); components=0
    while remaining:
        stack=[remaining.pop()]; components+=1
        while stack:
            v=stack.pop()
            for e in v.link_edges:
                other=e.other_vert(v)
                if other in remaining:
                    remaining.remove(other);stack.append(other)
    assert components==1, f'{obj.name}: {components} disconnected shells'
    bm.free()
    print(obj.name, 'closed connected mesh; volume',round(volume,3))
    return volume


def overlap_volume(a, b):
    check=copy_mesh(a,'Temporary overlap check')
    cutter=copy_mesh(b,'Temporary clearance envelope')
    boolean(check,cutter,'INTERSECT')
    bm=bmesh.new();bm.from_mesh(check.data)
    volume=abs(bm.calc_volume());bm.free()
    bpy.data.objects.remove(check,do_unlink=True)
    return volume


def verify_features(parts):
    from mathutils.bvhtree import BVHTree
    bm=bmesh.new();bm.from_mesh(parts['middle'].data)
    tree=BVHTree.FromBMesh(bm)
    for cx in (-43,11):
        for x in (cx-22.9,cx+22.9):
            for y in (-32.9,32.9):
                hit=tree.ray_cast(Vector((x,y,95)),Vector((0,0,-1)),30)[0]
                assert hit is not None and abs(hit.z-87.5)<.01, 'Perfboard pin changed'
    for x in (42.5,67.5):
        for y in (-25.5,25.5):
            hit=tree.ray_cast(Vector((x,y,95)),Vector((0,0,-1)),30)[0]
            assert hit is not None and abs(hit.z-84.5)<.01, 'Converter pad changed'
    for x in (38.5,71.5):
        for y in (-15,15):
            assert tree.ray_cast(Vector((x,y,79)),Vector((0,0,-1)),7)[0] is None, 'Blocked tie slot'
    bm.free()
    for name,outer,thickness,direction in PARTS:
        z=outer+direction*5
        for sign,side in ((-1,'left_side'),(1,'right_side')):
            # Clearance envelopes, not detailed threaded hardware models.
            seat=OUTER_X-HEAD_DEPTH
            screw=x_cylinder('M4x16 shank',sign,seat-SHANK_LENGTH,seat+.01,0,z,2)
            boolean(screw,x_cylinder('7x4 cylindrical head',sign,seat,seat+4,0,z,3.5),'UNION')
            radius=6.98/math.sqrt(3)
            ring=[(radius*math.cos(math.pi/6+i*math.tau/6),
                   z+radius*math.sin(math.pi/6+i*math.tau/6)) for i in range(6)]
            nut=x_prism('Nut envelope',sign,[(NUT_X-1.59,ring),(NUT_X+1.59,ring)])
            for hardware in (screw,nut):
                for target in (parts[name],parts[side]):
                    assert overlap_volume(target,hardware)<.001, 'Hardware interference'
                bpy.data.objects.remove(hardware,do_unlink=True)
    bm=bmesh.new();bm.from_mesh(parts['top'].data)
    tree=BVHTree.FromBMesh(bm)
    for x in (-40,40):
        for y in (-25.5,25.5):
            assert tree.ray_cast(Vector((x,y,151)),Vector((0,0,-1)),7)[0] is None, 'Blocked battery slot'
    # Sample the complete rectangular battery contact footprint, including its perimeter.
    for x in range(-70,71,5):
        for y in (-22.5,-15,0,15,22.5):
            hit=tree.ray_cast(Vector((x,y,151)),Vector((0,0,-1)),2)[0]
            assert hit is not None and abs(hit.z-150)<.01, 'Battery extends beyond top plate'
    bm.free()
    print('Circuit mounts preserved; six hardware paths clear; battery footprint and four tie slots checked.')


def print_matrix(obj, kind):
    rotation = Matrix.Identity(4)
    if kind=='left_side': rotation=Matrix.Rotation(-math.pi/2,4,'Y')
    if kind=='right_side' or kind=='joint_test_panel': rotation=Matrix.Rotation(math.pi/2,4,'Y')
    if kind=='top': rotation=Matrix.Rotation(math.pi,4,'X')
    points=[rotation @ v.co for v in obj.data.vertices]
    minima=[min(p[i] for p in points) for i in range(3)]
    maxima=[max(p[i] for p in points) for i in range(3)]
    shift=Matrix.Translation((-(minima[0]+maxima[0])/2,-(minima[1]+maxima[1])/2,-minima[2]))
    return shift@rotation, [round(maxima[i]-minima[i],3) for i in range(3)]


def stl(obj,path,matrix):
    obj.data.calc_loop_triangles()
    with path.open('wb') as output:
        output.write(b'Modular balancing robot; millimetres; supplied print orientation'.ljust(80,b'\0'))
        output.write(struct.pack('<I',len(obj.data.loop_triangles)))
        for tri in obj.data.loop_triangles:
            points=[matrix@obj.data.vertices[i].co for i in tri.vertices]
            normal=(points[1]-points[0]).cross(points[2]-points[0]).normalized()
            output.write(struct.pack('<12fH',*normal,*(v for p in points for v in p),0))


def setup_scene(scene):
    scene.unit_settings.system='METRIC';scene.unit_settings.scale_length=.001
    scene.unit_settings.length_unit='MILLIMETERS'
    scene.render.engine='BLENDER_WORKBENCH'
    scene.display.shading.light='STUDIO';scene.display.shading.color_type='MATERIAL'
    scene.display.shading.show_shadows=False;scene.display.shading.show_cavity=True
    scene.world=bpy.data.worlds.new(scene.name+' background');scene.world.color=(.12,.12,.12)
    scene.render.resolution_x=1400;scene.render.resolution_y=1000;scene.render.resolution_percentage=100


def render(scene, path, position, target, scale):
    bpy.context.window.scene=scene
    camera=bpy.data.objects.new('Preview camera',bpy.data.cameras.new('Preview camera'))
    scene.collection.objects.link(camera)
    camera.location=position
    camera.rotation_euler=(Vector(target)-camera.location).to_track_quat('-Z','Y').to_euler()
    camera.data.type='ORTHO';camera.data.ortho_scale=scale;scene.camera=camera
    scene.render.filepath=str(path)
    bpy.ops.render.render(write_still=True)


def main():
    scene=bpy.data.scenes.new('Modular chassis - assembled')
    bpy.context.window.scene=scene
    source_path=ROOT/'models/blender/balance_robot_chassis.blend'
    if bpy.data.filepath == str(source_path):
        original=next(o for o in bpy.data.objects if o.name.startswith('ONE PIECE'))
        source=copy_mesh(original,'Temporary source copy')
    else:
        with bpy.data.libraries.load(str(source_path),link=False) as (src,dst):
            dst.objects=[n for n in src.objects if n.startswith('ONE PIECE')]
        source=dst.objects[0];scene.collection.objects.link(source)
    parts={}
    for sign,name in ((-1,'left_side'),(1,'right_side')):
        obj=copy_mesh(source,name)
        boolean(obj,signed_box('Side partition',sign,70.5,81,-36,36,-1,151),'INTERSECT')
        boolean(obj,signed_box('Clear central plates',sign,0,77.5,-24,24,-1,151))
        for _,outer,thickness,direction in PARTS:
            panel_joint(obj,sign,outer,thickness,direction)
        parts[name]=obj
    for name,outer,thickness,direction in PARTS:
        low,high=sorted((outer,outer+direction*thickness))
        if name=='middle':high=87.51  # Preserve perfboard pins and converter supports.
        obj=copy_mesh(source,name)
        boolean(obj,box('Plate partition',((-77.5,-36,low),(77.5,36,high))),'INTERSECT')
        for sign in (-1,1):
            for y0,y1 in ((-36,-23.8),(23.8,36)):
                boolean(obj,signed_box('Pillar clearance',sign,70.3,81,y0,y1,-1,151))
            plate_joint(obj,sign,outer,thickness,direction)
        if name=='top':
            for x in (-40,40):
                for y in (-25.5,25.5):
                    boolean(obj,battery_slot(x,y))
            obj['battery_mm']='140 x 45 x 20, centred on top; two ties at X=-40,+40'
        parts[name]=obj
    bpy.data.objects.remove(source,do_unlink=True)
    colors={'left_side':(.12,.34,.5,1),'right_side':(.12,.34,.5,1),
            'base':(.25,.5,.62,1),'middle':(.18,.63,.46,1),'top':(.65,.4,.18,1)}
    report={}
    for name,obj in parts.items():
        mat=bpy.data.materials.new(name+' plastic');mat.diffuse_color=colors[name]
        obj.data.materials.clear();obj.data.materials.append(mat)
        volume=validate(obj)
        matrix,size=print_matrix(obj,name)
        stl(obj,ROOT/f'models/stl/balance_robot_modular_{name}.stl',matrix)
        report[name]={'print_size_mm':size,'volume_mm3':round(volume,3)}
        obj['part']=name;obj['print_size_mm']=size
    # Geometric fit: positive intersection volume must be zero for every pair.
    names=list(parts)
    for i,a in enumerate(names):
        for b in names[i+1:]:
            check=copy_mesh(parts[a],'Temporary interference check')
            cutter=copy_mesh(parts[b],'Temporary mate')
            boolean(check,cutter,'INTERSECT')
            bm=bmesh.new();bm.from_mesh(check.data)
            overlap=abs(bm.calc_volume());bm.free()
            bpy.data.objects.remove(check,do_unlink=True)
            assert overlap<.001, f'{a}/{b}: overlap {overlap} mm3'
    verify_features(parts)
    setup_scene(scene)
    render(scene,ROOT/'models/blender/balance_robot_modular_assembled.png',(240,-340,220),(0,0,75),245)
    # The fit test duplicates the same joint functions, tab pair and print orientations.
    fit=bpy.data.scenes.new('Joint fit test - print layout');bpy.context.window.scene=fit
    coupon_panel=box('joint_test_panel',((77.5,-26,68),(80.5,26,88)))
    panel_joint(coupon_panel,1,72.5,5,1)
    coupon_plate=box('joint_test_plate',((55.5,-24,72.5),(77.5,24,77.5)))
    plate_joint(coupon_plate,1,72.5,5,1)
    for name,obj in (('joint_test_panel',coupon_panel),('joint_test_plate',coupon_plate)):
        validate(obj)
        matrix,size=print_matrix(obj,name)
        stl(obj,ROOT/f'models/stl/balance_robot_{name}.stl',matrix)
        obj.data.transform(matrix)
        obj.location=(-19 if name=='joint_test_panel' else 19,0,0)
        mat=bpy.data.materials.new(name);mat.diffuse_color=(.2,.55,.65,1)
        obj.data.materials.append(mat)
        report[name]={'print_size_mm':size}
    bpy.context.view_layer.update()
    vertices=[];faces=[]
    for obj in (coupon_panel,coupon_plate):
        offset=len(vertices)
        vertices.extend(tuple(obj.matrix_world@v.co) for v in obj.data.vertices)
        faces.extend(tuple(offset+i for i in f.vertices) for f in obj.data.polygons)
    combined=mesh_object('Two separate fit-test pieces',vertices,faces)
    stl(combined,ROOT/'models/stl/balance_robot_joint_fit_test.stl',Matrix.Identity(4))
    bpy.data.objects.remove(combined,do_unlink=True)
    setup_scene(fit)
    render(fit,ROOT/'models/blender/balance_robot_joint_fit_test_preview.png',(90,-100,110),(0,0,4),120)
    # Save an assembled scene plus exploded and print-oriented scenes in one editable file.
    exploded=bpy.data.scenes.new('Modular chassis - exploded');bpy.context.window.scene=exploded
    for name,obj in parts.items():
        copy=copy_mesh(obj,name+' exploded')
        if name=='left_side':copy.location.x=-30
        if name=='right_side':copy.location.x=30
        if name=='base':copy.location.z=-20
        if name=='top':copy.location.z=25
    setup_scene(exploded)
    render(exploded,ROOT/'models/blender/balance_robot_modular_exploded.png',(280,-380,255),(0,0,75),365)
    print_scene=bpy.data.scenes.new('Modular chassis - print orientations');bpy.context.window.scene=print_scene
    offsets={'left_side':(-90,-85),'right_side':(90,-85),'base':(-90,10),'middle':(90,10),'top':(0,105)}
    for name,obj in parts.items():
        copy=copy_mesh(obj,name+' print')
        matrix,_=print_matrix(obj,name);copy.data.transform(matrix)
        copy.location=(*offsets[name],0)
    setup_scene(print_scene)
    render(print_scene,ROOT/'models/blender/balance_robot_modular_print_layout.png',(240,-340,450),(0,10,0),490)
    bpy.context.window.scene=scene
    bpy.data.libraries.write(str(ROOT/'models/blender/balance_robot_modular_chassis.blend'),
                             {scene,exploded,print_scene,fit},fake_user=True)
    bpy.data.libraries.write(str(ROOT/'models/blender/balance_robot_joint_fit_test.blend'),{fit},fake_user=True)
    print('All five parts are manifold; all assembled pair intersections have zero volume.')
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
