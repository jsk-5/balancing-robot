"""Build the modular chassis with zip-tie battery mounting and an underside IMU.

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
SHELF_BOTTOM = 72.5
SHELF_TOP = 77.5
BOARD_SEATING_Z = 84.5
PERFBOARD_CENTERS_X = (-43.0, 11.0)
PERFBOARD_HOLE_SPACING = (45.8, 65.8)
M2_BORE = 2.3
M2_NUT_AF = 4.3
M2_NUT_DEPTH = 1.8
M3_BORE = 3.4
M3_NUT_AF = 5.7
M3_NUT_DEPTH = 2.6
# SparkFun SEN-13762 Eagle board: STANDOFF1/2 at (14.224, 2.794/14.986).
# Rotate the PCB so its mounting strip faces the chassis and the sensor faces front.
IMU_HOLE_SPACING = 12.192
IMU_HOLE_Y = -12.285
IMU_BOARD_WIDTH = 17.78
IMU_BOARD_DEPTH = 17.018
IMU_REAR_Y = IMU_HOLE_Y + 2.794
IMU_FRONT_Y = IMU_REAR_Y - IMU_BOARD_DEPTH
IMU_CONTACT_Z = 137.0
IMU_NUT_BOTTOM = 144.6
IMU_NUT_TOP = 147.2
TIE_Y = 26.0
TIE_WIDTH = 4.5
TIE_SLOT_LENGTH = 6.0
TIE_SLOT_WIDTH = 3.0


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
    # Newly linked library objects may still have an unevaluated identity matrix.
    bpy.context.view_layer.update()
    obj = bpy.data.objects.new(name, source.data.copy())
    bpy.context.scene.collection.objects.link(obj)
    obj.matrix_world = source.matrix_world.copy()
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)
    # Source meshes are converted to world coordinates explicitly.
    obj.data.transform(obj.matrix_world)
    obj.matrix_world.identity()
    return obj


def z_prism(name, ring, bottom, top):
    n = len(ring)
    vertices = [(x, y, z) for z in (bottom, top) for x, y in ring]
    faces = [tuple(reversed(range(n))), tuple(range(n, 2*n))]
    faces += [(i, (i+1)%n, (i+1)%n+n, i+n) for i in range(n)]
    return mesh_object(name, vertices, faces)


def z_cylinder(name, x, y, bottom, top, diameter, segments=64):
    ring = [(x+diameter/2*math.cos(i*math.tau/segments),
             y+diameter/2*math.sin(i*math.tau/segments)) for i in range(segments)]
    return z_prism(name, ring, bottom, top)


def z_hex(name, x, y, bottom, top, across_flats):
    radius = across_flats/math.sqrt(3)
    ring = [(x+radius*math.cos(i*math.tau/6),
             y+radius*math.sin(i*math.tau/6)) for i in range(6)]
    return z_prism(name, ring, bottom, top)


def perfboard_holes():
    for cx in PERFBOARD_CENTERS_X:
        for x in (cx-PERFBOARD_HOLE_SPACING[0]/2, cx+PERFBOARD_HOLE_SPACING[0]/2):
            for y in (-PERFBOARD_HOLE_SPACING[1]/2, PERFBOARD_HOLE_SPACING[1]/2):
                yield x, y


def bolt_mount(plate, x, y, bore, nut_af, nut_depth):
    boolean(plate, z_cylinder('Vertical bolt clearance', x, y,
                             SHELF_BOTTOM-1, BOARD_SEATING_Z+1, bore))
    boolean(plate, z_hex('Underside nut loading pocket', x, y,
                        SHELF_BOTTOM-.1, SHELF_BOTTOM+nut_depth, nut_af))


def middle_bolted_mounts(plate):
    # Trim the press-fit pins exactly to the existing 7 mm shoulder seating plane.
    boolean(plate, box('Remove perfboard pins',
                       ((-78, -37, BOARD_SEATING_Z), (78, 37, 90))))
    for x, y in perfboard_holes():
        bolt_mount(plate, x, y, M2_BORE, M2_NUT_AF, M2_NUT_DEPTH)
    plate['circuit_mounts'] = 'Eight M2 bores and underside nut pockets; IMU moved beneath top deck'
    plate['board_seating_z_mm'] = BOARD_SEATING_Z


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
    for cx,start in ((x+(TIE_SLOT_LENGTH-TIE_SLOT_WIDTH)/2,-math.pi/2),
                     (x-(TIE_SLOT_LENGTH-TIE_SLOT_WIDTH)/2,math.pi/2)):
        ring.extend((cx+TIE_SLOT_WIDTH/2*math.cos(start+i*math.pi/24),
                     y+TIE_SLOT_WIDTH/2*math.sin(start+i*math.pi/24)) for i in range(25))
    n=len(ring)
    vertices=[(a,b,z) for z in (144,151) for a,b in ring]
    faces=[tuple(reversed(range(n))),tuple(range(n,2*n))]
    faces += [(i,(i+1)%n,(i+1)%n+n,i+n) for i in range(n)]
    return mesh_object('Battery zip-tie slot 6x3 mm',vertices,faces)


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
    mount_groups = [(list(perfboard_holes()), M2_BORE, M2_NUT_DEPTH, 2.0, 4.0, 1.6, 3.8)]
    for holes, bore, pocket_depth, shank, nut_af, nut_height, head in mount_groups:
        for x, y in holes:
            assert tree.ray_cast(Vector((x,y,95)),Vector((0,0,-1)),30)[0] is None, 'Blocked circuit bolt bore'
            hit=tree.ray_cast(Vector((x+bore/2+.3,y,95)),Vector((0,0,-1)),30)[0]
            assert hit is not None and abs(hit.z-BOARD_SEATING_Z)<.01, 'Incorrect shoulder height'
            roof=SHELF_BOTTOM+pocket_depth
            nut=z_hex('Circuit nut envelope',x,y,roof-nut_height,roof,nut_af)
            # Insertion from below must be unobstructed, including the pocket roof.
            loading=z_hex('Nut insertion envelope',x,y,SHELF_BOTTOM-4,roof,nut_af)
            # 14 mm bolts and 1.6 mm board are design assumptions, not measured hardware.
            top=BOARD_SEATING_Z+1.6
            screw=z_cylinder('Circuit 14 mm bolt envelope',x,y,top-14,top,shank)
            boolean(screw,z_cylinder('Circuit bolt head envelope',x,y,top-.01,top+3,head),'UNION')
            for hardware in (nut, loading, screw):
                for target in parts.values():
                    assert overlap_volume(target,hardware)<.001, 'Circuit hardware interference'
                bpy.data.objects.remove(hardware,do_unlink=True)
    # Bare perfboard envelopes establish seating clearance.
    board_bounds=[(cx-25,-35,cx+25,35) for cx in PERFBOARD_CENTERS_X]
    for x0,y0,x1,y1 in board_bounds:
        board=box('Bare PCB envelope',((x0,y0,BOARD_SEATING_Z),(x1,y1,BOARD_SEATING_Z+1.6)))
        for target in parts.values():
            assert overlap_volume(target,board)<.001, 'PCB interference'
        bpy.data.objects.remove(board,do_unlink=True)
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
        for y in (-TIE_Y,TIE_Y):
            assert tree.ray_cast(Vector((x,y,151)),Vector((0,0,-1)),7)[0] is None, 'Blocked battery slot'
    # Sample the complete rectangular battery contact footprint, including its perimeter.
    for x in range(-70,71,5):
        for y in (-22.5,-15,0,15,22.5):
            hit=tree.ray_cast(Vector((x,y,151)),Vector((0,0,-1)),2)[0]
            assert hit is not None and abs(hit.z-150)<.01, 'Battery extends beyond top plate'
    bm.free()
    print('Eight M2 bolt/nut paths and underside nut insertion clear; perfboard envelopes clear;')
    print('six chassis hardware paths clear; converter supports/slots and battery footprint/slots checked.')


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


def middle_preview(plate):
    scene = bpy.data.scenes.new('Middle plate - bolted circuit layout')
    bpy.context.window.scene = scene
    copy_mesh(plate, 'Middle plate detail')
    setup_scene(scene)
    render(scene, ROOT/'models/blender/balance_robot_modular_middle_preview.png',
           (120,-180,230), (0,-8,78), 200)
    render(scene, ROOT/'models/blender/balance_robot_modular_middle_underside.png',
           (120,-180,-90), (0,-8,77), 200)
    # Preview-only wire outlines, never included in the STL.
    layouts = [(cx-25,-35,cx+25,35,f'PERFBOARD {i+1}\n50 x 70 mm',(.2,.85,.4,1),3)
               for i,cx in enumerate(PERFBOARD_CENTERS_X)]
    layouts += [(41,-32,69,32,'CONVERTER\n28 x 64 mm',(.95,.65,.15,1),2.6)]
    label_material=bpy.data.materials.new('Circuit layout labels')
    label_material.diffuse_color=(.95,.95,.95,1)
    for x0,y0,x1,y1,label,color,size in layouts:
        mat=bpy.data.materials.new(label+' reference');mat.diffuse_color=color
        curve=bpy.data.curves.new(label+' outline','CURVE');curve.dimensions='3D'
        curve.bevel_depth=.18;curve.bevel_resolution=2
        spline=curve.splines.new('POLY');spline.points.add(3);spline.use_cyclic_u=True
        for point, (x,y) in zip(spline.points,[(x0,y0),(x1,y0),(x1,y1),(x0,y1)]):
            point.co=(x,y,BOARD_SEATING_Z+.2,1)
        outline=bpy.data.objects.new(label+' reference only',curve)
        scene.collection.objects.link(outline);curve.materials.append(mat)
        font=bpy.data.curves.new(label,'FONT');font.body=label;font.size=size
        font.align_x='CENTER';font.align_y='CENTER'
        text=bpy.data.objects.new(label+' label',font);scene.collection.objects.link(text)
        text.location=((x0+x1)/2,(y0+y1)/2,BOARD_SEATING_Z+.3)
        font.materials.append(label_material)
    render(scene, ROOT/'models/blender/balance_robot_modular_middle_layout.png',
           (0,-8,300), (0,-8,78), 184)
    return scene


def protected_top(plate):
    """Keep a smooth battery face; fit a recessed underside IMU and zip-tie slots."""
    for x in (-40,40):
        for y in (-TIE_Y,TIE_Y):
            boolean(plate,battery_slot(x,y))
    for sign in (-1,1):
        x=sign*IMU_HOLE_SPACING/2
        boolean(plate,z_cylinder('IMU contact shoulder',x,IMU_HOLE_Y,IMU_CONTACT_Z,142.7,5.4),'UNION')
        boolean(plate,box('IMU nut housing',((x-4.5,IMU_HOLE_Y-4.5,142.6),
                                            (x+4.5,IMU_HOLE_Y+4.5,145.1))),'UNION')
        boolean(plate,z_cylinder('Blind IMU screw bore',x,IMU_HOLE_Y,136,147.8,M3_BORE))
        boolean(plate,z_hex('Captive IMU nut seat',x,IMU_HOLE_Y,IMU_NUT_BOTTOM,IMU_NUT_TOP,M3_NUT_AF))
        # Nuts slide horizontally from the outside; the 5.7 mm channel holds their flats.
        a,b=sorted((x,x+sign*8))
        boolean(plate,box('Side nut loading channel',((a,IMU_HOLE_Y-M3_NUT_AF/2,IMU_NUT_BOTTOM),
                                                      (b,IMU_HOLE_Y+M3_NUT_AF/2,IMU_NUT_TOP))))
    plate['battery_mm']='140 x 45 x 20 envelope on 2 mm pad; two 4.5 mm zip ties in 6 x 3 mm slots'
    plate['imu_mount']='SparkFun SEN-13762 underneath, centre X=0 Y=-18; M3x12 from below; side-loaded nuts'


def soften_edges(obj,amount=.6):
    bpy.context.view_layer.objects.active=obj
    modifier=obj.modifiers.new('Rounded exposed edges','BEVEL')
    modifier.width=amount;modifier.segments=3
    bpy.ops.object.modifier_apply(modifier=modifier.name)


def verify_protected_top(parts):
    top=parts['top']
    targets=list(parts.values())
    def clear(envelope,label):
        for target in targets:
            overlap=overlap_volume(target,envelope)
            assert overlap<.001, (label,target.name,overlap)
        bpy.data.objects.remove(envelope,do_unlink=True)
    battery=box('Maximum battery envelope',((-70,-22.5,152),(70,22.5,172)))
    clear(battery,'Battery clearance')
    padding=box('Two mm cushioning pad',((-70,-22.5,150),(70,22.5,152)))
    clear(padding,'Padding clearance')
    pcb=box('IMU PCB envelope',((-IMU_BOARD_WIDTH/2,IMU_FRONT_Y,IMU_CONTACT_Z-1.6),
                               (IMU_BOARD_WIDTH/2,IMU_REAR_Y,IMU_CONTACT_Z)))
    clear(pcb,'IMU PCB clearance')
    # Electronics occupy the main part of the board, forward of its mounting strip.
    components=box('IMU component clearance',((-8.89,IMU_FRONT_Y,IMU_CONTACT_Z),
                                             (8.89,IMU_FRONT_Y+10.922,IMU_CONTACT_Z+5)))
    clear(components,'IMU component clearance')
    for sign in (-1,1):
        x=sign*IMU_HOLE_SPACING/2
        bolt=z_cylinder('M3x12 IMU screw',x,IMU_HOLE_Y,IMU_CONTACT_Z-1.6,IMU_CONTACT_Z+10.4,3)
        boolean(bolt,z_cylinder('IMU screw head',x,IMU_HOLE_Y,IMU_CONTACT_Z-4.6,IMU_CONTACT_Z-1.59,5.5),'UNION')
        clear(bolt,'IMU screw clearance')
        clear(z_hex('IMU nut envelope',x,IMU_HOLE_Y,IMU_NUT_TOP-2.4,IMU_NUT_TOP,5.5),'IMU nut')
        a,b=sorted((x,x+sign*8))
        clear(box('IMU nut insertion',((a,IMU_HOLE_Y-2.75,IMU_NUT_TOP-2.4),
                                       (b,IMU_HOLE_Y+2.75,IMU_NUT_TOP))),'IMU nut insertion')
        # A screw bore must stop at 147.8, leaving 2.2 mm to the battery face.
        hit=top.ray_cast(Vector((x,IMU_HOLE_Y,146.5)),Vector((0,0,1)),distance=4)
        assert hit[0] and abs(hit[1].z-147.8)<.01,'IMU blind bore roof'
    for x in (-40,40):clear(tie_envelope(x),'4.5 mm zip-tie route')
    assert IMU_FRONT_Y>-27 and IMU_REAR_Y<0
    print('Protected top checked: 140x45x20 battery + 2 mm pad; IMU PCB/component envelope;')
    print('Two M3x12 blind sensor screws, side nut access and two 4.5 mm zip-tie routes.')


def color_object(obj,color):
    material=bpy.data.materials.new(obj.name+' material');material.diffuse_color=color
    obj.data.materials.clear();obj.data.materials.append(material)
    return obj


def tie_envelope(x):
    # 4.5 mm wide, nominal 1.5 mm thick band; locking head is reference-only.
    outer=[(-26.75,143.5),(26.75,143.5),(26.75,150),(24,153),
           (24,173.5),(-24,173.5),(-24,153),(-26.75,150)]
    inner=[(-25.25,145),(25.25,145),(25.25,149.4),(22.5,152.4),
           (22.5,172),(-22.5,172),(-22.5,152.4),(-25.25,149.4)]
    band=x_prism('REFERENCE 4.5 mm zip tie',1,[(x-TIE_WIDTH/2,outer),(x+TIE_WIDTH/2,outer)])
    boolean(band,x_prism('Zip-tie interior',1,[(x-TIE_WIDTH/2-.1,inner),(x+TIE_WIDTH/2+.1,inner)]))
    return band


def add_upper_references():
    pad=color_object(box('REFERENCE cushioning pad',((-70,-22.5,150),(70,22.5,152))),(.06,.07,.08,1))
    battery=color_object(box('REFERENCE GNB battery envelope 140x45x20',((-70,-22.5,152),(70,22.5,172))),(.8,.23,.12,1))
    soften_edges(battery,1.5)
    board=box('REFERENCE SparkFun MPU9250 PCB',((-8.89,IMU_FRONT_Y,IMU_CONTACT_Z-1.6),(8.89,IMU_REAR_Y,IMU_CONTACT_Z)))
    for x in (-IMU_HOLE_SPACING/2,IMU_HOLE_SPACING/2):
        boolean(board,z_cylinder('Reference PCB hole',x,IMU_HOLE_Y,IMU_CONTACT_Z-2,IMU_CONTACT_Z+1,3.302))
    color_object(board,(.85,.08,.06,1))
    color_object(box('REFERENCE MPU9250 chip',((-1.5,-23.1774,IMU_CONTACT_Z),(1.5,-20.1774,IMU_CONTACT_Z+1))),(.05,.05,.05,1))
    # Zip ties wrap the battery and deck; head dimensions are illustrative only.
    for x in (-40,40):
        color_object(tie_envelope(x),(.05,.06,.07,1))
        color_object(box('REFERENCE schematic zip-tie lock',((x-3.5,-18,172),(x+3.5,-11,177))),(.05,.06,.07,1))
    for x in (-IMU_HOLE_SPACING/2,IMU_HOLE_SPACING/2):
        bolt=z_cylinder('REFERENCE M3x12 IMU screw',x,IMU_HOLE_Y,IMU_CONTACT_Z-1.6,IMU_CONTACT_Z+10.4,3)
        boolean(bolt,z_cylinder('IMU head',x,IMU_HOLE_Y,IMU_CONTACT_Z-4.6,IMU_CONTACT_Z-1.59,5.5),'UNION')
        color_object(bolt,(.35,.38,.42,1))
        color_object(z_hex('REFERENCE IMU nut',x,IMU_HOLE_Y,IMU_NUT_TOP-2.4,IMU_NUT_TOP,5.5),(.35,.38,.42,1))
    # Cable direction is schematic; route actual leads clear of the wheels.
    curve=bpy.data.curves.new('REFERENCE battery lead direction','CURVE');curve.dimensions='3D'
    curve.bevel_depth=1.3;curve.bevel_resolution=3
    spline=curve.splines.new('POLY');spline.points.add(3)
    for p,co in zip(spline.points,[(69,0,160,1),(76,0,160,1),(76,12,159,1),(76,18,153,1)]):p.co=co
    wire=bpy.data.objects.new('REFERENCE battery lead direction',curve);bpy.context.scene.collection.objects.link(wire)
    color_object(wire,(.6,.08,.04,1))


def protected_top_previews(parts):
    upper=bpy.data.scenes.new('Top deck - battery and sensor');bpy.context.window.scene=upper
    for name in ('top',):
        copy_mesh(parts[name],name+' upper detail')
    add_upper_references();setup_scene(upper)
    render(upper,ROOT/'models/blender/balance_robot_protected_top.png',(185,-230,250),(0,0,155),200)
    render(upper,ROOT/'models/blender/balance_robot_protected_top_underside.png',(120,-180,20),(0,-4,149),192)
    # A close underside view shows the PCB mount and hidden battery-face fasteners.
    render(upper,ROOT/'models/blender/balance_robot_protected_imu_detail.png',(42,-90,78),(0,-15,141),62)
    loaded=bpy.data.scenes.new('Robot - zip-tie battery assembly');bpy.context.window.scene=loaded
    for name,obj in parts.items():copy_mesh(obj,name+' loaded assembly')
    add_upper_references();setup_scene(loaded)
    render(loaded,ROOT/'models/blender/balance_robot_protected_assembly.png',(240,-340,230),(0,0,91),335)
    return upper,loaded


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
        if name=='middle':
            middle_bolted_mounts(obj)
        if name=='top':
            protected_top(obj)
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
    verify_protected_top(parts)
    setup_scene(scene)
    render(scene,ROOT/'models/blender/balance_robot_modular_assembled.png',(240,-340,230),(0,0,89),335)
    detail=middle_preview(parts['middle'])
    upper,loaded=protected_top_previews(parts)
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
    render(exploded,ROOT/'models/blender/balance_robot_modular_exploded.png',(280,-380,285),(0,0,104),380)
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
                             {scene,exploded,print_scene,fit,detail,upper,loaded},fake_user=True)
    bpy.data.libraries.write(str(ROOT/'models/blender/balance_robot_joint_fit_test.blend'),{fit},fake_user=True)
    print('All printable parts are manifold; all assembled pair intersections have zero volume.')
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
