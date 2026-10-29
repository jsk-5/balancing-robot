"""Add calibrated circuit mounts to the saved chassis (coordinates in millimetres).

Run with Blender --background --python <this file>, or execute in live Blender.
Keeps a pre-mount mesh datablock so rerunning rebuilds rather than duplicates mounts.
"""
from pathlib import Path
import math
import struct
import bpy
import bmesh
from mathutils import Vector
from mathutils.bvhtree import BVHTree

ROOT = Path(__file__).resolve().parents[2]
SHELF_TOP = 77.5
SEATING_Z = SHELF_TOP + 7.0
PERFBOARD_CENTERS_X = (-43.0, 11.0)
HOLE_SPACING_X = 45.8
HOLE_SPACING_Y = 65.8
PIN_DIAMETER = 2.0
PIN_HEIGHT = 3.0
BUCK_CENTER_X = 55.0


def boolean(target, operand, operation):
    bpy.context.view_layer.objects.active = target
    modifier = target.modifiers.new(operation, 'BOOLEAN')
    modifier.operation = operation
    modifier.solver = 'EXACT'
    modifier.object = operand
    bpy.ops.object.modifier_apply(modifier=modifier.name)
    bpy.data.objects.remove(operand, do_unlink=True)


def cube(name, location, dimensions):
    bpy.ops.mesh.primitive_cube_add(size=1, location=location)
    obj = bpy.context.object
    obj.name = name
    obj.dimensions = dimensions
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    return obj


def cone(name, x, y, bottom, height, diameter, top_diameter=None):
    bpy.ops.mesh.primitive_cone_add(
        vertices=96, radius1=diameter / 2,
        radius2=(diameter if top_diameter is None else top_diameter) / 2,
        depth=height, location=(x, y, bottom + height / 2))
    bpy.context.object.name = name
    return bpy.context.object


def capsule(x, y, width=3.0, length=12.0):
    radius = width / 2
    straight = length / 2 - radius
    ring = []
    for cy, start in ((straight, 0), (-straight, math.pi)):
        for i in range(25):
            angle = start + math.pi * i / 24
            ring.append((x + radius * math.cos(angle), y + cy + radius * math.sin(angle)))
    n = len(ring)
    vertices = [(px, py, z) for z in (71.5, 78.5) for px, py in ring]
    faces = [tuple(reversed(range(n))), tuple(range(n, 2 * n))]
    faces += [(i, (i + 1) % n, (i + 1) % n + n, i + n) for i in range(n)]
    mesh = bpy.data.meshes.new('Rounded zip-tie cutter')
    mesh.from_pydata(vertices, [], faces)
    obj = bpy.data.objects.new('Rounded zip-tie cutter', mesh)
    bpy.context.scene.collection.objects.link(obj)
    return obj


def validate(obj):
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bm.transform(obj.matrix_world)
    assert all(e.is_manifold for e in bm.edges), 'Non-manifold chassis'
    assert all(v.link_faces for v in bm.verts), 'Loose vertices'
    assert bm.calc_volume(signed=True) > 0, 'Reversed surface'
    remaining = set(bm.verts)
    components = 0
    while remaining:
        stack = [remaining.pop()]
        components += 1
        while stack:
            for edge in stack.pop().link_edges:
                for vertex in edge.verts:
                    if vertex in remaining:
                        remaining.remove(vertex)
                        stack.append(vertex)
    assert components == 1, f'{components} disconnected shells'
    tree = BVHTree.FromBMesh(bm)
    for cx in PERFBOARD_CENTERS_X:
        for x in (cx - HOLE_SPACING_X / 2, cx + HOLE_SPACING_X / 2):
            for y in (-HOLE_SPACING_Y / 2, HOLE_SPACING_Y / 2):
                hit = tree.ray_cast(Vector((x, y, 95)), Vector((0, 0, -1)), 30)[0]
                assert hit is not None and abs(hit.z - (SEATING_Z + PIN_HEIGHT)) < 0.01
    for x in (38.5, 71.5):
        for y in (-15, 15):
            assert tree.ray_cast(Vector((x, y, 79)), Vector((0, 0, -1)), 7)[0] is None
    # Check bare-board lift/front-removal envelopes against the original chassis.
    # Component heights and wiring are not represented by these envelopes.
    baseline = bmesh.new()
    baseline.from_mesh(obj['circuit_mounts_base_mesh'])
    baseline.transform(obj.matrix_world)
    baseline_tree = BVHTree.FromBMesh(baseline)
    for cx, width, depth in ((-43, 50, 70), (11, 50, 70), (55, 28, 64)):
        envelope = cube('Temporary removal envelope',
                        (cx, (-110 + depth / 2) / 2, 92.25),
                        (width, 110 + depth / 2, 15.5))
        bounds = bmesh.new()
        bounds.from_mesh(envelope.data)
        bounds.transform(envelope.matrix_world)
        assert not baseline_tree.overlap(BVHTree.FromBMesh(bounds)), 'Blocked removal path'
        bounds.free()
        bpy.data.objects.remove(envelope, do_unlink=True)
    baseline.free()
    print('Validated one closed manifold chassis; volume mm3:', bm.calc_volume())
    bm.free()


def export_stl(obj):
    mesh = obj.data
    mesh.calc_loop_triangles()
    path = ROOT / 'models/stl/balance_robot_chassis.stl'
    with path.open('wb') as output:
        output.write(b'Chassis with two perfboard mounts and buck-boost ties; mm'.ljust(80, b'\0'))
        output.write(struct.pack('<I', len(mesh.loop_triangles)))
        for triangle in mesh.loop_triangles:
            points = [obj.matrix_world @ mesh.vertices[i].co for i in triangle.vertices]
            normal = (points[1] - points[0]).cross(points[2] - points[0]).normalized()
            output.write(struct.pack('<12fH', *normal, *(v for p in points for v in p), 0))
    print('Exported', path)


def layout_preview(chassis, scene):
    """Render a clearly labelled cutaway; reference outlines are not print geometry."""
    preview = bpy.data.scenes.new('Circuit layout cutaway')
    bpy.context.window.scene = preview
    cut = bpy.data.objects.new('Middle shelf cutaway', chassis.data.copy())
    preview.collection.objects.link(cut)
    cut.matrix_world = chassis.matrix_world.copy()
    bm = bmesh.new()
    bm.from_mesh(cut.data)
    bm.transform(cut.matrix_world)
    for z, above in ((89, True), (72.49, False)):
        bmesh.ops.bisect_plane(bm, geom=list(bm.verts) + list(bm.edges) + list(bm.faces),
                              plane_co=(0, 0, z), plane_no=(0, 0, 1),
                              clear_outer=above, clear_inner=not above)
    bm.to_mesh(cut.data)
    bm.free()
    cut.matrix_world.identity()
    for cx, width, depth, label, color in (
            (-43, 50, 70, 'PERFBOARD 1\n50 x 70 mm', (.08, .7, .35, 1)),
            (11, 50, 70, 'PERFBOARD 2\n50 x 70 mm', (.08, .7, .35, 1)),
            (55, 28, 64, 'BUCK BOOST\n28 x 64 mm', (1, .55, .08, 1))):
        material = bpy.data.materials.new(label.split('\n')[0])
        material.diffuse_color = color
        curve = bpy.data.curves.new('Board outline', 'CURVE')
        curve.dimensions = '3D'
        curve.bevel_depth = .25
        spline = curve.splines.new('POLY')
        spline.points.add(3)
        for point, (x, y) in zip(spline.points, ((cx-width/2, -depth/2), (cx+width/2, -depth/2),
                                               (cx+width/2, depth/2), (cx-width/2, depth/2))):
            point.co = (x, y, 89.5, 1)
        spline.use_cyclic_u = True
        outline = bpy.data.objects.new('REFERENCE ' + label, curve)
        preview.collection.objects.link(outline)
        curve.materials.append(material)
        text = bpy.data.curves.new('Layout label', 'FONT')
        text.body = label
        text.align_x = 'CENTER'
        text.size = 2.8
        text.space_line = 1.3
        text.materials.append(material)
        obj = bpy.data.objects.new('Layout label', text)
        preview.collection.objects.link(obj)
        obj.location = (cx, 1, 90)
    camera_data = bpy.data.cameras.new('Cutaway camera')
    camera = bpy.data.objects.new('Cutaway camera', camera_data)
    preview.collection.objects.link(camera)
    camera.location = (0, 0, 250)
    camera_data.type = 'ORTHO'
    camera_data.ortho_scale = 174
    preview.camera = camera
    preview.render.engine = 'BLENDER_WORKBENCH'
    preview.display.shading.light = 'STUDIO'
    preview.display.shading.color_type = 'MATERIAL'
    preview.display.shading.show_shadows = False
    preview.display.shading.show_cavity = True
    preview.world = scene.world
    preview.render.resolution_x = 1600
    preview.render.resolution_y = 800
    preview.render.resolution_percentage = 100
    preview.render.filepath = str(ROOT / 'models/blender/balance_robot_chassis_circuit_layout.png')
    bpy.ops.render.render(write_still=True)
    bpy.context.window.scene = scene
    for obj in list(preview.objects):
        bpy.data.objects.remove(obj, do_unlink=True)
    bpy.data.scenes.remove(preview)


def main():
    scene = bpy.context.scene
    chassis = next((o for o in scene.objects if o.name.startswith('ONE PIECE')), None)
    if chassis is None:
        scene = bpy.data.scenes.new('Chassis perfboard integration')
        with bpy.data.libraries.load(str(ROOT / 'models/blender/balance_robot_chassis.blend'), link=False) as (src, dst):
            dst.objects = src.objects
        for obj in dst.objects:
            scene.collection.objects.link(obj)
        bpy.context.window.scene = scene
        chassis = next(o for o in scene.objects if o.name.startswith('ONE PIECE'))
    base = chassis.get('circuit_mounts_base_mesh')
    if base is None:
        base = chassis.data.copy()
        base.name = 'Chassis before circuit mounts'
        chassis['circuit_mounts_base_mesh'] = base
    chassis.data = base.copy()
    for cx in PERFBOARD_CENTERS_X:
        for x in (cx - HOLE_SPACING_X / 2, cx + HOLE_SPACING_X / 2):
            for y in (-HOLE_SPACING_Y / 2, HOLE_SPACING_Y / 2):
                # Sink each shoulder to the shelf underside; only 0.9 mm protrudes
                # past its front/rear edge, while the majority joins the shelf.
                boolean(chassis, cone('7 mm spacer', x, y, 72.5, 12.0, 6.0), 'UNION')
                boolean(chassis, cone('2 mm tested pin', x, y, SEATING_Z - .01, 2.51, PIN_DIAMETER), 'UNION')
                boolean(chassis, cone('Tested tapered tip', x, y, SEATING_Z + 2.49, .51, PIN_DIAMETER, 1.3), 'UNION')
    # Four edge pads leave the converter underside and tie paths accessible.
    for x in (42.5, 67.5):
        for y in (-25.5, 25.5):
            boolean(chassis, cube('Converter edge support', (x, y, 80.95), (3, 8, 7.1)), 'UNION')
    for x in (38.5, 71.5):
        for y in (-15, 15):
            boolean(chassis, capsule(x, y), 'DIFFERENCE')
    chassis['circuit_mounts'] = 'Two 50x70 perfboards at x=-43,11; 28x64 converter at x=55. All seated at z=84.5 mm.'
    validate(chassis)
    export_stl(chassis)
    scene.unit_settings.system = 'METRIC'
    scene.unit_settings.scale_length = .001
    scene.unit_settings.length_unit = 'MILLIMETERS'
    camera = next(o for o in scene.objects if o.type == 'CAMERA')
    scene.camera = camera
    camera.location = (230, -350, 220)
    camera.rotation_euler = (Vector((0, 0, 70)) - camera.location).to_track_quat('-Z', 'Y').to_euler()
    camera.data.type = 'ORTHO'
    camera.data.ortho_scale = 245
    scene.render.engine = 'BLENDER_WORKBENCH'
    scene.display.shading.light = 'STUDIO'
    scene.display.shading.color_type = 'MATERIAL'
    scene.display.shading.show_shadows = True
    scene.display.shading.show_cavity = True
    scene.display.shading.background_type = 'WORLD'
    if scene.world is None:
        scene.world = bpy.data.worlds.new('Chassis background')
    scene.world.color = (.12, .12, .12)
    scene.render.resolution_x = 1200
    scene.render.resolution_y = 1000
    scene.render.resolution_percentage = 100
    scene.render.filepath = str(ROOT / 'models/blender/balance_robot_chassis_preview.png')
    bpy.ops.object.select_all(action='DESELECT')
    chassis.select_set(True)
    bpy.context.view_layer.objects.active = chassis
    # Write only this scene, preserving other unsaved scenes in live Blender.
    bpy.data.libraries.write(str(ROOT / 'models/blender/balance_robot_chassis.blend'), {scene, base}, fake_user=True)
    bpy.ops.render.render(write_still=True)
    layout_preview(chassis, scene)
    print('Saved chassis source, assembly preview and layout cutaway')


if __name__ == '__main__':
    main()
