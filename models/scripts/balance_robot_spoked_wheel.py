"""Create a six-spoke wheel from the saved grooved wheel. Run with Blender --background --python."""
from pathlib import Path
import math
import struct
import bpy
import bmesh
from mathutils import Vector

ROOT = Path(__file__).resolve().parents[2]
def boolean(obj, cutter, operation):
    bpy.context.view_layer.objects.active = obj
    modifier = obj.modifiers.new(operation, 'BOOLEAN')
    modifier.operation = operation
    modifier.solver = 'EXACT'
    modifier.object = cutter
    bpy.ops.object.modifier_apply(modifier=modifier.name)
    bpy.data.objects.remove(cutter, do_unlink=True)


# Keep the source wheel's exact groove, bore and clamp geometry.
bpy.ops.wm.open_mainfile(filepath=str(ROOT / 'models/blender/balance_robot_wheel_grooved_6mm.blend'))
wheel = next(o for o in bpy.context.scene.objects if o.type == 'MESH')
wheel.name = '100mm six-spoke wheel - tested 6mm band groove'
bm = bmesh.new()
bm.from_mesh(wheel.data)
original_volume = bm.calc_volume()
bm.free()
SPOKES = 6
SPOKE_WIDTH_MM = 6.0
HUB_KEEP_RADIUS_MM = 16.0
RIM_INNER_RADIUS_MM = 44.0
WINDOW_CORNER_RADIUS_MM = 1.5
# Each window follows the rim and hub, with parallel sides leaving 6mm spokes.
for spoke in range(SPOKES):
    angle = spoke * 2 * math.pi / SPOKES
    sector = 2 * math.pi / SPOKES
    points = []
    for radius, reverse in ((HUB_KEEP_RADIUS_MM, False), (RIM_INNER_RADIUS_MM, True)):
        margin = math.asin((SPOKE_WIDTH_MM / 2) / radius)
        angles = [angle + margin + (sector - 2 * margin) * i / 32 for i in range(33)]
        if reverse:
            angles.reverse()
        points.extend((radius * math.cos(a), radius * math.sin(a)) for a in angles)
    n = len(points)
    vertices = [(x, y, z) for z in (-3, 20) for x, y in points]
    faces = [tuple(reversed(range(n))), tuple(range(n, 2*n))]
    faces.extend((i, (i+1)%n, (i+1)%n+n, i+n) for i in range(n))
    mesh = bpy.data.meshes.new('Rounded spoke window')
    mesh.from_pydata(vertices, [], faces)
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    bm.to_mesh(mesh)
    bm.free()
    cutter = bpy.data.objects.new('Spoke window', mesh)
    bpy.context.collection.objects.link(cutter)
    bpy.context.view_layer.objects.active = cutter
    bevel = cutter.modifiers.new('Rounded window corners', 'BEVEL')
    bevel.width = WINDOW_CORNER_RADIUS_MM
    bevel.segments = 4
    bevel.limit_method = 'ANGLE'
    bevel.angle_limit = math.radians(30)
    bpy.ops.object.modifier_apply(modifier=bevel.name)
    boolean(wheel, cutter, 'DIFFERENCE')
# Extend only the recessed bottom face to the bed. Its XY coordinates retain
# the D-bore profile; the groove, hub top and clamp fittings do not move.
RECESSED_BOTTOM_MM = 1.095
bottom_vertices = [v for v in wheel.data.vertices
                   if abs(v.co.z - RECESSED_BOTTOM_MM) < 0.0001]
assert bottom_vertices, 'Expected recessed underside was not found'
for vertex in bottom_vertices:
    assert vertex.co.xy.length < 45.001, 'Unexpected vertex in groove region'
    vertex.co.z = 0.0
wheel.data.update()

wheel.data.update()
bm = bmesh.new()
bm.from_mesh(wheel.data)
# Clean sub-micron coincident source vertices before STL triangulation.
bmesh.ops.remove_doubles(bm, verts=list(bm.verts), dist=0.00001)
bmesh.ops.dissolve_degenerate(bm, edges=list(bm.edges), dist=0.00001)
bmesh.ops.triangulate(bm, faces=list(bm.faces))
bmesh.ops.dissolve_degenerate(bm, edges=list(bm.edges), dist=0.00001)
bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
bm.to_mesh(wheel.data)
assert all(edge.is_manifold for edge in bm.edges), 'Wheel is not closed/manifold'
assert bm.calc_volume(signed=True) > 0, 'Incorrect surface orientation'
# Every downward-facing face of the lower web must now lie on the bed.
for face in bm.faces:
    if face.normal.z < -0.5 and face.calc_center_median().z < 0.49:
        assert all(abs(v.co.z) < 0.0001 for v in face.verts), 'Floating underside'
assert not any(abs(v.co.z - RECESSED_BOTTOM_MM) < 0.0001 for v in bm.verts), 'Recess remains'
print('Validated manifold wheel; volume mm3:', bm.calc_volume())
print('Original volume mm3:', original_volume)
print('Volume reduction percent:', 100 * (1 - bm.calc_volume() / original_volume))
# Verify the wheel is a single connected component.
seen = set()
stack = [next(iter(bm.verts))]
while stack:
    vertex = stack.pop()
    if vertex in seen:
        continue
    seen.add(vertex)
    stack.extend(edge.other_vert(vertex) for edge in vertex.link_edges)
assert len(seen) == len(bm.verts), 'Disconnected wheel mesh'
bm.free()
wheel.data.calc_loop_triangles()
path = ROOT / 'models/stl/balance_robot_wheel_spoked_grooved_6mm.stl'
with path.open('wb') as output:
    output.write(b'100mm wheel; 6.2mm wide x 0.8mm deep groove; millimetres'.ljust(80, b'\0'))
    output.write(struct.pack('<I', len(wheel.data.loop_triangles)))
    for triangle in wheel.data.loop_triangles:
        points = [wheel.data.vertices[i].co for i in triangle.vertices]
        normal = (points[1] - points[0]).cross(points[2] - points[0]).normalized()
        output.write(struct.pack('<12fH', *normal, *(v for p in points for v in p), 0))
scene = bpy.context.scene
scene.unit_settings.system = 'METRIC'
scene.unit_settings.scale_length = 0.001
scene.unit_settings.length_unit = 'MILLIMETERS'
for obj in list(bpy.context.scene.objects):
    if obj != wheel:
        bpy.data.objects.remove(obj, do_unlink=True)
bpy.context.preferences.filepaths.save_version = 0
bpy.ops.object.camera_add(location=(115, -145, 150))
camera = bpy.context.object
camera.rotation_euler = (Vector((0, 0, 4)) - camera.location).to_track_quat('-Z', 'Y').to_euler()
camera.data.type = 'ORTHO'
camera.data.ortho_scale = 120
scene.camera = camera
scene.render.engine = 'BLENDER_WORKBENCH'
scene.display.shading.light = 'STUDIO'
scene.display.shading.color_type = 'SINGLE'
scene.display.shading.single_color = (0.12, 0.43, 0.65)
scene.display.shading.show_shadows = False
scene.display.shading.show_xray = False
scene.display.shading.show_cavity = False
scene.display.shading.show_specular_highlight = True
scene.render.resolution_x = 1100
scene.render.resolution_y = 900
scene.render.resolution_percentage = 100
scene.render.filepath = str(ROOT / 'models/blender/balance_robot_wheel_spoked_grooved_6mm_preview.png')
bpy.ops.object.select_all(action='DESELECT')
wheel.select_set(True)
bpy.context.view_layer.objects.active = wheel
bpy.ops.wm.save_as_mainfile(filepath=str(ROOT / 'models/blender/balance_robot_wheel_spoked_grooved_6mm.blend'))
bpy.ops.render.render(write_still=True)
