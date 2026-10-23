"""Create a rubber-band wheel from the existing chassis. Run with Blender --background --python."""
from pathlib import Path
import math
import struct
import bpy
import bmesh
from mathutils import Vector

ROOT = Path(__file__).resolve().parents[2]
RIM_WIDTH_MM = 7.2
GROOVE_WIDTH_MM = 6.2
GROOVE_DEPTH_MM = 0.8
SEGMENTS = 128  # Match the original wheel circumference.


def ring(name, inner, outer, bottom, top):
    vertices = []
    for z, radius in ((bottom, inner), (bottom, outer), (top, inner), (top, outer)):
        vertices.extend((radius * math.cos(2 * math.pi * i / SEGMENTS),
                         radius * math.sin(2 * math.pi * i / SEGMENTS), z)
                        for i in range(SEGMENTS))
    faces = []
    for i in range(SEGMENTS):
        j = (i + 1) % SEGMENTS
        for a, b in ((0, 1), (1, 3), (3, 2), (2, 0)):
            faces.append((a * SEGMENTS + i, a * SEGMENTS + j,
                          b * SEGMENTS + j, b * SEGMENTS + i))
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(vertices, [], faces)
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def boolean(obj, cutter, operation):
    bpy.context.view_layer.objects.active = obj
    modifier = obj.modifiers.new(operation, 'BOOLEAN')
    modifier.operation = operation
    modifier.solver = 'EXACT'
    modifier.object = cutter
    bpy.ops.object.modifier_apply(modifier=modifier.name)
    bpy.data.objects.remove(cutter, do_unlink=True)


bpy.ops.wm.open_mainfile(filepath=str(ROOT / 'models/blender/balance_robot_chassis.blend'))
wheel = bpy.data.objects['Left 100mm wheel with calibrated M4 hub']
for obj in list(bpy.data.objects):
    if obj != wheel:
        bpy.data.objects.remove(obj, do_unlink=True)
wheel.location = (0, 0, 0)
wheel.rotation_euler = (0, 0, 0)
wheel.name = '100mm wheel - 6mm rubber band groove'
center = 5.01 / 2
bottom = center - RIM_WIDTH_MM / 2
boolean(wheel, ring('Wider rim', 45, 50, bottom, bottom + RIM_WIDTH_MM), 'UNION')
boolean(wheel, ring('Band groove', 50 - GROOVE_DEPTH_MM, 52,
                    center - GROOVE_WIDTH_MM / 2, center + GROOVE_WIDTH_MM / 2), 'DIFFERENCE')
# Place the lower rim lip on the print bed.
for vertex in wheel.data.vertices:
    vertex.co.z -= bottom
wheel.data.update()
bm = bmesh.new()
bm.from_mesh(wheel.data)
assert all(edge.is_manifold for edge in bm.edges), 'Wheel is not closed/manifold'
assert bm.calc_volume(signed=True) > 0, 'Incorrect surface orientation'
print('Validated manifold wheel; volume mm3:', bm.calc_volume())
bm.free()
wheel.data.calc_loop_triangles()
path = ROOT / 'models/stl/balance_robot_wheel_grooved_6mm.stl'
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
bpy.ops.object.camera_add(location=(115, -145, 115))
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
scene.render.filepath = str(ROOT / 'models/blender/balance_robot_wheel_grooved_6mm_preview.png')
bpy.ops.object.select_all(action='DESELECT')
wheel.select_set(True)
bpy.context.view_layer.objects.active = wheel
bpy.ops.wm.save_as_mainfile(filepath=str(ROOT / 'models/blender/balance_robot_wheel_grooved_6mm.blend'))
bpy.ops.render.render(write_still=True)
