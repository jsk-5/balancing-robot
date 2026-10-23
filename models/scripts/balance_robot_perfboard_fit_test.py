"""Run with Blender --background --python <this file>. All geometry is in mm."""
from pathlib import Path
import math
import struct
import bpy
from mathutils import Vector

ROOT = Path(__file__).resolve().parents[2]
SPACING_X = 45.8
SPACING_Y = 65.8
BASE_HEIGHT = 2.0
SPACER_HEIGHT = 7.0
PIN_HEIGHT = 3.0
SPACER_DIAMETER = 6.0
RAIL_WIDTH = 4.0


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
    obj = bpy.context.object
    obj.name = name
    return obj


def make_test(diameter):
    parts = []
    for x in (-SPACING_X / 2, SPACING_X / 2):
        parts.append(cube('Long rail', (x, 0, BASE_HEIGHT / 2),
                          (RAIL_WIDTH, SPACING_Y, BASE_HEIGHT)))
    for y in (-SPACING_Y / 2, SPACING_Y / 2):
        parts.append(cube('End rail', (0, y, BASE_HEIGHT / 2),
                          (SPACING_X, RAIL_WIDTH, BASE_HEIGHT)))
    for x in (-SPACING_X / 2, SPACING_X / 2):
        for y in (-SPACING_Y / 2, SPACING_Y / 2):
            parts.append(cone('Spacer', x, y, 0, BASE_HEIGHT + SPACER_HEIGHT,
                              SPACER_DIAMETER))
            # Slight overlaps ensure that the Boolean produces one solid.
            parts.append(cone('Pin', x, y, 8.99, 2.51, diameter))
            parts.append(cone('Lead-in', x, y, 11.49, 0.51, diameter, 1.3))
    result = parts.pop(0)
    for part in parts:
        bpy.context.view_layer.objects.active = result
        modifier = result.modifiers.new('Fuse solid', 'BOOLEAN')
        modifier.operation = 'UNION'
        modifier.solver = 'EXACT'
        modifier.object = part
        bpy.ops.object.modifier_apply(modifier=modifier.name)
        bpy.data.objects.remove(part, do_unlink=True)
    result.name = f'Perfboard fit test - {diameter:.1f} mm pins'
    return result


def export_stl(obj, path):
    mesh = obj.data
    mesh.calc_loop_triangles()
    edges = {}
    for polygon in mesh.polygons:
        for edge in polygon.edge_keys:
            key = tuple(sorted(edge))
            edges[key] = edges.get(key, 0) + 1
    assert all(count == 2 for count in edges.values()), 'Non-manifold mesh'
    with path.open('wb') as output:
        output.write(b'Perfboard fit test; millimetres'.ljust(80, b'\0'))
        output.write(struct.pack('<I', len(mesh.loop_triangles)))
        for triangle in mesh.loop_triangles:
            vertices = [obj.matrix_world @ mesh.vertices[i].co for i in triangle.vertices]
            normal = (vertices[1] - vertices[0]).cross(vertices[2] - vertices[0]).normalized()
            output.write(struct.pack('<12fH', *normal, *(v for p in vertices for v in p), 0))
    print(f'Validated closed mesh: {path.name}; bounds {tuple(round(v, 3) for v in obj.dimensions)} mm')


bpy.ops.object.select_all(action='SELECT')
bpy.ops.object.delete(use_global=False)
scene = bpy.context.scene
scene.unit_settings.system = 'METRIC'
scene.unit_settings.scale_length = 0.001
scene.unit_settings.length_unit = 'MILLIMETERS'
for diameter in (1.9, 2.0, 2.1):
    obj = make_test(diameter)
    suffix = str(diameter).replace('.', 'p')
    export_stl(obj, ROOT / 'models/stl' / f'balance_robot_perfboard_fit_test_{suffix}mm.stl')
    if diameter != 2.0:
        bpy.data.objects.remove(obj, do_unlink=True)
    else:
        nominal = obj

material = bpy.data.materials.new('Blue printed plastic')
material.diffuse_color = (0.03, 0.32, 0.55, 1)
nominal.data.materials.append(material)
bpy.ops.object.camera_add(location=(100, -120, 110))
camera = bpy.context.object
camera.rotation_euler = (Vector((0, 0, 3)) - camera.location).to_track_quat('-Z', 'Y').to_euler()
camera.data.type = 'ORTHO'
camera.data.ortho_scale = 105
scene.camera = camera
scene.render.engine = 'BLENDER_WORKBENCH'
scene.display.shading.light = 'STUDIO'
scene.display.shading.color_type = 'MATERIAL'
scene.display.shading.show_shadows = True
scene.display.shading.show_cavity = True
scene.display.shading.background_type = 'WORLD'
scene.world.color = (0.18, 0.18, 0.18)
scene.render.resolution_x = 1100
scene.render.resolution_y = 1000
scene.render.resolution_percentage = 100
scene.render.filepath = str(ROOT / 'models/blender/balance_robot_perfboard_fit_test_preview.png')
bpy.ops.object.select_all(action='DESELECT')
nominal.select_set(True)
bpy.context.view_layer.objects.active = nominal
bpy.ops.wm.save_as_mainfile(filepath=str(ROOT / 'models/blender/balance_robot_perfboard_fit_test.blend'))
bpy.ops.render.render(write_still=True)
