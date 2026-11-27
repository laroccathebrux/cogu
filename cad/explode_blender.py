"""Blender side of the exploded view (run after `python -m cad.explode`):

    /Applications/Blender.app/Contents/MacOS/Blender -b -P cad/explode_blender.py

Writes build/explode/cogu_explodido.blend (frame 1 = montado, frame 60 = explodido; scrub the timeline),
cogu.glb (assembled, one node per piece) and cogu.glb.txt (base64 of it, for the web viewer
cad/explode_viewer.html) and a few renders.
"""

import json
import math
from pathlib import Path

import bpy
from mathutils import Vector

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "build" / "explode"
MM = 0.001
meta = json.loads((OUT / "explode.json").read_text())

bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.unit_settings.system = "METRIC"
scene.unit_settings.length_unit = "MILLIMETERS"


def srgb_to_linear(c):
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


materials = {}


def material(rgb, alpha, metal):
    key = (tuple(rgb), alpha, metal)
    if key in materials:
        return materials[key]
    m = bpy.data.materials.new(f"mat_{len(materials)}")
    m.use_nodes = True
    bsdf = m.node_tree.nodes["Principled BSDF"]
    bsdf.inputs["Base Color"].default_value = (*[srgb_to_linear(c) for c in rgb], 1.0)
    bsdf.inputs["Roughness"].default_value = 0.35 if metal else 0.55
    bsdf.inputs["Metallic"].default_value = 0.9 if metal else 0.0
    bsdf.inputs["Alpha"].default_value = alpha
    if alpha < 1.0:
        m.surface_render_method = "BLENDED"
    m.diffuse_color = (*[srgb_to_linear(c) for c in rgb], alpha)
    materials[key] = m
    return m


collections = {}
objs = []
for it in meta:
    bpy.ops.wm.stl_import(filepath=str(OUT / it["stl"]))
    ob = bpy.context.selected_objects[0]
    ob.name = it["id"]
    ob.data.name = it["id"]
    # mesh in mm, pelvis frame: origin to the piece centre so the offset animates a clean location
    cx, cy, cz = it["centre"]
    ob.data.transform(__import__("mathutils").Matrix.Translation((-cx, -cy, -cz)))
    ob.scale = (MM, MM, MM)
    ob.location = (cx * MM, cy * MM, cz * MM)
    ob.data.materials.append(material(it["color"], it["opacity"], it["id"].startswith("bearing")))
    ob["rotulo"] = it["label"]
    g = it["group"]
    if g not in collections:
        col = bpy.data.collections.new(g)
        scene.collection.children.link(col)
        collections[g] = col
    for c in ob.users_collection:
        c.objects.unlink(ob)
    collections[g].objects.link(ob)
    bpy.ops.object.shade_auto_smooth() if hasattr(bpy.ops.object, "shade_auto_smooth") else None
    objs.append((ob, it))

# GLB, assembled (the web viewer applies the offsets itself)
bpy.ops.object.select_all(action="SELECT")
bpy.ops.export_scene.gltf(filepath=str(OUT / "cogu.glb"), export_format="GLB", use_selection=True,
                          export_extras=True, export_apply=False)
# the artifact host does not serve .glb: the viewer reads the same bytes as base64 text
import base64
(OUT / "cogu.glb.txt").write_text(base64.b64encode((OUT / "cogu.glb").read_bytes()).decode())

# explode animation: frame 1 assembled, frame 60 exploded
scene.frame_start, scene.frame_end = 1, 60
for ob, it in objs:
    base = Vector(ob.location)
    ob.keyframe_insert("location", frame=1)
    ob.location = base + Vector(it["offset"]) * MM
    ob.keyframe_insert("location", frame=60)
    ob.location = base

# camera + light + world
world = bpy.data.worlds.new("world")
scene.world = world
world.use_nodes = True
world.node_tree.nodes["Background"].inputs["Color"].default_value = (0.95, 0.95, 0.96, 1)
world.node_tree.nodes["Background"].inputs["Strength"].default_value = 0.9
sun = bpy.data.objects.new("sol", bpy.data.lights.new("sol", "SUN"))
sun.data.energy = 3.0
sun.rotation_euler = (math.radians(50), math.radians(10), math.radians(30))
scene.collection.objects.link(sun)
cam = bpy.data.objects.new("camera", bpy.data.cameras.new("camera"))
cam.data.type = "ORTHO"
scene.collection.objects.link(cam)
scene.camera = cam

scene.render.engine = "BLENDER_EEVEE_NEXT" if "BLENDER_EEVEE_NEXT" in [e.identifier for e in
                                                                       bpy.types.RenderSettings.bl_rna.properties["engine"].enum_items] else "BLENDER_EEVEE"
scene.render.resolution_x, scene.render.resolution_y = 1400, 1800
scene.render.film_transparent = False
scene.view_settings.view_transform = "Standard"


def aim(direction, frame, name, ortho):
    scene.frame_set(frame)
    target = Vector((0, 0, 0.26)) if frame == 60 else Vector((0, 0, 0.0))
    d = Vector(direction).normalized()
    cam.location = target + d * 2.0
    cam.rotation_euler = (-d).to_track_quat("-Z", "Y").to_euler()
    cam.data.ortho_scale = ortho
    scene.render.filepath = str(OUT / f"{name}.png")
    bpy.ops.render.render(write_still=True)


aim((1.0, 0.75, 0.45), 60, "explodido_frente", 1.7)
aim((-1.0, -0.6, 0.35), 60, "explodido_tras", 1.7)
aim((1.0, 0.0, 0.0), 60, "explodido_lado", 1.7)
aim((1.0, 0.75, 0.45), 1, "montado", 0.75)
scene.frame_set(60)
bpy.ops.wm.save_as_mainfile(filepath=str(OUT / "cogu_explodido.blend"))
print("ok", OUT)
