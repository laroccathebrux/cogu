"""Blender renders for the assembly guide (see cad/assembly_guide.py):

    /Applications/Blender.app/Contents/MacOS/Blender -b -P cad/assembly_guide_blender.py [-- --only 3 | --map]

Reads build/explode/explode.json (pieces) and build/guide/steps.json; writes build/guide/step_NN.jpg,
thumb_<key>.png, final.jpg, servo_map.jpg + servo_map_servos.png (the whole robot from behind, and its servos
alone on a transparent layer),
arrows.json (each arrow's ends in normalised image coordinates) and servos.json (where each servo lands in the
step pictures and in the map, same coordinates).
"""

import json
import math
import sys
from pathlib import Path

import bpy
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Matrix, Vector

ROOT = Path(__file__).resolve().parent.parent
EXP = ROOT / "build" / "explode"
OUT = ROOT / "build" / "guide"
MM = 0.001
RES = (1630, 1000)
argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
ONLY = int(argv[argv.index("--only") + 1]) if "--only" in argv else None
MAP_ONLY = "--map" in argv          # only the servo ID map

meta = {m["id"]: m for m in json.loads((EXP / "explode.json").read_text())}
guide = json.loads((OUT / "steps.json").read_text())

bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene


def lin(c):
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


mats = {}


def material(rgb, alpha, metal):
    key = (tuple(rgb), alpha, metal)
    if key not in mats:
        m = bpy.data.materials.new(f"m{len(mats)}")
        m.use_nodes = True
        b = m.node_tree.nodes["Principled BSDF"]
        b.inputs["Base Color"].default_value = (*[lin(c) for c in rgb], 1)
        b.inputs["Roughness"].default_value = 0.35 if metal else 0.6
        b.inputs["Metallic"].default_value = 0.85 if metal else 0.0
        b.inputs["Alpha"].default_value = alpha
        if alpha < 1:
            m.surface_render_method = "BLENDED"
        mats[key] = m
    return mats[key]


objs = {}
for pid, it in meta.items():
    bpy.ops.wm.stl_import(filepath=str(EXP / it["stl"]))
    ob = bpy.context.selected_objects[0]
    ob.name = pid
    c = Vector(it["centre"])
    ob.data.transform(Matrix.Translation(-c))
    ob.scale = (MM, MM, MM)
    ob.data.materials.append(material(it["color"], it["opacity"], pid.startswith("bearing")))
    objs[pid] = ob

# look: white ground, soft light, ink outlines (freestyle)
world = bpy.data.worlds.new("w")
scene.world = world
world.use_nodes = True
# the camera sees a pure white ground; the parts are lit by a softer grey
nt = world.node_tree
bg = nt.nodes["Background"]
bg.inputs["Color"].default_value = (1, 1, 1, 1)
bg.inputs["Strength"].default_value = 0.75
white = nt.nodes.new("ShaderNodeBackground")
white.inputs["Color"].default_value = (1, 1, 1, 1)
white.inputs["Strength"].default_value = 1.0
lp = nt.nodes.new("ShaderNodeLightPath")
mix = nt.nodes.new("ShaderNodeMixShader")
nt.links.new(lp.outputs["Is Camera Ray"], mix.inputs[0])
nt.links.new(bg.outputs[0], mix.inputs[1])
nt.links.new(white.outputs[0], mix.inputs[2])
nt.links.new(mix.outputs[0], nt.nodes["World Output"].inputs["Surface"])
sun = bpy.data.objects.new("sun", bpy.data.lights.new("sun", "SUN"))
sun.data.energy = 2.6
scene.collection.objects.link(sun)
cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam"))
cam.data.type = "ORTHO"
cam.data.clip_start, cam.data.clip_end = 0.001, 10.0
scene.collection.objects.link(cam)
scene.camera = cam
engines = [e.identifier for e in bpy.types.RenderSettings.bl_rna.properties["engine"].enum_items]
scene.render.engine = "BLENDER_EEVEE_NEXT" if "BLENDER_EEVEE_NEXT" in engines else "BLENDER_EEVEE"
scene.view_settings.view_transform = "Standard"
scene.render.use_freestyle = True
scene.render.line_thickness_mode = "ABSOLUTE"
scene.render.line_thickness = 1.3
vl = scene.view_layers[0]
fs = vl.freestyle_settings
ls = fs.linesets[0] if len(fs.linesets) else fs.linesets.new("ink")
ls.select_by_visibility = True
ls.select_silhouette = ls.select_border = ls.select_crease = True
if ls.linestyle is None:
    ls.linestyle = bpy.data.linestyles.new("ink")
ls.linestyle.color = (0.11, 0.13, 0.17)
ls.linestyle.thickness = 1.3
fs.crease_angle = math.radians(140)


def place(pid, disp):
    c = Vector(meta[pid]["centre"]) + Vector(disp)
    objs[pid].location = c * MM


def aim_and_fit(direction, extra_points, res, margin):
    """Orthographic camera along `direction` (towards the scene), framing every visible object + extra points."""
    d = Vector(direction).normalized()
    rot = (-d).to_track_quat("-Z", "Y")
    R = rot.to_matrix()
    Rt = R.transposed()
    bpy.context.view_layer.update()
    pts = []
    for ob in objs.values():
        if not ob.hide_render:
            pts += [ob.matrix_world @ Vector(c) for c in ob.bound_box]
    pts += extra_points
    loc = [Rt @ p for p in pts]
    xs, ys, zs = [p.x for p in loc], [p.y for p in loc], [p.z for p in loc]
    cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
    w, h = max(xs) - min(xs), max(ys) - min(ys)
    aspect = res[0] / res[1]
    scene.render.resolution_x, scene.render.resolution_y = res
    cam.data.ortho_scale = max(w, h * aspect) * margin if aspect >= 1 else max(w / aspect, h) * margin
    cam.rotation_euler = rot.to_euler()
    cam.location = R @ Vector((cx, cy, max(zs) + 1.0))
    # light from the camera's upper left
    sun.rotation_euler = (R @ Matrix.Rotation(math.radians(-35), 3, "X") @ Matrix.Rotation(math.radians(25), 3, "Y")).to_euler()
    bpy.context.view_layer.update()


def project(p):
    v = world_to_camera_view(scene, cam, p)
    return [round(v.x, 4), round(v.y, 4)]


def render(path, fmt):
    scene.render.image_settings.file_format = fmt
    if fmt == "JPEG":
        scene.render.image_settings.quality = 88
        scene.render.film_transparent = False
        scene.render.image_settings.color_mode = "RGB"
    else:
        scene.render.film_transparent = True
        scene.render.image_settings.color_mode = "RGBA"
    scene.render.filepath = str(path)
    bpy.ops.render.render(write_still=True)


def centre_of(ids, disp_of):
    pts = [Vector(meta[i]["centre"]) + Vector(disp_of(i)) for i in ids]
    return sum(pts, Vector()) / len(pts) * MM


arrows_path = OUT / "arrows.json"
arrows = json.loads(arrows_path.read_text()) if ((ONLY or MAP_ONLY) and arrows_path.exists()) else {}
arrows["_resolution"] = list(RES)
servos_path = OUT / "servos.json"
servo_px = json.loads(servos_path.read_text()) if ((ONLY or MAP_ONLY) and servos_path.exists()) else {}
MAP_RES = (1376, 1600)

for s in guide["steps"]:
    if MAP_ONLY or (ONLY and s["n"] != ONLY):
        continue
    for ob in objs.values():
        ob.hide_render = True
    moving = {}
    for mv in s["moves"]:
        for i in mv["ids"]:
            moving[i] = mv
    for pid, disp in s["show"].items():
        mv = moving.get(pid)
        d = Vector(disp) + (Vector(mv["frm"]) if mv and mv["frm"] else Vector())
        place(pid, d)
        objs[pid].hide_render = False
    targets, arr = [], []
    for mv in s["moves"]:
        if not mv["frm"]:
            continue
        ids = [i for i in mv["ids"] if i in s["show"]]
        a = centre_of(ids, lambda i: Vector(mv["disp"]) + Vector(mv["frm"]))
        b = centre_of(ids, lambda i: Vector(mv["disp"]))
        targets.append(b)
        arr.append((a, b))
    aim_and_fit(s["view"], targets, RES, 1.12)
    arrows[str(s["n"])] = [{"from": project(a), "to": project(b)} for a, b in arr]
    # where the servos of this step are drawn (for the ID callouts)
    servo_px[str(s["n"])] = {pid: project(objs[pid].location) for pid in s.get("tag", []) if pid in s["show"]}
    render(OUT / f"step_{s['n']:02d}.jpg", "JPEG")

if (MAP_ONLY or not ONLY) and "servo_map" in guide:
    # the servo ID map: whole robot at q = 0 from behind, every printed part plain white; then the servos alone on
    # a transparent layer with the same camera, which the PDF stacks on top (an X-ray: servos inside housings show)
    sm = guide["servo_map"]
    white = material((0.97, 0.97, 0.97), 1.0, False)
    swapped = {}
    for pid, ob in objs.items():
        ob.hide_render = pid in sm["hide"]
        place(pid, (0, 0, 0))
        if "_servo_" not in pid:
            swapped[pid] = ob.data.materials[0]
            ob.data.materials[0] = white
    aim_and_fit(sm["view"], [], MAP_RES, 1.10)
    servo_px["map"] = {pid: project(objs[pid].location) for pid in sm["servos"]}
    servo_px["map_resolution"] = list(MAP_RES)
    render(OUT / "servo_map.jpg", "JPEG")
    for pid, ob in objs.items():
        ob.hide_render = pid not in sm["servos"]
    render(OUT / "servo_map_servos.png", "PNG")
    for pid, m in swapped.items():
        objs[pid].data.materials[0] = m

if not ONLY and not MAP_ONLY:
    # finished robot
    for pid in objs:
        objs[pid].hide_render = False
        place(pid, (0, 0, 0))
    aim_and_fit((1.0, 0.7, 0.35), [], (1000, 1300), 1.06)
    render(OUT / "final.jpg", "JPEG")
    # part thumbnails
    for key, pid in guide["thumbs"].items():
        for ob in objs.values():
            ob.hide_render = True
        objs[pid].hide_render = False
        place(pid, (0, 0, 0))
        aim_and_fit((1.0, 0.75, 0.55), [], (360, 360), 1.08)
        render(OUT / f"thumb_{key}.png", "PNG")

arrows_path.write_text(json.dumps(arrows, indent=1))
servos_path.write_text(json.dumps(servo_px, indent=1))
print("ok", OUT)
