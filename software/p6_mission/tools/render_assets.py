"""Render the dashboard pictures from the team's Rev G CAD with Blender (pip install bpy, Python 3.11).

python render_assets.py <engineering package folder> <output folder> [preview]
Geometry is the CAD geometry. Water, dock, light, colours and the bottle are illustrative.
"""
import json
import math
import sys
from pathlib import Path

import bpy
from mathutils import Matrix, Vector

PKG, OUT, PREVIEW = Path(sys.argv[1]), Path(sys.argv[2]), "preview" in sys.argv
ONLY = [a.split("=")[1] for a in sys.argv if a.startswith("only=")]
CAD = PKG / "01_Final_CAD"
WATERLINE = 0.126
BASE_X = 0.70                  # CAD x of the ROS base_link
SKIP = ("wing_panel", "hull_mould_envelope", "keepout", "battery_fwd", "solar", "oil", "imu", "elec_contents")
COLOR = {"HUL": "E9EEF1", "FRM": "8E99A3", "WNG": "E8A33A", "DEF": "BFC8CF", "CNV": "39444F", "BIN": "2E6B5E",
         "PRP": "2A2F35", "BAT": "4A5560", "ELE": "D9DFE3", "SEN": "2B3137", "EXT": "F3F6F7", "BRD": "1668A8", "STR": "7B8289"}


def linear(hexa):
    values = [int(hexa[i:i + 2], 16) / 255 for i in (0, 2, 4)]
    return (*[v / 12.92 if v <= .04045 else ((v + .055) / 1.055) ** 2.4 for v in values], 1)


def material(name, hexa, rough=.45, metal=0.0, **inputs):
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = linear(hexa)
    b.inputs["Roughness"].default_value, b.inputs["Metallic"].default_value = rough, metal
    for k, v in inputs.items():
        b.inputs[k.replace("_", " ")].default_value = v
    return m


def add_stl(path, hexa, collection):
    bpy.ops.wm.stl_import(filepath=str(path), global_scale=.001)
    o = bpy.context.selected_objects[0]
    o.data.transform(Matrix.Translation((-BASE_X, 0, 0)) @ o.matrix_world)    # bake the mm to m scale
    o.matrix_world = Matrix.Identity(4)
    metal = .7 if hexa == COLOR["FRM"] else 0
    o.data.materials.append(material("c" + hexa, hexa, .35 if metal else .42, metal))
    if len(o.data.polygons) < 150000:
        bpy.ops.object.shade_auto_smooth(angle=math.radians(28))
    for c in o.users_collection:
        c.objects.unlink(o)
    collection.objects.link(o)
    return o


def collection(name):
    c = bpy.data.collections.new(name)
    bpy.context.scene.collection.children.link(c)
    return c


def build_robot():
    body, wings = collection("body"), {"port": [], "stbd": []}
    for f in sorted((CAD / "STL").glob("*.stl")):
        part, name = f.stem.split("_", 1)
        group = part.split("-")[1]
        if group in ("OIL", "SOL", "BATF") or any(s in name for s in SKIP):
            continue
        add_stl(f, "D8413A" if name == "estop" else COLOR.get(group, "B8C0C6"), body)
    parts = json.loads((PKG / "03_Engineering_Calculations/results/revg_cad.json").read_text())["parts"]
    for name, info in parts.items():
        f = CAD / "STEP/optimized" / f"{info['pn']}_{name}.stl"
        if not f.exists() or info["cfg"] not in ("A", "B"):
            continue
        if name.startswith("wing_insert"):
            hexa = "2F6F9E"
        elif name.startswith(("wing_frame", "wing_hub")):
            hexa = COLOR["WNG"]
        elif "window" in name:
            hexa = "22303B"
        else:
            hexa = COLOR.get(info["grp"], "8A939B")
        o = add_stl(f, hexa, body)
        if name.startswith(("wing_insert", "wing_frame", "wing_hub")):
            wings["port" if name.endswith("port") else "stbd"].append(o)
    add_stl(CAD / "STEP/vision_variant/AQ3-BRD-003_riva_lettering_roof.stl", COLOR["BRD"], body)
    return body, wings


def set_wings(wings, position):
    """0 = stowed, 1 = open 30 degrees. The CAD parts are drawn open."""
    for side, sign in (("port", 1), ("stbd", -1)):
        pivot = Vector((1.65 - BASE_X, sign * .515, 0))
        turn = Matrix.Rotation(sign * math.radians(150 * (1 - position)), 4, "Z")
        for o in wings[side]:
            o.matrix_world = Matrix.Translation(pivot) @ turn @ Matrix.Translation(-pivot)


def water(size, deep, light, scale, strength):
    bpy.ops.mesh.primitive_plane_add(size=size, location=(0, 0, WATERLINE))
    o = bpy.context.object
    m = material("water", deep, .12)
    m.node_tree.nodes["Principled BSDF"].inputs["IOR"].default_value = 1.33
    t, b = m.node_tree, m.node_tree.nodes["Principled BSDF"]
    new, link = t.nodes.new, t.links.new
    pos = new("ShaderNodeNewGeometry")
    patches, ripples, fine = new("ShaderNodeTexNoise"), new("ShaderNodeTexNoise"), new("ShaderNodeTexNoise")
    patches.inputs["Scale"].default_value = .22
    ripples.inputs["Scale"].default_value, ripples.inputs["Detail"].default_value = scale, 4
    ripples.inputs["Distortion"].default_value = .6
    fine.inputs["Scale"].default_value, fine.inputs["Detail"].default_value = scale * 4, 3
    for n in (patches, ripples, fine):
        link(pos.outputs["Position"], n.inputs["Vector"])
    ramp = new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].position, ramp.color_ramp.elements[1].position = .3, .75
    ramp.color_ramp.elements[0].color, ramp.color_ramp.elements[1].color = linear(deep), linear(light)
    link(patches.outputs["Fac"], ramp.inputs["Fac"])
    link(ramp.outputs["Color"], b.inputs["Base Color"])
    add = new("ShaderNodeMath")
    add.operation = "MULTIPLY_ADD"
    add.inputs[1].default_value = .25
    link(fine.outputs["Fac"], add.inputs[0])
    link(ripples.outputs["Fac"], add.inputs[2])
    bump = new("ShaderNodeBump")
    bump.inputs["Strength"].default_value, bump.inputs["Distance"].default_value = strength, .06
    link(add.outputs["Value"], bump.inputs["Height"])
    link(bump.outputs["Normal"], b.inputs["Normal"])
    o.data.materials.append(m)
    return o


def sun(energy, rotation, angle=3):
    d = bpy.data.lights.new("sun", "SUN")
    d.energy, d.angle, d.color = energy, math.radians(angle), (1, .95, .88)
    o = bpy.data.objects.new("sun", d)
    o.rotation_euler = [math.radians(a) for a in rotation]
    bpy.context.scene.collection.objects.link(o)


def sky(top, horizon, strength):
    w = bpy.context.scene.world or bpy.data.worlds.new("w")
    bpy.context.scene.world = w
    w.use_nodes = True
    t = w.node_tree
    bg = t.nodes["Background"]
    coord, split, ramp = (t.nodes.new(n) for n in ("ShaderNodeTexCoord", "ShaderNodeSeparateXYZ", "ShaderNodeValToRGB"))
    ramp.color_ramp.elements[0].color, ramp.color_ramp.elements[1].color = linear(horizon), linear(top)
    ramp.color_ramp.elements[1].position = .6
    t.links.new(coord.outputs["Generated"], split.inputs["Vector"])
    t.links.new(split.outputs["Z"], ramp.inputs["Fac"])
    t.links.new(ramp.outputs["Color"], bg.inputs["Color"])
    bg.inputs["Strength"].default_value = strength


def camera(location, target=None, ortho=None, lens=None):
    d = bpy.data.cameras.new("cam")
    o = bpy.data.objects.new("cam", d)
    bpy.context.scene.collection.objects.link(o)
    o.location = location
    if ortho:
        d.type, d.ortho_scale = "ORTHO", ortho
    if target:
        o.rotation_euler = (Vector(target) - Vector(location)).to_track_quat("-Z", "Y").to_euler()
    if lens:
        d.lens = lens
    d.clip_end = 2000
    bpy.context.scene.camera = o
    return o


def render(name, w, h, samples, alpha=False):
    if ONLY and not any(name.startswith(o) for o in ONLY):
        return
    s = bpy.context.scene
    s.render.engine = "CYCLES"
    s.cycles.samples, s.cycles.use_denoising = (12 if PREVIEW else samples), True
    s.render.resolution_x, s.render.resolution_y = w, h
    s.render.resolution_percentage = 45 if PREVIEW else 100
    s.render.film_transparent = alpha
    s.view_settings.view_transform = "AgX"
    s.render.image_settings.file_format = "PNG" if alpha else "JPEG"
    s.render.image_settings.color_mode = "RGBA" if alpha else "RGB"
    s.render.image_settings.quality = 88
    s.render.filepath = str(OUT / name)
    bpy.ops.render.render(write_still=True)


def fresh():
    bpy.ops.wm.read_factory_settings(use_empty=True)


def bottle(loc=(0, 0, 0), direction=0):
    """A floating plastic bottle, 0.24 m long, lying along +Y before rotation."""
    pts = [(0, 0), (.032, 0), (.036, .008), (.036, .05), (.033, .06), (.036, .07), (.036, .14), (.03, .17), (.014, .2), (.013, .215)]
    verts, faces, n = [], [], 40
    for r, y in pts:
        verts += [(r * math.cos(2 * math.pi * i / n), y - .11, r * math.sin(2 * math.pi * i / n)) for i in range(n)]
    for k in range(len(pts) - 1):
        faces += [(k * n + i, k * n + (i + 1) % n, (k + 1) * n + (i + 1) % n, (k + 1) * n + i) for i in range(n)]
    mesh = bpy.data.meshes.new("bottle")
    mesh.from_pydata(verts, [], faces)
    o = bpy.data.objects.new("bottle", mesh)
    mesh.materials.append(material("pet", "BFE3E8", .12))
    bpy.ops.mesh.primitive_cylinder_add(radius=.017, depth=.025, location=(0, .115, 0), rotation=(math.pi / 2, 0, 0))
    cap = bpy.context.object
    cap.data.materials.append(material("cap", "E4572E", .4))
    bpy.ops.mesh.primitive_cylinder_add(radius=.0372, depth=.06, location=(0, -.005, 0), rotation=(math.pi / 2, 0, 0), vertices=48)
    label = bpy.context.object
    label.data.materials.append(material("label", "F2F5F7", .5))
    bpy.context.scene.collection.objects.link(o)
    for p in mesh.polygons:
        p.use_smooth = True
    for x in (cap, label):
        for p in x.data.polygons:
            p.use_smooth = len(p.vertices) == 4
    m = Matrix.Translation(loc) @ Matrix.Rotation(direction, 4, "Z")
    for x in (o, cap, label):
        x.matrix_world = m @ x.matrix_world


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    # 1. Robot on the water, five wing positions
    fresh()
    _, wings = build_robot()
    water(400, "0E3D4C", "17566A", 3.2, .35)
    sky("6FA6C9", "DDE9EE", .75)
    sun(4.6, (48, 0, 60))
    camera((4.15, -2.75, 2.35), (.3, 0, .2), lens=60)
    for i in range(5):
        set_wings(wings, i / 4)
        render(f"robot_{i}.jpg", 1000, 620, 72)
    # 2. The same robot from above, cut out for the map
    for o in list(bpy.data.objects):
        if o.name.startswith("Plane"):
            bpy.data.objects.remove(o)
    camera((0, 0, 10), (0, 0, 0), ortho=3.0)
    bpy.context.scene.camera.rotation_euler = (0, 0, 0)
    for i in range(5):
        set_wings(wings, i / 4)
        render(f"top_{i}.png", 300, 300, 40, alpha=True)
    # 3. Pond from above: exactly 17.5 m x 12 m, world x -2..15.5, y -2.4..9.6
    fresh()
    water(60, "1B5866", "2F7F8A", 1.4, .5)
    sky("8FB9D3", "DDE9EE", .8)
    sun(3.2, (52, 0, 140), 1)
    wood = material("wood", "A58A68", .7)
    for i in range(9):
        bpy.ops.mesh.primitive_cube_add(size=1, location=(-1.52, -1.0 + i * .25, .4), scale=(.96, .225, .06))
        bpy.context.object.data.materials.append(wood)
    camera((6.75, 3.6, 30), (6.75, 3.6, 0), ortho=17.5)
    bpy.context.scene.camera.rotation_euler = (0, 0, 0)
    render("pond.jpg", 1400, 960, 48)
    # 4. View from the simulated camera: 70 deg wide, horizon at row 180 of 480 like mock_vision.py
    fresh()
    water(900, "0F4150", "1B6274", 1.5, .3)
    sky("7FB0D0", "E3ECEF", .85)
    sun(2.6, (55, 0, 60))
    bank = material("bank", "4E6B4A", .95)
    for i in range(150):
        a, r = math.radians(-75 + i), 95 + 8 * math.sin(i * 1.7)
        bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=3, radius=1, location=(r * math.cos(a), r * math.sin(a), 0),
                                              scale=(3.5, 3.5, 2.2 + 1.6 * abs(math.sin(i * 2.3)) + .8 * math.sin(i * .37)))
        bpy.context.object.data.materials.append(bank)
    c = camera((0, 0, WATERLINE + .5), (10, 0, WATERLINE + .5))
    c.data.angle = math.radians(70)
    c.data.shift_y = -60 / 640
    render("camera.jpg", 960, 720, 64)
    # 5. Floating bottle cut-outs, from the camera and from above
    fresh()
    sky("9CC3DA", "E3ECEF", 1)
    sun(3, (45, 0, 120))
    bottle(direction=math.radians(115))
    camera((0, -1, .28), (0, 0, 0), ortho=.27)
    render("bottle.png", 240, 240, 48, alpha=True)
    camera((0, 0, 3), (0, 0, 0), ortho=.27)
    render("bottle_top.png", 120, 120, 48, alpha=True)


main()
