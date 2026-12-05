# Cena: alvo de competicao de arco e flecha (aneis vermelho/branco, mosca vermelha)
# Cena inicial (so estetica, NAO usada no dataset): 3 alvos de palha em cavaletes, flechas, grama e arvores.
# Uso: blender --background --factory-startup --python cena_cosmetica.py -- [--preview] [--out DIR]
# Gera alvo_arco_e_flecha.png e .blend em scripts/alvos/saida (ou em --out). O video de teste
# (video/gerar_video.py) reaproveita esta cena como campo de tiro, sem as flechas.
import bpy, bmesh, math, os, sys, random
from mathutils import Vector, Matrix, Euler, Quaternion

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
PREVIEW = "--preview" in argv
OUT_DIR = argv[argv.index("--out") + 1] if "--out" in argv else os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "saida")
BASE = "alvo_arco_e_flecha"
random.seed(7)

scene = bpy.context.scene
for ob in list(bpy.data.objects):
    bpy.data.objects.remove(ob, do_unlink=True)
coll = scene.collection

# ------------------------------------------------------------------ helpers
def new_mat(name):
    m = bpy.data.materials.new(name)
    try:
        m.use_nodes = True
    except Exception:
        pass
    nt = m.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    nt.links.new(bsdf.outputs[0], out.inputs["Surface"])
    return m, nt, bsdf

def set_in(node, name, value):
    try:
        node.inputs[name].default_value = value
    except (KeyError, TypeError):
        pass

def simple_mat(name, color, rough=0.5, metallic=0.0, spec=None):
    m, nt, b = new_mat(name)
    set_in(b, "Base Color", (*color, 1))
    set_in(b, "Roughness", rough)
    set_in(b, "Metallic", metallic)
    if spec is not None:
        set_in(b, "Specular IOR Level", spec)
    return m

class G:
    """Pequeno construtor de grafos de nos."""
    def __init__(self, nt):
        self.nt, self.N, self.L = nt, nt.nodes, nt.links
    def link(self, a, b):
        self.L.new(a, b)
    def math(self, op, a, b=None):
        n = self.N.new("ShaderNodeMath"); n.operation = op
        for i, v in enumerate((a, b)):
            if v is None:
                continue
            if isinstance(v, (int, float)):
                n.inputs[i].default_value = v
            else:
                self.L.new(v, n.inputs[i])
        return n.outputs[0]
    def ramp(self, fac, stops, interp="LINEAR"):
        n = self.N.new("ShaderNodeValToRGB")
        cr = n.color_ramp; cr.interpolation = interp
        els = cr.elements
        (p0, c0), (p1, c1) = stops[0], stops[-1]
        els[0].position, els[0].color = p0, (*c0, 1)
        els[1].position, els[1].color = p1, (*c1, 1)
        for p, c in stops[1:-1]:
            e = els.new(p); e.color = (*c, 1)
        self.L.new(fac, n.inputs["Fac"])
        return n.outputs["Color"]
    def noise(self, vec, scale, detail=4.0, rough=0.5, distortion=0.0):
        n = self.N.new("ShaderNodeTexNoise")
        if vec is not None:
            self.L.new(vec, n.inputs["Vector"])
        set_in(n, "Scale", scale); set_in(n, "Detail", detail)
        set_in(n, "Roughness", rough); set_in(n, "Distortion", distortion)
        return n.outputs["Fac"]
    def bump(self, height, strength, dist=0.01):
        n = self.N.new("ShaderNodeBump")
        set_in(n, "Strength", strength); set_in(n, "Distance", dist)
        self.L.new(height, n.inputs["Height"])
        return n.outputs["Normal"]
    def objcoord(self):
        return self.N.new("ShaderNodeTexCoord").outputs["Object"]

def mesh_obj(name, bm, mat=None, parent=None, loc=(0, 0, 0), rot=(0, 0, 0), smooth=False):
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me); bm.free()
    if smooth:
        for p in me.polygons:
            p.use_smooth = True
        try:
            me.set_sharp_from_angle(angle=math.radians(40))
        except Exception:
            pass
    ob = bpy.data.objects.new(name, me)
    coll.objects.link(ob)
    if mat:
        me.materials.append(mat)
    if parent:
        ob.parent = parent
    ob.location = loc
    ob.rotation_euler = rot
    return ob

def cyl(r, depth, segs=64):
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=segs,
                          radius1=r, radius2=r, depth=depth)
    return bm

def box(sx, sy, sz):
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    bmesh.ops.scale(bm, vec=(sx, sy, sz), verts=bm.verts)
    return bm

def empty(name, loc=(0, 0, 0), parent=None):
    e = bpy.data.objects.new(name, None)
    coll.objects.link(e)
    e.empty_display_size = 0.25
    e.location = loc
    if parent:
        e.parent = parent
    return e

def beam(name, p1, p2, w, t, mat):
    p1, p2 = Vector(p1), Vector(p2)
    d = p2 - p1
    ob = mesh_obj(name, box(w, t, d.length), mat)
    ob.location = (p1 + p2) / 2
    ob.rotation_mode = "QUATERNION"
    ob.rotation_quaternion = d.normalized().to_track_quat("Z", "Y")
    return ob

# ------------------------------------------------------------------ materiais
FACE_R = 0.61          # face de 122 cm
N_RINGS = 10
RED = (0.62, 0.012, 0.012)
WHITE = (0.82, 0.82, 0.79)
BLACK = (0.012, 0.012, 0.012)

def face_material():
    m, nt, bsdf = new_mat("Alvo_Face")
    g = G(nt)
    oc = g.objcoord()
    sep = g.N.new("ShaderNodeSeparateXYZ"); g.link(oc, sep.inputs[0])
    comb = g.N.new("ShaderNodeCombineXYZ")
    g.link(sep.outputs[0], comb.inputs[0]); g.link(sep.outputs[1], comb.inputs[1])
    ln = g.N.new("ShaderNodeVectorMath"); ln.operation = "LENGTH"
    g.link(comb.outputs[0], ln.inputs[0])
    r = ln.outputs["Value"]

    w = FACE_R / N_RINGS
    lw = 0.0009                                   # meia-largura da linha preta (m)
    t = g.math("DIVIDE", r, w)
    k = g.math("FLOOR", t)                        # 0 = mosca
    par = g.math("MODULO", k, 2.0)                # 0 -> vermelho, 1 -> branco
    outside = g.math("GREATER_THAN", r, FACE_R)   # margem do papel = branco
    par = g.math("MAXIMUM", par, outside)
    fr = g.math("FRACT", t)
    d = g.math("MINIMUM", fr, g.math("SUBTRACT", 1.0, fr))
    line = g.math("LESS_THAN", d, lw / w)
    line = g.math("MULTIPLY", line, g.math("LESS_THAN", r, FACE_R + lw))
    xring = g.math("LESS_THAN", g.math("ABSOLUTE", g.math("SUBTRACT", r, w / 2)), lw * 0.7)
    line = g.math("MAXIMUM", line, xring)

    # furinhos de flechas antigas, concentrados perto do centro
    vor = g.N.new("ShaderNodeTexVoronoi")
    try:
        vor.voronoi_dimensions = "2D"
    except Exception:
        pass
    g.link(comb.outputs[0], vor.inputs["Vector"])
    set_in(vor, "Scale", 16.0)
    hole = g.math("LESS_THAN", vor.outputs["Distance"], 0.0028 * 16.0)
    hole = g.math("MULTIPLY", hole, g.math("GREATER_THAN", vor.outputs["Color"], 0.60))
    hole = g.math("MULTIPLY", hole, g.math("LESS_THAN", r, 0.30))
    dark = g.math("MAXIMUM", line, hole)

    v = g.math("MULTIPLY", g.math("SUBTRACT", 1.0, dark),
               g.math("ADD", 0.5, g.math("MULTIPLY", par, 0.5)))
    col = g.ramp(v, [(0.0, BLACK), (0.4, RED), (0.9, WHITE)], interp="CONSTANT")
    g.link(col, bsdf.inputs["Base Color"])
    set_in(bsdf, "Roughness", 0.72)
    set_in(bsdf, "Specular IOR Level", 0.3)
    g.link(g.bump(g.noise(oc, 350.0, 2.0), 0.04), bsdf.inputs["Normal"])
    return m

def straw_material():
    m, nt, bsdf = new_mat("Palha")
    g = G(nt)
    oc = g.objcoord()
    mp = g.N.new("ShaderNodeMapping"); g.link(oc, mp.inputs["Vector"])
    mp.inputs["Scale"].default_value = (1.0, 1.0, 5.0)
    n = g.noise(mp.outputs[0], 18.0, 10.0, 0.62, 1.2)
    col = g.ramp(n, [(0.30, (0.30, 0.19, 0.05)), (0.55, (0.52, 0.36, 0.11)), (0.75, (0.68, 0.52, 0.20))])
    g.link(col, bsdf.inputs["Base Color"])
    set_in(bsdf, "Roughness", 0.92)
    g.link(g.bump(g.noise(mp.outputs[0], 90.0, 8.0, 0.7, 2.0), 0.55), bsdf.inputs["Normal"])
    return m

def wood_material():
    m, nt, bsdf = new_mat("Madeira")
    g = G(nt)
    n = g.noise(g.objcoord(), 9.0, 6.0, 0.6, 3.0)
    col = g.ramp(n, [(0.35, (0.10, 0.045, 0.018)), (0.65, (0.24, 0.12, 0.05))])
    g.link(col, bsdf.inputs["Base Color"])
    set_in(bsdf, "Roughness", 0.65)
    return m

def grass_material():
    m, nt, bsdf = new_mat("Grama")
    g = G(nt)
    oc = g.objcoord()
    big = g.noise(oc, 0.35, 6.0, 0.6)
    col = g.ramp(big, [(0.35, (0.030, 0.075, 0.012)), (0.65, (0.085, 0.16, 0.025))])
    # faixas de grama cortada
    wave = g.N.new("ShaderNodeTexWave"); g.link(oc, wave.inputs["Vector"])
    set_in(wave, "Scale", 0.22); set_in(wave, "Distortion", 0.0)
    try:
        wave.bands_direction = "X"
    except Exception:
        pass
    stripe = g.math("GREATER_THAN", wave.outputs["Fac"], 0.5)
    hsv = g.N.new("ShaderNodeHueSaturation")
    g.link(col, hsv.inputs["Color"])
    g.link(g.math("ADD", 0.95, g.math("MULTIPLY", stripe, 0.09)), hsv.inputs["Value"])
    g.link(hsv.outputs["Color"], bsdf.inputs["Base Color"])
    set_in(bsdf, "Roughness", 0.95)
    set_in(bsdf, "Specular IOR Level", 0.25)
    g.link(g.bump(g.noise(oc, 260.0, 3.0, 0.8), 0.35), bsdf.inputs["Normal"])
    return m

def foliage_material():
    m, nt, bsdf = new_mat("Folhagem")
    g = G(nt)
    n = g.noise(g.objcoord(), 1.6, 6.0, 0.65)
    col = g.ramp(n, [(0.3, (0.012, 0.035, 0.008)), (0.7, (0.05, 0.10, 0.02))])
    g.link(col, bsdf.inputs["Base Color"])
    set_in(bsdf, "Roughness", 0.85)
    return m

M_FACE = face_material()
M_STRAW = straw_material()
M_WOOD = wood_material()
M_GRASS = grass_material()
M_FOLIAGE = foliage_material()
M_CARBON = simple_mat("Carbono", (0.018, 0.018, 0.02), rough=0.22)
M_WRAP = simple_mat("Wrap_Flecha", (0.80, 0.80, 0.80), rough=0.35)
M_VANE = simple_mat("Pena_Amarela", (0.85, 0.72, 0.01), rough=0.4)
M_VANE_COCK = simple_mat("Pena_Laranja", (0.90, 0.20, 0.01), rough=0.4)
M_NOCK = simple_mat("Nock", (0.90, 0.20, 0.01), rough=0.25)
M_PLATE = simple_mat("Placa", (0.80, 0.80, 0.78), rough=0.5)
M_NUMBER = simple_mat("Numero", (0.015, 0.015, 0.015), rough=0.5)

# ------------------------------------------------------------------ alvo
BOSS_R = 0.66
BOSS_D = 0.30
TILT = math.radians(12)
CENTER_H = 1.30
FACE_T = 0.004

def build_target(name, x, y, number):
    rot = Euler((math.radians(90) - TILT, 0, 0))
    root = empty(name, (x, y, CENTER_H))
    root.rotation_euler = rot
    M = Matrix.Translation((x, y, CENTER_H)) @ rot.to_matrix().to_4x4()

    mesh_obj(name + "_Face", cyl(FACE_R + 0.015, FACE_T, 256), M_FACE, root, (0, 0, FACE_T / 2))
    boss = mesh_obj(name + "_Palha", cyl(BOSS_R, BOSS_D, 128), M_STRAW, root,
                    (0, 0, -BOSS_D / 2 - 0.001), smooth=True)
    bev = boss.modifiers.new("Bevel", "BEVEL")
    bev.width = 0.035; bev.segments = 4

    leg_z = -BOSS_D - 0.001 - 0.03
    for s in (-1, 1):
        mesh_obj(f"{name}_Perna_{'E' if s < 0 else 'D'}", box(0.07, 2.25, 0.05), M_WOOD, root,
                 (s * 0.50, -0.225, leg_z))
    mesh_obj(name + "_Apoio", box(1.30, 0.06, BOSS_D + 0.10), M_WOOD, root,
             (0, -BOSS_R - 0.03, -BOSS_D / 2 - 0.03))
    mesh_obj(name + "_Travessa", box(1.10, 0.06, 0.04), M_WOOD, root, (0, 0.80, leg_z - 0.045))

    top = M @ Vector((0, 0.86, leg_z - 0.07))
    beam(name + "_Perna_Tras", top, (x, top.y + 1.05, -0.05), 0.07, 0.05, M_WOOD)

    # placa de numero acima do alvo
    plate_z = leg_z + 0.025 + 0.0075
    mesh_obj(name + "_Placa", box(1.10, 0.20, 0.015), M_PLATE, root, (0, 0.79, plate_z))
    cu = bpy.data.curves.new(name + "_NumeroTxt", "FONT")
    cu.body = str(number); cu.align_x = "CENTER"; cu.align_y = "CENTER"
    cu.size = 0.16; cu.extrude = 0.001
    txt = bpy.data.objects.new(name + "_Numero", cu)
    coll.objects.link(txt)
    txt.data.materials.append(M_NUMBER)
    txt.parent = root
    txt.location = (0, 0.79, plate_z + 0.009)
    return root, M

# ------------------------------------------------------------------ flecha
SHAFT_L = 0.74
SHAFT_R = 0.0045
EMBED = 0.14

def vane_bm(L=0.10, H=0.021):
    zr = SHAFT_L - 0.03
    zf = zr - L
    prof = [(0.0, zf), (0.0, zr), (0.55, zr), (0.85, zr - 0.12 * L), (1.0, zr - 0.3 * L),
            (0.9, zr - 0.5 * L), (0.6, zr - 0.72 * L), (0.25, zr - 0.9 * L)]
    bm = bmesh.new()
    vs = [bm.verts.new((SHAFT_R + h * H, 0.0, z)) for h, z in prof]
    bm.faces.new(vs)
    return bm

def make_arrow(name, hit, direction, spin):
    d = Vector(direction).normalized()
    root = empty(name, Vector(hit) - d * EMBED)
    root.rotation_mode = "QUATERNION"
    root.rotation_quaternion = d.to_track_quat("Z", "Y") @ Quaternion((0, 0, 1), spin)
    mesh_obj(name + "_Haste", cyl(SHAFT_R, SHAFT_L, 24), M_CARBON, root, (0, 0, SHAFT_L / 2), smooth=True)
    mesh_obj(name + "_Wrap", cyl(SHAFT_R + 0.0003, 0.14, 24), M_WRAP, root,
             (0, 0, SHAFT_L - 0.09), smooth=True)
    mesh_obj(name + "_Nock", cyl(0.0056, 0.024, 24), M_NOCK, root, (0, 0, SHAFT_L + 0.008), smooth=True)
    for i in range(3):
        a = i * 2 * math.pi / 3
        v = mesh_obj(f"{name}_Pena{i + 1}", vane_bm(), M_VANE_COCK if i == 0 else M_VANE, root,
                     rot=(0, 0, a))
        sol = v.modifiers.new("Espessura", "SOLIDIFY")
        sol.thickness = 0.0008; sol.offset = 0.0
    return root

# ------------------------------------------------------------------ montagem
main_root, M_main = build_target("Alvo_1", 0.0, 0.0, 7)
build_target("Alvo_2", 2.9, 0.0, 8)
build_target("Alvo_3", 5.8, 0.0, 9)

# flechas: uma na mosca, duas perto
for i, (hx, hy, jx, jz, spin) in enumerate([
        (0.014, -0.020, 0.02, 0.06, 0.3),
        (-0.100, 0.058, -0.03, 0.09, 1.4),
        (0.072, -0.155, 0.04, 0.05, 2.2)]):
    hit = M_main @ Vector((hx, hy, FACE_T))
    make_arrow(f"Flecha_{i + 1}", hit, (jx, -1.0, jz), spin)

# chao
bm = bmesh.new()
vs = [bm.verts.new(v) for v in ((-120, -120, 0), (120, -120, 0), (120, 120, 0), (-120, 120, 0))]
bm.faces.new(vs)
mesh_obj("Chao_Grama", bm, M_GRASS)

# linha de arvores ao fundo (desfocada pela profundidade de campo)
clouds = bpy.data.textures.new("Nuvem_Arvore", "CLOUDS")
clouds.noise_scale = 0.55
for i in range(60):
    x = random.uniform(-70, 90)
    y = random.uniform(65, 95)
    s = random.uniform(4.5, 8.5)
    bm = bmesh.new()
    bmesh.ops.create_icosphere(bm, subdivisions=5, radius=1.0)
    t = mesh_obj(f"Arvore_{i:02d}", bm, M_FOLIAGE, loc=(x, y, s * random.uniform(1.1, 1.6)), smooth=True)
    t.scale = (s, s * random.uniform(0.8, 1.1), s * random.uniform(1.0, 1.4))
    dm = t.modifiers.new("Deslocar", "DISPLACE")
    dm.texture = clouds; dm.strength = 0.45; dm.mid_level = 0.5
    dm.texture_coords = "GLOBAL"
    mesh_obj(f"Tronco_{i:02d}", cyl(0.25, s * 1.6, 12), M_WOOD, loc=(x, y, s * 0.8))

# sol
sun_data = bpy.data.lights.new("Sol", "SUN")
sun_data.energy = float(os.environ.get("SUN", "5.0"))
sun_data.angle = math.radians(1.5)
sun = bpy.data.objects.new("Sol", sun_data)
coll.objects.link(sun)
sun_dir = Vector((0.55, 0.70, -0.62)).normalized()     # direcao em que a luz viaja
sun.rotation_euler = (-sun_dir).to_track_quat("Z", "Y").to_euler()

# ceu
world = bpy.data.worlds.new("Ceu")
scene.world = world
try:
    world.use_nodes = True
except Exception:
    pass
wn = world.node_tree
wn.nodes.clear()
sky = wn.nodes.new("ShaderNodeTexSky")
bg = wn.nodes.new("ShaderNodeBackground")
wout = wn.nodes.new("ShaderNodeOutputWorld")
sky_types = [e.identifier for e in sky.bl_rna.properties["sky_type"].enum_items]
for cand in ("MULTIPLE_SCATTERING", "NISHITA", "SINGLE_SCATTERING", "HOSEK_WILKIE", "PREETHAM"):
    if cand in sky_types:
        sky.sky_type = cand
        break
print("SKY types:", sky_types, "-> usando", sky.sky_type)
for attr, val in (("sun_disc", False), ("sun_elevation", math.radians(38)),
                  ("sun_rotation", math.atan2(-sun_dir.x, -sun_dir.y)),
                  ("altitude", 100.0), ("air_density", 1.0), ("dust_density", 1.2)):
    if hasattr(sky, attr):
        try:
            setattr(sky, attr, val)
        except Exception as e:
            print("sky attr", attr, e)
wn.links.new(sky.outputs[0], bg.inputs["Color"])
bg.inputs["Strength"].default_value = float(os.environ.get("SKY_STRENGTH", "0.12"))
wn.links.new(bg.outputs[0], wout.inputs["Surface"])

# camera
cam_data = bpy.data.cameras.new("Camera")
cam_data.lens = 35
cam = bpy.data.objects.new("Camera", cam_data)
coll.objects.link(cam)
cam.location = (-2.35, -4.05, 1.40)
look = Vector((0.65, 0.0, 1.08))
cam.rotation_euler = (look - cam.location).to_track_quat("-Z", "Y").to_euler()
scene.camera = cam
cam_data.dof.use_dof = True
cam_data.dof.focus_object = main_root
cam_data.dof.aperture_fstop = 1.8

# ------------------------------------------------------------------ render
scene.render.engine = "CYCLES"
device = "CPU"
try:
    prefs = bpy.context.preferences.addons["cycles"].preferences
    for dev_type in ("OPTIX", "CUDA", "HIP", "ONEAPI"):
        try:
            prefs.compute_device_type = dev_type
        except TypeError:
            continue
        getattr(prefs, "refresh_devices", prefs.get_devices)()
        if any(dv.type == dev_type for dv in prefs.devices):
            for dv in prefs.devices:
                dv.use = dv.type == dev_type
            scene.cycles.device = "GPU"
            device = dev_type
            break
except Exception as e:
    print("GPU setup falhou:", e)
print("Cycles device:", device)

scene.cycles.samples = 48 if PREVIEW else 512
scene.cycles.use_denoising = True
scene.render.resolution_x = 1920
scene.render.resolution_y = 1080
scene.render.resolution_percentage = 50 if PREVIEW else 100
scene.render.image_settings.file_format = "PNG"
scene.view_settings.view_transform = "Standard"
scene.view_settings.look = "None"
scene.view_settings.exposure = float(os.environ.get("EXPOSURE", "-0.4"))
print("look:", scene.view_settings.look)

if os.environ.get("SO_CENA") != "1":      # SO_CENA=1: so monta a cena (usado por video\gerar_video.py)
    os.makedirs(OUT_DIR, exist_ok=True)
    png = os.path.join(OUT_DIR, BASE + ("_preview" if PREVIEW else "") + ".png")
    scene.render.filepath = png
    if not PREVIEW:
        bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT_DIR, BASE + ".blend"))
    bpy.ops.render.render(write_still=True)
    print("RENDER OK:", png)
