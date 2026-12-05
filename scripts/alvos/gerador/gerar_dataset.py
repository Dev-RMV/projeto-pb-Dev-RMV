# Gerador de dataset sintetico: alvos impressos vistos pela camera de um robo.
# Cada imagem e uma cena nova e aleatoria. Saida no formato YOLO + metadados JSON.
#
# Uso (na raiz do repositorio; o dataset versionado em datasets/alvos saiu destas duas sementes):
#   blender --background --factory-startup --python scripts/alvos/gerador/gerar_dataset.py -- --n 2000 --seed 11 --split train
#   blender --background --factory-startup --python scripts/alvos/gerador/gerar_dataset.py -- --n 400 --seed 12 --split val
# Opcoes: --out DIR  --res 1280x720  --samples 64  --start 0 (retomar a partir de um indice)
import argparse
import colorsys
import json
import math
import os
import random
import sys
import time

import bmesh
import bpy
import numpy as np
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Euler, Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))

ap = argparse.ArgumentParser()
ap.add_argument("--n", type=int, default=16)
ap.add_argument("--seed", type=int, default=0)
ap.add_argument("--split", default="train")
ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(HERE))), "datasets", "alvos"))
ap.add_argument("--res", default="1280x720")
ap.add_argument("--samples", type=int, default=64)
ap.add_argument("--start", type=int, default=0)
ap.add_argument("--verificar", action="store_true",
                help="so remonta as cenas (sem renderizar) e lista as que tem a camera fechada dentro de um objeto")
args = ap.parse_args(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else [])
RES_X, RES_Y = map(int, args.res.lower().split("x"))

scene = bpy.context.scene
coll = scene.collection

# ------------------------------------------------------------------ arte do alvo
spec = json.load(open(os.path.join(HERE, "arte", "variantes.json"), encoding="utf-8"))
PAGE_W = spec["pagina_mm"][0] / 1000.0
PAGE_H = spec["pagina_mm"][1] / 1000.0
R_TARGET = spec["raio_mm"] / 1000.0
VARIANTES = []
for v in spec["variantes"]:
    im = bpy.data.images.load(os.path.join(HERE, "arte", v["arquivo"]))
    im.use_fake_user = True
    VARIANTES.append((v["nome"], im, v["peso"]))

# ------------------------------------------------------------------ utilidades
def srgb2lin(c):
    return tuple(x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4 for x in c)

def cor(rng, sat=(0.0, 0.9), val=(0.05, 0.95), hue=None):
    h = rng.random() if hue is None else hue
    return srgb2lin(colorsys.hsv_to_rgb(h, rng.uniform(*sat), rng.uniform(*val)))

def vermelho(rng):
    return cor(rng, sat=(0.75, 1.0), val=(0.55, 0.95), hue=rng.uniform(-0.02, 0.02) % 1.0)

def set_in(node, name, value):
    try:
        node.inputs[name].default_value = value
    except (KeyError, TypeError):
        pass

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

def ramp(nt, fac, c1, c2, interp="LINEAR", p1=0.3, p2=0.7):
    n = nt.nodes.new("ShaderNodeValToRGB")
    n.color_ramp.interpolation = interp
    e = n.color_ramp.elements
    e[0].position, e[0].color = p1, (*c1, 1)
    e[1].position, e[1].color = p2, (*c2, 1)
    nt.links.new(fac, n.inputs["Fac"])
    return n.outputs["Color"]

def mat_aleatorio(rng, name="Mat", c1=None, c2=None):
    """Material procedural aleatorio (randomizacao de dominio)."""
    m, nt, bsdf = new_mat(name)
    c1 = c1 or cor(rng)
    c2 = c2 or cor(rng)
    tc = nt.nodes.new("ShaderNodeTexCoord").outputs["Object"]
    kind = rng.choice(["liso", "liso", "ruido", "voronoi", "faixas", "xadrez", "tijolo"])
    col = None
    if kind == "ruido":
        n = nt.nodes.new("ShaderNodeTexNoise"); nt.links.new(tc, n.inputs["Vector"])
        set_in(n, "Scale", rng.uniform(0.5, 30)); set_in(n, "Detail", rng.uniform(0, 10))
        set_in(n, "Distortion", rng.uniform(0, 3))
        col = ramp(nt, n.outputs["Fac"], c1, c2)
    elif kind == "voronoi":
        n = nt.nodes.new("ShaderNodeTexVoronoi"); nt.links.new(tc, n.inputs["Vector"])
        set_in(n, "Scale", rng.uniform(1, 40))
        col = ramp(nt, n.outputs["Distance"], c1, c2)
    elif kind == "faixas":
        n = nt.nodes.new("ShaderNodeTexWave"); nt.links.new(tc, n.inputs["Vector"])
        set_in(n, "Scale", rng.uniform(0.5, 15)); set_in(n, "Distortion", rng.uniform(0, 6))
        try:
            n.bands_direction = rng.choice(["X", "Y", "Z", "DIAGONAL"])
        except Exception:
            pass
        col = ramp(nt, n.outputs["Fac"], c1, c2, interp=rng.choice(["LINEAR", "CONSTANT"]))
    elif kind == "xadrez":
        n = nt.nodes.new("ShaderNodeTexChecker"); nt.links.new(tc, n.inputs["Vector"])
        set_in(n, "Color1", (*c1, 1)); set_in(n, "Color2", (*c2, 1)); set_in(n, "Scale", rng.uniform(1, 25))
        col = n.outputs["Color"]
    elif kind == "tijolo":
        n = nt.nodes.new("ShaderNodeTexBrick"); nt.links.new(tc, n.inputs["Vector"])
        set_in(n, "Color1", (*c1, 1)); set_in(n, "Color2", (*c2, 1))
        set_in(n, "Mortar", (*cor(rng, sat=(0, 0.2)), 1)); set_in(n, "Scale", rng.uniform(1, 10))
        col = n.outputs["Color"]
    if col is not None:
        nt.links.new(col, bsdf.inputs["Base Color"])
    else:
        set_in(bsdf, "Base Color", (*c1, 1))
    set_in(bsdf, "Roughness", rng.uniform(0.15, 1.0))
    set_in(bsdf, "Metallic", 1.0 if rng.random() < 0.08 else 0.0)
    if rng.random() < 0.4:
        n = nt.nodes.new("ShaderNodeTexNoise"); nt.links.new(tc, n.inputs["Vector"])
        set_in(n, "Scale", rng.uniform(5, 200))
        b = nt.nodes.new("ShaderNodeBump"); set_in(b, "Strength", rng.uniform(0.05, 0.5))
        nt.links.new(n.outputs["Fac"], b.inputs["Height"])
        nt.links.new(b.outputs["Normal"], bsdf.inputs["Normal"])
    return m

def mat_palha(rng):
    """Palha de fardo de tiro com arco (como na cena estetica inicial)."""
    m, nt, bsdf = new_mat("Palha")
    tc = nt.nodes.new("ShaderNodeTexCoord").outputs["Object"]
    mp = nt.nodes.new("ShaderNodeMapping"); nt.links.new(tc, mp.inputs["Vector"])
    mp.inputs["Scale"].default_value = (1.0, 1.0, rng.uniform(3, 8))
    n = nt.nodes.new("ShaderNodeTexNoise"); nt.links.new(mp.outputs[0], n.inputs["Vector"])
    set_in(n, "Scale", rng.uniform(12, 30)); set_in(n, "Detail", 10.0)
    set_in(n, "Roughness", 0.62); set_in(n, "Distortion", 1.2)
    base = (rng.uniform(0.45, 0.75), rng.uniform(0.33, 0.58), rng.uniform(0.12, 0.30))
    col = ramp(nt, n.outputs["Fac"], srgb2lin(tuple(x * 0.55 for x in base)), srgb2lin(base))
    nt.links.new(col, bsdf.inputs["Base Color"])
    set_in(bsdf, "Roughness", 0.9)
    n2 = nt.nodes.new("ShaderNodeTexNoise"); nt.links.new(mp.outputs[0], n2.inputs["Vector"])
    set_in(n2, "Scale", rng.uniform(60, 120)); set_in(n2, "Detail", 8.0)
    b = nt.nodes.new("ShaderNodeBump"); set_in(b, "Strength", 0.5)
    nt.links.new(n2.outputs["Fac"], b.inputs["Height"])
    nt.links.new(b.outputs["Normal"], bsdf.inputs["Normal"])
    return m

def cor_papel(rng):
    """Branco de papel: branco, marfim ou reciclado."""
    t = rng.random()
    if t < 0.7:
        base = (rng.uniform(0.9, 0.98),) * 3
    elif t < 0.85:
        base = (0.97, rng.uniform(0.92, 0.96), rng.uniform(0.80, 0.88))
    else:
        v = rng.uniform(0.78, 0.9)
        base = (v, v * 0.98, v * 0.94)
    return srgb2lin(base)

def mat_papel(rng, name="Papel"):
    m, nt, bsdf = new_mat(name)
    set_in(bsdf, "Base Color", (*cor_papel(rng), 1))
    set_in(bsdf, "Roughness", rng.uniform(0.4, 0.85))
    return m

def mnode(nt, op, a, b=None):
    n = nt.nodes.new("ShaderNodeMath"); n.operation = op
    for i, v in enumerate((a, b)):
        if v is None:
            continue
        if isinstance(v, (int, float)):
            n.inputs[i].default_value = v
        else:
            nt.links.new(v, n.inputs[i])
    return n.outputs[0]

def aplicar_recorte(rng, nt, bsdf, corte, W, H, R):
    """Deixa transparente o papel fora do recorte (circulo ou quadrado em volta do alvo)."""
    tc = nt.nodes.new("ShaderNodeTexCoord")
    sep = nt.nodes.new("ShaderNodeSeparateXYZ"); nt.links.new(tc.outputs["UV"], sep.inputs[0])
    x = mnode(nt, "MULTIPLY", mnode(nt, "SUBTRACT", sep.outputs[0], 0.5), W)
    y = mnode(nt, "MULTIPLY", mnode(nt, "SUBTRACT", sep.outputs[1], 0.5), H)
    if corte["tipo"] == "circulo":
        d = mnode(nt, "SQRT", mnode(nt, "ADD", mnode(nt, "MULTIPLY", x, x), mnode(nt, "MULTIPLY", y, y)))
    else:
        d = mnode(nt, "MAXIMUM", mnode(nt, "ABSOLUTE", x), mnode(nt, "ABSOLUTE", y))
    if corte["irregular"] > 0:                    # borda de tesoura
        nz = nt.nodes.new("ShaderNodeTexNoise"); nt.links.new(tc.outputs["UV"], nz.inputs["Vector"])
        set_in(nz, "Scale", rng.uniform(8, 25)); set_in(nz, "Detail", 2.0)
        d = mnode(nt, "SUBTRACT", d, mnode(nt, "MULTIPLY", mnode(nt, "SUBTRACT", nz.outputs["Fac"], 0.5),
                                          2 * corte["irregular"]))
    dentro = mnode(nt, "LESS_THAN", d, R + corte["margem"])
    transp = nt.nodes.new("ShaderNodeBsdfTransparent")
    mix = nt.nodes.new("ShaderNodeMixShader")
    nt.links.new(dentro, mix.inputs[0])
    nt.links.new(transp.outputs[0], mix.inputs[1])
    nt.links.new(bsdf.outputs[0], mix.inputs[2])
    out = next(n for n in nt.nodes if n.type == "OUTPUT_MATERIAL")
    nt.links.new(mix.outputs[0], out.inputs["Surface"])

def mesh_obj(name, bm, mat=None, loc=(0, 0, 0), rot=None, smooth=False):
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me); bm.free()
    if smooth:
        for p in me.polygons:
            p.use_smooth = True
    ob = bpy.data.objects.new(name, me)
    coll.objects.link(ob)
    if mat:
        me.materials.append(mat)
    ob.location = loc
    if rot is not None:
        ob.rotation_mode = "QUATERNION"
        ob.rotation_quaternion = rot
    return ob

def box_bm(sx, sy, sz):
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    bmesh.ops.scale(bm, vec=(sx, sy, sz), verts=bm.verts)
    return bm

def plane_bm(sx, sy):
    bm = bmesh.new()
    vs = [bm.verts.new((x * sx / 2, y * sy / 2, 0)) for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    bm.faces.new(vs)
    return bm

def prim_bm(rng, size):
    bm = bmesh.new()
    k = rng.choice(["cubo", "cilindro", "esfera", "cone", "toro", "caixa"])
    if k == "cubo":
        bmesh.ops.create_cube(bm, size=size)
    elif k == "caixa":
        bmesh.ops.create_cube(bm, size=1.0)
        bmesh.ops.scale(bm, vec=[size * rng.uniform(0.3, 1.5) for _ in range(3)], verts=bm.verts)
    elif k == "cilindro":
        bmesh.ops.create_cone(bm, cap_ends=True, segments=32, radius1=size / 2, radius2=size / 2,
                              depth=size * rng.uniform(0.3, 2.5))
    elif k == "cone":
        bmesh.ops.create_cone(bm, cap_ends=True, segments=32, radius1=size / 2, radius2=0.0, depth=size)
    elif k == "esfera":
        bmesh.ops.create_uvsphere(bm, u_segments=32, v_segments=16, radius=size / 2)
    else:
        R, r, nu, nv = size / 2, size * rng.uniform(0.05, 0.2), 32, 12
        vs = [[bm.verts.new(((R + r * math.cos(b)) * math.cos(a), (R + r * math.cos(b)) * math.sin(a), r * math.sin(b)))
               for b in (2 * math.pi * j / nv for j in range(nv))] for a in (2 * math.pi * i / nu for i in range(nu))]
        for i in range(nu):
            for j in range(nv):
                bm.faces.new((vs[i][j], vs[(i + 1) % nu][j], vs[(i + 1) % nu][(j + 1) % nv], vs[i][(j + 1) % nv]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    return bm, k

def basis_from_normal(n, roll=0.0, up=Vector((0, 0, 1))):
    """Matriz 3x3 com Z = normal, X horizontal e Y 'para cima', girada de roll em torno de Z."""
    n = n.normalized()
    x = up.cross(n)
    if x.length < 1e-6:
        x = Vector((1, 0, 0))
    x.normalize()
    y = n.cross(x)
    c, s = math.cos(roll), math.sin(roll)
    x, y = x * c + y * s, -x * s + y * c
    return Matrix((x, y, n)).transposed()

def limpar():
    for ob in list(bpy.data.objects):
        bpy.data.objects.remove(ob, do_unlink=True)
    for datablocks in (bpy.data.meshes, bpy.data.materials, bpy.data.lights, bpy.data.cameras,
                       bpy.data.textures, bpy.data.worlds, bpy.data.curves):
        for d in list(datablocks):
            if d.users == 0:
                datablocks.remove(d)

# ------------------------------------------------------------------ camera do robo
class Cam:
    def __init__(self, rng):
        self.h = rng.uniform(0.15, 1.3)
        self.hfov = math.radians(rng.uniform(60, 100))
        self.pitch = math.radians(rng.uniform(-12, 15))
        self.roll = math.radians(rng.gauss(0, 2))
        self.loc = Vector((0, 0, self.h))
        self.rot = Euler((math.radians(90) + self.pitch, self.roll, 0), "XYZ").to_matrix()
        self.tan = math.tan(self.hfov / 2)
        self.aspect = RES_X / RES_Y
        self.f_px = RES_X / 2 / self.tan
        data = bpy.data.cameras.new("Camera")
        data.sensor_fit = "HORIZONTAL"
        data.sensor_width = 36.0
        data.lens = 18.0 / self.tan
        data.clip_start = 0.02
        self.obj = bpy.data.objects.new("Camera", data)
        coll.objects.link(self.obj)
        self.obj.location = self.loc
        self.obj.rotation_euler = self.rot.to_euler()
        scene.camera = self.obj

    def ray(self, u, v):
        """Direcao no mundo do pixel normalizado (u: esq->dir, v: cima->baixo)."""
        d = Vector(((u - 0.5) * 2 * self.tan, (0.5 - v) * 2 * self.tan / self.aspect, -1.0))
        return (self.rot @ d).normalized()

# ------------------------------------------------------------------ folha impressa
NX, NY = 40, 56

def folha_material(rng, img, corte, W, H, R):
    m, nt, bsdf = new_mat("Folha")
    tex = nt.nodes.new("ShaderNodeTexImage"); tex.image = img; tex.interpolation = "Cubic"
    hsv = nt.nodes.new("ShaderNodeHueSaturation")
    nt.links.new(tex.outputs["Color"], hsv.inputs["Color"])
    set_in(hsv, "Hue", 0.5 + rng.gauss(0, 0.012))
    set_in(hsv, "Saturation", rng.uniform(0.7, 1.15))
    set_in(hsv, "Value", rng.uniform(0.82, 1.05))
    # tinta do papel/impressora (leve)
    tinta = nt.nodes.new("ShaderNodeVectorMath"); tinta.operation = "MULTIPLY"
    tinta.inputs[1].default_value = ([1 - rng.uniform(0, 0.08) * rng.random() for _ in range(3)] if rng.random() < 0.8
                                     else list(cor_papel(rng)))        # papel marfim/reciclado
    nt.links.new(hsv.outputs["Color"], tinta.inputs[0])
    nt.links.new(tinta.outputs["Vector"], bsdf.inputs["Base Color"])
    brilhante = rng.random() < 0.15
    set_in(bsdf, "Roughness", rng.uniform(0.08, 0.25) if brilhante else rng.uniform(0.4, 0.85))
    set_in(bsdf, "Specular IOR Level", rng.uniform(0.3, 0.7))
    if corte["tipo"] != "folha":
        aplicar_recorte(rng, nt, bsdf, corte, W, H, R)
    return m, brilhante

def folha_negativa_material(rng):
    """Folha que NAO e alvo: circulo vermelho simples, folha em branco ou um padrao qualquer."""
    tipo = rng.choice(["circulo", "circulo", "branca", "padrao"])
    if tipo == "branca":
        return mat_papel(rng, "Folha_Branca")
    if tipo == "padrao":
        return mat_aleatorio(rng, "Folha_Padrao")
    m, nt, bsdf = new_mat("Folha_Negativa")
    tc = nt.nodes.new("ShaderNodeTexCoord").outputs["Object"]
    vm = nt.nodes.new("ShaderNodeVectorMath"); vm.operation = "LENGTH"
    mp = nt.nodes.new("ShaderNodeMapping"); nt.links.new(tc, mp.inputs["Vector"])
    mp.inputs["Location"].default_value = (rng.uniform(-0.05, 0.05), rng.uniform(-0.08, 0.08), 0)
    nt.links.new(mp.outputs[0], vm.inputs[0])
    lt = nt.nodes.new("ShaderNodeMath"); lt.operation = "LESS_THAN"
    nt.links.new(vm.outputs["Value"], lt.inputs[0]); lt.inputs[1].default_value = rng.uniform(0.02, 0.09)
    col = ramp(nt, lt.outputs[0], srgb2lin((0.97, 0.97, 0.95)), vermelho(rng), interp="CONSTANT", p1=0.0, p2=0.5)
    nt.links.new(col, bsdf.inputs["Base Color"])
    set_in(bsdf, "Roughness", 0.6)
    return m

class Alvo:
    def __init__(self, idx, rng, s, center, basis, variante, curva, rugas, negativo=False, corte=None):
        self.idx, self.s, self.variante, self.negativo = idx, s, variante, negativo
        self.W, self.H, self.R = PAGE_W * s, PAGE_H * s, R_TARGET * s
        self.corte = corte or {"tipo": "folha", "margem": 0.0, "irregular": 0.0}
        lim = None
        if self.corte["tipo"] != "folha":
            # so as celulas perto do recorte viram faces; os vertices ficam todos (a ordem importa p/ os rotulos)
            lim = self.R + self.corte["margem"] + self.corte["irregular"] + 1.5 * max(self.W / NX, self.H / NY)
        verts, faces = [], []
        for j in range(NY + 1):
            for i in range(NX + 1):
                verts.append(((i / NX - 0.5) * self.W, (j / NY - 0.5) * self.H, 0.0))
        for j in range(NY):
            for i in range(NX):
                if lim is not None:
                    cx, cy = ((i + 0.5) / NX - 0.5) * self.W, ((j + 0.5) / NY - 0.5) * self.H
                    dist = math.hypot(cx, cy) if self.corte["tipo"] == "circulo" else max(abs(cx), abs(cy))
                    if dist > lim:
                        continue
                a = j * (NX + 1) + i
                faces.append((a, a + 1, a + NX + 2, a + NX + 1))
        me = bpy.data.meshes.new(f"Alvo_{idx}")
        me.from_pydata(verts, [], faces)
        uv = me.uv_layers.new(name="UVMap")
        for poly in me.polygons:
            for li in poly.loop_indices:
                x, y, _ = verts[me.loops[li].vertex_index]
                uv.data[li].uv = (x / self.W + 0.5, y / self.H + 0.5)
        if negativo:
            me.materials.append(folha_negativa_material(rng))
            self.brilhante = False
        else:
            img = next(im for nome, im, _ in VARIANTES if nome == variante)
            mat, self.brilhante = folha_material(rng, img, self.corte, self.W, self.H, self.R)
            me.materials.append(mat)
        self.obj = bpy.data.objects.new(f"Alvo_{idx}", me)
        coll.objects.link(self.obj)
        self.obj.matrix_world = Matrix.Translation(center) @ basis.to_4x4()
        self.curva, self.rugas = curva, rugas
        if abs(curva) > 0.5:
            md = self.obj.modifiers.new("Curva", "SIMPLE_DEFORM")
            md.deform_method = "BEND"
            md.deform_axis = rng.choice(["X", "Y"])
            md.angle = math.radians(curva)
        if rugas > 0:
            tex = bpy.data.textures.new(f"Rugas_{idx}", "CLOUDS")
            tex.noise_scale = rng.uniform(0.03, 0.15)
            md = self.obj.modifiers.new("Rugas", "DISPLACE")
            md.texture = tex; md.strength = rugas; md.texture_coords = "LOCAL"
        self.center, self.basis = center, basis

    # posicoes deformadas (mundo) interpoladas na grade original
    def amostrador(self, dg):
        ob = self.obj.evaluated_get(dg)
        me = ob.to_mesh()
        mw = ob.matrix_world
        n = len(me.vertices)
        co = np.empty(n * 3, dtype=np.float64)
        me.vertices.foreach_get("co", co)
        ob.to_mesh_clear()
        co = co.reshape(-1, 3)
        assert n == (NX + 1) * (NY + 1), "modificador mudou a topologia da folha"
        grid = co.reshape(NY + 1, NX + 1, 3)
        M = np.array(mw)

        def f(x, y):
            gi = min(max((x / self.W + 0.5) * NX, 0), NX - 1e-6)
            gj = min(max((y / self.H + 0.5) * NY, 0), NY - 1e-6)
            i, j = int(gi), int(gj)
            a, b = gi - i, gj - j
            p = (grid[j, i] * (1 - a) * (1 - b) + grid[j, i + 1] * a * (1 - b)
                 + grid[j + 1, i] * (1 - a) * b + grid[j + 1, i + 1] * a * b)
            w = M @ np.array([p[0], p[1], p[2], 1.0])
            return Vector(w[:3])
        return f

# ------------------------------------------------------------------ montagem da cena
def sortear_variante(rng):
    r = rng.random() * sum(p for _, _, p in VARIANTES)
    for nome, _, p in VARIANTES:
        r -= p
        if r <= 0:
            return nome
    return VARIANTES[0][0]

def projetar(cam, p):
    """Projecao manual (a camera ainda nao passou pelo depsgraph)."""
    q = cam.rot.transposed() @ (p - cam.loc)
    if q.z >= -1e-3:
        return None
    x = q.x / -q.z / (2 * cam.tan) + 0.5
    y = 0.5 - q.y / -q.z / (2 * cam.tan / cam.aspect)
    return x * RES_X, y * RES_Y, -q.z

def sortear_pixel(rng, r_px):
    """Centro do alvo na imagem: 85% inteiro no quadro, 15% cortado na borda."""
    if rng.random() < 0.85:
        return rng.uniform(0.04, 0.96), rng.uniform(0.06, 0.94)
    lado = rng.choice(["esq", "dir", "cima", "baixo"])
    e = rng.uniform(-0.7, 0.3) * r_px                   # negativo = centro fora do quadro
    if lado in ("esq", "dir"):
        u = (e if lado == "esq" else RES_X - e) / RES_X
        return u, rng.uniform(0.1, 0.9)
    v = (e if lado == "cima" else RES_Y - e) / RES_Y
    return rng.uniform(0.1, 0.9), v

def colocar_alvos(rng, cam, meta):
    n = rng.choices([0, 1, 2, 3, 4], weights=[0.12, 0.50, 0.22, 0.11, 0.05])[0]
    alvos, suportes, ocupado = [], [], []          # ocupado: (u_px, v_px, raio_px) de cada alvo+suporte
    for k in range(n):
        for tentativa in range(15):
            montagem = rng.choices(["parede", "painel", "caixa", "solto", "chao", "fardo"],
                                   weights=[0.26, 0.16, 0.14, 0.12, 0.08, 0.24])[0]
            if montagem == "fardo":     # face de 19 cm ate 122 cm (tamanho de competicao)
                s = math.exp(rng.uniform(math.log(1.0), math.log(6.4)))
            else:                       # A5 .. A2
                s = math.exp(rng.uniform(math.log(0.6), math.log(2.0)))
            W, H, R = PAGE_W * s, PAGE_H * s, R_TARGET * s
            # recorte do papel: a rede nao pode depender da folha branca em volta do alvo
            if montagem == "fardo":
                tipo_corte = rng.choices(["circulo", "quadrado", "folha"], weights=[0.60, 0.25, 0.15])[0]
            else:
                tipo_corte = rng.choices(["folha", "circulo", "quadrado"], weights=[0.40, 0.40, 0.20])[0]
            if tipo_corte == "circulo":
                margem = 0.0 if rng.random() < 0.35 else rng.uniform(-0.0015, 0.010)
            elif tipo_corte == "quadrado":
                margem = rng.uniform(0.002, 0.010)
            else:
                margem = 0.0
            irregular = rng.uniform(0.0003, 0.002) if tipo_corte != "folha" and rng.random() < 0.6 else 0.0
            corte = {"tipo": tipo_corte, "margem": margem * s, "irregular": irregular * s}
            meia_alt = H / 2 if tipo_corte == "folha" else R + margem * s
            r_px = math.exp(rng.uniform(math.log(7), math.log(0.42 * RES_Y)))
            d = min(max(cam.f_px * R / r_px, 0.35), 25.0)
            u, v = sortear_pixel(rng, r_px)
            ray = cam.ray(u, v)
            t = None
            if montagem == "chao":
                t = (cam.h - 0.002) / -ray.z if ray.z < -0.08 else None
                if t is None or t > 12:
                    montagem = "solto"
            if montagem == "chao":
                center = cam.loc + ray * t
                basis = basis_from_normal(Vector((0, 0, 1)), 0.0, up=Vector((0, 1, 0)))
                basis = Matrix.Rotation(rng.uniform(0, 2 * math.pi), 3, "Z") @ basis
            else:
                center = cam.loc + ray * d
                center.z = max(center.z, meia_alt + 0.02)
                if montagem == "fardo":
                    fator_fardo = rng.uniform(1.08, 1.5)
                    meia_fardo = (max(W, H) / 2 if tipo_corte == "folha" else R) * fator_fardo
                    center.z = max(center.z, meia_fardo + 0.03)
                to_cam = cam.loc - center
                nh = Vector((to_cam.x, to_cam.y, 0)).normalized()
                yaw = max(min(rng.gauss(0, 32), 72), -72)
                nh = Matrix.Rotation(math.radians(yaw), 3, "Z") @ nh
                if montagem in ("painel", "fardo"):
                    tilt = math.radians(rng.uniform(0, 25 if montagem == "painel" else 15))
                    n_vec = nh * math.cos(tilt) + Vector((0, 0, 1)) * math.sin(tilt)
                elif montagem == "solto":
                    n_vec = (to_cam.normalized() + Vector([rng.gauss(0, 0.35) for _ in range(3)])).normalized()
                    if n_vec.dot(to_cam) < 0.3 * to_cam.length:
                        n_vec = to_cam.normalized()
                else:
                    n_vec = nh
                roll = math.radians(rng.gauss(0, 6)) if rng.random() < 0.8 else rng.uniform(0, 2 * math.pi)
                basis = basis_from_normal(n_vec, roll)
            # dimensoes do suporte (sorteadas aqui para checar sobreposicao)
            dims = {}
            if montagem == "parede":
                dims = {"larg": rng.uniform(0.5, 2.0), "lat": rng.uniform(-0.25, 0.25)}
                raio = dims["larg"] / 2
            elif montagem == "caixa":
                dims = {"larg": W + rng.uniform(0.05, 0.6), "prof": rng.uniform(0.15, 0.8), "lat": rng.uniform(-0.3, 0.3)}
                raio = max(dims["larg"], H) / 2
            elif montagem == "painel":
                dims = {"f": rng.uniform(1.05, 1.5), "esp": rng.uniform(0.005, 0.03)}
                raio = max(W, H) * dims["f"] / 2
            elif montagem == "fardo":
                forma = rng.choice(["redondo", "quadrado"])
                dims = {"forma": forma, "meia": meia_fardo, "prof": rng.uniform(0.15, 0.45) * max(1.0, s / 3)}
                raio = meia_fardo * (1.42 if forma == "quadrado" else 1.0)
            else:
                raio = max(W, H) / 2
            pc = projetar(cam, center)
            if pc is None:
                continue
            ex = cam.f_px * raio / pc[2]
            if any(math.hypot(pc[0] - ou, pc[1] - ov) < 0.9 * (ex + orr) for ou, ov, orr in ocupado):
                continue
            break
        else:
            continue                                   # nao coube sem sobrepor: pula este alvo
        ocupado.append((pc[0], pc[1], ex))
        curva = rng.uniform(-30, 30) if montagem == "solto" else (rng.uniform(-8, 8) if rng.random() < 0.4 else 0.0)
        rugas = rng.uniform(0.0005, 0.004) if rng.random() < 0.35 else 0.0
        negativo = rng.random() < 0.10
        if negativo:
            corte = None                               # folha negativa e sempre a folha inteira
        variante = sortear_variante(rng)
        off = 0.006 if abs(curva) > 0.5 or rugas else 0.003
        normal = Vector(basis.col[2])
        alvo = Alvo(len(alvos), rng, s, center + normal * off, basis, variante, curva, rugas, negativo, corte)
        alvo.montagem = montagem
        alvos.append(alvo)
        suportes.append((montagem, center, basis, s, dims))
    return alvos, suportes

def construir_suportes(rng, suportes):
    for i, (montagem, c, basis, s, dims) in enumerate(suportes):
        W, H = PAGE_W * s, PAGE_H * s
        n = Vector(basis.col[2])
        nh = Vector((n.x, n.y, 0))
        nh = nh.normalized() if nh.length > 1e-3 else Vector((0, -1, 0))
        xh = Vector((0, 0, 1)).cross(nh).normalized()
        # rot_h: X horizontal, Y = cima, Z = normal horizontal
        rot_h = Matrix((xh, Vector((0, 0, 1)), nh)).transposed()
        if montagem == "parede":
            larg, esp = dims["larg"], 0.08
            alt = c.z + rng.uniform(0.4, 1.6)
            p = c - nh * (esp / 2) + xh * dims["lat"] * larg
            p.z = alt / 2
            mesh_obj(f"Parede_{i}", box_bm(larg, alt, esp), mat_aleatorio(rng, "Parede"), p, rot_h.to_quaternion())
        elif montagem == "caixa":
            larg, prof = dims["larg"], dims["prof"]
            alt = c.z + H / 2 + rng.uniform(0.02, 0.5)
            p = c - nh * (prof / 2) + xh * dims["lat"] * (larg - W)
            p.z = alt / 2
            mesh_obj(f"Caixa_{i}", box_bm(larg, alt, prof), mat_aleatorio(rng, "Caixa"), p, rot_h.to_quaternion())
        elif montagem == "painel":
            f, esp = dims["f"], dims["esp"]
            p = c - n * (esp / 2 + 0.001)
            mesh_obj(f"Painel_{i}", box_bm(W * f, H * f, esp), mat_aleatorio(rng, "Painel"), p, basis.to_quaternion())
            mat_perna = mat_aleatorio(rng, "Perna")
            yv = Vector(basis.col[1]); xv = Vector(basis.col[0])
            base = c - yv * (H * f / 2) - n * 0.02
            for sgn in (-1, 1):
                top = base + xv * sgn * W * f * 0.35
                if top.z > 0.05:
                    bot = Vector((top.x, top.y, 0.0)) - nh * rng.uniform(0.0, 0.15)
                    d = top - bot
                    mesh_obj(f"Perna_{i}", box_bm(0.03, 0.03, d.length), mat_perna, (top + bot) / 2,
                             d.normalized().to_track_quat("Z", "Y"))

def construir_fardos(rng, suportes):
    for i, (montagem, c, basis, s, dims) in enumerate(suportes):
        if montagem != "fardo":
            continue
        n = Vector(basis.col[2])
        b0 = basis_from_normal(n, 0.0)                 # o fardo nao gira junto com a folha
        nh = Vector((n.x, n.y, 0))
        nh = nh.normalized() if nh.length > 1e-3 else Vector((0, -1, 0))
        meia, prof = dims["meia"], dims["prof"]
        mat = mat_palha(rng) if rng.random() < 0.7 else mat_aleatorio(rng, "Espuma", c1=cor(rng, sat=(0, 0.35), val=(0.1, 0.7)))
        p = c - n * (prof / 2 + 0.002)
        if dims["forma"] == "redondo":
            bm = bmesh.new()
            bmesh.ops.create_cone(bm, cap_ends=True, segments=64, radius1=meia, radius2=meia, depth=prof)
            mesh_obj(f"Fardo_{i}", bm, mat, p, b0.to_quaternion())
        else:
            mesh_obj(f"Fardo_{i}", box_bm(2 * meia, 2 * meia, prof), mat, p, b0.to_quaternion())
        # cavalete (como na cena estetica): duas pernas paralelas ao fardo, atras dele,
        # do chao ate acima do topo, mais uma perna traseira de apoio
        yv, xv = Vector(b0.col[1]), Vector(b0.col[0])
        mat_perna = mat_aleatorio(rng, "Cavalete")
        esp = rng.uniform(0.04, 0.08)
        if yv.z > 0.2:
            for sgn in (-1, 1):
                p0 = c - n * (prof + 0.03) + xv * sgn * meia * 0.6
                topo = p0 + yv * meia * 1.15
                pe = p0 + yv * (-p0.z / yv.z)          # onde a perna encontra o chao
                d = topo - pe
                mesh_obj(f"Cavalete_{i}", box_bm(esp, esp, d.length), mat_perna, (topo + pe) / 2,
                         d.normalized().to_track_quat("Z", "Y"))
            topo = c - n * (prof + 0.05) + yv * meia * 1.1
            pe = Vector((topo.x, topo.y, 0.0)) - nh * rng.uniform(0.5, 1.0)
            d = topo - pe
            mesh_obj(f"Cavalete_Tras_{i}", box_bm(esp, esp, d.length), mat_perna, (topo + pe) / 2,
                     d.normalized().to_track_quat("Z", "Y"))

def construir_ambiente(rng, cam, alvos, meta):
    externo = rng.random() < 0.3
    meta["ambiente"] = "externo" if externo else "interno"
    mesh_obj("Chao", plane_bm(200, 200), mat_aleatorio(rng, "Chao"))
    ys = [a.center.y for a in alvos] + [2.0]
    xs = [abs(a.center.x) for a in alvos] + [1.0]
    zs = [a.center.z + a.H / 2 for a in alvos] + [1.8]
    if not externo:
        alt = max(max(zs) + rng.uniform(0.3, 1.5), 2.4)
        fundo = max(ys) + rng.uniform(1.0, 8.0)
        lado = max(xs) + rng.uniform(0.5, 5.0)
        mesh_obj("Parede_Fundo", box_bm(60, 0.1, alt), mat_aleatorio(rng, "PF"), (rng.uniform(-3, 3), fundo + 0.05, alt / 2))
        for sgn in (-1, 1):
            if rng.random() < 0.7:
                mesh_obj("Parede_Lado", box_bm(0.1, 60, alt), mat_aleatorio(rng, "PL"), (sgn * (lado + rng.uniform(0, 3)), 0, alt / 2))
        if rng.random() < 0.8:
            mesh_obj("Teto", plane_bm(60, 60), mat_aleatorio(rng, "Teto"), (0, 0, alt))
            meta["teto_m"] = round(alt, 3)
        # quadros/cartazes na parede do fundo
        for i in range(rng.randint(0, 6)):
            w, h = rng.uniform(0.2, 1.5), rng.uniform(0.2, 1.2)
            q = Euler((math.radians(90), 0, 0)).to_quaternion()
            t = rng.random()
            m = (mat_papel(rng) if t < 0.35 else
                 mat_aleatorio(rng, "Cartaz", c1=vermelho(rng) if t < 0.55 else None))
            mesh_obj("Cartaz", plane_bm(w, h), m, (rng.uniform(-6, 6), fundo - 0.005, rng.uniform(h / 2 + 0.1, alt - h / 2)), q)
    meta["externo"] = externo
    return externo

def colocar_distratores(rng, cam, alvos):
    for i in range(rng.randint(3, 18)):
        size = math.exp(rng.uniform(math.log(0.08), math.log(1.5)))
        u, v = rng.uniform(-0.1, 1.1), rng.uniform(0.3, 1.1)
        ray = cam.ray(u, v)
        d = rng.uniform(0.6, 14)
        p = cam.loc + ray * d
        p.z = size / 2 * rng.uniform(0.6, 1.0) if rng.random() < 0.75 else rng.uniform(size / 2, 2.2)
        bm, k = prim_bm(rng, size)
        # distancia minima: nada de camera dentro/colada num objeto, nem objeto engolindo um alvo
        raio = max(v.co.length for v in bm.verts)
        if (p - cam.loc).length - raio < 0.35 or any((p - a.center).length < raio + 1.2 * a.R for a in alvos):
            bm.free()
            continue
        tipo = rng.random()
        if tipo < 0.12:       # cone de transito listrado vermelho/branco
            m = mat_aleatorio(rng, "Listrado", c1=vermelho(rng), c2=srgb2lin((0.95, 0.95, 0.95)))
        elif tipo < 0.30:     # objeto vermelho qualquer
            m = mat_aleatorio(rng, "Vermelho", c1=vermelho(rng))
        else:
            m = mat_aleatorio(rng, "Distrator")
        q = Euler((rng.uniform(-0.3, 0.3), rng.uniform(-0.3, 0.3), rng.uniform(0, 6.3))).to_quaternion()
        mesh_obj(f"Distrator_{i}_{k}", bm, m, p, q, smooth=k in ("esfera", "cilindro", "toro", "cone"))
    # folhas soltas em branco (no chao, encostadas ou penduradas): papel branco nao e alvo
    for i in range(rng.choice([0, 0, 1, 2, 3])):
        k = math.exp(rng.uniform(math.log(0.5), math.log(2.5)))
        w, h = PAGE_W * k, PAGE_H * k
        ray = cam.ray(rng.uniform(0.05, 0.95), rng.uniform(0.2, 0.95))
        p = cam.loc + ray * rng.uniform(0.8, 10)
        if rng.random() < 0.5:                         # deitada no chao
            p.z = 0.003
            q = Euler((0, 0, rng.uniform(0, 6.3))).to_quaternion()
        else:                                          # em pe, virada para a camera
            p.z = max(p.z, h / 2 + 0.01)
            q = (cam.loc - p).to_track_quat("Z", "Y") @ Euler((0, 0, rng.gauss(0, 0.2))).to_quaternion()
        mesh_obj(f"Papel_Branco_{i}", plane_bm(w, h), mat_papel(rng), p, q)
    # oclusores entre a camera e os alvos
    for a in alvos:
        if rng.random() < 0.28:
            frac = rng.uniform(0.3, 0.85)
            p = cam.loc.lerp(a.center, frac)
            lateral = a.basis.col[0] * rng.uniform(-1.2, 1.2) * a.R * frac + Vector((0, 0, 1)) * rng.uniform(-1, 1) * a.R * frac
            size = a.R * frac * rng.uniform(0.4, 1.6)
            bm, k = prim_bm(rng, size)
            raio = max(v.co.length for v in bm.verts)
            po = p + lateral
            if (po - cam.loc).length - raio < 0.25 or (po - a.center).length < raio + 0.02:
                bm.free()                              # colado na camera ou engolindo o alvo
                continue
            mesh_obj(f"Oclusor_{a.idx}", bm, mat_aleatorio(rng, "Oclusor"), po,
                     Euler([rng.uniform(0, 6.3) for _ in range(3)]).to_quaternion())

def iluminar(rng, externo, meta):
    world = bpy.data.worlds.new("Mundo")
    scene.world = world
    try:
        world.use_nodes = True
    except Exception:
        pass
    nt = world.node_tree
    nt.nodes.clear()
    bg = nt.nodes.new("ShaderNodeBackground")
    out = nt.nodes.new("ShaderNodeOutputWorld")
    nt.links.new(bg.outputs[0], out.inputs["Surface"])
    sun_el = math.radians(rng.uniform(8, 80))
    sun_az = rng.uniform(0, 2 * math.pi)
    if externo or rng.random() < 0.3:
        sky = nt.nodes.new("ShaderNodeTexSky")
        for attr, val in (("sky_type", "MULTIPLE_SCATTERING"), ("sun_disc", False),
                          ("sun_elevation", sun_el), ("sun_rotation", sun_az),
                          ("air_density", rng.uniform(0.5, 3)), ("dust_density", rng.uniform(0.5, 6))):
            try:
                setattr(sky, attr, val)
            except Exception:
                pass
        nt.links.new(sky.outputs[0], bg.inputs["Color"])
        bg.inputs["Strength"].default_value = rng.uniform(0.05, 0.35)
    else:
        bg.inputs["Color"].default_value = (*cor(rng, sat=(0, 0.3), val=(0.3, 1.0)), 1)
        bg.inputs["Strength"].default_value = rng.uniform(0.1, 1.5)
    if externo or rng.random() < 0.35:
        sd = bpy.data.lights.new("Sol", "SUN")
        sd.energy = rng.uniform(1.0, 6.0)
        sd.angle = math.radians(rng.uniform(0.5, 8))
        sd.color = colorsys.hsv_to_rgb(rng.uniform(0.05, 0.6), rng.uniform(0, 0.2), 1.0)
        so = bpy.data.objects.new("Sol", sd); coll.objects.link(so)
        so.rotation_euler = Euler((math.pi / 2 - sun_el, 0, sun_az + math.pi))
    if not externo:
        for i in range(rng.randint(1, 4)):
            tipo = rng.choice(["POINT", "AREA", "SPOT"])
            ld = bpy.data.lights.new(f"Luz_{i}", tipo)
            ld.energy = rng.uniform(40, 900) if tipo != "AREA" else rng.uniform(100, 2000)
            ld.color = colorsys.hsv_to_rgb(rng.uniform(0.05, 0.6), rng.uniform(0, 0.35), 1.0)
            if tipo == "AREA":
                ld.size = rng.uniform(0.3, 2.0)
            if tipo == "SPOT":
                ld.spot_size = math.radians(rng.uniform(30, 120))
            lo = bpy.data.objects.new(f"Luz_{i}", ld); coll.objects.link(lo)
            teto = meta.get("teto_m")
            z = rng.uniform(1.5, max(1.6, teto - 0.15)) if teto else rng.uniform(1.8, 3.2)
            lo.location = (rng.uniform(-4, 4), rng.uniform(-1, 8), z)
            alvo = Vector((rng.uniform(-2, 2), rng.uniform(1, 6), rng.uniform(0, 1)))
            lo.rotation_euler = (alvo - lo.location).to_track_quat("-Z", "Y").to_euler()

# ------------------------------------------------------------------ rotulos
N_BORDA = 96
N_VIS = 160

def rotular(rng, cam, alvos):
    dg = bpy.context.evaluated_depsgraph_get()
    rotulos, info = [], []
    angs = [2 * math.pi * i / N_BORDA for i in range(N_BORDA)]
    for a in alvos:
        amostra = a.amostrador(dg)
        borda = [amostra(a.R * math.cos(t), a.R * math.sin(t)) for t in angs]
        proj = [world_to_camera_view(scene, cam.obj, p) for p in borda]
        reg = {"idx": a.idx, "variante": a.variante, "montagem": a.montagem, "negativo": a.negativo,
               "escala": round(a.s, 3), "raio_m": round(a.R, 4), "curva_graus": round(a.curva, 1),
               "rugas": round(a.rugas, 4), "brilhante": a.brilhante,
               "corte": a.corte["tipo"], "margem_corte_mm": round(a.corte["margem"] * 1000, 1)}
        if any(p.z <= 0.01 for p in proj):
            reg["rotulado"] = False; reg["motivo"] = "atras_da_camera"
            info.append(reg); continue
        us = [p.x * RES_X for p in proj]
        vs = [(1 - p.y) * RES_Y for p in proj]
        x0, x1, y0, y1 = min(us), max(us), min(vs), max(vs)
        cx0, cx1 = max(x0, 0), min(x1, RES_X)
        cy0, cy1 = max(y0, 0), min(y1, RES_Y)
        centro = world_to_camera_view(scene, cam.obj, amostra(0.0, 0.0))
        c_px = (centro.x * RES_X, (1 - centro.y) * RES_Y)
        if cx1 - cx0 <= 0 or cy1 - cy0 <= 0:
            reg["rotulado"] = False; reg["motivo"] = "fora_do_quadro"
            info.append(reg); continue
        # visibilidade por ray casting
        vis = dentro = 0
        bloqueio = {}
        for _ in range(N_VIS):
            r = a.R * math.sqrt(rng.random()); t = rng.uniform(0, 2 * math.pi)
            p = amostra(r * math.cos(t), r * math.sin(t))
            q = world_to_camera_view(scene, cam.obj, p)
            if not (0 <= q.x <= 1 and 0 <= q.y <= 1 and q.z > 0):
                continue
            dentro += 1
            d = p - cam.loc
            dist = d.length
            hit = scene.ray_cast(dg, cam.loc, d.normalized(), distance=dist - 0.004)
            if not hit[0]:
                vis += 1
            else:
                bloqueio[hit[4].name] = bloqueio.get(hit[4].name, 0) + 1
        normal = Vector(a.obj.matrix_world.col[2][:3]).normalized()
        view = (cam.loc - a.center).normalized()
        reg.update({
            "bbox_amodal_px": [round(x0, 1), round(y0, 1), round(x1, 1), round(y1, 1)],
            "bbox_px": [round(cx0, 1), round(cy0, 1), round(cx1, 1), round(cy1, 1)],
            "centro_real_px": [round(c_px[0], 2), round(c_px[1], 2)],
            "centro_bbox_px": [round((cx0 + cx1) / 2, 2), round((cy0 + cy1) / 2, 2)],
            "visivel": round(vis / N_VIS, 3),
            "no_quadro": round(dentro / N_VIS, 3),
            "distancia_m": round((a.center - cam.loc).length, 3),
            "bloqueado_por": dict(sorted(bloqueio.items(), key=lambda kv: -kv[1])[:3]),
            "inclinacao_graus": round(math.degrees(math.acos(max(-1, min(1, abs(normal.dot(view)))))), 1),
        })
        w, h = cx1 - cx0, cy1 - cy0
        ok = (not a.negativo) and vis / N_VIS >= 0.30 and w >= 5 and h >= 5
        reg["rotulado"] = ok
        if ok:
            rotulos.append((0, (cx0 + cx1) / 2 / RES_X, (cy0 + cy1) / 2 / RES_Y, w / RES_X, h / RES_Y))
        info.append(reg)
    return rotulos, info

def camera_fechada(cam, ponto=None):
    """Nome do distrator/oclusor que contem o ponto (camera por padrao), ou None.
    Teste de paridade: um raio que sai de dentro de uma malha fechada a atravessa um numero impar de vezes
    (3 direcoes, maioria de votos)."""
    dg = bpy.context.evaluated_depsgraph_get()
    p = cam.loc if ponto is None else ponto
    for ob in scene.objects:
        # planos (chao, teto, folhas, cartazes, papeis) nao sao fechados: ficam de fora
        if ob.type != "MESH" or ob.name.startswith(("Chao", "Teto", "Alvo_", "Cartaz", "Papel_Branco")):
            continue
        inv = ob.matrix_world.inverted()
        o = inv @ p
        votos = 0
        for d in ((1, 0, 0), (0, 1, 0), (0, 0, 1)):
            dl = (inv.to_3x3() @ Vector(d)).normalized()
            n, orig = 0, o.copy()
            for _ in range(32):
                ok, loc, _, _ = ob.ray_cast(orig, dl, depsgraph=dg)
                if not ok:
                    break
                n += 1
                orig = loc + dl * 1e-5
            votos += n % 2
        if votos >= 2:
            return ob.name
    return None

# ------------------------------------------------------------------ render
def configurar_render():
    scene.render.engine = "CYCLES"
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
                print("Cycles device:", dev_type)
                break
    except Exception as e:
        print("GPU indisponivel:", e)
    c = scene.cycles
    c.use_adaptive_sampling = True
    c.adaptive_threshold = 0.03
    c.use_denoising = True
    c.max_bounces = 6
    c.caustics_reflective = c.caustics_refractive = False
    scene.render.resolution_x, scene.render.resolution_y = RES_X, RES_Y
    scene.render.use_persistent_data = True

def medir_brilho(path):
    im = bpy.data.images.load(path, check_existing=False)
    px = np.empty(len(im.pixels), dtype=np.float32)
    im.pixels.foreach_get(px)
    bpy.data.images.remove(im)
    px = px.reshape(-1, 4)
    return float((px[:, 0] * 0.2126 + px[:, 1] * 0.7152 + px[:, 2] * 0.0722).mean())

def farol(rng, cam):
    """Luz junto da camera (como um farol do robo), usada so se a cena ficou escura demais."""
    ld = bpy.data.lights.new("Farol", "SPOT")
    ld.energy = rng.uniform(150, 600)
    ld.spot_size = math.radians(rng.uniform(70, 120))
    lo = bpy.data.objects.new("Farol", ld); coll.objects.link(lo)
    lo.location = cam.loc + Vector((rng.uniform(-0.2, 0.2), 0, rng.uniform(0.05, 0.4)))
    lo.rotation_euler = cam.rot.to_euler()

def renderizar(rng, caminho, meta, tmp, cam):
    vt = "Standard" if rng.random() < 0.7 else "AgX"
    scene.view_settings.view_transform = vt
    scene.view_settings.look = "None"
    # medicao de exposicao (como o auto-exposure da camera)
    scene.view_settings.exposure = 0.0
    scene.render.resolution_percentage = 12
    scene.cycles.samples = 8
    scene.cycles.use_denoising = False
    scene.render.image_settings.file_format = "PNG"
    scene.render.filepath = tmp
    t_m = time.time()
    bpy.ops.render.render(write_still=True)
    brilho = medir_brilho(tmp)
    if brilho < 0.02:                   # luzes bloqueadas: acende o farol e mede de novo
        farol(rng, cam)
        meta["farol"] = True
        bpy.ops.render.render(write_still=True)
        brilho = medir_brilho(tmp)
    meta["t_medicao_s"] = round(time.time() - t_m, 2)
    brilho = max(brilho, 1e-4)
    alvo_brilho = rng.uniform(0.30, 0.55)
    expo = max(min(2.2 * math.log2(alvo_brilho / brilho), 5.0), -5.0)
    scene.view_settings.exposure = expo
    scene.render.resolution_percentage = 100
    scene.cycles.samples = args.samples
    scene.cycles.use_denoising = True
    scene.render.image_settings.file_format = "JPEG"
    q = rng.randint(72, 95)
    scene.render.image_settings.quality = q
    scene.render.filepath = caminho
    t_r = time.time()
    bpy.ops.render.render(write_still=True)
    meta["t_render_s"] = round(time.time() - t_r, 2)
    meta.update({"view_transform": vt, "exposicao": round(expo, 2), "brilho_medido": round(brilho, 3),
                 "jpeg_qualidade": q})

# ------------------------------------------------------------------ laco principal
def main():
    out = args.out
    for sub in ("images", "labels", "meta"):
        os.makedirs(os.path.join(out, sub, args.split), exist_ok=True)
    with open(os.path.join(out, "data.yaml"), "w", encoding="utf-8") as f:
        # sem a chave "path": o Ultralytics usa a pasta do proprio data.yaml, e o dataset pode mudar de lugar
        f.write("train: images/train\nval: images/val\nnames:\n  0: alvo\n")
    configurar_render()
    tmp = os.path.join(bpy.app.tempdir or out, "_medicao.png")
    t0 = time.time()
    fechadas = []
    for i in range(args.start, args.start + args.n):
        nome = f"{args.split}_s{args.seed}_{i:06d}"
        # ate 3 tentativas: se a cena sair escura demais mesmo com o farol, sorteia outra para esta imagem
        for tentativa in range(3):
            img_seed = args.seed * 1_000_003 + i + 7919 * tentativa
            rng = random.Random(img_seed)
            t_ini = time.time()
            limpar()
            scene.cycles.seed = img_seed % 2**31
            meta = {"arquivo": nome + ".jpg", "seed": img_seed, "tentativa": tentativa, "resolucao": [RES_X, RES_Y]}
            cam = Cam(rng)
            meta["camera"] = {"altura_m": round(cam.h, 3), "hfov_graus": round(math.degrees(cam.hfov), 1),
                              "pitch_graus": round(math.degrees(cam.pitch), 1), "roll_graus": round(math.degrees(cam.roll), 1)}
            alvos, suportes = colocar_alvos(rng, cam, meta)
            construir_suportes(rng, suportes)
            construir_fardos(rng, suportes)
            externo = construir_ambiente(rng, cam, alvos, meta)
            colocar_distratores(rng, cam, alvos)
            iluminar(rng, externo, meta)
            bpy.context.view_layer.update()
            if args.verificar:
                break
            rotulos, info = rotular(rng, cam, alvos)
            meta["alvos"] = info
            meta["t_cena_s"] = round(time.time() - t_ini, 2)
            renderizar(rng, os.path.join(out, "images", args.split, nome + ".jpg"), meta, tmp, cam)
            if meta["brilho_medido"] >= 0.01:
                break
            print(f"  {nome}: cena escura demais (brilho {meta['brilho_medido']}), sorteando outra", flush=True)
        if args.verificar:
            fechado = camera_fechada(cam)
            if fechado:
                fechadas.append({"arquivo": nome + ".jpg", "objeto": fechado})
                print("CAMERA FECHADA:", nome, "dentro de", fechado, flush=True)
            continue
        with open(os.path.join(out, "labels", args.split, nome + ".txt"), "w") as f:
            for c, x, y, w, h in rotulos:
                f.write(f"{c} {x:.6f} {y:.6f} {w:.6f} {h:.6f}\n")
        with open(os.path.join(out, "meta", args.split, nome + ".json"), "w", encoding="utf-8") as f:
            json.dump(meta, f, indent=1, ensure_ascii=False)
        feitos = i - args.start + 1
        dt = (time.time() - t0) / feitos
        print(f"[{feitos}/{args.n}] {nome}  alvos={len(alvos)} rotulados={len(rotulos)}  "
              f"{dt:.2f}s/img  faltam ~{dt * (args.n - feitos) / 60:.1f} min", flush=True)
    if args.verificar:
        arq = os.path.join(out, f"verificacao_{args.split}_s{args.seed}.json")
        with open(arq, "w", encoding="utf-8") as f:
            json.dump(fechadas, f, indent=1, ensure_ascii=False)
        print(f"VERIFICACAO: {len(fechadas)} de {args.n} cenas com a camera fechada -> {arq}", flush=True)


if __name__ == "__main__":   # permite `import gerar_dataset` (gerar_labels_seg.py) sem rodar
    main()
