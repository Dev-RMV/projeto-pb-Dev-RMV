# Video de TESTE para a deteccao/rastreamento: camera de robo passeando no campo de tiro da cena
# estetica (sem flechas) + dois alvos impressos (folha A4 numa caixa e recorte circular numa placa).
# Gera os quadros (JPEG) e o GABARITO de cada quadro (caixas YOLO + formato MOT com ID de cada alvo).
#
# Uso: blender --background --factory-startup --python scripts/alvos/video/gerar_video.py -- [--previa] [--samples 32]
#   --previa : renderiza so 8 quadros espalhados, em 50%, para conferir o trajeto (video/previa/)
# Depois: python scripts/alvos/video/montar_videos.py
# Saida: video/quadros/ (720 JPEG, fora do git) e video/gabarito/ (gt_mot.txt e gabarito.json, versionados).
import json
import math
import os
import sys

import bmesh
import bpy
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Matrix, Vector

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
PREVIA = "--previa" in argv
SAMPLES = int(argv[argv.index("--samples") + 1]) if "--samples" in argv else 32
FPS = 30
DURACAO = 24.0
N = int(FPS * DURACAO)
RES_X, RES_Y = 1280, 720                 # mesmo modo da camera DV20
HFOV = 70.0                              # campo de visao da DV20 ainda nao medido; valor tipico
ALTURA_CAM = 0.60                        # altura da camera no robo (m)
PITCH = 2.0                              # camera levemente para cima (graus)

# ------------------------------------------------------------------ 1) cena estetica, sem renderizar
os.environ["SO_CENA"] = "1"
cena_py = os.path.join(RAIZ, "gerador", "cena_cosmetica.py")
g = {"__name__": "__cena__", "__file__": cena_py}
exec(compile(open(cena_py, encoding="utf-8").read(), cena_py, "exec"), g)
scene = bpy.context.scene
coll = scene.collection

for ob in list(bpy.data.objects):        # flechas fora (atrapalhariam a deteccao)
    if ob.name.startswith("Flecha_"):
        bpy.data.objects.remove(ob, do_unlink=True)


def basis_from_normal(n, up=Vector((0, 0, 1))):
    n = n.normalized()
    x = up.cross(n).normalized()
    return Matrix((x, n.cross(x), n)).transposed()


def material(nome, cor, rugosidade=0.7):
    m = bpy.data.materials.new(nome)
    try:
        m.use_nodes = True
    except Exception:
        pass
    b = next(n for n in m.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
    b.inputs["Base Color"].default_value = (*cor, 1)
    b.inputs["Roughness"].default_value = rugosidade
    return m


def caixa(nome, dims, centro, basis, mat):
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    bmesh.ops.scale(bm, vec=dims, verts=bm.verts)
    me = bpy.data.meshes.new(nome); bm.to_mesh(me); bm.free()
    me.materials.append(mat)
    ob = bpy.data.objects.new(nome, me); coll.objects.link(ob)
    ob.matrix_world = Matrix.Translation(centro) @ basis.to_4x4()
    return ob


# ------------------------------------------------------------------ 2) alvos impressos (arte real)
spec = json.load(open(os.path.join(RAIZ, "gerador", "arte", "variantes.json"), encoding="utf-8"))
PW, PH, RT = spec["pagina_mm"][0] / 1000, spec["pagina_mm"][1] / 1000, spec["raio_mm"] / 1000
img = bpy.data.images.load(os.path.join(RAIZ, "gerador", "arte", "alvo_principal.png"))
mat_folha = bpy.data.materials.new("Folha_Impressa")
try:
    mat_folha.use_nodes = True
except Exception:
    pass
nt = mat_folha.node_tree
bsdf = next(n for n in nt.nodes if n.type == "BSDF_PRINCIPLED")
tex = nt.nodes.new("ShaderNodeTexImage"); tex.image = img
nt.links.new(tex.outputs["Color"], bsdf.inputs["Base Color"])
bsdf.inputs["Roughness"].default_value = 0.65


def folha(nome, centro, basis, circular=False):
    bm = bmesh.new()
    if circular:
        bmesh.ops.create_circle(bm, cap_ends=True, segments=128, radius=RT * 1.03)   # recorte com 3% de margem
    else:
        for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            bm.verts.new((x * PW / 2, y * PH / 2, 0))
        bm.faces.new(bm.verts)
    uv = bm.loops.layers.uv.new("UVMap")
    for f in bm.faces:
        for lp in f.loops:
            lp[uv].uv = (lp.vert.co.x / PW + 0.5, lp.vert.co.y / PH + 0.5)
    me = bpy.data.meshes.new(nome); bm.to_mesh(me); bm.free()
    me.materials.append(mat_folha)
    ob = bpy.data.objects.new(nome, me); coll.objects.link(ob)
    ob.matrix_world = Matrix.Translation(centro) @ basis.to_4x4()
    return ob


# folha A4 inteira na frente de uma caixa de papelao
p_caixa = Vector((-2.2, -3.0, 0.0))
n_caixa = Vector((-3.0 - p_caixa.x, -11.0 - p_caixa.y, 0)).normalized()
b_caixa = basis_from_normal(n_caixa)
caixa("Caixa_Papelao", (0.50, 0.45, 0.35), p_caixa + Vector((0, 0, 0.225)) - n_caixa * 0.175, b_caixa,
      material("Papelao", (0.45, 0.30, 0.16), 0.85))
c_folha_caixa = p_caixa + Vector((0, 0, 0.225)) + n_caixa * 0.002
folha("Alvo_4_Folha", c_folha_caixa, b_caixa)

# recorte circular numa placa de madeira num poste
p_placa = Vector((4.0, -4.5, 0.85))
n_placa = Vector((-1.5 - p_placa.x, -7.0 - p_placa.y, 0)).normalized()
n_placa = (n_placa * math.cos(math.radians(8)) + Vector((0, 0, 1)) * math.sin(math.radians(8))).normalized()
b_placa = basis_from_normal(n_placa)
mat_madeira = material("Madeira_Placa", (0.30, 0.17, 0.08), 0.6)
caixa("Placa", (0.34, 0.34, 0.015), p_placa - n_placa * 0.009, b_placa, mat_madeira)
caixa("Poste", (0.05, 0.05, 0.85 - 0.17), Vector((p_placa.x, p_placa.y, (0.85 - 0.17) / 2)) - n_placa * 0.04,
      basis_from_normal(Vector((n_placa.x, n_placa.y, 0))), mat_madeira)
folha("Alvo_5_Recorte", p_placa + n_placa * 0.0015, b_placa, circular=True)

# ------------------------------------------------------------------ 3) camera do robo e trajeto
cam_data = bpy.data.cameras.new("Camera_Robo")
cam_data.sensor_fit = "HORIZONTAL"
cam_data.sensor_width = 36.0
cam_data.lens = 18.0 / math.tan(math.radians(HFOV / 2))
cam_data.clip_start = 0.05
cam = bpy.data.objects.new("Camera_Robo", cam_data)
coll.objects.link(cam)
scene.camera = cam

# (tempo s, x, y, rumo em graus: 0 = +Y, positivo = para a direita). Entre dois pontos o robo acelera e
# freia suavemente; pontos repetidos = robo parado.
TRAJETO = [
    (0.0, -3.0, -11.0, 22),
    (1.5, -3.0, -11.0, 22),     # parado
    (8.5, -1.8, -7.2, 18),      # anda ~4 m devagar
    (10.0, -1.8, -7.2, 18),     # para
    (13.5, -1.8, -7.2, 58),     # gira no lugar para a direita (placa e alvos 2/3)
    (15.0, -1.8, -7.2, 58),     # para
    (19.0, -1.8, -7.2, -10),    # gira para a esquerda (caixa)
    (20.0, -1.8, -7.2, -10),    # para
    (24.0, -1.6, -5.0, 0),      # anda ~2 m em direcao a caixa
]


def pose(t):
    for (t0, x0, y0, r0), (t1, x1, y1, r1) in zip(TRAJETO, TRAJETO[1:]):
        if t <= t1:
            u = 0.0 if t1 == t0 else min(max((t - t0) / (t1 - t0), 0.0), 1.0)
            s = u * u * (3 - 2 * u)                         # acelera e freia suave
            movendo = (x0, y0, r0) != (x1, y1, r1) and 0 < u < 1
            return x0 + (x1 - x0) * s, y0 + (y1 - y0) * s, r0 + (r1 - r0) * s, movendo
    t_, x, y, r = TRAJETO[-1]
    return x, y, r, False


for f in range(1, N + 1):
    t = (f - 1) / FPS
    x, y, rumo, movendo = pose(t)
    a = 1.0 if movendo else 0.25                            # vibracao do robo (menor parado)
    z = ALTURA_CAM + a * 0.002 * (math.sin(2 * math.pi * 7.3 * t) + 0.6 * math.sin(2 * math.pi * 13.1 * t + 1.0))
    pitch = PITCH + a * 0.25 * math.sin(2 * math.pi * 5.7 * t + 0.3)
    roll = a * 0.3 * math.sin(2 * math.pi * 4.1 * t + 2.0)
    cam.location = (x, y, z)
    cam.rotation_euler = (math.radians(90 + pitch), math.radians(roll), math.radians(-rumo))
    cam.keyframe_insert("location", frame=f)
    cam.keyframe_insert("rotation_euler", frame=f)

scene.frame_start, scene.frame_end = 1, N
scene.render.fps = FPS
scene.render.use_motion_blur = True
scene.render.motion_blur_shutter = 0.5                     # 1/60 s, como uma camera a 30 fps

# ------------------------------------------------------------------ 4) gabarito por quadro
bpy.context.view_layer.update()
FACE_R, FACE_T = g["FACE_R"], g["FACE_T"]
alvos = []
for i in (1, 2, 3):
    M = bpy.data.objects[f"Alvo_{i}"].matrix_world.copy()
    alvos.append({"id": i, "nome": f"fardo_{i}", "R": FACE_R, "M": M, "z": FACE_T})
for i, nome in ((4, "Alvo_4_Folha"), (5, "Alvo_5_Recorte")):
    alvos.append({"id": i, "nome": nome, "R": RT, "M": bpy.data.objects[nome].matrix_world.copy(), "z": 0.0005})
N_BORDA, N_VIS = 96, 64
ouro = math.pi * (3 - math.sqrt(5))
for a in alvos:
    a["borda"] = [a["M"] @ Vector((a["R"] * math.cos(2 * math.pi * k / N_BORDA),
                                   a["R"] * math.sin(2 * math.pi * k / N_BORDA), a["z"])) for k in range(N_BORDA)]
    a["dentro"] = [a["M"] @ Vector((a["R"] * math.sqrt((k + 0.5) / N_VIS) * math.cos(k * ouro),
                                    a["R"] * math.sqrt((k + 0.5) / N_VIS) * math.sin(k * ouro), a["z"] + 0.002))
                   for k in range(N_VIS)]
    a["centro"] = a["M"] @ Vector((0, 0, a["z"]))

scene.render.resolution_x, scene.render.resolution_y = RES_X, RES_Y
scene.render.resolution_percentage = 100


def gabarito(f):
    scene.frame_set(f)
    dg = bpy.context.evaluated_depsgraph_get()
    loc = cam.matrix_world.translation.copy()
    linhas_yolo, linhas_mot, info = [], [], []
    for a in alvos:
        pr = [world_to_camera_view(scene, cam, p) for p in a["borda"]]
        if any(p.z <= 0.05 for p in pr):
            continue
        us = [p.x * RES_X for p in pr]
        vs = [(1 - p.y) * RES_Y for p in pr]
        x0, x1 = max(min(us), 0), min(max(us), RES_X)
        y0, y1 = max(min(vs), 0), min(max(vs), RES_Y)
        if x1 - x0 <= 0 or y1 - y0 <= 0:
            continue
        vis = 0
        for p in a["dentro"]:
            q = world_to_camera_view(scene, cam, p)
            if not (0 <= q.x <= 1 and 0 <= q.y <= 1 and q.z > 0):
                continue
            d = p - loc
            if not scene.ray_cast(dg, loc, d.normalized(), distance=d.length - 0.004)[0]:
                vis += 1
        vis /= N_VIS
        if vis <= 0:
            continue
        c = world_to_camera_view(scene, cam, a["centro"])
        w, h = x1 - x0, y1 - y0
        linhas_mot.append(f"{f},{a['id']},{x0:.1f},{y0:.1f},{w:.1f},{h:.1f},1,1,{vis:.3f}")
        rot = vis >= 0.30 and w >= 5 and h >= 5
        if rot:
            linhas_yolo.append(f"0 {(x0 + x1) / 2 / RES_X:.6f} {(y0 + y1) / 2 / RES_Y:.6f} {w / RES_X:.6f} {h / RES_Y:.6f}")
        info.append({"id": a["id"], "alvo": a["nome"], "bbox_px": [round(x0, 1), round(y0, 1), round(x1, 1), round(y1, 1)],
                     "centro_real_px": [round(c.x * RES_X, 2), round((1 - c.y) * RES_Y, 2)], "visivel": round(vis, 3),
                     "rotulado": rot, "distancia_m": round((a["centro"] - loc).length, 2)})
    return linhas_yolo, linhas_mot, info


# ------------------------------------------------------------------ 5) render
scene.cycles.samples = SAMPLES
scene.cycles.use_adaptive_sampling = True
scene.cycles.adaptive_threshold = 0.03
scene.cycles.use_denoising = True
scene.render.use_persistent_data = True
scene.render.image_settings.file_format = "JPEG"
scene.render.image_settings.quality = 95

if PREVIA:
    pasta = os.path.join(AQUI, "previa")
    os.makedirs(pasta, exist_ok=True)
    scene.render.resolution_percentage = 50
    for f in (1, 90, 240, 330, 420, 520, 620, 720):
        _, mot, _ = gabarito(f)
        scene.frame_set(f)
        scene.render.filepath = os.path.join(pasta, f"previa_{f:04d}.jpg")
        bpy.ops.render.render(write_still=True)
        print("previa", f, "| alvos no gabarito:", [m.split(",")[1] for m in mot])
else:
    pasta_q = os.path.join(AQUI, "quadros")
    pasta_l = os.path.join(AQUI, "gabarito", "labels_yolo")
    os.makedirs(pasta_q, exist_ok=True)
    os.makedirs(pasta_l, exist_ok=True)
    mot_todas, meta = [], {"fps": FPS, "quadros": N, "resolucao": [RES_X, RES_Y], "hfov_graus": HFOV,
                           "altura_camera_m": ALTURA_CAM, "trajeto": TRAJETO,
                           "alvos": {a["id"]: a["nome"] for a in alvos}, "por_quadro": {}}
    for f in range(1, N + 1):
        yolo, mot, info = gabarito(f)
        with open(os.path.join(pasta_l, f"quadro_{f:04d}.txt"), "w") as fh:
            fh.write("\n".join(yolo) + ("\n" if yolo else ""))
        mot_todas += mot
        meta["por_quadro"][f] = info
    with open(os.path.join(AQUI, "gabarito", "gt_mot.txt"), "w") as fh:
        fh.write("\n".join(mot_todas) + "\n")
    with open(os.path.join(AQUI, "gabarito", "gabarito.json"), "w", encoding="utf-8") as fh:
        json.dump(meta, fh, ensure_ascii=False)
    print("gabarito pronto:", len(mot_todas), "caixas em", N, "quadros", flush=True)
    scene.render.filepath = os.path.join(pasta_q, "quadro_####")
    bpy.ops.render.render(animation=True)
    print("VIDEO OK", flush=True)
