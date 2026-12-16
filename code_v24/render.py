"""MuJoCo 로 부품 · 조립 그림을 그린다(PNG 배열). shot([(메시, rgb)], 방향, 크기)."""
import os; os.environ.setdefault("MUJOCO_GL", "egl")
import numpy as np, mujoco, tempfile, trimesh


def shot(items, az=35, el=-20, size=(1600, 1200), zoom=1.0, bg=(1, 1, 1), look=None, extent=None):
    spec = mujoco.MjSpec(); spec.visual.global_.offwidth, spec.visual.global_.offheight = size
    spec.visual.quality.shadowsize = 4096; spec.visual.quality.offsamples = 8
    spec.visual.headlight.ambient = [.45] * 3; spec.visual.headlight.diffuse = [.45] * 3; spec.visual.headlight.specular = [.1] * 3
    t = spec.add_texture(); t.name = "sky"; t.type = mujoco.mjtTexture.mjTEXTURE_SKYBOX; t.builtin = mujoco.mjtBuiltin.mjBUILTIN_FLAT
    t.rgb1 = bg; t.rgb2 = bg; t.width = 64; t.height = 384
    L = spec.worldbody.add_light(); L.pos = [.6, -1, 1.6]; L.dir = [-.4, .6, -1]; L.diffuse = [.35] * 3; L.castshadow = False
    lo, hi = np.full(3, 1e9), np.full(3, -1e9)
    for k, it in enumerate(items):
        m, c = it[0], it[1]; al = it[2] if len(it) > 2 else 1.0
        lo = np.minimum(lo, m.bounds[0]); hi = np.maximum(hi, m.bounds[1])
        F = m.faces; V = m.vertices[F].reshape(-1, 3) * 1e-3                       # 면마다 따로(모서리가 또렷하게)
        e = spec.add_mesh(); e.name = f"m{k}"; e.uservert = V.astype(np.float32).ravel(); e.userface = np.arange(len(V)).astype(np.int32)
        e.usernormal = np.repeat(m.face_normals, 3, 0).astype(np.float32).ravel(); e.userfacenormal = np.arange(len(V)).astype(np.int32)
        e.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL
        g = spec.worldbody.add_geom(); g.type = mujoco.mjtGeom.mjGEOM_MESH; g.meshname = e.name; g.rgba = [*c, al]; g.contype = 0; g.conaffinity = 0
    md = spec.compile(); d = mujoco.MjData(md); mujoco.mj_forward(md, d)
    r = mujoco.Renderer(md, size[1], size[0]); cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = (np.array(look) if look is not None else (lo + hi) / 2) * 1e-3
    md.vis.global_.fovy = 12
    rad = (extent if extent else np.linalg.norm(hi - lo) / 2) * 1e-3
    cam.distance = rad / np.tan(np.radians(6)) / zoom * .95; cam.azimuth = az; cam.elevation = el
    md.vis.map.znear = .01; r.update_scene(d, cam); img = r.render().copy(); r.close()
    return img


def up_rot(up):
    return trimesh.geometry.align_vectors(np.array(up, float), [0, 0, 1])
