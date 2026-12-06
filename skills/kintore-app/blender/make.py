# 使い方：Blender -b --factory-startup --python-exit-code 1 -P make.py -- <種目のid> <書き出すフォルダ> [コマ数] [大きさ] [still]
# 1コマずつ体を動かして、PNG で書き出す（動画にまとめるのは build.sh）
import bpy, sys, os, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mathutils import Vector as V, Matrix, Euler
import rig as RG
from human_rig import HumanRig
from exercises import EXERCISES


def clear():
    for o in list(bpy.data.objects):
        bpy.data.objects.remove(o, do_unlink=True)


def main():
    argv = sys.argv[sys.argv.index('--') + 1:]
    ex_id, out = argv[0], argv[1]
    frames = int(argv[2]) if len(argv) > 2 else 60
    res = int(argv[3]) if len(argv) > 3 else 640
    only = argv[4] if len(argv) > 4 else ''
    clear()
    spec = EXERCISES[ex_id]
    R = HumanRig(hot=spec['muscles'], grip=spec.get('grip', True)) if os.environ.get('KINTORE_BODY', 'human') == 'human' else RG.Rig(hot=spec['muscles'])
    P = RG.Props()
    RG.stage(**spec.get('stage', {}))
    ctx = spec['setup'](R, P)
    R.highlight(spec['muscles'])
    if 'trail' in spec:
        make_trail(R, P, spec, ctx)
    fit_camera(R, P, spec, ctx)
    RG.render_settings(res=res)
    os.makedirs(out, exist_ok=True)
    sc = bpy.context.scene
    todo = range(frames)
    if only:  # 確認用：決まったコマだけ
        todo = [int(x) for x in only.split(',')]
    for f in todo:
        t = f / frames
        p = spec.get('phase', default_phase)(t)
        R.reset()
        spec['pose'](R, P, ctx, p, t)
        R.update()
        if 'after' in spec:
            spec['after'](R, P, ctx, p, t)
            R.update()
        sc.render.filepath = os.path.join(out, f'f{f:03d}.png')
        bpy.ops.render.render(write_still=True)
    print('できた', ex_id, len(list(todo)))


def pose_at(R, P, spec, ctx, p, t=0):
    R.reset()
    spec['pose'](R, P, ctx, p, t)
    R.update()
    if 'after' in spec:
        spec['after'](R, P, ctx, p, t)
        R.update()


# 手（道具）の通り道に、光る点を並べる
def make_trail(R, P, spec, ctx, gap=0.035):
    import bmesh
    paths = None
    for i in range(41):
        pose_at(R, P, spec, ctx, i / 40)
        pts = spec['trail'](R, ctx)
        if paths is None:
            paths = [[] for _ in pts]
        for k, q in enumerate(pts):
            paths[k].append(V(q))
    m = bpy.data.materials.new('通り道')
    m.use_nodes = True
    b = next(n for n in m.node_tree.nodes if n.type == 'BSDF_PRINCIPLED')
    b.inputs['Base Color'].default_value = (0.3, 0.85, 1.0, 1)
    b.inputs['Emission Color'].default_value = (0.3, 0.85, 1.0, 1)
    b.inputs['Emission Strength'].default_value = 6.0
    me = bpy.data.meshes.new('通り道')
    bm = bmesh.new()
    for path in paths:
        dots = [path[0]]
        acc = 0.0
        for a, c in zip(path, path[1:]):
            seg = (c - a).length
            while acc + seg >= gap:
                k = (gap - acc) / seg if seg else 0
                a = a.lerp(c, k)
                seg = (c - a).length
                acc = 0.0
                dots.append(a.copy())
            acc += seg
        for d in dots:
            bmesh.ops.create_uvsphere(bm, u_segments=8, v_segments=6, radius=0.0075, matrix=Matrix.Translation(d))
    bm.to_mesh(me)
    bm.free()
    o = bpy.data.objects.new('通り道', me)
    bpy.context.scene.collection.objects.link(o)
    o.data.materials.append(m)
    return o


def fit_camera(R, P, spec, ctx):
    # いくつかの姿勢で、体と道具の角の点を集め、ぜんぶ画面に収まる距離を探す
    stage_names = {'床', 'マット'}
    pts = []
    dg = bpy.context.evaluated_depsgraph_get()
    for p in (0, 0.25, 0.5, 0.75, 1):
        R.reset()
        spec['pose'](R, P, ctx, p, 0)
        R.update()
        if 'after' in spec:
            spec['after'](R, P, ctx, p, 0)
            R.update()
        dg = bpy.context.evaluated_depsgraph_get()
        for o in bpy.context.scene.objects:
            if o.type != 'MESH' or o.name in stage_names or o.hide_render:
                continue
            ev = o.evaluated_get(dg)
            mw = ev.matrix_world
            pts += [mw @ V(c) for c in ev.bound_box]
    cam = dict(spec['cam'])
    margin = cam.pop('margin', 0.84)
    lo = V((min(p.x for p in pts), min(p.y for p in pts), min(p.z for p in pts)))
    hi = V((max(p.x for p in pts), max(p.y for p in pts), max(p.z for p in pts)))
    center = (lo + hi) / 2
    center.z = (lo.z + hi.z) / 2 + cam.pop('lift', 0.0)
    cam['target'] = center
    co = RG.camera(**cam)
    sc = bpy.context.scene
    half = math.atan(18 / co.data.lens)  # センサー36mm の半分
    t = math.tan(half) * margin
    fwd = (center - co.location).normalized()
    # カメラの向きはそのまま、距離だけ変える
    rot = co.rotation_euler.to_matrix()
    inv = rot.inverted()
    best = 1.0
    for d in [x * 0.05 for x in range(20, 200)]:
        loc = center - fwd * d
        ok = True
        for p in pts:
            q = inv @ (p - loc)
            z = -q.z
            if z <= 0.05 or abs(q.x / z) > t or abs(q.y / z) > t:
                ok = False
                break
        if ok:
            best = d
            break
    co.location = center - fwd * best
    return co


def default_phase(t):
    # 0→1→0 を、上と下で少しためるように
    return (1 - math.cos(2 * math.pi * t)) / 2


if __name__ == '__main__':
    main()
