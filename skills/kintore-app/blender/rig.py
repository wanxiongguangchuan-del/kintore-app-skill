# 筋トレのお手本アニメを Blender で一から作る：人体モデル・道具・照明・カメラ
# Blender 4.5 で動作確認。make.py から読み込む
import bpy, math
from mathutils import Vector, Matrix, Euler, Quaternion

V = Vector

# ---------- 色 ----------
def mat(name, color, rough=0.5, emit=None, emit_str=0.0, metal=0.0, sss=0.0):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = next(n for n in m.node_tree.nodes if n.type == 'BSDF_PRINCIPLED')
    b.inputs['Base Color'].default_value = (*color, 1)
    b.inputs['Roughness'].default_value = rough
    b.inputs['Metallic'].default_value = metal
    if sss:
        b.inputs['Subsurface Weight'].default_value = sss
        b.inputs['Subsurface Radius'].default_value = (0.4, 0.25, 0.2)
        b.inputs['Subsurface Scale'].default_value = 0.03
    if emit:
        b.inputs['Emission Color'].default_value = (*emit, 1)
        b.inputs['Emission Strength'].default_value = emit_str
    return m


class Rig:
    """骨組み（IK つき）と、骨に付けた体の形・筋肉"""

    def __init__(self, hot=(), meta_k=1.42):
        self.hot = set(hot)
        self.meta_k = meta_k
        self.meta_n = 0
        self.body_mat = mat('体', (0.50, 0.50, 0.52), rough=0.42, sss=0.15)
        self.hot_mat = mat('効く筋肉', (0.95, 0.16, 0.10), rough=0.38, emit=(1.0, 0.22, 0.10), emit_str=0.9)
        self.muscles = {}
        self.build_armature()
        self.build_body()
        self.calibrate_poles()

    # ---------- 骨組み ----------
    def build_armature(self):
        ad = bpy.data.armatures.new('骨')
        ob = bpy.data.objects.new('骨', ad)
        bpy.context.scene.collection.objects.link(ob)
        bpy.context.view_layer.objects.active = ob
        ob.select_set(True)
        bpy.ops.object.mode_set(mode='EDIT')
        eb = ad.edit_bones

        def bone(name, h, t, parent=None, roll=0.0, conn=False):
            b = eb.new(name)
            b.head, b.tail, b.roll = V(h), V(t), roll
            if parent:
                b.parent = eb[parent]
                b.use_connect = conn
            return b

        bone('root', (0, 0, 0), (0, 0.2, 0))
        bone('pelvis', (0, 0, 0.93), (0, 0, 1.05), 'root')
        bone('spine', (0, 0, 1.05), (0, 0, 1.25), 'pelvis', conn=True)
        bone('chest', (0, 0, 1.25), (0, 0, 1.45), 'spine', conn=True)
        bone('neck', (0, 0, 1.45), (0, -0.01, 1.54), 'chest', conn=True)
        bone('head', (0, -0.01, 1.54), (0, -0.01, 1.74), 'neck', conn=True)
        for s, x in (('L', 1), ('R', -1)):
            bone(f'clav.{s}', (0.03 * x, 0, 1.42), (0.19 * x, 0.0, 1.42), 'chest')
            bone(f'upperarm.{s}', (0.19 * x, 0, 1.42), (0.19 * x, 0.025, 1.14), f'clav.{s}', conn=True)
            bone(f'forearm.{s}', (0.19 * x, 0.025, 1.14), (0.19 * x, 0.0, 0.88), f'upperarm.{s}', conn=True)
            bone(f'hand.{s}', (0.19 * x, 0.0, 0.88), (0.19 * x, -0.005, 0.79), f'forearm.{s}', conn=True)
            bone(f'thigh.{s}', (0.095 * x, 0, 0.93), (0.095 * x, -0.025, 0.51), 'pelvis')
            bone(f'shin.{s}', (0.095 * x, -0.025, 0.51), (0.095 * x, 0.0, 0.09), f'thigh.{s}', conn=True)
            bone(f'foot.{s}', (0.095 * x, 0.0, 0.09), (0.095 * x, -0.15, 0.02), f'shin.{s}', conn=True)
            # IK の目標（世界の向きのまま）と、ひじ・ひざの向き
            bone(f'ik_hand.{s}', (0.19 * x, 0.0, 0.88), (0.19 * x, 0.1, 0.88), 'root')
            bone(f'pole_arm.{s}', (0.19 * x, 0.6, 1.14), (0.19 * x, 0.7, 1.14), 'root')
            bone(f'ik_foot.{s}', (0.095 * x, 0.0, 0.09), (0.095 * x, -0.15, 0.02), 'root')
            bone(f'pole_knee.{s}', (0.095 * x, -0.6, 0.51), (0.095 * x, -0.7, 0.51), 'root')
        bpy.ops.object.mode_set(mode='POSE')
        self.ob = ob
        pb = ob.pose.bones
        for p in pb:
            p.rotation_mode = 'QUATERNION'
        for s in 'LR':
            c = pb[f'forearm.{s}'].constraints.new('IK')
            c.target, c.subtarget = ob, f'ik_hand.{s}'
            c.pole_target, c.pole_subtarget = ob, f'pole_arm.{s}'
            c.chain_count = 2
            c = pb[f'shin.{s}'].constraints.new('IK')
            c.target, c.subtarget = ob, f'ik_foot.{s}'
            c.pole_target, c.pole_subtarget = ob, f'pole_knee.{s}'
            c.chain_count = 2
            c = pb[f'foot.{s}'].constraints.new('COPY_ROTATION')
            c.target, c.subtarget = ob, f'ik_foot.{s}'
            # 手首は前腕の向きに合わせつつ、少しだけ目標の向きに寄せる
        bpy.ops.object.mode_set(mode='OBJECT')
        ad.display_type = 'STICK'
        ob.hide_render = True

    def pb(self, name):
        return self.ob.pose.bones[name]

    def update(self):
        bpy.context.view_layer.update()

    # 世界の座標で、骨の位置と向きを決める（root の下の骨だけ）
    def set_world(self, name, loc=None, rot=None):
        p = self.pb(name)
        rest = p.bone.matrix_local
        r3 = rest.to_3x3()
        if loc is not None:
            p.location = r3.inverted() @ (V(loc) - rest.translation)
        if rot is not None:
            R = rot if isinstance(rot, Matrix) else Euler([math.radians(a) for a in rot], 'XYZ').to_matrix()
            p.rotation_quaternion = (r3.inverted() @ R @ r3).to_quaternion()

    # 体の骨（背骨・首）を、その骨から見た角度で曲げる：x=前に倒す y=ひねる z=横に倒す
    def bend(self, name, x=0, y=0, z=0):
        # 骨は上向きなので、ローカルの X=横軸、Y=骨の向き、Z=前後。前に倒す＝ X 軸まわり
        q = Euler((math.radians(x), math.radians(y), math.radians(-z)), 'XYZ').to_quaternion()
        self.pb(name).rotation_quaternion = q

    # 骨に付いた点（立った姿勢での座標）が、今どこにあるか
    def at(self, name, rest_point):
        p = self.pb(name)
        return self.ob.matrix_world @ (p.matrix @ p.bone.matrix_local.inverted() @ V(rest_point))

    def head_pos(self, name):
        return self.ob.matrix_world @ self.pb(name).head

    def tail_pos(self, name):
        return self.ob.matrix_world @ self.pb(name).tail

    def bone_matrix(self, name):
        p = self.pb(name)
        return self.ob.matrix_world @ p.matrix @ p.bone.matrix_local.inverted()

    def reset(self):
        for p in self.ob.pose.bones:
            p.location = (0, 0, 0)
            p.rotation_quaternion = (1, 0, 0, 0)

    # ---------- 体の形 ----------
    def blob(self, name, center, size, bone, material, rot=(0, 0, 0), seg=40, meta=False):
        if meta:
            return self.meta(center, size, bone, rot)
        me = bpy.data.meshes.new(name)
        import bmesh
        bm = bmesh.new()
        bmesh.ops.create_uvsphere(bm, u_segments=seg, v_segments=seg // 2, radius=1.0)
        bm.to_mesh(me)
        bm.free()
        for poly in me.polygons:
            poly.use_smooth = True
        o = bpy.data.objects.new(name, me)
        bpy.context.scene.collection.objects.link(o)
        o.data.materials.append(material)
        R = Euler([math.radians(a) for a in rot], 'XYZ').to_matrix().to_4x4()
        world = Matrix.Translation(V(center)) @ R @ Matrix.Diagonal((*size, 1))
        o.parent = self.ob
        o.parent_type = 'BONE'
        o.parent_bone = bone
        self.update()
        o.matrix_world = world
        return o

    # なめらかにつながる体（メタボール）。名前が「体」「体.001」…のものが1つにくっつく
    def meta(self, center, size, bone, rot=(0, 0, 0), stiff=2.0):
        name = '体' if self.meta_n == 0 else f'体.{self.meta_n:03d}'
        self.meta_n += 1
        mb = bpy.data.metaballs.new(name)
        if name == '体':
            mb.resolution = 0.02
            mb.render_resolution = 0.007
            mb.threshold = 0.6
            mb.materials.append(self.body_mat)
        el = mb.elements.new()
        el.type, el.radius, el.stiffness = 'BALL', 1.0, stiff
        o = bpy.data.objects.new(name, mb)
        bpy.context.scene.collection.objects.link(o)
        k = self.meta_k
        R = Euler([math.radians(a) for a in rot], 'XYZ').to_matrix().to_4x4()
        world = Matrix.Translation(V(center)) @ R @ Matrix.Diagonal((size[0] * k, size[1] * k, size[2] * k, 1))
        o.parent = self.ob
        o.parent_type = 'BONE'
        o.parent_bone = bone
        self.update()
        o.matrix_world = world
        return o

    # 骨に沿って皮をかぶせる（スキン＋なめらか）。重みは、近い骨ほど強くつける
    def skin_part(self, name, pts, edges, bones):
        me = bpy.data.meshes.new(name + '_芯')
        me.from_pydata([p[0] for p in pts], edges, [])
        o = bpy.data.objects.new(name + '_芯', me)
        bpy.context.scene.collection.objects.link(o)
        o.modifiers.new('皮', 'SKIN')
        for i, p in enumerate(pts):
            r = p[1] if isinstance(p[1], (tuple, list)) else (p[1], p[1])
            me.skin_vertices[0].data[i].radius = r
        me.skin_vertices[0].data[0].use_root = True
        sub = o.modifiers.new('なめらか', 'SUBSURF')
        sub.levels = sub.render_levels = 2
        self.update()
        ev = o.evaluated_get(bpy.context.evaluated_depsgraph_get())
        body = bpy.data.meshes.new_from_object(ev)
        bpy.data.objects.remove(o, do_unlink=True)
        for poly in body.polygons:
            poly.use_smooth = True
        ob = bpy.data.objects.new(name, body)
        bpy.context.scene.collection.objects.link(ob)
        ob.data.materials.append(self.body_mat)
        ob.parent = self.ob
        mod = ob.modifiers.new('骨', 'ARMATURE')
        mod.object = self.ob
        segs = []
        for bn in bones:
            bb = self.ob.data.bones[bn]
            segs.append((ob.vertex_groups.new(name=bn), V(bb.head_local), V(bb.tail_local)))
        for v in body.vertices:
            ds = []
            for g, a, b in segs:
                ab = b - a
                t = max(0.0, min(1.0, (v.co - a).dot(ab) / ab.length_squared))
                ds.append(((v.co - (a + ab * t)).length + 1e-4, g))
            ds.sort(key=lambda x: x[0])
            w = [(1 / d ** 8, g) for d, g in ds[:2]]
            tot = sum(x for x, _ in w)
            for x, g in w:
                g.add([v.index], x / tot, 'REPLACE')
        return ob

    def build_body(self):
        M = self.body_mat
        b = self.blob
        # 胴体と頭
        self.skin_part('胴体', [
            ((0, 0.01, 0.9), (0.13, 0.1)),
            ((0, 0.005, 1.0), (0.135, 0.095)),
            ((0, 0.0, 1.12), (0.12, 0.085)),
            ((0, 0.0, 1.25), (0.14, 0.095)),
            ((0, 0.0, 1.37), (0.16, 0.1)),
            ((0, 0.005, 1.44), (0.11, 0.075)),
            ((0, 0.0, 1.5), (0.05, 0.05)),
            ((0, -0.008, 1.56), (0.055, 0.055)),
            ((0, -0.012, 1.64), (0.078, 0.092)),
            ((0, -0.012, 1.72), (0.06, 0.07)),
            ((0, -0.012, 1.755), (0.02, 0.02)),
        ], [(i, i + 1) for i in range(10)], ['pelvis', 'spine', 'chest', 'neck', 'head'])
        b('あご', (0, -0.055, 1.6), (0.05, 0.045, 0.04), 'head', M)
        b('肩まわり', (0, 0.01, 1.42), (0.19, 0.08, 0.055), 'chest', M)
        for s, x in (('L', 1), ('R', -1)):
            self.skin_part(f'腕.{s}', [
                ((0.18 * x, 0.0, 1.425), 0.055),
                ((0.19 * x, 0.012, 1.3), 0.047),
                ((0.19 * x, 0.025, 1.14), 0.036),
                ((0.19 * x, 0.015, 1.04), 0.041),
                ((0.19 * x, 0.0, 0.89), 0.027),
                ((0.19 * x, -0.003, 0.83), (0.026, 0.038)),
                ((0.19 * x, -0.005, 0.78), (0.018, 0.03)),
            ], [(i, i + 1) for i in range(6)], [f'upperarm.{s}', f'forearm.{s}', f'hand.{s}'])
            self.skin_part(f'脚.{s}', [
                ((0.095 * x, 0.0, 0.95), 0.085),
                ((0.097 * x, -0.012, 0.75), 0.08),
                ((0.095 * x, -0.025, 0.51), 0.05),
                ((0.095 * x, -0.005, 0.36), 0.052),
                ((0.095 * x, 0.0, 0.11), 0.033),
                ((0.095 * x, -0.03, 0.05), (0.038, 0.035)),
                ((0.095 * x, -0.16, 0.025), (0.035, 0.018)),
            ], [(i, i + 1) for i in range(6)], [f'thigh.{s}', f'shin.{s}', f'foot.{s}'])
        # 筋肉（ふだんは体と同じ色。効く筋肉だけ赤く光らせる）
        mus = {}

        def m(key, s, *a, **k):
            o = self.blob(f'{key}.{s}', *a, self.hot_mat if key in self.hot else M, **k)
            mus.setdefault(key, []).append(o)

        for s, x in (('L', 1), ('R', -1)):
            m('chest', s, (0.075 * x, -0.072, 1.36), (0.075, 0.03, 0.06), 'chest', rot=(0, 15 * x, 0))
            m('delt', s, (0.195 * x, 0.0, 1.39), (0.056, 0.058, 0.07), 'upperarm.' + s)
            m('biceps', s, (0.19 * x, -0.016, 1.27), (0.031, 0.028, 0.085), 'upperarm.' + s)
            m('triceps', s, (0.19 * x, 0.034, 1.28), (0.032, 0.03, 0.09), 'upperarm.' + s)
            m('forearm', s, (0.193 * x, 0.002, 1.04), (0.036, 0.033, 0.08), 'forearm.' + s)
            m('traps', s, (0.065 * x, 0.03, 1.455), (0.07, 0.035, 0.04), 'chest', rot=(0, -20 * x, 0))
            m('lats', s, (0.1 * x, 0.052, 1.28), (0.055, 0.035, 0.11), 'chest', rot=(0, -10 * x, 0))
            m('abs', s, (0.03 * x, -0.058, 1.15), (0.033, 0.025, 0.1), 'spine')
            m('oblique', s, (0.093 * x, -0.028, 1.12), (0.03, 0.045, 0.07), 'spine')
            m('lowback', s, (0.04 * x, 0.058, 1.12), (0.03, 0.025, 0.1), 'spine')
            m('glute', s, (0.075 * x, 0.058, 0.88), (0.07, 0.05, 0.08), 'pelvis')
            m('quads', s, (0.097 * x, -0.042, 0.72), (0.055, 0.045, 0.17), 'thigh.' + s)
            m('hams', s, (0.095 * x, 0.028, 0.72), (0.055, 0.04, 0.16), 'thigh.' + s)
            m('calf', s, (0.095 * x, 0.016, 0.37), (0.04, 0.035, 0.09), 'shin.' + s)
            m('shin', s, (0.095 * x, -0.033, 0.3), (0.02, 0.02, 0.11), 'shin.' + s)
        self.muscles = mus

    def highlight(self, keys):
        pass  # 作るときに決める（Rig(hot=...)）

    # IK のひじ・ひざが、向けた方へ曲がるように角度を合わせる
    def calibrate_poles(self):
        for name, pole, tgt_bone, joint in (
            ('forearm.L', 'pole_arm.L', 'ik_hand.L', 'forearm.L'),
            ('forearm.R', 'pole_arm.R', 'ik_hand.R', 'forearm.R'),
            ('shin.L', 'pole_knee.L', 'ik_foot.L', 'shin.L'),
            ('shin.R', 'pole_knee.R', 'ik_foot.R', 'shin.R'),
        ):
            c = self.pb(name).constraints[0]
            arm = name.startswith('forearm')
            s = name[-1]
            x = 1 if s == 'L' else -1
            # 試す姿勢：手（足）を引き寄せて大きく曲げ、ひじ（ひざ）を横へ向ける
            self.reset()
            if arm:
                self.set_world(tgt_bone, (0.19 * x, -0.1, 1.2))
                pole_loc = V((0.9 * x, 0.0, 1.2))
            else:
                self.set_world(tgt_bone, (0.095 * x, 0.1, 0.4))
                pole_loc = V((0.9 * x, 0.0, 0.6))
            self.set_world(pole, pole_loc)
            best = None
            for ang in (-90, 0, 90, 180):
                c.pole_angle = math.radians(ang)
                self.update()
                j = self.head_pos(joint)
                d = (j - pole_loc).length
                if best is None or d < best[0]:
                    best = (d, ang)
            c.pole_angle = math.radians(best[1])
        self.reset()
        self.update()


# ---------- 道具 ----------
def _mesh_obj(name, me, material, parent=None):
    o = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(o)
    o.data.materials.append(material)
    if parent:
        o.parent = parent
    return o


def cyl(name, r, depth, material, loc=(0, 0, 0), rot=(0, 0, 0), seg=40, parent=None, bevel=0.0):
    import bmesh
    me = bpy.data.meshes.new(name)
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, segments=seg, radius1=r, radius2=r, depth=depth)
    bm.to_mesh(me)
    bm.free()
    o = _mesh_obj(name, me, material, parent)
    o.location = loc
    o.rotation_euler = [math.radians(a) for a in rot]
    _smooth_sides(o, bevel)
    return o


def box(name, size, material, loc=(0, 0, 0), rot=(0, 0, 0), parent=None, bevel=0.015):
    import bmesh
    me = bpy.data.meshes.new(name)
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    for v in bm.verts:
        v.co = V((v.co.x * size[0], v.co.y * size[1], v.co.z * size[2]))
    bm.to_mesh(me)
    bm.free()
    o = _mesh_obj(name, me, material, parent)
    o.location = loc
    o.rotation_euler = [math.radians(a) for a in rot]
    if bevel:
        m = o.modifiers.new('角を丸める', 'BEVEL')
        m.width, m.segments = bevel, 3
        m.limit_method = 'NONE'
        o.modifiers.new('なめらか', 'WEIGHTED_NORMAL')
        for poly in me.polygons:
            poly.use_smooth = True
    return o


def _smooth_sides(o, bevel):
    me = o.data
    for poly in me.polygons:
        poly.use_smooth = abs(poly.normal.z) < 0.5
    if bevel:
        m = o.modifiers.new('角を丸める', 'BEVEL')
        m.width, m.segments = bevel, 2
        m.limit_method = 'ANGLE'


class Props:
    def __init__(self):
        self.steel = mat('鉄', (0.75, 0.76, 0.78), rough=0.25, metal=1.0)
        self.black = mat('黒い金属', (0.05, 0.05, 0.055), rough=0.35, metal=0.6)
        self.plate = mat('プレート', (0.035, 0.035, 0.04), rough=0.55)
        self.pad = mat('パッド', (0.06, 0.06, 0.065), rough=0.7)
        self.frame = mat('マシンの枠', (0.18, 0.185, 0.2), rough=0.4, metal=0.7)
        self.cable_m = mat('ワイヤー', (0.6, 0.6, 0.62), rough=0.3, metal=1.0)

    def empty(self, name):
        e = bpy.data.objects.new(name, None)
        bpy.context.scene.collection.objects.link(e)
        return e

    # バーベル：まん中が原点、X 方向に長い
    def barbell(self, plates=2, length=1.9):
        root = self.empty('バーベル')
        cyl('バー', 0.0135, length, self.steel, rot=(0, 90, 0), parent=root, seg=24)
        for sgn in (1, -1):
            cyl('つば', 0.026, 0.04, self.steel, loc=(sgn * 0.62, 0, 0), rot=(0, 90, 0), parent=root)
            x = 0.665
            for i in range(plates):
                r = 0.225 if i == 0 else 0.17
                cyl('プレート', r, 0.045, self.plate, loc=(sgn * (x + 0.0225), 0, 0), rot=(0, 90, 0), parent=root, bevel=0.006)
                x += 0.05
            cyl('留め具', 0.03, 0.03, self.steel, loc=(sgn * (x + 0.015), 0, 0), rot=(0, 90, 0), parent=root)
        return root

    # ダンベル：まん中が原点、X 方向に長い
    def dumbbell(self, name='ダンベル'):
        root = self.empty(name)
        cyl('持ち手', 0.016, 0.3, self.steel, rot=(0, 90, 0), parent=root, seg=20)
        for sgn in (1, -1):
            cyl('おもり', 0.07, 0.05, self.plate, loc=(sgn * 0.09, 0, 0), rot=(0, 90, 0), parent=root, bevel=0.008)
            cyl('おもり2', 0.058, 0.03, self.plate, loc=(sgn * 0.13, 0, 0), rot=(0, 90, 0), parent=root, bevel=0.006)
        return root

    # 平らなベンチ（Y 方向に長い）。top＝座面の高さ
    def bench(self, y0=-0.25, y1=0.95, top=0.45, back_angle=0, seat_len=0.42):
        root = self.empty('ベンチ')
        th = 0.07
        if back_angle == 0:
            box('座面', (0.3, y1 - y0, th), self.pad, loc=(0, (y0 + y1) / 2, top - th / 2), parent=root)
        else:
            # 座面（y0〜y0+seat_len）と、傾けた背もたれ
            box('座面', (0.3, seat_len, th), self.pad, loc=(0, y0 + seat_len / 2, top - th / 2), parent=root)
            L = y1 - (y0 + seat_len)
            a = math.radians(back_angle)
            cy = y0 + seat_len + math.cos(a) * L / 2
            cz = top - th / 2 + math.sin(a) * L / 2
            box('背もたれ', (0.3, L, th), self.pad, loc=(0, cy, cz), rot=(back_angle, 0, 0), parent=root)
            box('背もたれの支え', (0.06, 0.06, cz), self.frame, loc=(0, cy + 0.05, cz / 2), parent=root, bevel=0.01)
        box('脚の枠', (0.08, (y1 - y0) * 0.9, 0.06), self.frame, loc=(0, (y0 + y1) / 2, top - th - 0.08), parent=root, bevel=0.01)
        for yy in (y0 + 0.08, y1 - 0.12) if back_angle == 0 else (y0 + 0.08, y0 + seat_len + 0.1):
            box('脚', (0.06, 0.06, top - th - 0.08), self.frame, loc=(0, yy, (top - th - 0.08) / 2), parent=root, bevel=0.01)
            box('脚の台', (0.42, 0.07, 0.04), self.frame, loc=(0, yy, 0.02), parent=root, bevel=0.01)
        return root

    # 横棒（懸垂・ディップス）
    def bar_between(self, a, b, r=0.016, material=None):
        a, b = V(a), V(b)
        d = b - a
        o = cyl('棒', r, d.length, material or self.steel, seg=20)
        o.location = (a + b) / 2
        o.rotation_mode = 'QUATERNION'
        o.rotation_quaternion = d.to_track_quat('Z', 'Y')
        return o

    def post(self, x, y, h, w=0.07):
        return box('柱', (w, w, h), self.frame, loc=(x, y, h / 2), bevel=0.008)

    # ケーブル：滑車から持ち手までの線（毎コマ動かす）
    def cable(self):
        o = cyl('ケーブル', 0.0045, 1.0, self.cable_m, seg=8)
        o.rotation_mode = 'QUATERNION'
        return o

    def set_cable(self, o, a, b):
        a, b = V(a), V(b)
        d = b - a
        o.location = (a + b) / 2
        o.rotation_quaternion = d.to_track_quat('Z', 'Y')
        o.scale = (1, 1, max(d.length, 0.001))

    def pulley(self, loc, facing=(0, 1, 0)):
        root = self.empty('滑車')
        cyl('滑車の輪', 0.05, 0.025, self.black, parent=root, rot=(0, 90, 0))
        box('滑車の箱', (0.05, 0.1, 0.1), self.frame, loc=(0, 0, 0.05), parent=root, bevel=0.01)
        root.location = loc
        return root


# ---------- 部屋・照明・カメラ ----------
def stage(mat_size=(1.1, 2.1), mat_center=(0, 0)):
    sc = bpy.context.scene
    w = bpy.data.worlds.new('背景')
    w.use_nodes = True
    bg = next(n for n in w.node_tree.nodes if n.type == 'BACKGROUND')
    bg.inputs['Color'].default_value = (0.012, 0.012, 0.014, 1)
    bg.inputs['Strength'].default_value = 1.0
    sc.world = w
    floor_m = mat('床', (0.02, 0.02, 0.022), rough=0.8)
    mat_m = mat('マット', (0.045, 0.045, 0.05), rough=0.9)
    box('床', (30, 30, 0.02), floor_m, loc=(0, 0, -0.01), bevel=0)
    box('マット', (mat_size[0], mat_size[1], 0.012), mat_m, loc=(mat_center[0], mat_center[1], 0.006), bevel=0.004)

    def area(name, loc, target, power, size, color=(1, 1, 1)):
        ld = bpy.data.lights.new(name, 'AREA')
        ld.energy, ld.size, ld.color = power, size, color
        lo = bpy.data.objects.new(name, ld)
        sc.collection.objects.link(lo)
        lo.location = loc
        lo.rotation_euler = (V(target) - V(loc)).to_track_quat('-Z', 'Y').to_euler()
        return lo

    area('正面の光', (-2.2, -2.6, 3.2), (0, 0, 1.0), 160, 2.5, (1.0, 0.97, 0.93))
    area('補助の光', (2.6, -1.8, 1.6), (0, 0, 1.0), 45, 3.0, (0.85, 0.9, 1.0))
    area('後ろの光', (0.6, 2.8, 2.8), (0, 0, 1.2), 220, 1.5, (0.9, 0.95, 1.0))
    area('上の光', (0, 0, 4.0), (0, 0, 0), 40, 3.0)


def camera(target, azim=-35, elev=12, dist=4.2, lens=50):
    sc = bpy.context.scene
    cd = bpy.data.cameras.new('カメラ')
    cd.lens = lens
    co = bpy.data.objects.new('カメラ', cd)
    sc.collection.objects.link(co)
    a, e = math.radians(azim), math.radians(elev)
    t = V(target)
    # azim=0 で正面（-Y 側）から見る。プラスで人の左（+X）側へ回る
    co.location = t + V((math.sin(a) * math.cos(e), -math.cos(a) * math.cos(e), math.sin(e))) * dist
    co.rotation_euler = (t - co.location).to_track_quat('-Z', 'Y').to_euler()
    sc.camera = co
    return co


def render_settings(res=640, samples=32):
    sc = bpy.context.scene
    for eng in ('BLENDER_EEVEE_NEXT', 'BLENDER_EEVEE'):
        try:
            sc.render.engine = eng
            break
        except TypeError:
            pass
    sc.render.resolution_x = sc.render.resolution_y = res
    sc.render.resolution_percentage = 100
    sc.render.image_settings.file_format = 'PNG'
    ee = sc.eevee
    ee.taa_render_samples = samples
    for k, v in (('use_shadows', True), ('use_raytracing', True), ('use_gtao', True)):
        if hasattr(ee, k):
            setattr(ee, k, v)
    sc.view_settings.view_transform = 'AgX'
    try:
        sc.view_settings.look = 'AgX - Medium High Contrast'
    except TypeError:
        pass
