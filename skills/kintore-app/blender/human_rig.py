# MPFB で作ったリアルな体（_bl/human.blend）を読み込み、rig.Rig と同じ使い方で動かす
# ・手と足は IK（目標の位置を決めると、ひじ・ひざが自然に曲がる）
# ・鍛える筋肉は、体の表面に赤く塗る（骨の重みと位置で範囲を決め、ふちをぼかす）
import bpy, os, math
from mathutils import Vector as V, Matrix, Euler

HERE = os.path.dirname(os.path.abspath(__file__))
P = 'mixamorig:'
NAMES = {'pelvis': 'Hips', 'spine': 'Spine', 'spine1': 'Spine1', 'chest': 'Spine2', 'neck': 'Neck', 'head': 'Head'}
for s, side in (('L', 'Left'), ('R', 'Right')):
    NAMES.update({f'clav.{s}': f'{side}Shoulder', f'upperarm.{s}': f'{side}Arm', f'forearm.{s}': f'{side}ForeArm',
                  f'hand.{s}': f'{side}Hand', f'thigh.{s}': f'{side}UpLeg', f'shin.{s}': f'{side}Leg',
                  f'foot.{s}': f'{side}Foot', f'toe.{s}': f'{side}ToeBase'})
EXTRA = ('ik_hand', 'pole_arm', 'ik_foot', 'pole_knee')


def bn(name):
    if name.split('.')[0] in EXTRA:
        return name
    return P + NAMES[name]


def node_mat(name):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    return m


class HumanRig:
    def __init__(self, hot=(), grip=True):
        self.hot = list(hot)
        with bpy.data.libraries.load(os.path.join(HERE, '_bl', 'human.blend'), link=False) as (src, dst):
            dst.objects = [n for n in src.objects]
        for o in dst.objects:
            bpy.context.scene.collection.objects.link(o)
        self.body = bpy.data.objects['人体']
        self.ob = bpy.data.objects['人体の骨']
        self.add_controls()
        self.rest = {k: V(self.ob.data.bones[bn(k)].head_local) for k in NAMES}
        self.hip = self.rest['pelvis'].copy()
        self.ankle_z = self.rest['foot.L'].z
        L = lambda k: self.ob.data.bones[bn(k)].length
        self.upper_len, self.fore_len = L('upperarm.L'), L('forearm.L')
        self.thigh_len, self.shin_len = L('thigh.L'), L('shin.L')
        self.arm_len = self.upper_len + self.fore_len
        self.leg_len = self.thigh_len + self.shin_len
        sh = (self.rest['upperarm.L'] + self.rest['upperarm.R']) / 2
        self.sh_off = sh - self.hip  # 骨盤から見た、両肩のまん中
        self.grip = grip
        self.make_material()
        self.add_eyes()
        sub = self.body.modifiers.new('なめらか', 'SUBSURF')
        sub.levels, sub.render_levels = 0, 1
        self.calibrate_poles()

    # ---------- 動かすための骨（IK の目標・ひじとひざの向き） ----------
    def add_controls(self):
        ob = self.ob
        bpy.context.view_layer.objects.active = ob
        for o in bpy.context.selected_objects:
            o.select_set(False)
        ob.select_set(True)
        bpy.ops.object.mode_set(mode='EDIT')
        eb = ob.data.edit_bones
        for s in 'LR':
            hand, fore, foot, arm, leg = (eb[bn(f'{k}.{s}')] for k in ('hand', 'forearm', 'foot', 'upperarm', 'shin'))
            b = eb.new(f'ik_hand.{s}')
            b.head, b.tail = hand.head.copy(), hand.head + V((0, 0.08, 0))
            b = eb.new(f'pole_arm.{s}')
            b.head, b.tail = fore.head + V((0, 0.5, 0)), fore.head + V((0, 0.58, 0))
            b = eb.new(f'ik_foot.{s}')
            b.head, b.tail, b.roll = foot.head.copy(), foot.tail.copy(), foot.roll
            b = eb.new(f'pole_knee.{s}')
            b.head, b.tail = leg.head + V((0, -0.5, 0)), leg.head + V((0, -0.58, 0))
        bpy.ops.object.mode_set(mode='POSE')
        pb = ob.pose.bones
        for p in pb:
            p.rotation_mode = 'QUATERNION'
            p.ik_stretch = 0
        for s in 'LR':
            c = pb[bn(f'forearm.{s}')].constraints.new('IK')
            c.target, c.subtarget = ob, f'ik_hand.{s}'
            c.pole_target, c.pole_subtarget = ob, f'pole_arm.{s}'
            c.chain_count = 2
            c = pb[bn(f'shin.{s}')].constraints.new('IK')
            c.target, c.subtarget = ob, f'ik_foot.{s}'
            c.pole_target, c.pole_subtarget = ob, f'pole_knee.{s}'
            c.chain_count = 2
            c = pb[bn(f'foot.{s}')].constraints.new('COPY_ROTATION')
            c.target, c.subtarget = ob, f'ik_foot.{s}'
        bpy.ops.object.mode_set(mode='OBJECT')
        ob.hide_render = True

    def pb(self, name):
        return self.ob.pose.bones[bn(name)]

    def update(self):
        bpy.context.view_layer.update()

    def set_world(self, name, loc=None, rot=None):
        p = self.pb(name)
        rest = p.bone.matrix_local
        r3 = rest.to_3x3()
        if loc is not None:
            if p.parent:
                raise ValueError('set_world は親のない骨だけ')
            p.location = r3.inverted() @ (V(loc) - rest.translation)
        if rot is not None:
            R = rot if isinstance(rot, Matrix) else Euler([math.radians(a) for a in rot], 'XYZ').to_matrix()
            p.rotation_quaternion = (r3.inverted() @ R @ r3).to_quaternion()

    # 体の骨を、体から見た向きで曲げる：x=前に倒す（マイナスで反らす） y=ひねる z=横に倒す
    def bend(self, name, x=0, y=0, z=0):
        def rot(k):
            return (Euler((math.radians(x) * k, 0, 0)).to_matrix() @ Euler((0, 0, math.radians(y) * k)).to_matrix()
                    @ Euler((0, math.radians(z) * k, 0)).to_matrix())
        R = rot(1)
        names = ['spine', 'spine1'] if name == 'spine' else [name]
        for n in names:
            p = self.pb(n)
            r3 = p.bone.matrix_local.to_3x3()
            Rn = R if len(names) == 1 else rot(0.5)
            p.rotation_quaternion = (r3.inverted() @ Rn @ r3).to_quaternion()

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
        if self.grip:
            self.curl(1.0)

    # 指を握る（1.0 で握る、0 で開く）
    def curl(self, k=1.0, sides='LR'):
        for s in sides:
            side = 'Left' if s == 'L' else 'Right'
            for f in ('Index', 'Middle', 'Ring', 'Pinky'):
                for i, a in ((1, 55), (2, 75), (3, 55)):
                    p = self.ob.pose.bones.get(f'{P}{side}Hand{f}{i}')
                    if p:
                        p.rotation_quaternion = Euler((math.radians(a * k), 0, 0)).to_quaternion()
            for i, a in ((1, 10), (2, 25), (3, 30)):
                p = self.ob.pose.bones.get(f'{P}{side}HandThumb{i}')
                if p:
                    p.rotation_quaternion = Euler((math.radians(a * k), 0, 0)).to_quaternion()

    def highlight(self, keys):
        pass

    def calibrate_poles(self):
        for s, x in (('L', 1), ('R', -1)):
            for kind in ('arm', 'leg'):
                if kind == 'arm':
                    c = self.pb(f'forearm.{s}').constraints[0]
                    base = self.rest[f'upperarm.{s}']
                    tgt, pole, joint = f'ik_hand.{s}', f'pole_arm.{s}', f'forearm.{s}'
                    tloc = base + V((0.05 * x, -0.2, -0.15))
                    ploc = base + V((0.7 * x, 0.1, -0.2))
                else:
                    c = self.pb(f'shin.{s}').constraints[0]
                    base = self.rest[f'thigh.{s}']
                    tgt, pole, joint = f'ik_foot.{s}', f'pole_knee.{s}', f'shin.{s}'
                    tloc = base + V((0.0, 0.15, -0.5))
                    ploc = base + V((0.7 * x, -0.1, -0.3))
                best = None
                for ang in range(-180, 180, 15):
                    self.reset()
                    self.set_world(tgt, tloc)
                    self.set_world(pole, ploc)
                    c.pole_angle = math.radians(ang)
                    self.update()
                    j = self.head_pos(joint)
                    # ひじ（ひざ）が、向けた方へいちばん出ている角度
                    mid = (self.head_pos(f'upperarm.{s}' if kind == 'arm' else f'thigh.{s}') + tloc) / 2
                    d = (j - mid).normalized().dot((ploc - mid).normalized())
                    if best is None or d > best[0]:
                        best = (d, ang)
                c.pole_angle = math.radians(best[1])
        self.reset()
        self.update()

    # ---------- 目 ----------
    def add_eyes(self):
        me = self.body.data
        vg = {g.name: g.index for g in self.body.vertex_groups}
        coords = self.rest_coords()
        m = node_mat('目')
        b = next(n for n in m.node_tree.nodes if n.type == 'BSDF_PRINCIPLED')
        b.inputs['Base Color'].default_value = (0.35, 0.35, 0.37, 1)
        b.inputs['Roughness'].default_value = 0.25
        import bmesh
        for side in ('l', 'r'):
            gi = vg.get(f'helper-{side}-eye')
            if gi is None:
                continue
            pts = [coords[v.index] for v in me.vertices if any(g.group == gi and g.weight > 0.5 for g in v.groups)]
            if not pts:
                continue
            c = sum(pts, V()) / len(pts)
            r = max((p - c).length for p in pts)
            em = bpy.data.meshes.new('目')
            bm = bmesh.new()
            bmesh.ops.create_uvsphere(bm, u_segments=24, v_segments=12, radius=r * 0.95)
            bm.to_mesh(em)
            bm.free()
            for poly in em.polygons:
                poly.use_smooth = True
            eo = bpy.data.objects.new('目', em)
            bpy.context.scene.collection.objects.link(eo)
            eo.data.materials.append(m)
            eo.parent = self.ob
            eo.parent_type = 'BONE'
            eo.parent_bone = bn('head')
            self.update()
            eo.matrix_world = Matrix.Translation(c)

    def rest_coords(self):
        if hasattr(self, '_rc'):
            return self._rc
        me = self.body.data
        if me.shape_keys:
            k = self.body.shape_key_add(name='今の形', from_mix=True)
            co = [V(d.co) for d in k.data]
            self.body.shape_key_remove(k)
        else:
            co = [V(v.co) for v in me.vertices]
        self._rc = co
        return co

    # ---------- 体の色：灰色・黒いショートパンツ・赤い筋肉 ----------
    def make_material(self):
        me = self.body.data
        co = self.rest_coords()
        groups = {g.index: g.name.replace(P, '') for g in self.body.vertex_groups}
        W = []
        for v in me.vertices:
            d = {}
            for g in v.groups:
                n = groups.get(g.group)
                if n:
                    d[n] = d.get(n, 0) + g.weight
            W.append(d)
        bones = self.ob.data.bones

        def seg(name):
            b = bones[P + name]
            return V(b.head_local), V(b.tail_local)

        def along(p, name):
            a, b = seg(name)
            ab = b - a
            t = (p - a).dot(ab) / ab.length_squared
            d = ab.normalized()
            off = (p - a) - d * ((p - a).dot(d))
            front = (V((0, -1, 0)) - d * V((0, -1, 0)).dot(d)).normalized()
            return t, off.dot(front), off

        def w(i, *names):
            return sum(W[i].get(n, 0) for n in names)

        hot = set(self.hot)
        mask = [0.0] * len(co)
        shorts = [0.0] * len(co)
        sh = {s: V(bones[P + f'{side}Arm'].head_local) for s, side in (('L', 'Left'), ('R', 'Right'))}
        for i, p in enumerate(co):
            x, y, z = p
            ax = abs(x)
            side = 'Left' if x > 0 else 'Right'
            s = 'L' if x > 0 else 'R'
            arm = w(i, f'{side}Arm', f'{side}ForeArm', f'{side}Hand')
            torso = arm < 0.4
            on = False
            # ショートパンツ
            ul = w(i, f'{side}UpLeg')
            if z > 0.7 and z < 1.03 and torso and not (ul > 0.5 and along(p, f'{side}UpLeg')[0] > 0.42):
                shorts[i] = 1.0
            if 'chest' in hot and torso and 1.24 < z < 1.45 and y < -0.035 and ax < 0.19:
                on = True
            if (p - sh[s]).length < 0.115 and ax > 0.15:
                if 'delt' in hot or ('delt_front' in hot and y < 0.005) or ('delt_rear' in hot and y > -0.005):
                    on = True
            if ('biceps' in hot or 'triceps' in hot) and w(i, f'{side}Arm') > 0.5:
                t, f, _ = along(p, f'{side}Arm')
                if 0.3 < t < 0.95:
                    if 'biceps' in hot and f > 0.004:
                        on = True
                    if 'triceps' in hot and f < -0.004:
                        on = True
            if 'forearm' in hot and w(i, f'{side}ForeArm') > 0.5 and along(p, f'{side}ForeArm')[0] < 0.75:
                on = True
            if 'traps' in hot and torso and y > 0.02 and z < 1.58 and ((z > 1.42 and ax < 0.17) or (z > 1.26 and ax < 0.075)):
                on = True
            if 'lats' in hot and torso and y > -0.02 and 1.1 < z < 1.37 and 0.06 < ax < 0.21:
                on = True
            if 'abs' in hot and torso and y < -0.04 and 1.0 < z < 1.27 and ax < 0.075:
                on = True
            if 'oblique' in hot and torso and 0.98 < z < 1.22 and 0.075 < ax < 0.2 and y < 0.03:
                on = True
            if 'lowback' in hot and torso and y > 0.02 and 0.98 < z < 1.22 and ax < 0.075:
                on = True
            if 'glute' in hot and torso and y > 0.01 and 0.8 < z < 1.0 and ax < 0.2:
                on = True
            if ul > 0.5 and ('quads' in hot or 'hams' in hot):
                t, f, _ = along(p, f'{side}UpLeg')
                if 0.12 < t < 0.92:
                    if 'quads' in hot and f > 0.0:
                        on = True
                    if 'hams' in hot and f < -0.01 and t > 0.2:
                        on = True
            if w(i, f'{side}Leg') > 0.5 and ('calf' in hot or 'shin' in hot):
                t, f, _ = along(p, f'{side}Leg')
                if 'calf' in hot and f < -0.005 and 0.05 < t < 0.62:
                    on = True
                if 'shin' in hot and f > 0.01 and 0.1 < t < 0.7:
                    on = True
            mask[i] = 1.0 if on else 0.0
        # ふちをぼかす（となりの頂点と平均）
        nb = [[] for _ in co]
        for e in me.edges:
            a, b = e.vertices
            nb[a].append(b)
            nb[b].append(a)
        for arr, it in ((mask, 4), (shorts, 2)):
            for _ in range(it):
                arr[:] = [(arr[i] * 2 + sum(arr[j] for j in nb[i])) / (2 + len(nb[i])) if nb[i] else arr[i] for i in range(len(arr))]
        for nm, arr in (('効く', mask), ('パンツ', shorts)):
            at = me.attributes.new(nm, 'FLOAT', 'POINT')
            at.data.foreach_set('value', arr)

        m = node_mat('体')
        nt = m.node_tree
        b = next(n for n in nt.nodes if n.type == 'BSDF_PRINCIPLED')
        a1 = nt.nodes.new('ShaderNodeAttribute'); a1.attribute_name = '効く'
        a2 = nt.nodes.new('ShaderNodeAttribute'); a2.attribute_name = 'パンツ'
        # 効く：少しシャープにする
        ramp = nt.nodes.new('ShaderNodeValToRGB')
        ramp.color_ramp.elements[0].position = 0.25
        ramp.color_ramp.elements[1].position = 0.6
        nt.links.new(a1.outputs['Fac'], ramp.inputs['Fac'])
        mix2 = nt.nodes.new('ShaderNodeMix'); mix2.data_type = 'RGBA'
        mix2.inputs['A'].default_value = (0.42, 0.42, 0.44, 1)
        mix2.inputs['B'].default_value = (0.02, 0.02, 0.022, 1)
        sramp = nt.nodes.new('ShaderNodeValToRGB')
        sramp.color_ramp.elements[0].position = 0.4
        sramp.color_ramp.elements[1].position = 0.6
        nt.links.new(a2.outputs['Fac'], sramp.inputs['Fac'])
        nt.links.new(sramp.outputs['Color'], mix2.inputs['Factor'])
        mix1 = nt.nodes.new('ShaderNodeMix'); mix1.data_type = 'RGBA'
        mix1.inputs['B'].default_value = (0.9, 0.12, 0.07, 1)
        nt.links.new(mix2.outputs['Result'], mix1.inputs['A'])
        nt.links.new(ramp.outputs['Color'], mix1.inputs['Factor'])
        nt.links.new(mix1.outputs['Result'], b.inputs['Base Color'])
        em = nt.nodes.new('ShaderNodeMix'); em.data_type = 'RGBA'
        em.inputs['A'].default_value = (0, 0, 0, 1)
        em.inputs['B'].default_value = (1.0, 0.18, 0.08, 1)
        nt.links.new(ramp.outputs['Color'], em.inputs['Factor'])
        nt.links.new(em.outputs['Result'], b.inputs['Emission Color'])
        b.inputs['Emission Strength'].default_value = 0.8
        b.inputs['Roughness'].default_value = 0.5
        b.inputs['Subsurface Weight'].default_value = 0.12
        b.inputs['Subsurface Scale'].default_value = 0.02
        self.body.data.materials.clear()
        self.body.data.materials.append(m)
