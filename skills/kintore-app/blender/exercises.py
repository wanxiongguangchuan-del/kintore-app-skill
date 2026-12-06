# 種目ごとの道具・動き・カメラ・赤くする筋肉
# pose(R, P, c, p, t)：p は 0（始めの姿勢）→1（いちばん動かした姿勢）→0 とくり返す。t は 0〜1 の時間
# 向きの約束：人は -Y（カメラ側）を向いて立つ。+X が人の左。体から見た向き（B(...)）は
#   x=外（左右は自動で反転）、y=後ろ（マイナスで前）、z=上（頭の方）
import math
from mathutils import Vector as V, Matrix, Euler
import rig as RG

S = {'L': 1, 'R': -1}
EX = {}


def ex(id, **k):
    EX[id] = k
    return k


def lerp(a, b, p):
    if isinstance(a, (int, float)):
        return a + (b - a) * p
    return V(a).lerp(V(b), p)


def nrm(v):
    return V(v).normalized()


def mir(v, x):
    return V((v[0] * x, v[1], v[2]))


def B(R, v, bone='chest'):
    """体から見た向きを、世界の向きに直す"""
    return R.bone_matrix(bone).to_3x3() @ V(v)


def F(R, v, frame):
    return B(R, v, frame) if frame else V(v)


def shoulder(R, s):
    return R.head_pos(f'upperarm.{s}')


def hipj(R, s):
    return R.head_pos(f'thigh.{s}')


def grip_point(R, s):
    return (R.head_pos(f'hand.{s}') * 0.45 + R.tail_pos(f'hand.{s}') * 0.55)


def grips(R):
    return (grip_point(R, 'L') + grip_point(R, 'R')) / 2


# ---------- 体の置き方 ----------
def body(R, loc, rot=(0, 0, 0)):
    R.set_world('pelvis', loc, rot)


def by_shoulders(R, center, rot=(0, 0, 0)):
    """両肩のまん中が center に来るように、骨盤を置く"""
    Rm = Euler([math.radians(a) for a in rot], 'XYZ').to_matrix()
    R.set_world('pelvis', V(center) - Rm @ R.sh_off, rot)


def stand(R, pelvis=None, lean=0, feet_w=0.12, feet_y=0.0, toe_out=8, knee_out=0.25, feet_z=None):
    R.set_world('pelvis', R.hip if pelvis is None else pelvis, (lean, 0, 0))
    z = R.ankle_z if feet_z is None else feet_z
    for s, x in S.items():
        R.set_world(f'ik_foot.{s}', (feet_w * x, feet_y, z), (0, 0, toe_out * x))
        R.set_world(f'pole_knee.{s}', ((feet_w + knee_out) * x, feet_y - 1.0, 0.5))


def feet(R, pts, rot=(0, 0, 0), poles=None, toe_out=0):
    """足首の位置（左・右）を決める。poles はひざを向ける点"""
    for s, x in S.items():
        q = pts[s] if isinstance(pts, dict) else mir(pts, x)
        r = rot[s] if isinstance(rot, dict) else (rot[0], rot[1], rot[2] * x + toe_out * x)
        R.set_world(f'ik_foot.{s}', q, r)
        if poles is not None:
            po = poles[s] if isinstance(poles, dict) else mir(poles, x)
            R.set_world(f'pole_knee.{s}', po)


def hands(R, tg, po):
    for s in 'LR':
        R.set_world(f'ik_hand.{s}', tg[s])
        R.set_world(f'pole_arm.{s}', po[s])


def arms(R, d, pole, frac=0.95, frame='chest', sides='LR'):
    """肩から d の向きへ、腕の長さ×frac のところに手を置く（d と pole は左手の向き。右は反転）"""
    for s in sides:
        x = S[s]
        sh = shoulder(R, s)
        dd = d[s] if isinstance(d, dict) else mir(d, x)
        pp = pole[s] if isinstance(pole, dict) else mir(pole, x)
        R.set_world(f'ik_hand.{s}', sh + F(R, dd, frame).normalized() * R.arm_len * frac)
        R.set_world(f'pole_arm.{s}', sh + F(R, pp, frame).normalized() * 0.6)


def arm_hinge(R, up_d, fore_d, pole=None, frame='chest', sides='LR'):
    """ひじの位置（上腕の向き）と前腕の向きで手を置く（カールなど）"""
    for s in sides:
        x = S[s]
        sh = shoulder(R, s)
        u = up_d[s] if isinstance(up_d, dict) else mir(up_d, x)
        f = fore_d[s] if isinstance(fore_d, dict) else mir(fore_d, x)
        e = sh + F(R, u, frame).normalized() * R.upper_len
        h = e + F(R, f, frame).normalized() * R.fore_len * 0.995
        R.set_world(f'ik_hand.{s}', h)
        pp = F(R, mir(pole, x), frame) if pole is not None else -F(R, f, frame)
        R.set_world(f'pole_arm.{s}', e + pp.normalized() * 0.5)


def leg_hinge(R, thigh_d, shin_d, pole=None, frame='pelvis', rot=(0, 0, 0), sides='LR'):
    for s in sides:
        x = S[s]
        hj = hipj(R, s)
        u = thigh_d[s] if isinstance(thigh_d, dict) else mir(thigh_d, x)
        f = shin_d[s] if isinstance(shin_d, dict) else mir(shin_d, x)
        k = hj + F(R, u, frame).normalized() * R.thigh_len
        a = k + F(R, f, frame).normalized() * R.shin_len * 0.995
        r = rot[s] if isinstance(rot, dict) else rot
        R.set_world(f'ik_foot.{s}', a, r)
        pp = F(R, mir(pole, x), frame) if pole is not None else -F(R, f, frame)
        R.set_world(f'pole_knee.{s}', k + pp.normalized() * 0.5)


def hang_arms(R, frac=0.93, out=0.04, fwd=0.0):
    tg, po = {}, {}
    for s, x in S.items():
        sh = shoulder(R, s)
        tg[s] = sh + nrm((out * x, fwd, -1)) * R.arm_len * frac
        po[s] = sh + V((0.15 * x, 0.6, -0.3))
    hands(R, tg, po)


# ---------- 道具の置き方 ----------
def place(obj, loc, axis=(1, 0, 0), up=(0, 0, 1)):
    x = V(axis).normalized()
    u = V(up)
    z = (u - x * u.dot(x))
    if z.length < 1e-4:
        z = V((0, 0, 1)) if abs(x.z) < 0.9 else V((0, 1, 0))
        z = z - x * z.dot(x)
    z.normalize()
    y = z.cross(x)
    m = Matrix((x, y, z)).transposed().to_4x4()
    m.translation = V(loc)
    obj.matrix_world = m


def hand_dir(R, s):
    return (R.tail_pos(f'hand.{s}') - R.head_pos(f'hand.{s}')).normalized()


def hold_dumbbells(R, dbs, axis=(0, 1, 0)):
    for s, o in zip('LR', dbs):
        g = grip_point(R, s)
        hd = hand_dir(R, s)
        a = V(axis[s] if isinstance(axis, dict) else axis)
        a = (a - hd * a.dot(hd))
        if a.length < 1e-3:
            a = V((1, 0, 0))
        place(o, g, a.normalized())


def hold_bar(R, bar):
    gl, gr = grip_point(R, 'L'), grip_point(R, 'R')
    place(bar, (gl + gr) / 2, gl - gr)


def two_dbs(P):
    return [P.dumbbell(), P.dumbbell()]


def db_trail(R, c):
    return [c['db'][0].matrix_world.translation.copy(), c['db'][1].matrix_world.translation.copy()]


def grip_trail(R, c):
    return [grip_point(R, 'L'), grip_point(R, 'R')]


def one_grip_trail(s):
    return lambda R, c: [grip_point(R, s)]


def cable_tower(P, x, y, h, pulley_z, face=(0, -1, 0)):
    P.post(x, y, h, 0.09)
    RG.box('枠の上', (0.16, 0.16, 0.05), P.frame, loc=(x, y, h + 0.02), bevel=0.01)
    back = -V(face)
    RG.box('おもりの箱', (0.26, 0.26, 1.0), P.frame, loc=V((x, y, 0.55)) + back * 0.2, bevel=0.01)
    pl = V((x, y, pulley_z)) + V(face) * 0.08
    P.pulley(pl)
    return pl


def handle(P, length=0.14, r=0.016):
    return RG.cyl('持ち手', r, length, P.black, rot=(0, 90, 0), seg=16)


def straight_bar(P, length=0.5):
    root = P.empty('まっすぐのバー')
    RG.cyl('バー', 0.014, length, P.steel, rot=(0, 90, 0), seg=16, parent=root)
    return root


def lat_bar(P):
    root = P.empty('ラットバー')
    RG.cyl('バー', 0.014, 0.9, P.steel, rot=(0, 90, 0), seg=16, parent=root)
    for sg in (1, -1):
        o = RG.cyl('はし', 0.014, 0.22, P.steel, rot=(0, 90 - 25 * sg, 0), seg=16, parent=root)
        o.location = (sg * 0.52, 0, -0.04)
        RG.cyl('にぎり', 0.02, 0.16, P.black, loc=(sg * 0.33, 0, 0), rot=(0, 90, 0), seg=16, parent=root)
    return root


def rope_handle(P):
    return [P.cable(), P.cable()]


def stick(P, r=0.022, mat=None):
    o = RG.cyl('アーム', r, 1.0, mat or P.frame, seg=16)
    o.rotation_mode = 'QUATERNION'
    return o


def plate_box(P, size, mat=None):
    return RG.box('板', size, mat or P.frame, bevel=0.01)


def cable_after(R, P, c, p, t):
    hold_bar(R, c['bar'])
    P.set_cable(c['cab'], c['pl'], grips(R))


def rope_after(R, P, c, p, t):
    m = grips(R) + V((0, -0.1, 0))
    P.set_cable(c['cab'], c['pl'], m)
    for s, o in zip('LR', c['rope']):
        P.set_cable(o, m, grip_point(R, s))


# ============================================================
# 胸
# ============================================================
def lie_on_bench(R, top=0.45, y=0.0, feet_y=-0.62):
    body(R, (0, y, top + 0.15), (-90, 0, 0))
    R.bend('chest', x=-6)
    R.bend('neck', x=8)
    feet(R, (0.3, y + feet_y, R.ankle_z), (0, 0, 10), poles=(0.45, y + feet_y - 0.2, 1.0))


def bench_setup(R, P):
    P.bench(y0=-0.3, y1=1.0, top=0.45)
    return {'bar': P.barbell(plates=1)}


def lying_press_gen(top_x, bot_x, bot_dy=-0.07, bot_dz=0.12, pole=(0.9, 0.15, None)):
    def pose(R, P, c, p, t):
        lie_on_bench(R)
        R.update()
        tg, po = {}, {}
        for s, x in S.items():
            sh = shoulder(R, s)
            top = V((top_x * x, sh.y - 0.04, sh.z + R.arm_len * 0.93))
            bot = V((bot_x * x, sh.y + bot_dy, sh.z + bot_dz))
            tg[s] = lerp(top, bot, p)
            po[s] = V((pole[0] * x, sh.y + pole[1], 0.3 if pole[2] is None else pole[2]))
        hands(R, tg, po)
    return pose


LYING = dict(cam=dict(azim=60, elev=30), stage=dict(mat_size=(1.4, 2.4), mat_center=(0, 0.3)))

ex('bench', setup=bench_setup, pose=lying_press_gen(0.27, 0.3), after=lambda R, P, c, p, t: hold_bar(R, c['bar']),
   trail=grip_trail, muscles=['chest', 'delt_front', 'triceps'], **LYING)
ex('cg-bench', setup=bench_setup, pose=lying_press_gen(0.16, 0.16, bot_dy=-0.12, bot_dz=0.13, pole=(0.35, -0.4, 0.2)),
   after=lambda R, P, c, p, t: hold_bar(R, c['bar']), trail=grip_trail, muscles=['triceps', 'chest'], **LYING)


def dbp_setup(R, P):
    P.bench(y0=-0.3, y1=1.0, top=0.45)
    return {'db': two_dbs(P)}


ex('db-press', setup=dbp_setup, pose=lying_press_gen(0.13, 0.36, bot_dy=-0.04, bot_dz=0.1, pole=(0.9, 0.1, 0.2)),
   after=lambda R, P, c, p, t: hold_dumbbells(R, c['db'], (1, 0, 0)), trail=db_trail,
   muscles=['chest', 'delt_front', 'triceps'], **LYING)


def fly_pose(R, P, c, p, t):
    lie_on_bench(R)
    R.update()
    tg, po = {}, {}
    a = math.radians(lerp(8, 80, p))
    for s, x in S.items():
        sh = shoulder(R, s)
        d = V((math.sin(a) * x, -0.03, math.cos(a)))
        tg[s] = sh + d.normalized() * R.arm_len * 0.88
        po[s] = sh + V((0.3 * x, 0.6, -0.6))
    hands(R, tg, po)


ex('db-fly', setup=dbp_setup, pose=fly_pose, after=lambda R, P, c, p, t: hold_dumbbells(R, c['db'], (0, 1, 0)),
   trail=db_trail, muscles=['chest'], cam=dict(azim=25, elev=35), stage=LYING['stage'])


# --- インクライン
def incline_setup(R, P, kind='bar', angle=30):
    P.bench(y0=-0.35, y1=0.95, top=0.45, back_angle=angle, seat_len=0.42)
    c = {'angle': angle}
    if kind == 'bar':
        c['bar'] = P.barbell(plates=1)
    else:
        c['db'] = two_dbs(P)
    return c


def sit_incline(R, angle, seat_y=0.04, top=0.45):
    body(R, (0, seat_y + 0.04, top + 0.14), (-(90 - angle) + 4, 0, 0))
    R.bend('chest', x=-4)
    R.bend('neck', x=10 + (90 - angle) * 0.1)
    feet(R, (0.28, seat_y - 0.62, R.ankle_z), (0, 0, 12), poles=(0.45, seat_y - 0.9, 1.0))


def incline_bp_pose(R, P, c, p, t, db=False):
    sit_incline(R, c['angle'])
    R.update()
    tg, po = {}, {}
    for s, x in S.items():
        sh = shoulder(R, s)
        top = V(((0.12 if db else 0.27) * x, sh.y - 0.08, sh.z + R.arm_len * 0.9))
        bot = sh + B(R, ((0.17 if db else 0.1) * x, -0.13, -0.05))
        bot.x = (0.36 if db else 0.3) * x
        tg[s] = lerp(top, bot, p)
        po[s] = sh + B(R, (0.6 * x, 0.35, -0.4))
    hands(R, tg, po)


ex('incline-bp', setup=lambda R, P: incline_setup(R, P, 'bar'), pose=incline_bp_pose,
   after=lambda R, P, c, p, t: hold_bar(R, c['bar']), trail=grip_trail,
   muscles=['chest', 'delt_front', 'triceps'], cam=dict(azim=65, elev=22))
ex('incline-db', setup=lambda R, P: incline_setup(R, P, 'db'),
   pose=lambda R, P, c, p, t: incline_bp_pose(R, P, c, p, t, db=True),
   after=lambda R, P, c, p, t: hold_dumbbells(R, c['db'], (1, 0, 0)), trail=db_trail,
   muscles=['chest', 'delt_front', 'triceps'], cam=dict(azim=55, elev=22))


# --- 腕立て伏せ（足上げは、足を台に乗せる）
def pushup_pose_gen(feet_z, hand_w=0.25):
    def pose(R, P, c, p, t):
        F0 = V((0, 0.95, feet_z))
        Lh = 0.92
        span = Lh + R.sh_off.z

        def ang(sz):
            return math.asin(max(-0.95, min(0.95, (sz - F0.z) / span)))
        phi = ang(lerp(0.56, 0.24, p))
        th = 90 - math.degrees(phi)
        d = V((0, -math.cos(phi), math.sin(phi)))
        body(R, F0 + d * Lh, (th, 0, 0))
        R.bend('neck', x=-12)
        feet(R, {'L': (0.1, F0.y, F0.z), 'R': (-0.1, F0.y, F0.z)}, rot=(th + 25, 0, 0),
             poles={'L': (0.12, F0.y - 0.4, F0.z - 1.0), 'R': (-0.12, F0.y - 0.4, F0.z - 1.0)})
        R.update()
        top_sh_y = F0.y - math.cos(ang(0.56)) * span
        tg, po = {}, {}
        for s, x in S.items():
            sh = shoulder(R, s)
            tg[s] = V((hand_w * x, top_sh_y + 0.02, 0.045))
            po[s] = sh + V((0.5 * x, 0.35, 0.25))
        hands(R, tg, po)
    return pose


def box_step(P, y, h, w=0.5, d=0.4):
    RG.box('台', (w, d, h), P.pad, loc=(0, y, h / 2), bevel=0.02)
    return {}


FLOOR = dict(cam=dict(azim=-70, elev=14), stage=dict(mat_size=(1.0, 2.2), mat_center=(0, 0.3)))
ex('pushup', setup=lambda R, P: {}, pose=pushup_pose_gen(0.04), grip=False,
   trail=lambda R, c: [R.head_pos('neck')], muscles=['chest', 'delt_front', 'triceps'], **FLOOR)
ex('decline-pushup', setup=lambda R, P: box_step(P, 0.98, 0.42), pose=pushup_pose_gen(0.47), grip=False,
   trail=lambda R, c: [R.head_pos('neck')], muscles=['chest', 'delt_front', 'triceps'], **FLOOR)


# --- ディップス
def dip_setup(R, P, h=1.25):
    for x in (0.27, -0.27):
        P.bar_between((x, -0.35, h), (x, 0.45, h), 0.022, P.black)
        P.post(x, 0.45, h, 0.06)
        P.post(x, -0.35, h, 0.06)
    return {'h': h}


def legs_tucked(R, back=0.38, down=-0.66, tilt=40):
    Rm = R.bone_matrix('pelvis').to_3x3()
    hp = R.head_pos('pelvis')
    feet(R, {s: hp + Rm @ V((0.06 * x, back, down)) for s, x in S.items()}, rot=(tilt, 0, 0),
         poles={s: hp + Rm @ V((0.12 * x, -0.9, -0.35)) for s, x in S.items()})


def dip_pose(R, P, c, p, t, lean=22):
    hz = c['h'] + 0.03
    sz = lerp(hz + R.arm_len * 0.92, hz + 0.16, p)
    by_shoulders(R, (0, 0.06 + 0.05 * p, sz), (lean, 0, 0))
    R.update()
    legs_tucked(R, tilt=lean + 40)
    tg, po = {}, {}
    for s, x in S.items():
        sh = shoulder(R, s)
        tg[s] = V((0.27 * x, 0.08, hz))
        po[s] = sh + V((0.2 * x, 0.6, -0.2))
    hands(R, tg, po)


ex('dips', setup=dip_setup, pose=dip_pose, trail=lambda R, c: [R.head_pos('neck')],
   muscles=['chest', 'triceps'], cam=dict(azim=-60, elev=8))


# --- ケーブルクロスオーバー
def ccross_setup(R, P):
    pl = {}
    for s, x in S.items():
        pl[s] = cable_tower(P, 0.95 * x, 0.25, 2.25, 2.1, face=(-x, 0, 0))
    return {'pl': pl, 'cab': {s: P.cable() for s in 'LR'}, 'h': {s: handle(P, 0.12) for s in 'LR'}}


def ccross_pose(R, P, c, p, t):
    stand(R, lean=14)
    feet(R, {'L': (0.13, -0.2, R.ankle_z), 'R': (-0.13, 0.2, R.ankle_z)},
         poles={'L': (0.3, -1.2, 0.5), 'R': (-0.3, -0.8, 0.5)})
    R.update()
    tg, po = {}, {}
    for s, x in S.items():
        sh = shoulder(R, s)
        d = nrm(lerp(V((0.85 * x, 0.15, 0.55)), V((0.18 * x, -0.75, -0.55)), p))
        tg[s] = sh + d * R.arm_len * 0.88
        po[s] = sh + V((0.4 * x, 0.6, 0.3))
    hands(R, tg, po)


def two_cable_after(R, P, c, p, t):
    for s in 'LR':
        g = grip_point(R, s)
        place(c['h'][s], g, (0, 0, 1))
        P.set_cable(c['cab'][s], c['pl'][s], g)


ex('cable-cross', setup=ccross_setup, pose=ccross_pose, after=two_cable_after, trail=grip_trail,
   muscles=['chest'], cam=dict(azim=-30, elev=10), stage=dict(mat_size=(2.4, 1.4)))


# --- ペックフライ（マシン）／リアデルトフライ（マシン）
def machine_seat(P, seat_z=0.48, y=0.12, back=True, front_pad=False):
    RG.box('座面', (0.42, 0.4, 0.07), P.pad, loc=(0, y, seat_z - 0.035))
    RG.box('座面の柱', (0.08, 0.08, seat_z - 0.07), P.frame, loc=(0, y, (seat_z - 0.07) / 2))
    RG.box('土台', (0.6, 0.9, 0.04), P.frame, loc=(0, y + 0.1, 0.02))
    if back:
        RG.box('背もたれ', (0.4, 0.07, 0.62), P.pad, loc=(0, y + 0.24, seat_z + 0.38), rot=(-6, 0, 0))
        RG.box('背もたれの柱', (0.08, 0.08, seat_z + 0.75), P.frame, loc=(0, y + 0.33, (seat_z + 0.75) / 2))
    if front_pad:
        RG.box('胸のパッド', (0.36, 0.08, 0.5), P.pad, loc=(0, y - 0.3, seat_z + 0.42))
        RG.box('胸のパッドの柱', (0.08, 0.08, seat_z + 0.75), P.frame, loc=(0, y - 0.4, (seat_z + 0.75) / 2))


def sit(R, seat_z=0.48, y=0.12, lean=-4, feet_y=-0.42, feet_w=0.18):
    body(R, (0, y, seat_z + 0.12), (lean, 0, 0))
    feet(R, (feet_w, y + feet_y, R.ankle_z), (0, 0, 8), poles=(feet_w + 0.15, y - 1.0, 0.8))


def pecfly_setup(R, P, post_y=0.42, front=False):
    machine_seat(P, back=not front, front_pad=front)
    for x in (0.3, -0.3):
        RG.box('柱', (0.07, 0.07, 1.9), P.frame, loc=(x, post_y, 0.95))
    return {'arm': {s: stick(P) for s in 'LR'}, 'h': {s: handle(P, 0.16, 0.018) for s in 'LR'}, 'py': post_y}


def pecfly_pose(R, P, c, p, t):
    sit(R)
    R.bend('chest', x=-5)
    R.update()
    tg, po = {}, {}
    for s, x in S.items():
        sh = shoulder(R, s)
        d = nrm(lerp(V((0.95 * x, 0.25, -0.12)), V((0.12 * x, -1, -0.12)), p))
        tg[s] = sh + d * R.arm_len * 0.86
        po[s] = sh + V((0.2 * x, 0.4, -0.8))
    hands(R, tg, po)


def machine_arm_after(R, P, c, p, t):
    for s, x in S.items():
        g = grip_point(R, s)
        place(c['h'][s], g, (0, 0, 1))
        P.set_cable(c['arm'][s], V((0.3 * x, c['py'], g.z + 0.08)), g + V((0, 0, 0.08)))


ex('pec-fly', setup=pecfly_setup, pose=pecfly_pose, after=machine_arm_after, trail=grip_trail,
   muscles=['chest'], cam=dict(azim=-30, elev=12))


def rearfly_pose(R, P, c, p, t):
    sit(R, lean=8, feet_y=-0.3)
    R.update()
    tg, po = {}, {}
    for s, x in S.items():
        sh = shoulder(R, s)
        d = nrm(lerp(V((0.12 * x, -1, -0.05)), V((1 * x, 0.2, -0.05)), p))
        tg[s] = sh + d * R.arm_len * 0.9
        po[s] = sh + V((0.2 * x, 0.2, 0.8))
    hands(R, tg, po)


ex('rear-fly', setup=lambda R, P: pecfly_setup(R, P, post_y=-0.5, front=True), pose=rearfly_pose,
   after=machine_arm_after, trail=grip_trail, muscles=['delt_rear', 'traps'], cam=dict(azim=-140, elev=18))


# ============================================================
# 肩
# ============================================================
def side_pose(R, P, c, p, t):
    stand(R)
    R.update()
    tg, po = {}, {}
    a = math.radians(lerp(10, 84, p))
    for s, x in S.items():
        sh = shoulder(R, s)
        d = V((math.sin(a) * x, -0.08, -math.cos(a))).normalized()
        tg[s] = sh + d * R.arm_len * 0.95
        po[s] = sh + V((0.25 * x, 0.6, -0.15))
    hands(R, tg, po)


ex('side-raise', setup=lambda R, P: {'db': two_dbs(P)}, pose=side_pose,
   after=lambda R, P, c, p, t: hold_dumbbells(R, c['db'], (0, -1, 0)), trail=db_trail,
   muscles=['delt'], cam=dict(azim=-28, elev=8))


def front_pose(R, P, c, p, t):
    stand(R)
    R.update()
    a = math.radians(lerp(8, 88, p))
    arms(R, (0.06, -math.sin(a), -math.cos(a)), (0.4, 0.3, -0.6), frac=0.95, frame=None)


ex('front-raise', setup=lambda R, P: {'db': two_dbs(P)}, pose=front_pose,
   after=lambda R, P, c, p, t: hold_dumbbells(R, c['db'], (1, 0, 0)), trail=db_trail,
   muscles=['delt_front'], cam=dict(azim=-60, elev=8))


def dbsp_setup(R, P):
    P.bench(y0=-0.25, y1=0.75, top=0.45, back_angle=82, seat_len=0.42)
    return {'db': two_dbs(P)}


def dbsp_pose(R, P, c, p, t):
    body(R, (0, 0.1, 0.59), (-6, 0, 0))
    feet(R, (0.25, -0.5, R.ankle_z), (0, 0, 10), poles=(0.4, -1.2, 0.8))
    R.update()
    tg, po = {}, {}
    for s, x in S.items():
        sh = shoulder(R, s)
        top = sh + V((-0.1 * x, -0.03, R.arm_len * 0.92))
        bot = sh + V((0.17 * x, -0.06, 0.06))
        tg[s] = lerp(bot, top, p)
        po[s] = sh + V((0.6 * x, 0.1, -0.45))
    hands(R, tg, po)


ex('db-sp', setup=dbsp_setup, pose=dbsp_pose,
   after=lambda R, P, c, p, t: hold_dumbbells(R, c['db'], (1, 0, 0)), trail=db_trail,
   muscles=['delt', 'triceps'], cam=dict(azim=-30, elev=8))


def bbsp_pose(R, P, c, p, t):
    stand(R, feet_w=0.14)
    R.bend('neck', x=lerp(-6, 4, p))
    R.update()
    tg, po = {}, {}
    for s, x in S.items():
        sh = shoulder(R, s)
        bot = sh + V((0.07 * x, -0.14, 0.0))
        top = sh + V((0.04 * x, 0.02, R.arm_len * 0.93))
        tg[s] = lerp(bot, top, p)
        po[s] = sh + V((0.35 * x, -0.45, -0.5))
    hands(R, tg, po)


ex('bb-sp', setup=lambda R, P: {'bar': P.barbell(plates=1)}, pose=bbsp_pose,
   after=lambda R, P, c, p, t: hold_bar(R, c['bar']), trail=grip_trail,
   muscles=['delt', 'triceps'], cam=dict(azim=-55, elev=8))


def pike_pose(R, P, c, p, t):
    H = lerp(V((0, 0.08, 0.8)), V((0, 0.0, 0.76)), p)
    phi = math.radians(lerp(-45, -72, p))
    th = 90 - math.degrees(phi)
    body(R, H, (th, 0, 0))
    R.bend('neck', x=-10)
    feet(R, {'L': (0.12, 0.5, R.ankle_z), 'R': (-0.12, 0.5, R.ankle_z)},
         poles={'L': (0.14, -0.6, 0.6), 'R': (-0.14, -0.6, 0.6)})
    R.update()
    tg, po = {}, {}
    for s, x in S.items():
        sh = shoulder(R, s)
        tg[s] = V((0.25 * x, -0.33, 0.045))
        po[s] = sh + V((0.5 * x, 0.4, 0.1))
    hands(R, tg, po)


ex('pike-pushup', setup=lambda R, P: {}, pose=pike_pose, grip=False, trail=lambda R, c: [R.tail_pos('head')],
   muscles=['delt', 'triceps'], cam=dict(azim=-72, elev=10), stage=dict(mat_size=(1.0, 2.0)))


def cside_setup(R, P):
    pl = cable_tower(P, -0.75, 0.05, 2.2, 0.15, face=(1, 0, 0))
    return {'pl': pl, 'cab': P.cable(), 'h': handle(P, 0.12)}


def cside_pose(R, P, c, p, t):
    stand(R, feet_w=0.13)
    R.update()
    a = math.radians(lerp(-12, 82, p))
    sh = shoulder(R, 'L')
    d = nrm((math.sin(a), -0.12, -math.cos(a)))
    R.set_world('ik_hand.L', sh + d * R.arm_len * 0.93)
    R.set_world('pole_arm.L', sh + V((0.3, 0.6, -0.1)))
    R.set_world('ik_hand.R', R.at('pelvis', (-0.17, -0.03, 1.0)))
    R.set_world('pole_arm.R', shoulder(R, 'R') + V((-0.6, 0.3, -0.3)))


def cside_after(R, P, c, p, t):
    g = grip_point(R, 'L')
    place(c['h'], g, (0, 0, 1))
    P.set_cable(c['cab'], c['pl'], g)


ex('cable-side', setup=cside_setup, pose=cside_pose, after=cside_after, trail=one_grip_trail('L'),
   muscles=['delt'], cam=dict(azim=-15, elev=8), stage=dict(mat_size=(2.0, 1.3), mat_center=(-0.2, 0)))


def rear_pose(R, P, c, p, t):
    stand(R, pelvis=R.hip + V((0, 0.12, -0.08)), lean=68, feet_w=0.13)
    R.bend('neck', x=-25)
    R.update()
    tg, po = {}, {}
    a = math.radians(lerp(6, 80, p))
    for s, x in S.items():
        sh = shoulder(R, s)
        d = V((math.sin(a) * x, 0.0, -math.cos(a)))
        tg[s] = sh + d.normalized() * R.arm_len * 0.9
        po[s] = sh + V((0.2 * x, 0.2, 0.8))
    hands(R, tg, po)


ex('rear-raise', setup=lambda R, P: {'db': two_dbs(P)}, pose=rear_pose,
   after=lambda R, P, c, p, t: hold_dumbbells(R, c['db'], (0, 1, 0)), trail=db_trail,
   muscles=['delt_rear', 'traps'], cam=dict(azim=-40, elev=14))


def facepull_setup(R, P):
    pl = cable_tower(P, 0, -1.25, 2.2, 1.7, face=(0, 1, 0))
    return {'pl': pl, 'cab': P.cable(), 'rope': rope_handle(P)}


def facepull_pose(R, P, c, p, t):
    stand(R, lean=lerp(4, -6, p), feet_w=0.14, feet_y=0.1)
    R.update()
    tg, po = {}, {}
    for s, x in S.items():
        sh = shoulder(R, s)
        start = sh + nrm((-0.12 * x, -1, 0.12)) * R.arm_len * 0.92
        end = sh + V((0.06 * x, -0.13, 0.17))
        tg[s] = lerp(start, end, p)
        po[s] = sh + V((0.7 * x, 0.1, 0.3))
    hands(R, tg, po)


ex('face-pull', setup=facepull_setup, pose=facepull_pose, after=rope_after, trail=grip_trail,
   muscles=['delt_rear', 'traps'], cam=dict(azim=-125, elev=12), stage=dict(mat_size=(1.2, 2.2), mat_center=(0, -0.4)))


# ============================================================
# 腕
# ============================================================
def curl_pose_gen(a0=8, a1=135):
    def pose(R, P, c, p, t):
        stand(R, feet_w=0.13)
        R.update()
        a = math.radians(lerp(a0, a1, p))
        arm_hinge(R, (0.05, -0.08, -1), (0.06, -math.sin(a), -math.cos(a)), pole=(0.1, 0.6, -0.1), frame=None)
    return pose


def supinate(p):
    d = nrm(lerp(V((0, 1, 0)), V((1, 0, 0)), p))
    return {'L': d, 'R': d}


ex('bb-curl', setup=lambda R, P: {'bar': P.barbell(plates=1, length=1.5)}, pose=curl_pose_gen(),
   after=lambda R, P, c, p, t: hold_bar(R, c['bar']), trail=grip_trail,
   muscles=['biceps', 'forearm'], cam=dict(azim=-60, elev=8))
ex('db-curl', setup=lambda R, P: {'db': two_dbs(P)}, pose=curl_pose_gen(),
   after=lambda R, P, c, p, t: hold_dumbbells(R, c['db'], supinate(p)),
   trail=db_trail, muscles=['biceps'], cam=dict(azim=-40, elev=8))
ex('hammer', setup=lambda R, P: {'db': two_dbs(P)}, pose=curl_pose_gen(),
   after=lambda R, P, c, p, t: hold_dumbbells(R, c['db'], (0, 1, 0)), trail=db_trail,
   muscles=['biceps', 'forearm'], cam=dict(azim=-40, elev=8))


def incurl_pose(R, P, c, p, t):
    sit_incline(R, 45, seat_y=0.04)
    R.update()
    a = math.radians(lerp(5, 125, p))
    arm_hinge(R, (0.12, 0.02, -1), (0.08, -math.sin(a), -math.cos(a)), pole=(0.0, 0.6, -0.2), frame=None)


ex('incline-curl', setup=lambda R, P: incline_setup(R, P, 'db', angle=45), pose=incurl_pose,
   after=lambda R, P, c, p, t: hold_dumbbells(R, c['db'], (1, 0, 0)), trail=db_trail,
   muscles=['biceps'], cam=dict(azim=-70, elev=12))


def pushdown_setup(R, P):
    pl = cable_tower(P, 0, -0.55, 2.25, 2.1, face=(0, 1, 0))
    return {'pl': pl, 'cab': P.cable(), 'bar': straight_bar(P, 0.42)}


def pushdown_pose(R, P, c, p, t):
    stand(R, lean=12, feet_w=0.14, feet_y=0.05)
    R.update()
    a = math.radians(lerp(95, 8, p))
    arm_hinge(R, (0.08, -0.1, -1), (0.05, -math.sin(a), -math.cos(a)), pole=(0.1, 0.6, 0.0), frame=None)


ex('pushdown', setup=pushdown_setup, pose=pushdown_pose, after=cable_after, trail=grip_trail,
   muscles=['triceps'], cam=dict(azim=-75, elev=10), stage=dict(mat_size=(1.2, 1.8), mat_center=(0, -0.2)))


def ohext_pose(R, P, c, p, t):
    stand(R, feet_w=0.14)
    R.update()
    a = math.radians(lerp(5, 140, p))
    for s, x in S.items():
        sh = shoulder(R, s)
        e = sh + nrm((-0.22 * x, -0.12, 1)) * R.upper_len
        h = e + nrm((-0.25 * x, math.sin(a), math.cos(a))) * R.fore_len * 0.98
        R.set_world(f'ik_hand.{s}', h)
        R.set_world(f'pole_arm.{s}', e + V((0, -0.5, 0.2)))


def ohext_after(R, P, c, p, t):
    place(c['db'], grips(R) + V((0, 0, 0.02)), (0, 0, 1), up=(0, -1, 0))


ex('oh-ext', setup=lambda R, P: {'db': P.dumbbell()}, pose=ohext_pose, after=ohext_after,
   trail=lambda R, c: [c['db'].matrix_world.translation.copy()], muscles=['triceps'],
   cam=dict(azim=-70, elev=8))


def chair(P, y=0.42, h=0.45):
    RG.box('いすの座面', (0.46, 0.42, 0.05), P.pad, loc=(0, y, h - 0.025))
    for dx in (0.2, -0.2):
        for dy in (-0.18, 0.18):
            RG.box('いすの脚', (0.035, 0.035, h - 0.05), P.frame, loc=(dx, y + dy, (h - 0.05) / 2), bevel=0.005)
    RG.box('いすの背', (0.46, 0.04, 0.45), P.pad, loc=(0, y + 0.2, h + 0.25))
    return {}


def bdips_pose(R, P, c, p, t):
    sz = lerp(0.45 + R.arm_len * 0.93, 0.45 + 0.2, p)
    by_shoulders(R, (0, 0.2, sz), (6, 0, 0))
    R.update()
    feet(R, (0.13, -0.62, R.ankle_z), (0, 0, 6), poles=(0.2, -1.2, 1.2))
    tg, po = {}, {}
    for s, x in S.items():
        sh = shoulder(R, s)
        tg[s] = V((0.2 * x, 0.32, 0.47))
        po[s] = sh + V((0.15 * x, 0.7, 0.0))
    hands(R, tg, po)


ex('bench-dips', setup=lambda R, P: chair(P), pose=bdips_pose, grip=False,
   trail=lambda R, c: [R.head_pos('neck')], muscles=['triceps'], cam=dict(azim=-70, elev=10))


def wcurl_setup(R, P):
    P.bench(y0=-0.2, y1=1.0, top=0.45)
    return {'db': two_dbs(P)}


def wcurl_pose(R, P, c, p, t):
    body(R, (0, -0.02, 0.59), (22, 0, 0))
    feet(R, (0.2, -0.5, R.ankle_z), (0, 0, 8), poles=(0.3, -1.2, 0.9))
    R.update()
    tg, po = {}, {}
    for s, x in S.items():
        k = R.tail_pos(f'thigh.{s}')
        tg[s] = k + V((-0.06 * x, -0.06, 0.06))
        po[s] = shoulder(R, s) + V((0.1 * x, 0.3, -0.8))
    hands(R, tg, po)


def wcurl_after(R, P, c, p, t):
    for s in 'LR':
        R.pb(f'hand.{s}').rotation_quaternion = Euler((math.radians(lerp(-45, 35, p)), 0, 0)).to_quaternion()
    R.update()
    hold_dumbbells(R, c['db'], (1, 0, 0))


ex('wrist-curl', setup=wcurl_setup, pose=wcurl_pose, after=wcurl_after, trail=db_trail,
   muscles=['forearm'], cam=dict(azim=-50, elev=22))


# ============================================================
# 背中
# ============================================================
def pullup_setup(R, P, h=2.3):
    for x in (0.75, -0.75):
        P.post(x, 0.0, h + 0.05, 0.07)
    P.bar_between((0.78, 0, h), (-0.78, 0, h), 0.016)
    return {'h': h}


def pullup_pose(R, P, c, p, t):
    h = c['h']
    sz = lerp(h - R.arm_len * 0.95, h - 0.2, p)
    by_shoulders(R, (0, 0.02 + 0.06 * p, sz), (-10, 0, 0))
    R.bend('neck', x=-10 * p)
    R.update()
    legs_tucked(R, back=0.3, down=-0.72, tilt=40)
    tg, po = {}, {}
    for s, x in S.items():
        sh = shoulder(R, s)
        tg[s] = V((0.42 * x, 0.0, h - 0.035))
        po[s] = sh + V((0.6 * x, 0.1, -0.5))
    hands(R, tg, po)


ex('pullup', setup=pullup_setup, pose=pullup_pose, trail=lambda R, c: [R.head_pos('neck')],
   muscles=['lats', 'biceps'], cam=dict(azim=-150, elev=6))


def hlr_pose(R, P, c, p, t):
    h = c['h']
    by_shoulders(R, (0, 0.0, h - R.arm_len * 0.97), (-6 * p, 0, 0))
    R.update()
    tg, po = {}, {}
    for s, x in S.items():
        sh = shoulder(R, s)
        tg[s] = V((0.3 * x, 0.0, h - 0.035))
        po[s] = sh + V((0.5 * x, 0.2, -0.5))
    hands(R, tg, po)
    a = math.radians(lerp(4, 92, p))
    for s, x in S.items():
        hj = hipj(R, s)
        d = V((0.02 * x, -math.sin(a), -math.cos(a)))
        R.set_world(f'ik_foot.{s}', hj + d * R.leg_len * 0.98, (20 - math.degrees(a), 0, 0))
        R.set_world(f'pole_knee.{s}', hj + d * 0.45 + V((0, -math.cos(a), math.sin(a))) * 0.6)


ex('hanging-lr', setup=pullup_setup, pose=hlr_pose, trail=lambda R, c: [R.head_pos('foot.L')],
   muscles=['abs'], cam=dict(azim=-65, elev=6))


def latpd_setup(R, P):
    RG.box('座面', (0.42, 0.4, 0.07), P.pad, loc=(0, 0.1, 0.44))
    RG.box('座面の柱', (0.08, 0.08, 0.41), P.frame, loc=(0, 0.1, 0.2))
    RG.box('ひざのパッド', (0.44, 0.12, 0.1), P.pad, loc=(0, -0.2, 0.68))
    RG.box('ひざのパッドの柱', (0.06, 0.06, 0.66), P.frame, loc=(0, -0.28, 0.33))
    RG.box('土台', (0.7, 1.2, 0.04), P.frame, loc=(0, 0.25, 0.02))
    P.post(0, 0.55, 2.45, 0.1)
    RG.box('上の枠', (0.08, 0.7, 0.08), P.frame, loc=(0, 0.25, 2.45))
    pl = V((0, -0.05, 2.38))
    P.pulley(pl)
    return {'pl': pl, 'cab': P.cable(), 'bar': lat_bar(P)}


def latpd_pose(R, P, c, p, t):
    body(R, (0, 0.12, 0.6), (lerp(-6, -16, p), 0, 0))
    feet(R, (0.2, -0.32, R.ankle_z), (0, 0, 8), poles=(0.35, -1.2, 0.8))
    R.update()
    tg, po = {}, {}
    for s, x in S.items():
        sh = shoulder(R, s)
        top = sh + nrm((0.5 * x, -0.06, 0.86)) * R.arm_len * 0.95
        bot = sh + V((0.22 * x, -0.16, 0.02))
        tg[s] = lerp(top, bot, p)
        po[s] = sh + V((0.4 * x, 0.25, -0.6))
    hands(R, tg, po)


ex('lat-pd', setup=latpd_setup, pose=latpd_pose, after=cable_after, trail=grip_trail,
   muscles=['lats', 'biceps'], cam=dict(azim=-130, elev=10))


def sapd_setup(R, P):
    pl = cable_tower(P, 0, -0.95, 2.25, 2.0, face=(0, 1, 0))
    return {'pl': pl, 'cab': P.cable(), 'bar': straight_bar(P, 0.5)}


def sapd_pose(R, P, c, p, t):
    stand(R, pelvis=R.hip + V((0, 0.08, -0.04)), lean=28, feet_w=0.14)
    R.update()
    a = math.radians(lerp(100, 12, p))
    arms(R, (0.1, -math.sin(a), -math.cos(a)), (0.3, 0.4, -0.4), frac=0.93, frame=None)


ex('sa-pd', setup=sapd_setup, pose=sapd_pose, after=cable_after, trail=grip_trail,
   muscles=['lats'], cam=dict(azim=-75, elev=8), stage=dict(mat_size=(1.2, 2.0), mat_center=(0, -0.3)))


def bbrow_pose(R, P, c, p, t):
    stand(R, pelvis=R.hip + V((0, 0.15, -0.1)), lean=52, feet_w=0.15)
    R.bend('neck', x=-20)
    R.update()
    tg, po = {}, {}
    for s, x in S.items():
        sh = shoulder(R, s)
        bot = sh + V((0.03 * x, -0.02, -R.arm_len * 0.93))
        top = sh + V((0.02 * x, 0.2, -0.3))
        tg[s] = lerp(bot, top, p)
        po[s] = sh + V((0.35 * x, 0.6, 0.2))
    hands(R, tg, po)


ex('bb-row', setup=lambda R, P: {'bar': P.barbell(plates=1)}, pose=bbrow_pose,
   after=lambda R, P, c, p, t: hold_bar(R, c['bar']), trail=grip_trail,
   muscles=['lats', 'traps', 'delt_rear'], cam=dict(azim=-70, elev=8))


def crow_setup(R, P):
    RG.box('座面', (0.4, 0.5, 0.06), P.pad, loc=(0, 0.25, 0.37))
    RG.box('座面の台', (0.3, 0.4, 0.34), P.frame, loc=(0, 0.25, 0.17))
    RG.box('足の板', (0.45, 0.05, 0.3), P.frame, loc=(0, -0.58, 0.2), rot=(-25, 0, 0))
    RG.box('土台', (0.6, 1.9, 0.04), P.frame, loc=(0, -0.3, 0.02))
    P.post(0, -1.15, 1.2, 0.1)
    pl = V((0, -1.05, 0.42))
    P.pulley(pl)
    return {'pl': pl, 'cab': P.cable(), 'bar': straight_bar(P, 0.24)}


def crow_pose(R, P, c, p, t):
    body(R, (0, 0.22, 0.52), (lerp(18, -6, p), 0, 0))
    feet(R, (0.13, -0.5, 0.25), (-55, 0, 0), poles=(0.25, -0.6, 1.2))
    R.update()
    tg, po = {}, {}
    for s, x in S.items():
        sh = shoulder(R, s)
        start = sh + nrm((-0.06 * x, -1, -0.32)) * R.arm_len * 0.93
        end = sh + V((0.06 * x, -0.05, -0.33))
        tg[s] = lerp(start, end, p)
        po[s] = sh + V((0.25 * x, 0.6, -0.3))
    hands(R, tg, po)


ex('cable-row', setup=crow_setup, pose=crow_pose, after=cable_after, trail=grip_trail,
   muscles=['lats', 'traps'], cam=dict(azim=-80, elev=12), stage=dict(mat_size=(1.2, 2.4), mat_center=(0, -0.3)))


def dbrow_setup(R, P):
    b = P.bench(y0=-0.55, y1=0.95, top=0.45)
    b.location = (0.14, 0, 0)
    return {'db': P.dumbbell()}


def dbrow_pose(R, P, c, p, t):
    body(R, (0.02, 0.32, 0.95), (82, 0, 0))
    R.bend('neck', x=-15)
    feet(R, {'L': (0.12, 0.72, 0.5), 'R': (-0.26, 0.25, R.ankle_z)}, rot={'L': (165, 0, 0), 'R': (0, 0, -10)},
         poles={'L': (0.14, 0.2, -1.0), 'R': (-0.35, -0.8, 0.5)})
    R.update()
    shl, shr = shoulder(R, 'L'), shoulder(R, 'R')
    R.set_world('ik_hand.L', V((0.18, shl.y - 0.02, 0.5)))
    R.set_world('pole_arm.L', shl + V((0.4, 0.3, 0)))
    bot = shr + V((-0.02, -0.02, -R.arm_len * 0.93))
    top = shr + V((-0.02, 0.22, -0.26))
    R.set_world('ik_hand.R', lerp(bot, top, p))
    R.set_world('pole_arm.R', shr + V((-0.3, 0.5, 0.4)))


def dbrow_after(R, P, c, p, t):
    R.curl(0.0, 'L')
    R.update()
    g = grip_point(R, 'R')
    hd = hand_dir(R, 'R')
    a = V((0, 1, 0))
    place(c['db'], g, (a - hd * a.dot(hd)).normalized())


ex('db-row', setup=dbrow_setup, pose=dbrow_pose, after=dbrow_after,
   trail=lambda R, c: [c['db'].matrix_world.translation.copy()],
   muscles=['lats', 'traps'], cam=dict(azim=-70, elev=14), stage=dict(mat_size=(1.3, 2.2), mat_center=(0, 0.2)))


def shrug_pose(R, P, c, p, t):
    stand(R, feet_w=0.14)
    R.bend('clav.L', z=-14 * p)
    R.bend('clav.R', z=14 * p)
    R.update()
    hang_arms(R, frac=0.95, out=0.05)


ex('shrug', setup=lambda R, P: {'db': two_dbs(P)}, pose=shrug_pose,
   after=lambda R, P, c, p, t: hold_dumbbells(R, c['db'], (0, 1, 0)),
   trail=lambda R, c: [shoulder(R, 'L'), shoulder(R, 'R')], muscles=['traps'], cam=dict(azim=-150, elev=10))


def backext_setup(R, P):
    hip = V((0, 0.06, 0.95))
    foot = V((0, 0.58, 0.32))
    d = (foot - hip).normalized()          # 脚の向き（腰から足へ）
    n = V((0, -d.z, d.y))                   # 脚の前（下向き）
    if n.z > 0:
        n = -n
    pad = RG.box('腰のパッド', (0.42, 0.34, 0.08), P.pad, bevel=0.02)
    place(pad, hip + d * 0.2 + n * 0.13, (1, 0, 0), up=-n)
    roll = RG.cyl('足のパッド', 0.05, 0.36, P.pad, rot=(0, 90, 0), seg=24)
    roll.location = foot - n * 0.08 - d * 0.04
    a = hip + d * 0.2 + n * 0.2
    b2 = foot + n * 0.1
    P.bar_between(a, b2 + d * 0.05, 0.03, P.frame)
    P.bar_between(V((0, a.y, 0.03)), a, 0.035, P.frame)
    P.bar_between(V((0, b2.y + 0.05, 0.03)), b2 + d * 0.05, 0.035, P.frame)
    RG.box('土台', (0.6, 1.2, 0.04), P.frame, loc=(0, 0.3, 0.02))
    return {}


def backext_pose(R, P, c, p, t):
    th = lerp(150, 52, p)
    body(R, (0, 0.06, 0.95), (th, 0, 0))
    R.bend('neck', x=-10)
    feet(R, (0.1, 0.58, 0.32), (-30, 0, 0), poles=(0.12, -0.2, -0.6))
    R.update()
    for s, x in S.items():
        R.set_world(f'ik_hand.{s}', R.at('chest', (-0.1 * x, -0.17, 1.37)))
        R.set_world(f'pole_arm.{s}', shoulder(R, s) + B(R, (0.6 * x, -0.2, -0.6)))


ex('back-ext', setup=backext_setup, pose=backext_pose, trail=lambda R, c: [R.tail_pos('head')],
   muscles=['lowback', 'glute'], cam=dict(azim=-125, elev=18), stage=dict(mat_size=(1.0, 2.0)))


def deadlift_pose_gen(rdl=False):
    def pose(R, P, c, p, t):
        if rdl:
            q = p
            pel = R.hip + V((0, 0.28 * q, -0.08 * q))
            lean = 72 * q
        else:
            q = 1 - p
            pel = R.hip + V((0, 0.33 * q, -0.47 * q))
            lean = 58 * q
        stand(R, pelvis=pel, lean=lean, feet_w=0.14, toe_out=8, knee_out=0.12)
        R.bend('neck', x=-lean * 0.4)
        R.update()
        hang_arms(R, frac=0.96, out=0.07)
    return pose


ex('deadlift', setup=lambda R, P: {'bar': P.barbell(plates=2)}, pose=deadlift_pose_gen(),
   after=lambda R, P, c, p, t: hold_bar(R, c['bar']), trail=lambda R, c: [grip_point(R, 'R') + V((-0.05, 0, 0))],
   muscles=['lowback', 'glute', 'hams'], cam=dict(azim=-72, elev=8))
ex('rdl', setup=lambda R, P: {'bar': P.barbell(plates=1)}, pose=deadlift_pose_gen(rdl=True),
   after=lambda R, P, c, p, t: hold_bar(R, c['bar']), trail=lambda R, c: [grip_point(R, 'R') + V((-0.05, 0, 0))],
   muscles=['hams', 'glute'], cam=dict(azim=-72, elev=8))


def superman_pose(R, P, c, p, t):
    body(R, (0, 0.05, 0.12 + 0.03 * p), (90, 0, 0))
    R.bend('spine', x=-10 * p)
    R.bend('chest', x=-10 * p)
    R.bend('neck', x=-10 * p)
    R.update()
    arms(R, (0.25, 0.22 * p + 0.05, 1), (0.2, -0.6, 0.2), frac=0.97, frame='chest')
    for s, x in S.items():
        hj = hipj(R, s)
        d = B(R, nrm((0.04 * x, 0.25 * p + 0.04, -1)), 'pelvis')
        R.set_world(f'ik_foot.{s}', hj + d * R.leg_len * 0.98, (155, 0, 0))
        R.set_world(f'pole_knee.{s}', hj + d * 0.45 + V((0, 0, -1)))


ex('superman', setup=lambda R, P: {}, pose=superman_pose, grip=False,
   trail=lambda R, c: [R.tail_pos('hand.L'), R.tail_pos('foot.L')],
   muscles=['lowback', 'glute'], cam=dict(azim=-70, elev=16), stage=dict(mat_size=(1.0, 2.6)))


# ============================================================
# 腹筋
# ============================================================
def lie_floor(R, y=0.0, knees=True):
    body(R, (0, y, 0.11), (-90, 0, 0))
    if knees:
        feet(R, (0.13, y - 0.48, R.ankle_z), (0, 0, 4), poles=(0.2, y - 0.6, 1.2))


def crunch_pose(R, P, c, p, t):
    lie_floor(R)
    R.bend('spine', x=16 * p)
    R.bend('chest', x=16 * p)
    R.bend('neck', x=10 * p)
    R.update()
    for s, x in S.items():
        R.set_world(f'ik_hand.{s}', R.at('head', (0.075 * x, 0.06, 1.66)))
        R.set_world(f'pole_arm.{s}', shoulder(R, s) + B(R, (0.8 * x, 0.1, 0.2)))


ex('crunch', setup=lambda R, P: {}, pose=crunch_pose, grip=False, trail=lambda R, c: [R.tail_pos('head')],
   muscles=['abs'], cam=dict(azim=-70, elev=16), stage=dict(mat_size=(1.0, 2.2)))


def legraise_pose(R, P, c, p, t):
    lie_floor(R, knees=False)
    R.update()
    a = math.radians(lerp(6, 88, p))
    for s, x in S.items():
        hj = hipj(R, s)
        d = V((0.02 * x, -math.cos(a), math.sin(a)))
        R.set_world(f'ik_foot.{s}', hj + d * R.leg_len * 0.985, (-60 - math.degrees(a), 0, 0))
        R.set_world(f'pole_knee.{s}', hj + d * 0.45 + V((0, math.sin(a), math.cos(a))) * 0.6)
    arms(R, (0.15, 0.03, -1), (0.4, 0.4, 0.0), frac=0.95, frame='chest')


ex('leg-raise', setup=lambda R, P: {}, pose=legraise_pose, grip=False,
   trail=lambda R, c: [R.head_pos('foot.L')], muscles=['abs'], cam=dict(azim=-70, elev=14),
   stage=dict(mat_size=(1.0, 2.4)))


def ccrunch_setup(R, P):
    pl = cable_tower(P, 0, -0.65, 2.25, 2.05, face=(0, 1, 0))
    return {'pl': pl, 'cab': P.cable(), 'rope': rope_handle(P)}


def ccrunch_pose(R, P, c, p, t):
    body(R, (0, 0.02, 0.56), (lerp(12, 38, p), 0, 0))
    R.bend('spine', x=24 * p)
    R.bend('chest', x=18 * p)
    R.bend('neck', x=8 * p)
    feet(R, (0.13, 0.44, 0.08), (100, 0, 0), poles=(0.15, -0.6, -0.3))
    R.update()
    for s, x in S.items():
        R.set_world(f'ik_hand.{s}', R.at('head', (0.085 * x, -0.03, 1.62)))
        R.set_world(f'pole_arm.{s}', shoulder(R, s) + B(R, (0.3 * x, -0.4, -0.6)))


ex('cable-crunch', setup=ccrunch_setup, pose=ccrunch_pose, after=rope_after, trail=lambda R, c: [R.tail_pos('head')],
   muscles=['abs'], cam=dict(azim=-75, elev=10), stage=dict(mat_size=(1.0, 2.0), mat_center=(0, -0.2)))


def russian_pose(R, P, c, p, t):
    body(R, (0, 0.05, 0.16), (-48, 0, 0))
    tw = math.sin(2 * math.pi * t) * 38
    R.bend('spine', x=10, y=tw * 0.4)
    R.bend('chest', y=tw * 0.6)
    feet(R, (0.1, -0.42, 0.16), (-20, 0, 0), poles=(0.15, -0.5, 1.2))
    R.update()
    for s, x in S.items():
        R.set_world(f'ik_hand.{s}', R.at('chest', (0.05 * x, -0.36, 1.25)))
        R.set_world(f'pole_arm.{s}', shoulder(R, s) + B(R, (0.6 * x, 0.1, -0.6)))


def russian_after(R, P, c, p, t):
    place(c['db'], grips(R) + B(R, (0, -0.04, 0)), B(R, (1, 0, 0)))


ex('russian', setup=lambda R, P: {'db': P.dumbbell()}, pose=russian_pose, after=russian_after,
   phase=lambda t: 0.5, trail=lambda R, c: [c['db'].matrix_world.translation.copy()],
   muscles=['oblique', 'abs'], cam=dict(azim=-25, elev=16), stage=dict(mat_size=(1.2, 1.8)))


def splank_pose(R, P, c, p, t):
    tilt = lerp(13, 20, p)
    phi = math.radians(tilt)
    axis = V((-math.cos(phi), 0, math.sin(phi)))
    Fp = V((0.82, 0.0, 0.08))
    rot = (0, -(90 - tilt), 0)
    body(R, Fp + axis * 0.93, rot)
    feet(R, {'L': Fp + V((0, -0.08, 0.02)), 'R': Fp + V((0, 0.06, 0.0))}, rot={'L': rot, 'R': rot},
         poles={'L': Fp + V((-0.4, -1, 0.2)), 'R': Fp + V((-0.4, -1, 0.2))})
    R.update()
    shr = shoulder(R, 'R')
    R.set_world('ik_hand.R', V((shr.x + 0.02, shr.y - 0.25, 0.05)))
    R.set_world('pole_arm.R', V((shr.x, shr.y + 0.25, -0.6)))
    R.set_world('ik_hand.L', R.at('pelvis', (0.15, -0.03, 1.02)))
    R.set_world('pole_arm.L', shoulder(R, 'L') + V((0, 0.4, 0.4)))


ex('side-plank', setup=lambda R, P: {}, pose=splank_pose, grip=False, trail=lambda R, c: [R.head_pos('pelvis')],
   muscles=['oblique'], cam=dict(azim=-8, elev=10), stage=dict(mat_size=(2.2, 1.0)))


# ============================================================
# 脚
# ============================================================
def squat_pose(R, P, c, p, t):
    stand(R, pelvis=lerp(R.hip, R.hip + V((0, 0.2, -0.38)), p), lean=lerp(0, 38, p), feet_w=0.17, toe_out=14, knee_out=0.18)
    R.bend('spine', x=lerp(0, 4, p))
    R.bend('neck', x=lerp(0, -18, p))
    R.bend('head', x=lerp(0, -12, p))
    R.update()
    bar = R.at('chest', (0, 0.11, 1.47))
    c['barpos'] = bar
    tg, po = {}, {}
    for s, x in S.items():
        tg[s] = bar + V((0.36 * x, -0.01, -0.07))
        po[s] = shoulder(R, s) + V((0.35 * x, 0.6, -0.5))
    hands(R, tg, po)


def squat_after(R, P, c, p, t):
    place(c['bar'], c['barpos'], R.bone_matrix('chest').to_3x3() @ V((1, 0, 0)))


ex('squat', setup=lambda R, P: {'bar': P.barbell(plates=2)}, pose=squat_pose, after=squat_after,
   trail=lambda R, c: [c['barpos'] + V((-0.5, 0, 0)), c['barpos'] + V((0.5, 0, 0))],
   muscles=['quads', 'glute', 'hams'], cam=dict(azim=-58, elev=8))


def goblet_pose(R, P, c, p, t):
    stand(R, pelvis=lerp(R.hip, R.hip + V((0, 0.14, -0.42)), p), lean=lerp(0, 24, p), feet_w=0.19, toe_out=18, knee_out=0.2)
    R.bend('neck', x=lerp(0, -12, p))
    R.update()
    for s, x in S.items():
        R.set_world(f'ik_hand.{s}', R.at('chest', (0.045 * x, -0.25, 1.27)))
        R.set_world(f'pole_arm.{s}', shoulder(R, s) + B(R, (0.25 * x, -0.2, -0.8)))


def goblet_after(R, P, c, p, t):
    place(c['db'], grips(R) + B(R, (0, -0.02, 0.02)), B(R, (0, 0, 1)), up=B(R, (0, -1, 0)))


ex('goblet', setup=lambda R, P: {'db': P.dumbbell()}, pose=goblet_pose, after=goblet_after,
   trail=lambda R, c: [c['db'].matrix_world.translation.copy()], muscles=['quads', 'glute'],
   cam=dict(azim=-55, elev=8))


def bulg_setup(R, P):
    P.bench(y0=0.55, y1=1.3, top=0.45)
    return {'db': two_dbs(P)}


def bulg_pose(R, P, c, p, t):
    body(R, lerp(V((0.03, 0.12, 0.93)), V((0.03, 0.16, 0.55)), p), (lerp(10, 22, p), 0, 0))
    feet(R, {'L': (0.12, 0.8, 0.5), 'R': (-0.11, -0.4, R.ankle_z)}, rot={'L': (160, 0, 0), 'R': (0, 0, -6)},
         poles={'L': (0.14, 0.0, -1.0), 'R': (-0.2, -1.4, 0.5)})
    R.update()
    hang_arms(R, frac=0.95, out=0.06)


ex('bulgarian', setup=bulg_setup, pose=bulg_pose,
   after=lambda R, P, c, p, t: hold_dumbbells(R, c['db'], (0, 1, 0)), trail=lambda R, c: [R.head_pos('pelvis')],
   muscles=['glute', 'quads'], cam=dict(azim=-75, elev=8), stage=dict(mat_size=(1.0, 2.2), mat_center=(0, 0.3)))


def legpress_setup(R, P):
    RG.box('座面', (0.46, 0.45, 0.08), P.pad, loc=(0, 0.25, 0.42), rot=(12, 0, 0))
    RG.box('背もたれ', (0.46, 0.08, 0.72), P.pad, loc=(0, 0.6, 0.72), rot=(-50, 0, 0))
    RG.box('土台', (0.8, 2.2, 0.05), P.frame, loc=(0, -0.45, 0.025))
    RG.box('座面の台', (0.4, 0.6, 0.36), P.frame, loc=(0, 0.4, 0.2))
    d = nrm((0, -0.72, 0.69))
    base = V((0, -0.05, 0.6))
    for x in (0.38, -0.38):
        P.bar_between(base + V((x, 0, -0.2)) - d * 0.1, base + V((x, 0, -0.2)) + d * 1.7, 0.03, P.frame)
    plate = plate_box(P, (0.6, 0.55, 0.05), P.black)
    horns = [RG.cyl('おもり', 0.2, 0.06, P.plate, seg=32) for _ in range(2)]
    return {'d': d, 'plate': plate, 'horns': horns}


def legpress_pose(R, P, c, p, t):
    body(R, (0, 0.3, 0.6), (-50, 0, 0))
    R.update()
    d = c['d']
    hc = (hipj(R, 'L') + hipj(R, 'R')) / 2
    fc = hc + d * lerp(R.leg_len * 0.95, 0.42, p)
    c['fc'] = fc
    for s, x in S.items():
        R.set_world(f'ik_foot.{s}', fc + V((0.15 * x, 0, 0)), (-130, 0, 8 * x))
        R.set_world(f'pole_knee.{s}', hc + d * 0.3 + V((0.35 * x, 0.1, 0.9)))
        R.set_world(f'ik_hand.{s}', R.at('pelvis', (0.27 * x, 0.0, 0.88)))
        R.set_world(f'pole_arm.{s}', shoulder(R, s) + B(R, (0.6 * x, 0.4, -0.2)))


def legpress_after(R, P, c, p, t):
    d = c['d']
    fc = c['fc'] + d * 0.09
    place(c['plate'], fc + d * 0.02, (1, 0, 0), up=d)
    for i, x in enumerate((0.42, -0.42)):
        place(c['horns'][i], fc + d * 0.05 + V((x, 0, 0)), d, up=(1, 0, 0))
        o = c['horns'][i]
        o.rotation_mode = 'QUATERNION'
        o.rotation_quaternion = V((1, 0, 0)).to_track_quat('Z', 'Y')


ex('leg-press', setup=legpress_setup, pose=legpress_pose, after=legpress_after,
   trail=lambda R, c: [c['fc'] + V((0.22, 0, 0))], muscles=['quads', 'glute'],
   cam=dict(azim=-80, elev=12), stage=dict(mat_size=(1.2, 2.6), mat_center=(0, -0.3)))


def roller_setup(R, P):
    return {'arm': stick(P, 0.025), 'roll': RG.cyl('ローラー', 0.05, 0.36, P.pad, rot=(0, 90, 0), seg=24)}


def legext_setup(R, P):
    machine_seat(P, seat_z=0.55, y=0.18)
    return roller_setup(R, P)


def legext_pose(R, P, c, p, t):
    body(R, (0, 0.2, 0.68), (-8, 0, 0))
    R.update()
    a = math.radians(lerp(4, 82, p))
    leg_hinge(R, (0.02, -1, -0.08), (0, -math.sin(a), -math.cos(a)), pole=(0, -0.3, 1), frame=None,
              rot=(10 - math.degrees(a), 0, 0))
    for s, x in S.items():
        R.set_world(f'ik_hand.{s}', R.at('pelvis', (0.25 * x, 0.0, 0.9)))
        R.set_world(f'pole_arm.{s}', shoulder(R, s) + V((0.5 * x, 0.3, -0.3)))


def roller_after(R, P, c, p, t, side=1):
    a = (R.head_pos('foot.L') + R.head_pos('foot.R')) / 2
    k = (R.head_pos('shin.L') + R.head_pos('shin.R')) / 2
    sd = (a - k).normalized()
    n = V((0, -sd.z, sd.y))
    if (n.y < 0) != (side > 0):
        n = -n
    roll = a + n * 0.07 + sd * 0.02
    place(c['roll'], roll, (1, 0, 0))
    P.set_cable(c['arm'], k + V((0.27, 0, 0)), roll + V((0.2, 0, 0)))


ex('leg-ext', setup=legext_setup, pose=legext_pose, after=lambda R, P, c, p, t: roller_after(R, P, c, p, t, 1),
   trail=lambda R, c: [R.head_pos('foot.L')], muscles=['quads'], cam=dict(azim=-75, elev=10))


def legcurl_setup(R, P):
    RG.box('台', (0.42, 1.15, 0.08), P.pad, loc=(0, 0.05, 0.6))
    RG.box('台の脚', (0.08, 0.08, 0.56), P.frame, loc=(0, -0.3, 0.28))
    RG.box('台の脚2', (0.08, 0.08, 0.56), P.frame, loc=(0, 0.45, 0.28))
    RG.box('土台', (0.6, 1.5, 0.04), P.frame, loc=(0, 0.1, 0.02))
    for x in (0.28, -0.28):
        RG.cyl('にぎり', 0.016, 0.16, P.black, loc=(x, -0.48, 0.66), rot=(90, 0, 0))
    return roller_setup(R, P)


def legcurl_pose(R, P, c, p, t):
    body(R, (0, 0.12, 0.74), (90, 0, 0))
    R.bend('neck', x=-20)
    R.update()
    a = math.radians(lerp(4, 115, p))
    leg_hinge(R, (0.02, 1, -0.04), (0, math.cos(a), math.sin(a)), pole=(0, 0, -1), frame=None, rot=(180, 0, 0))
    for s, x in S.items():
        R.set_world(f'ik_hand.{s}', V((0.28 * x, -0.48, 0.66)))
        R.set_world(f'pole_arm.{s}', shoulder(R, s) + V((0.5 * x, 0.2, -0.4)))


ex('leg-curl', setup=legcurl_setup, pose=legcurl_pose, after=lambda R, P, c, p, t: roller_after(R, P, c, p, t, -1),
   trail=lambda R, c: [R.head_pos('foot.L')], muscles=['hams'], cam=dict(azim=-75, elev=14),
   stage=dict(mat_size=(1.0, 2.2)))


def thrust_setup(R, P):
    b = P.bench(y0=-0.6, y1=0.6, top=0.42)
    b.rotation_euler = (0, 0, math.radians(90))
    b.location = (0, 0.62, 0)
    return {'bar': P.barbell(plates=1)}


def thrust_pose_gen(bench=True):
    def pose(R, P, c, p, t):
        if bench:
            by_shoulders(R, (0, 0.48, 0.5), (lerp(-52, -92, p), 0, 0))
            R.bend('neck', x=lerp(10, 24, p))
        else:
            by_shoulders(R, (0, 0.5, 0.1), (lerp(-90, -118, p), 0, 0))
            R.bend('neck', x=10)
        feet(R, (0.17, -0.42 if bench else -0.28, R.ankle_z), (0, 0, 10), poles=(0.3, -0.8, 1.2))
        R.update()
        if bench:
            bar = R.at('pelvis', (0, -0.2, 0.9))
            c['barpos'] = bar
            for s, x in S.items():
                R.set_world(f'ik_hand.{s}', bar + V((0.32 * x, 0, 0.01)))
                R.set_world(f'pole_arm.{s}', shoulder(R, s) + V((0.6 * x, -0.2, 0.3)))
        else:
            for s, x in S.items():
                sh = shoulder(R, s)
                R.set_world(f'ik_hand.{s}', V((sh.x + 0.06 * x, sh.y - 0.46, 0.04)))
                R.set_world(f'pole_arm.{s}', sh + V((0.4 * x, 0, 0.5)))
    return pose


ex('hip-thrust', setup=thrust_setup, pose=thrust_pose_gen(True),
   after=lambda R, P, c, p, t: place(c['bar'], c['barpos'], (1, 0, 0)),
   trail=lambda R, c: [c['barpos'] + V((-0.45, 0, 0))], muscles=['glute'], cam=dict(azim=-70, elev=12))
ex('glute-bridge', setup=lambda R, P: {}, pose=thrust_pose_gen(False), grip=False,
   trail=lambda R, c: [R.head_pos('pelvis')], muscles=['glute', 'hams'], cam=dict(azim=-70, elev=12),
   stage=dict(mat_size=(1.0, 2.0)))


def calf_setup(R, P):
    RG.box('段', (0.6, 0.3, 0.1), P.pad, loc=(0, -0.08, 0.05), bevel=0.01)
    return {'db': two_dbs(P)}


def calf_pose(R, P, c, p, t):
    rot = lerp(-18, 32, p)
    z = 0.1 + R.ankle_z + lerp(-0.03, 0.1, p)
    stand(R, pelvis=R.hip + V((0, 0.0, z - R.ankle_z)), feet_w=0.12, feet_y=0.04, feet_z=z)
    for s, x in S.items():
        R.set_world(f'ik_foot.{s}', (0.12 * x, 0.04, z), (rot, 0, 6 * x))
    R.update()
    hang_arms(R, frac=0.95, out=0.05)


ex('calf', setup=calf_setup, pose=calf_pose, after=lambda R, P, c, p, t: hold_dumbbells(R, c['db'], (0, 1, 0)),
   trail=lambda R, c: [R.head_pos('foot.R') + V((-0.04, 0.05, 0))], muscles=['calf'], cam=dict(azim=-80, elev=6))


def toe_setup(R, P):
    RG.box('かべ', (2.0, 0.1, 2.4), P.pad, loc=(0, 0.25, 1.2), bevel=0)
    return {}


def toe_pose(R, P, c, p, t):
    rot = lerp(0, -28, p)
    stand(R, pelvis=R.hip + V((0, 0.06, 0)), lean=-3, feet_w=0.12, feet_y=-0.12)
    for s, x in S.items():
        R.set_world(f'ik_foot.{s}', (0.12 * x, -0.12, R.ankle_z), (rot, 0, 6 * x))
    R.update()
    hang_arms(R, frac=0.96, out=0.06, fwd=0.03)


ex('toe-raise', setup=toe_setup, pose=toe_pose, grip=False, trail=lambda R, c: [R.tail_pos('toe.R')],
   muscles=['shin'], cam=dict(azim=-70, elev=6))


# ============================================================
# 追加（2026-12-06 オーナーのメモから）
# ============================================================
def smith_setup(R, P):
    c = bench_setup(R, P)
    for x in (0.72, -0.72):
        P.post(x, 0.42, 2.1, 0.07)
    RG.box('上の枠', (1.5, 0.08, 0.08), P.frame, loc=(0, 0.42, 2.12))
    return c


ex('smith-bench', setup=smith_setup, pose=lying_press_gen(0.27, 0.3),
   after=lambda R, P, c, p, t: hold_bar(R, c['bar']), trail=grip_trail,
   muscles=['chest', 'delt_front', 'triceps'], cam=dict(azim=60, elev=24), stage=LYING['stage'])


def cfly_setup(R, P):
    pl = {}
    for s, x in S.items():
        pl[s] = cable_tower(P, 0.95 * x, 0.2, 2.25, 0.2, face=(-x, 0, 0))
    return {'pl': pl, 'cab': {s: P.cable() for s in 'LR'}, 'h': {s: handle(P, 0.12) for s in 'LR'}}


def cfly_pose(R, P, c, p, t):
    stand(R, lean=4, feet_w=0.15)
    R.update()
    tg, po = {}, {}
    for s, x in S.items():
        sh = shoulder(R, s)
        d = nrm(lerp(V((0.85 * x, 0.1, -0.55)), V((0.15 * x, -0.85, 0.4)), p))
        tg[s] = sh + d * R.arm_len * 0.88
        po[s] = sh + V((0.3 * x, 0.5, -0.6))
    hands(R, tg, po)


ex('cable-fly', setup=cfly_setup, pose=cfly_pose, after=two_cable_after, trail=grip_trail,
   muscles=['chest'], cam=dict(azim=-30, elev=8), stage=dict(mat_size=(2.4, 1.4)))


# うつ伏せでインクラインベンチに胸をつける（インクラインサイドレイズ・チェストサポーテッドロウ）
def prone_incline_setup(R, P):
    # 胸をのせる斜めのパッド（体の傾きに合わせる）と支柱・土台
    RG.box('胸のパッド', (0.32, 0.62, 0.08), P.pad, loc=(0, -0.07, 1.14), rot=(-42, 0, 0), bevel=0.02)
    RG.box('パッドの支え', (0.07, 0.07, 1.08), P.frame, loc=(0, 0.0, 0.54), bevel=0.01)
    RG.box('土台', (0.5, 0.09, 0.05), P.frame, loc=(0, 0.0, 0.025), bevel=0.01)
    RG.box('土台2', (0.09, 0.9, 0.05), P.frame, loc=(0, 0.25, 0.025), bevel=0.01)
    return {'db': two_dbs(P)}


def prone_incline(R):
    body(R, (0, 0.28, 0.98), (42, 0, 0))
    R.bend('neck', x=-20)
    feet(R, (0.14, 0.62, R.ankle_z), (20, 0, 6), poles=(0.2, -0.4, 0.4))
    R.update()


def iside_pose(R, P, c, p, t):
    prone_incline(R)
    a = math.radians(lerp(8, 82, p))
    tg, po = {}, {}
    for s, x in S.items():
        sh = shoulder(R, s)
        tg[s] = sh + nrm((math.sin(a) * x, -0.12, -math.cos(a))) * R.arm_len * 0.93
        po[s] = sh + V((0.2 * x, 0.6, 0.3))
    hands(R, tg, po)


def csrow_pose(R, P, c, p, t):
    prone_incline(R)
    tg, po = {}, {}
    for s, x in S.items():
        sh = shoulder(R, s)
        bot = sh + V((0.03 * x, -0.04, -R.arm_len * 0.93))
        top = sh + V((0.05 * x, 0.2, -0.27))
        tg[s] = lerp(bot, top, p)
        po[s] = sh + V((0.35 * x, 0.6, 0.3))
    hands(R, tg, po)


ex('incline-side', setup=prone_incline_setup, pose=iside_pose,
   after=lambda R, P, c, p, t: hold_dumbbells(R, c['db'], (0, -1, 0)), trail=db_trail,
   muscles=['delt'], cam=dict(azim=-35, elev=14))
ex('cs-row', setup=prone_incline_setup, pose=csrow_pose,
   after=lambda R, P, c, p, t: hold_dumbbells(R, c['db'], (0, 1, 0)), trail=db_trail,
   muscles=['lats', 'traps', 'delt_rear'], cam=dict(azim=-70, elev=12))


def abroll_setup(R, P):
    w = P.empty('アブローラー')
    RG.cyl('車輪', 0.09, 0.07, P.black, rot=(0, 90, 0), seg=32, parent=w, bevel=0.01)
    RG.cyl('持ち手', 0.014, 0.36, P.steel, rot=(0, 90, 0), seg=16, parent=w)
    return {'w': w}


def abroll_pose(R, P, c, p, t):
    body(R, lerp(V((0, 0.02, 0.56)), V((0, -0.12, 0.4)), p), (lerp(28, 74, p), 0, 0))
    R.bend('spine', x=lerp(14, 0, p))
    R.bend('neck', x=-10)
    feet(R, (0.12, 0.44, 0.08), (100, 0, 0), poles=(0.14, -0.6, -0.3))
    R.update()
    hy = lerp(-0.42, -0.98, p)
    c['wp'] = V((0, hy, 0.09))
    for s, x in S.items():
        R.set_world(f'ik_hand.{s}', V((0.12 * x, hy, 0.1)))
        R.set_world(f'pole_arm.{s}', shoulder(R, s) + V((0.3 * x, 0.4, -0.2)))


ex('ab-roller', setup=abroll_setup, pose=abroll_pose, after=lambda R, P, c, p, t: place(c['w'], c['wp'], (1, 0, 0)),
   trail=lambda R, c: [c['wp'] + V((0.22, 0, 0))], muscles=['abs'], cam=dict(azim=-72, elev=12),
   stage=dict(mat_size=(1.0, 2.2), mat_center=(0, -0.2)))


def lyext_pose(R, P, c, p, t):
    lie_on_bench(R)
    R.update()
    a = math.radians(lerp(8, 118, p))
    for s, x in S.items():
        sh = shoulder(R, s)
        e = sh + B(R, nrm((-0.12 * x, -1, 0.2))) * R.upper_len
        h = e + B(R, nrm((-0.05 * x, -math.cos(a), math.sin(a)))) * R.fore_len * 0.99
        R.set_world(f'ik_hand.{s}', h)
        R.set_world(f'pole_arm.{s}', e + B(R, (0, -0.3, -1)) * 0.5)


ex('lying-ext', setup=bench_setup, pose=lyext_pose, after=lambda R, P, c, p, t: hold_bar(R, c['bar']),
   trail=grip_trail, muscles=['triceps'], **LYING)


def coh_setup(R, P, high=False):
    pl = cable_tower(P, 0, 0.75, 2.25, 1.95 if high else 0.2, face=(0, -1, 0))
    return {'pl': pl, 'cab': P.cable(), 'rope': rope_handle(P)}


def coh_pose(R, P, c, p, t):
    stand(R, lean=6, feet_w=0.14, feet_y=-0.1)
    feet(R, {'L': (0.14, -0.3, R.ankle_z), 'R': (-0.14, 0.05, R.ankle_z)},
         poles={'L': (0.3, -1.3, 0.5), 'R': (-0.3, -1, 0.5)})
    R.update()
    a = math.radians(lerp(140, 8, p))
    for s, x in S.items():
        sh = shoulder(R, s)
        e = sh + nrm((-0.2 * x, -0.12, 1)) * R.upper_len
        R.set_world(f'ik_hand.{s}', e + nrm((-0.2 * x, math.sin(a), math.cos(a))) * R.fore_len * 0.98)
        R.set_world(f'pole_arm.{s}', e + V((0, -0.5, 0.2)))


def rope_back_after(R, P, c, p, t):
    m = grips(R) + V((0, 0.08, 0))
    P.set_cable(c['cab'], c['pl'], m)
    for s, o in zip('LR', c['rope']):
        P.set_cable(o, m, grip_point(R, s))


ex('cable-oh', setup=coh_setup, pose=coh_pose, after=rope_back_after, trail=grip_trail,
   muscles=['triceps'], cam=dict(azim=-75, elev=8), stage=dict(mat_size=(1.2, 1.8), mat_center=(0, 0.2)))


def clean_pose(R, P, c, p, t):
    stand(R, lean=38, feet_w=0.14)
    feet(R, {'L': (0.14, -0.35, R.ankle_z), 'R': (-0.14, 0.15, R.ankle_z)},
         poles={'L': (0.3, -1.4, 0.5), 'R': (-0.3, -1, 0.5)})
    R.bend('neck', x=-20)
    R.update()
    a = math.radians(lerp(130, 6, p))
    for s, x in S.items():
        sh = shoulder(R, s)
        u = B(R, nrm((-0.15 * x, -0.35, 1)))
        e = sh + u * R.upper_len
        back = B(R, (0, 1, 0))
        f = (u * math.cos(a) + back * math.sin(a)).normalized()
        R.set_world(f'ik_hand.{s}', e + f * R.fore_len * 0.98)
        R.set_world(f'pole_arm.{s}', e + B(R, (0, -0.4, 0.3)) * 0.5)


ex('cable-lean-oh', setup=lambda R, P: coh_setup(R, P, high=True), pose=clean_pose, after=rope_back_after,
   trail=grip_trail, muscles=['triceps'], cam=dict(azim=-75, elev=8), stage=dict(mat_size=(1.2, 1.8), mat_center=(0, 0.2)))


def cfrench_setup(R, P):
    pl = cable_tower(P, 0, 0.75, 2.25, 0.2, face=(0, -1, 0))
    return {'pl': pl, 'cab': P.cable(), 'h': handle(P, 0.12)}


def cfrench_pose(R, P, c, p, t):
    stand(R, lean=4, feet_w=0.14, feet_y=-0.1)
    R.update()
    a = math.radians(lerp(140, 8, p))
    sh = shoulder(R, 'L')
    e = sh + nrm((-0.12, -0.1, 1)) * R.upper_len
    R.set_world('ik_hand.L', e + nrm((-0.15, math.sin(a), math.cos(a))) * R.fore_len * 0.98)
    R.set_world('pole_arm.L', e + V((0.2, -0.5, 0.2)))
    R.set_world('ik_hand.R', R.at('pelvis', (-0.17, -0.03, 1.0)))
    R.set_world('pole_arm.R', shoulder(R, 'R') + V((-0.6, 0.3, -0.3)))


def cfrench_after(R, P, c, p, t):
    g = grip_point(R, 'L')
    place(c['h'], g, (1, 0, 0))
    P.set_cable(c['cab'], c['pl'], g)


ex('cable-french', setup=cfrench_setup, pose=cfrench_pose, after=cfrench_after, trail=one_grip_trail('L'),
   muscles=['triceps'], cam=dict(azim=-60, elev=8), stage=dict(mat_size=(1.2, 1.8), mat_center=(0, 0.2)))


def cwrist_setup(R, P):
    c = wcurl_setup(R, P)
    for o in c['db']:
        o.hide_render = True
    pl = cable_tower(P, 0, -1.0, 1.4, 0.2, face=(0, 1, 0))
    c.update({'pl': pl, 'cab': P.cable(), 'bar': straight_bar(P, 0.4)})
    return c


def cwrist_after(R, P, c, p, t):
    for s in 'LR':
        R.pb(f'hand.{s}').rotation_quaternion = Euler((math.radians(lerp(-45, 35, p)), 0, 0)).to_quaternion()
    R.update()
    cable_after(R, P, c, p, t)


ex('cable-wrist', setup=cwrist_setup, pose=wcurl_pose, after=cwrist_after, trail=grip_trail,
   muscles=['forearm'], cam=dict(azim=-55, elev=20), stage=dict(mat_size=(1.2, 2.0), mat_center=(0, -0.3)))

ex('reverse-curl', setup=lambda R, P: {'bar': P.barbell(plates=1, length=1.5)}, pose=curl_pose_gen(a1=125),
   after=lambda R, P, c, p, t: hold_bar(R, c['bar']), trail=grip_trail,
   muscles=['forearm', 'biceps'], cam=dict(azim=-60, elev=8))


def hack_setup(R, P):
    d = nrm((0, 0.55, 0.83))  # 背もたれの向き（下から上）
    for x in (0.32, -0.32):
        P.bar_between(V((x, 0.3, 0.1)), V((x, 0.3, 0.1)) + d * 2.0, 0.035, P.frame)
    RG.box('足の台', (0.7, 0.5, 0.06), P.frame, loc=(0, -0.15, 0.12), rot=(-20, 0, 0))
    RG.box('土台', (0.9, 1.6, 0.05), P.frame, loc=(0, 0.3, 0.025))
    pad = RG.box('背中のパッド', (0.42, 0.75, 0.08), P.pad, bevel=0.02)
    return {'pad': pad, 'd': d}


def hack_pose(R, P, c, p, t):
    pel = lerp(R.hip + V((0, 0.08, 0.04)), R.hip + V((0, 0.36, -0.36)), p)
    stand(R, pelvis=pel, lean=-28, feet_w=0.15, feet_y=-0.18, toe_out=14, knee_out=0.2, feet_z=R.ankle_z + 0.08)
    R.update()
    for s, x in S.items():
        R.set_world(f'ik_hand.{s}', shoulder(R, s) + B(R, (0.08 * x, -0.12, 0.05)))
        R.set_world(f'pole_arm.{s}', shoulder(R, s) + B(R, (0.5 * x, 0, -0.6)))


def hack_after(R, P, c, p, t):
    m = R.bone_matrix('chest').to_3x3()
    place(c['pad'], R.at('spine', (0, 0.14, 1.2)), (1, 0, 0), up=m @ V((0, 1, 0)) * -1)


ex('hack-squat', setup=hack_setup, pose=hack_pose, after=hack_after, trail=lambda R, c: [R.head_pos('pelvis')],
   muscles=['quads', 'glute'], cam=dict(azim=-72, elev=8))


def cpress_pose(R, P, c, p, t):
    body(R, (0, 0.3, 0.6), (-50, 0, 0))
    R.update()
    d = c['d']
    hc = (hipj(R, 'L') + hipj(R, 'R')) / 2
    fc = hc + d * (R.leg_len * 0.97)
    c['fc'] = fc + d * lerp(0.0, 0.07, p)
    for s, x in S.items():
        R.set_world(f'ik_foot.{s}', fc + V((0.13 * x, 0, 0)), (lerp(-110, -150, p), 0, 6 * x))
        R.set_world(f'pole_knee.{s}', hc + d * 0.4 + V((0.2 * x, 0.1, 0.9)))
        R.set_world(f'ik_hand.{s}', R.at('pelvis', (0.27 * x, 0.0, 0.88)))
        R.set_world(f'pole_arm.{s}', shoulder(R, s) + B(R, (0.6 * x, 0.4, -0.2)))


ex('calf-press', setup=legpress_setup, pose=cpress_pose, after=legpress_after,
   trail=lambda R, c: [c['fc'] + V((0.22, 0, 0))], muscles=['calf'],
   cam=dict(azim=-80, elev=12), stage=dict(mat_size=(1.2, 2.6), mat_center=(0, -0.3)))


EXERCISES = EX
