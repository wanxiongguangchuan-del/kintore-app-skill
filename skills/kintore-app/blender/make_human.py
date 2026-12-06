# 筋肉質の男性（175cm・細マッチョ）を MPFB（MakeHuman の Blender 版）で作り、骨組みを入れて _bl/human.blend に保存する
# 使い方：BLENDER_USER_RESOURCES=_bl/user Blender -b --factory-startup -P make_human.py
import bpy, os, sys
from bl_ext.user_default.mpfb.services.humanservice import HumanService

HERE = os.path.dirname(os.path.abspath(__file__))

for o in list(bpy.data.objects):
    bpy.data.objects.remove(o, do_unlink=True)

macro = {
    'gender': 1.0, 'age': 0.42, 'muscle': 0.92, 'weight': 0.42, 'proportions': 0.85,
    'height': 0.62, 'cupsize': 0.5, 'firmness': 0.5,
    'race': {'asian': 0.6, 'caucasian': 0.3, 'african': 0.1},
}
body = HumanService.create_human(macro_detail_dict=macro, scale=0.1)
rig = HumanService.add_builtin_rig(body, 'mixamo')
body.name, rig.name = '人体', '人体の骨'

# 身長を 175cm にそろえる
bpy.context.view_layer.update()
ev = body.evaluated_get(bpy.context.evaluated_depsgraph_get())
zs = [(ev.matrix_world @ v.co).z for v in ev.data.vertices]
h = max(zs) - min(zs)
k = 1.75 / h
rig.scale = (k, k, k)
bpy.context.view_layer.update()
print('身長', h, '→ 1.75 倍率', k)
bpy.ops.object.select_all(action='DESELECT')
rig.select_set(True)
body.select_set(True)
bpy.context.view_layer.objects.active = rig
bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(HERE, '_bl', 'human.blend'))
print('保存しました')
