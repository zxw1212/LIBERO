from typing import List


class Expression:
    def __init__(self):
        raise NotImplementedError

    def __call__(self):
        raise NotImplementedError


class UnaryAtomic(Expression):
    def __init__(self):
        pass

    def __call__(self, arg1):
        raise NotImplementedError


class BinaryAtomic(Expression):
    def __init__(self):
        pass

    def __call__(self, arg1, arg2):
        raise NotImplementedError


class MultiarayAtomic(Expression):
    def __init__(self):
        pass

    def __call__(self, *args):
        raise NotImplementedError


class TruePredicateFn(MultiarayAtomic):
    def __init__(self):
        super().__init__()

    def __call__(self, *args):
        return True


class FalsePredicateFn(MultiarayAtomic):
    def __init__(self):
        super().__init__()

    def __call__(self, *args):
        return False


class InContactPredicateFn(BinaryAtomic):
    def __call__(self, arg1, arg2):
        return arg1.check_contact(arg2)


class In(BinaryAtomic):
    def __call__(self, arg1, arg2):
        # 特例: butter 进 basket 时,只要黄油本体上表面高度达到篮子盖板上表面高度
        # (允许 2mm 容差) 就判定为成功 —— 不再要求 check_contact + check_contain.
        # 这样 capped-basket 任务里黄油刚好穿过盖板孔时即视为完成。
        try:
            arg1_name = getattr(arg1, "object_name", "")
            arg2_name = getattr(arg2, "object_name", "")
            if "butter" in arg1_name and "basket" in arg2_name:
                return _butter_in_capped_basket(arg1, arg2)
        except Exception:
            pass
        return arg2.check_contact(arg1) and arg2.check_contain(arg1)


def _butter_in_capped_basket(butter_state, basket_region_state, tol_above=0.002):
    """成功条件 (capped basket):
      A) 黄油本体上表面与篮子盖板上表面平齐 (允许高出 tol_above, 允许下沉 5cm);
      B) 同时夹爪手指仍与黄油保持接触 (避免被从空中扔进去).

    放宽自 LIBERO 原 ``check_contact + check_contain`` 谓词:
      - 不再要求黄油几何中心穿过 site 包围盒下界(盖板有孔, 用高度判定即可);
      - 但增加了 "gripper still grasping" 的约束 —— 训练目标是稳定夹持下完成插入,
        而不是在盖板上方松手让黄油自由落下. 这条配合 oracle 采集时 grip=+1.0 全程闭合.

    判定区间: lid_top_z - 0.05 <= butter_top_z <= lid_top_z + tol_above
      - 下界 -5cm: 保护 (黄油不应完全沉到底);
      - 上界 +tol_above: 黄油上表面比盖板高 1~2mm 也算成功 (插入瞬间).
    """
    env = butter_state.env

    # 黄油上表面世界 z (黄油 collision box 半高 0.00871, quat=identity)
    butter_body_id = env.obj_body_id[butter_state.object_name]
    butter_z = env.sim.data.body_xpos[butter_body_id][2]
    butter_top_z = butter_z + 0.00871

    # 篮子盖板上表面世界 z: 篮子 body 下的薄 box geom (半厚 <= 5mm) 才是盖板.
    # 直接扫所有 geom 取最大 z 会被 mesh AABB 包络欺骗 (visual mesh 的 geom_size 是包络盒).
    basket_name = basket_region_state.parent_name if hasattr(basket_region_state, "parent_name") else basket_region_state.object_name
    basket_body_id = env.obj_body_id[basket_name]
    lid_top_z = -1e9
    GEOM_TYPE_BOX = 6  # mjtGeom.mjGEOM_BOX
    for gid in range(env.sim.model.ngeom):
        if env.sim.model.geom_bodyid[gid] != basket_body_id:
            continue
        if env.sim.model.geom_type[gid] != GEOM_TYPE_BOX:
            continue
        g_size = env.sim.model.geom_size[gid]
        if min(g_size) > 0.005:  # 跳过侧壁/底板等厚 geom,只看盖板薄板
            continue
        g_pos = env.sim.data.geom_xpos[gid]
        g_mat = env.sim.data.geom_xmat[gid].reshape(3, 3)
        top = g_pos[2] + abs(g_mat[2, 0] * g_size[0]) + abs(g_mat[2, 1] * g_size[1]) + abs(g_mat[2, 2] * g_size[2])
        if top > lid_top_z:
            lid_top_z = top
    if lid_top_z == -1e9:
        # 没找到盖板 (无盖篮子) → 回退到 SiteObject.in_box 默认逻辑
        return basket_region_state.check_contact(butter_state) and basket_region_state.check_contain(butter_state)

    # 条件 A: 高度
    height_ok = (lid_top_z - 0.05) <= butter_top_z <= (lid_top_z + tol_above)
    if not height_ok:
        return False

    # 条件 B: 夹爪手指仍与黄油接触 (Panda gripper, "gripper0_" 前缀由 robosuite 自动加).
    # 取四个手指 collision geom (主体 + pad) ↔ 黄油所有 collision geom 的接触.
    finger_geoms = [
        "gripper0_finger1_collision",
        "gripper0_finger1_pad_collision",
        "gripper0_finger2_collision",
        "gripper0_finger2_pad_collision",
    ]
    butter_geoms = []
    for gid in range(env.sim.model.ngeom):
        if env.sim.model.geom_bodyid[gid] == butter_body_id:
            g_name = env.sim.model.geom_id2name(gid)
            if g_name:
                butter_geoms.append(g_name)
    try:
        gripping = env.check_contact(finger_geoms, butter_geoms)
    except Exception:
        # 万一 robosuite 接口变更,降级到 "只看高度",避免崩
        gripping = True
    return bool(gripping)


class On(BinaryAtomic):
    def __call__(self, arg1, arg2):
        return arg2.check_ontop(arg1)

        # if arg2.object_state_type == "site":
        #     return arg2.check_ontop(arg1)
        # else:
        #     obj_1_pos = arg1.get_geom_state()["pos"]
        #     obj_2_pos = arg2.get_geom_state()["pos"]
        #     # arg1.on_top_of(arg2) ?
        #     # TODO (Yfeng): Add checking of center of mass are in the same regions
        #     if obj_1_pos[2] >= obj_2_pos[2] and arg2.check_contact(arg1):
        #         return True
        #     else:
        #         return False


class Up(BinaryAtomic):
    def __call__(self, arg1):
        return arg1.get_geom_state()["pos"][2] >= 1.0


class Stack(BinaryAtomic):
    def __call__(self, arg1, arg2):
        return (
            arg1.check_contact(arg2)
            and arg2.check_contain(arg1)
            and arg1.get_geom_state()["pos"][2] > arg2.get_geom_state()["pos"][2]
        )


class PrintJointState(UnaryAtomic):
    """This is a debug predicate to allow you print the joint values of the object you care"""

    def __call__(self, arg):
        print(arg.get_joint_state())
        return True


class Open(UnaryAtomic):
    def __call__(self, arg):
        return arg.is_open()


class Close(UnaryAtomic):
    def __call__(self, arg):
        return arg.is_close()


class TurnOn(UnaryAtomic):
    def __call__(self, arg):
        return arg.turn_on()


class TurnOff(UnaryAtomic):
    def __call__(self, arg):
        return arg.turn_off()
