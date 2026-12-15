"""仅用 MuJoCo 重放新旧交还目标，测量相同持握初态下的自由球滑移。"""
from bisect import bisect_right
import copy
import json
import math
import sys
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np


def smooth(u):
    u = max(0., min(u, 1.))
    return u**3 * (10. - 15. * u + 6. * u**2)


def compare(scene, radius_mm, automatic, manual, samples):
    # 将原场景球移到世界节点并赋予 6 个自由度，保留接触与摩擦参数。
    tree = ET.parse(scene)
    world = tree.find("worldbody")
    palm = world.find(".//body[@name='right_hand_C_MC']")
    ball = palm.find("body[@name='teleop_locked_object']")
    palm.remove(ball)
    ball.set("name", "free_ball")
    ball.insert(0, ET.Element("freejoint"))
    geom = ball.find("geom")
    geom.set("name", "ball_surface")
    geom.set("size", str(radius_mm / 1000))
    geom.set("mass", "0.060")
    world.append(ball)
    model = mj.MjModel.from_xml_string(ET.tostring(tree.getroot(), encoding="unicode"))
    if (model.nq != 29 or model.nv != 28 or model.neq or
            model.jnt_type[-1] != mj.mjtJoint.mjJNT_FREE or
            not np.array_equal(model.actuator_trnid[:, 0], np.arange(22))):
        raise ValueError("需要原始 22 轴顺序且球仅以自由关节连接世界")

    hand = model.body("right_hand_C_MC").id
    body = model.body("free_ball").id
    surface = model.geom("ball_surface").id
    dt = model.opt.timestep
    start = mj.MjData(model)
    start.qpos[:22] = automatic
    mj.mj_kinematics(model, start)
    # 掌面局部 +X，指尖 +Z。球从掌心上方落下，合拢 0.6 s，再让掌心向指尖倾斜 25°。
    offset = np.array([26. + radius_mm, 0., 67.]) / 1000
    start.qpos[22:25] = start.xpos[hand] + start.xmat[hand].reshape(3, 3) @ offset
    # 三指和四指握持达到静止所需的时间不同。倾斜结束后要求连续 100 ms
    # 满足相同的速度阈值，最早 1.8 秒开始对照，超过 3 秒仍不稳定则失败。
    stable_steps = 0
    for k in range(round(3. / dt)):
        t = k * dt
        angle = math.radians(25.) * smooth((t - .8) / .4)
        model.opt.gravity[:] = [-9.81 * math.cos(angle), 0., 9.81 * math.sin(angle)]
        start.ctrl[:] = automatic + (manual - automatic) * smooth(t / .6)
        mj.mj_step(model, start)
        stable_steps = stable_steps + 1 if np.linalg.norm(start.qvel[22:25]) <= .02 else 0
        if start.time >= 1.8 and stable_steps * dt >= .1:
            break
    else:
        raise ValueError(f"交还前 {radius_mm} mm 自由球未稳定，无法进行同初态对比")
    mj.mj_forward(model, start)

    def relative(data):
        return data.xmat[hand].reshape(3, 3).T @ (data.xpos[body] - data.xpos[hand])

    anchor = relative(start)
    stamps, targets = zip(*samples)

    def replay(legacy):
        data = copy.copy(start)
        distances, counts = [], []
        palm_supported = True
        last_contact = 0.
        for k in range(round(1. / dt) + 1):
            t = k * dt
            if legacy:
                # 原流程在 50 Hz 下等待两帧逆解，再以 500 ms 五次曲线退回原目标。
                tick = math.floor(t * 50 + 1e-9) / 50
                data.ctrl[:] = manual + (automatic - manual) * smooth((tick - .04) / .5)
            else:
                data.ctrl[:] = targets[bisect_right(stamps, round(t * 1e9)) - 1]
            mj.mj_forward(model, data)
            contacts = {int(g) for c in data.contact if c.efc_address >= 0 and surface in c.geom
                        for g in c.geom if g != surface}
            if contacts:
                last_contact = t
            palm_supported &= any(model.geom_bodyid[g] == hand for g in contacts)
            distances.append(float(np.linalg.norm(relative(data) - anchor) * 1000))
            counts.append(len(contacts))
            mj.mj_step(model, data)
        return dict(peak_mm=max(distances), final_mm=distances[-1], min_surfaces=min(counts),
                    palm_supported=palm_supported, no_contact_ms=(1. - last_contact) * 1000)

    return replay(False), replay(True)


if __name__ == "__main__":
    payload = json.load(sys.stdin)
    results = {radius: compare(sys.argv[1], radius, np.array(payload["automatic"]),
                               np.array(payload["manual"]), payload["samples"])
               for radius in (32, 38)}
    print(json.dumps(results, allow_nan=False))
