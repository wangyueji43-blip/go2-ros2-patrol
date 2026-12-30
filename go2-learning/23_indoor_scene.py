"""生成室内巡检场景，复用平地策略和 Go2 初始状态。"""
from pathlib import Path
import mujoco as mj
from mjlab.entity import Entity
from go2_locomotion.flat import make_env_cfg


def main():
    cfg = make_env_cfg()
    robot = Entity(cfg.scene.entities["robot"])
    world = robot.spec.worldbody
    world.add_geom(name="floor", type=mj.mjtGeom.mjGEOM_PLANE,
                   size=[0, 0, .1], rgba=[.67, .72, .77, 1])

    # 用平面四个边界定义墙和货架。MuJoCo 的 box size 取半长。
    def box(name, x0, x1, y0, y1, color, height=.85):
        world.add_geom(name=name, type=mj.mjtGeom.mjGEOM_BOX,
                       pos=[(x0+x1)/2, (y0+y1)/2, height/2],
                       size=[(x1-x0)/2, (y1-y0)/2, height/2], rgba=color)

    wall = [.28, .39, .49, 1]
    rack = [.83, .46, .15, 1]
    # 12 m × 8 m，起点 (0,0)，沿 +x 留出直行通道。
    box("west", -2.1, -2, -4, 4, wall)
    box("east", 10, 10.1, -4, 4, wall)
    box("north", -2.1, 10.1, 4, 4.1, wall)
    box("south", -2.1, 10.1, -4.1, -4, wall)
    box("rack_a", 1, 4, 1.1, 1.9, rack)
    box("rack_b", 2, 5.5, -2, -1.1, rack)
    box("divider", 6.7, 6.85, -.9, 2.3, wall)
    box("crate", 8.4, 9.1, -2.7, -1.9, [.19, .56, .49, 1], .6)

    model = robot.compile()
    cfg.sim.mujoco.apply(model)
    path = Path(__file__).parent / "deploy_cpp/go2_indoor.mjb"
    mj.mj_saveModel(model, str(path))
    print(path, model.nq, model.nv, model.nu)


if __name__ == "__main__":
    main()
