from pathlib import Path
import mujoco as mj
import numpy as np
from mjlab.entity import Entity, EntityCfg, EntityArticulationInfoCfg
from mjlab.actuator import BuiltinPositionActuatorCfg
ROOT = Path(__file__).resolve().parents[2]
XML_PATH = ROOT / 'assets' / 'unitree_go2' / 'go2.xml'

def get_spec():
    spec = mj.MjSpec.from_file(str(XML_PATH))
    for motor in list(spec.actuators):
        spec.delete(motor)
    for name, kind in (('imu_ang_vel', mj.mjtSensor.mjSENS_GYRO), ('imu_lin_vel', mj.mjtSensor.mjSENS_VELOCIMETER), ('imu_lin_acc', mj.mjtSensor.mjSENS_ACCELEROMETER)):
        spec.add_sensor(name=name, type=kind, objtype=mj.mjtObj.mjOBJ_SITE, objname='imu')
    spec.add_sensor(name='root_angmom', type=mj.mjtSensor.mjSENS_SUBTREEANGMOM, objtype=mj.mjtObj.mjOBJ_BODY, objname='base')
    for joint in spec.joints:
        if joint.type == mj.mjtJoint.mjJNT_HINGE:
            joint.damping[:] = 0.0
            joint.frictionloss = 0.0
    for key in list(spec.keys):
        spec.delete(key)
    return spec

def get_go2_cfg():
    hip_thigh = BuiltinPositionActuatorCfg(target_names_expr=('.*_(hip|thigh)_joint',), stiffness=20.0, damping=1.0, effort_limit=23.5, armature=0.01)
    calf = BuiltinPositionActuatorCfg(target_names_expr=('.*_calf_joint',), stiffness=40.0, damping=2.0, effort_limit=45.0, armature=0.02)
    init_state = EntityCfg.InitialStateCfg(pos=(0.0, 0.0, 0.32), joint_pos={'.*L_hip_joint': -0.1, '.*R_hip_joint': 0.1, '.*_thigh_joint': 0.9, '.*_calf_joint': -1.8}, joint_vel={'.*': 0.0})
    articulation = EntityArticulationInfoCfg(actuators=(hip_thigh, calf), soft_joint_pos_limit_factor=0.9)
    return EntityCfg(spec_fn=get_spec, sort_actuators=True, init_state=init_state, articulation=articulation)
if __name__ == '__main__':
    cfg = get_go2_cfg()
    robot = Entity(cfg)
    robot.spec.worldbody.add_geom(type=mj.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.1])
    model = robot.compile()
    data = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, data, 0)
    print('========== Go2 配置检查 ==========')
    print('关节数量:', model.njnt)
    print('驱动器数量:', model.nu)
    print('传感器数量:', model.nsensor)
    print('\n初始关节角度:')
    print(data.qpos[7:])
    print('\nKp:')
    print(model.actuator_gainprm[:, 0])
    print('\nKd:')
    print(-model.actuator_biasprm[:, 2])
    print('\n关节被动阻尼:')
    print(model.dof_damping[6:])
    print('\nArmature:')
    print(model.dof_armature[6:])
    print('\n初始控制目标:')
    print(data.ctrl)
    print('\n========== 站立测试 ==========')
    dt = model.opt.timestep
    for step in range(round(3.0 / dt)):
        mj.mj_step(model, data)
        if (step + 1) % round(0.5 / dt) == 0:
            print(f'时间={data.time:.2f}s', f'高度={data.qpos[2]:.4f}m', f'接触数量={data.ncon}')
    print('\n最终机身位置:')
    print(data.qpos[:3])
    print('\n最终机身速度:')
    print(data.qvel[:6])
