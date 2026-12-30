import mujoco as mj
import torch
from mjlab.managers.observation_manager import ObservationTermCfg
from mjlab.tasks.velocity.config.go1.env_cfgs import unitree_go1_flat_env_cfg
from .go2 import get_go2_cfg, get_spec

def warp_spec():
    spec = get_spec()
    defaults = mj.MjOption()
    spec.option.cone = defaults.cone
    spec.option.impratio = defaults.impratio
    for geom in spec.geoms:
        geom.margin = 0.0
        if geom.name in ('FL', 'FR', 'RL', 'RR'):
            leg = geom.name
            geom.name = f'{leg}_foot_collision'
            geom.parent.add_site(name=leg, pos=geom.pos, size=[0.005, 0, 0])
    return spec

def gait_phase(env):
    t = env.episode_length_buf * env.step_dt
    angle = 2 * torch.pi * (t % 0.6 / 0.6)
    phase = torch.stack((angle.sin(), angle.cos()), dim=1)
    cmd = env.command_manager.get_command('twist')
    moving = cmd[:, :2].norm(dim=1) + cmd[:, 2].abs() > 0.1
    return phase * moving[:, None]

def make_env_cfg(play=False):
    cfg = unitree_go1_flat_env_cfg(play=play)
    cfg.sim.mujoco.cone = 'elliptic'
    cfg.sim.mujoco.impratio = 10
    robot = get_go2_cfg()
    robot.spec_fn = warp_spec
    cfg.scene.entities = {'robot': robot}
    cfg.viewer.body_name = 'base'
    cfg.events['base_com'].params['asset_cfg'].body_names = ('base',)
    for key in ('upright', 'body_ang_vel'):
        cfg.rewards[key].params['asset_cfg'].body_names = ('base',)
    cfg.actions['joint_pos'].scale = 0.25
    cfg.curriculum = {}
    cmd = cfg.commands['twist']
    cmd.heading_command = False
    cmd.rel_heading_envs = 0.0
    cmd.ranges.heading = None
    cmd.ranges.lin_vel_x = (-0.5, 1.0)
    cmd.ranges.lin_vel_y = (-0.5, 0.5)
    cmd.ranges.ang_vel_z = (-1.0, 1.0)
    for name, group in cfg.observations.items():
        terms = group.terms
        terms['phase'] = ObservationTermCfg(func=gait_phase)
        order = ['base_ang_vel', 'projected_gravity', 'command', 'phase', 'joint_pos', 'joint_vel', 'actions']
        if name == 'critic':
            order = ['base_lin_vel', *order, 'foot_height', 'foot_air_time', 'foot_contact', 'foot_contact_forces']
        group.terms = {key: terms[key] for key in order}
    return cfg
