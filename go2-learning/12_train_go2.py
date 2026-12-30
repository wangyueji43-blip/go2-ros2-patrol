import sys
from mjlab.scripts.train import main
from mjlab.tasks.registry import register_mjlab_task
from mjlab.tasks.velocity.config.go1.rl_cfg import unitree_go1_ppo_runner_cfg
from mjlab.tasks.velocity.rl import VelocityOnPolicyRunner
from go2_locomotion.flat import make_env_cfg
if __name__ == '__main__':
    agent = unitree_go1_ppo_runner_cfg()
    agent.experiment_name = 'go2_flat'
    agent.max_iterations = 2
    agent.logger = 'tensorboard'
    agent.upload_model = False
    task = 'Local-Go2-Flat'
    train_env = make_env_cfg()
    train_env.scene.num_envs = 64
    register_mjlab_task(task_id=task, env_cfg=train_env, play_env_cfg=make_env_cfg(play=True), rl_cfg=agent, runner_cls=VelocityOnPolicyRunner)
    sys.argv.insert(1, task)
    main()
