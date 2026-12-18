"""Forward-only PPO refinement candidate; original Yertle config stays unchanged."""
from isaaclab.actuators import ImplicitActuatorCfg

def apply_forward_v1(cfg):
    # Shared by training and replay, not an inference-only physics change.
    cfg.scene.robot.actuators["legs"]=ImplicitActuatorCfg(
        joint_names_expr=[".*_shoulder",".*_thigh",".*_shin"],
        effort_limit_sim=3.0,velocity_limit_sim=10.0,stiffness=25.0,damping=0.5)
    props=cfg.scene.robot.spawn.articulation_props
    props.solver_position_iteration_count=8
    props.solver_velocity_iteration_count=2
    cfg.sim.physx.enable_external_forces_every_iteration=True
    cmd=cfg.commands.base_velocity
    cmd.heading_command=False
    cmd.rel_heading_envs=0.
    cmd.rel_standing_envs=0.
    cmd.debug_vis=False
    cmd.ranges.lin_vel_x=(.15,.30)
    cmd.ranges.lin_vel_y=(0.,0.)
    cmd.ranges.ang_vel_z=(0.,0.)
    cmd.resampling_time_range=(5.,10.)
    cfg.events.reset_base.params["pose_range"]={"x":(0.,0.),"y":(0.,0.),"yaw":(0.,0.)}
    cfg.events.reset_robot_joints.params["position_range"]=(.95,1.05)
    cfg.events.add_base_mass=None
    cfg.events.physics_material=None
    cfg.events.base_external_force_torque=None
    cfg.events.push_robot=None
    cfg.observations.policy.enable_corruption=False
    # Narrow tracking tolerance at the speed of a small quadruped.
    cfg.rewards.track_lin_vel_xy_exp.weight=3.
    cfg.rewards.track_lin_vel_xy_exp.params["std"]=.12
    cfg.rewards.action_rate_l2.weight=-.025
    cfg.rewards.dof_acc_l2.weight=-5e-7
    cfg.rewards.feet_air_time.weight=.5
    cfg.rewards.feet_air_time.params["threshold"]=.15
    # Existing observations, action dimensions, scale and network unchanged.
    return cfg
