"""Reuse Yertle native clock and read joint position/velocity through Isaac Lab GPU tensors."""
from trio_ros_ipc import ROBOTS, DOMAIN, Commands, bind, drain, send, isolated
import time

def enable(app):
    isolated()
    from isaacsim.core.utils.extensions import enable_extension
    import os
    import omni.kit.app
    print("STEP03_BRIDGE_START",os.environ.get("ROS_DISTRO"),os.environ.get("RMW_IMPLEMENTATION"),flush=True)
    enable_extension("isaacsim.ros2.bridge")
    app.update()
    manager=omni.kit.app.get_app().get_extension_manager()
    if not manager.is_extension_enabled("isaacsim.ros2.bridge"):
        raise RuntimeError("ROS2 Bridge extension did not enable; inspect native loader messages")
    from isaacsim.ros2.bridge import _ros2_bridge
    interface=_ros2_bridge.acquire_ros2_bridge_interface()
    if not interface.get_startup_status():
        raise RuntimeError("ROS2 Bridge backend startup failed; inspect ROS_DISTRO and bundled library loader")
    print("STEP03_BRIDGE_BACKEND_READY",flush=True)

def graph():
    # Same node types and tick/time connections as isaac_lab/ros2_bridge.py.
    # Deliberately omit its ArticulationController and JointState subscriber:
    # OperatorGait is the sole owner of joint targets.
    import omni.graph.core as og
    nodes=[("OnTick","omni.graph.action.OnPlaybackTick"),
           ("ReadSimTime","isaacsim.core.nodes.IsaacReadSimulationTime"),
           ("Context","isaacsim.ros2.bridge.ROS2Context"),
           ("PublishClock","isaacsim.ros2.bridge.ROS2PublishClock")]
    links=[("OnTick.outputs:tick","PublishClock.inputs:execIn"),
           ("ReadSimTime.outputs:simulationTime","PublishClock.inputs:timeStamp"),
           ("Context.outputs:context","PublishClock.inputs:context")]
    vals=[("Context.inputs:useDomainIDEnvVar",True),("Context.inputs:domain_id",int(DOMAIN)),
          ("PublishClock.inputs:topicName","/clock")]
    # Isaac Sim 5.1 ROS2PublishJointState requests projected joint forces
    # through a CPU tensor even with GPU PhysX (IsaacSim issue #237).
    # Keep the native clock; use the same live articulation tensors already
    # consumed by the proven walking controller for joint telemetry.
    og.Controller.edit({"graph_path":"/TrioROSGraph","evaluator_name":"execution"},
        {og.Controller.Keys.CREATE_NODES:nodes,og.Controller.Keys.CONNECT:links,
         og.Controller.Keys.SET_VALUES:vals})
    print("STEP03_NATIVE_GRAPH_CREATED: /clock; joint_states via GPU tensor IPC",flush=True)

class SimIPC:
    def __init__(self,directory):
        isolated()
        self.directory=directory
        self.socket=bind(directory,"sim.sock")
        self.commands=Commands()
        self.state=self.commands.snapshot(time.monotonic())
        self.sent=0
    def tick(self,enabled=True):
        for d in drain(self.socket):
            self.commands.accept(d.get("robot"),d.get("values"),d.get("stamp"),time.monotonic())
        self.state=self.commands.snapshot(time.monotonic())
        return {n:v["command"] if enabled else [0.,0.,0.] for n,v in self.state.items()}
    def telemetry(self,robots,controllers,requests,sim_time):
        from isaaclab.utils.math import quat_apply_inverse
        packet={"kind":"state","sim_time":sim_time,"robots":{}}
        for n,r in robots.items():
            state=r.data.root_link_state_w
            quat=state[:,3:7]
            lin=quat_apply_inverse(quat,state[:,7:10])[0].tolist()
            ang=quat_apply_inverse(quat,state[:,10:13])[0].tolist()
            packet["robots"][n]={"position":state[0,:3].tolist(),"quat_wxyz":quat[0].tolist(),
                "linear_body":lin,"angular_body":ang,"request":requests[n],
                "joint_names":list(r.joint_names),"joint_position":r.data.joint_pos[0].tolist(),
                "joint_velocity":r.data.joint_vel[0].tolist(),
                "motion":controllers[n].motion.copy(),**self.state[n]}
        if send(self.socket,self.directory,"ros.sock",packet): self.sent+=1
    def close(self):
        self.socket.close()
