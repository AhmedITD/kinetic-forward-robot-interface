import time
from dataclasses import dataclass


@dataclass
class PandaConfig:
    time_step: float = 1.0 / 240.0
    position_gain: float = 0.2
    velocity_gain: float = 1.0
    max_force: float = 120.0


class PandaSimulation:
    """
    Franka Panda simulation backed by PyBullet.

    Exposes a minimal API:
    - connect()
    - set_arm_joint_positions(q7)
    - set_gripper(opening_width_m)
    - step()
    - disconnect()
    """

    def __init__(self, gui: bool = True, config: PandaConfig | None = None):
        self.gui = gui
        self.config = config or PandaConfig()
        self._p = None
        self._client_id = None
        self._robot_id = None
        self._arm_joint_indices: list[int] = []
        self._gripper_joint_indices: list[int] = []

    def connect(self):
        try:
            import pybullet as p
            import pybullet_data
        except Exception as e:  # noqa: BLE001
            raise RuntimeError(
                "PyBullet is required for Panda simulation. Install it with: pip install pybullet"
            ) from e

        self._p = p
        self._client_id = p.connect(p.GUI if self.gui else p.DIRECT)
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.resetSimulation()
        p.setGravity(0, 0, -9.81)
        p.setTimeStep(self.config.time_step)

        p.loadURDF("plane.urdf")
        # PyBullet data includes this Panda URDF
        self._robot_id = p.loadURDF(
            "franka_panda/panda.urdf",
            basePosition=[0, 0, 0],
            useFixedBase=True,
        )

        self._arm_joint_indices = []
        self._gripper_joint_indices = []
        for ji in range(p.getNumJoints(self._robot_id)):
            info = p.getJointInfo(self._robot_id, ji)
            name = info[1].decode("utf-8")
            joint_type = info[2]
            if joint_type == p.JOINT_REVOLUTE and name.startswith("panda_joint"):
                self._arm_joint_indices.append(ji)
            if joint_type == p.JOINT_PRISMATIC and name in ("panda_finger_joint1", "panda_finger_joint2"):
                self._gripper_joint_indices.append(ji)

        # Ensure stable ordering panda_joint1..7
        self._arm_joint_indices = self._arm_joint_indices[:7]

        # Start from a reasonable "home" posture.
        home = [0.0, -0.3, 0.0, -2.2, 0.0, 2.0, 0.8]
        self.set_arm_joint_positions(home)
        self.set_gripper(0.08)
        for _ in range(60):
            self.step()

    def set_arm_joint_positions(self, q7: list[float] | tuple[float, ...]):
        if self._p is None or self._robot_id is None:
            return
        if len(q7) != 7:
            raise ValueError("Expected 7 joint angles for Panda arm.")
        for idx, q in zip(self._arm_joint_indices, q7):
            self._p.setJointMotorControl2(
                bodyUniqueId=self._robot_id,
                jointIndex=idx,
                controlMode=self._p.POSITION_CONTROL,
                targetPosition=float(q),
                positionGain=self.config.position_gain,
                velocityGain=self.config.velocity_gain,
                force=self.config.max_force,
            )

    def set_gripper(self, opening_width_m: float):
        """Set gripper opening width (meters). 0.0 closed, ~0.08 open."""
        if self._p is None or self._robot_id is None or not self._gripper_joint_indices:
            return
        width = float(max(0.0, min(0.08, opening_width_m)))
        target = width / 2.0
        for idx in self._gripper_joint_indices:
            self._p.setJointMotorControl2(
                bodyUniqueId=self._robot_id,
                jointIndex=idx,
                controlMode=self._p.POSITION_CONTROL,
                targetPosition=target,
                force=40.0,
            )

    def step(self):
        if self._p is None:
            return
        self._p.stepSimulation()
        if self.gui:
            time.sleep(self.config.time_step)

    def disconnect(self):
        if self._p is not None and self._client_id is not None:
            self._p.disconnect(self._client_id)
        self._p = None
        self._client_id = None
        self._robot_id = None
