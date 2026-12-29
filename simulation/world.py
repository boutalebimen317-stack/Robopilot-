import pybullet as p
import pybullet_data


def create_world() -> int:
    """Initialize the RoboPilot simulation environment."""

    client_id = p.connect(p.GUI)

    if client_id < 0:
        raise RuntimeError("Failed to connect to PyBullet GUI.")

    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)
    p.setTimeStep(1.0 / 240.0)
    p.setRealTimeSimulation(0)

    p.loadURDF("plane.urdf")

    # Create a fixed obstacle in front of the robot.
    p.createMultiBody(
        baseMass=0,
        baseCollisionShapeIndex=p.createCollisionShape(
            p.GEOM_BOX,
            halfExtents=[0.25, 0.25, 0.25],
        ),
        baseVisualShapeIndex=p.createVisualShape(
            p.GEOM_BOX,
            halfExtents=[0.25, 0.25, 0.25],
            rgbaColor=[1, 0, 0, 1],
        ),
        basePosition=[3, 0, 0.25],
    )

    return client_id