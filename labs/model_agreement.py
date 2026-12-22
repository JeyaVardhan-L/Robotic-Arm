"""Do the URDF and the MJCF describe the same robot?

Pinocchio reads the URDF and MuJoCo reads the MJCF, then both are posed at the
same random joint values. Writes results/model_agreement.json.
"""

import mujoco
import numpy as np
import pinocchio as pin

from labs.common import provenance, write_result
from robot.generate import OUT
from robot.spec import ARM_JOINTS

CONFIGURATIONS = 1000
SEED = 0
JOINT_NAMES = [f"{name}_joint" for name in (*ARM_JOINTS, "finger_left", "finger_right")]


def compare(configurations: int = CONFIGURATIONS, seed: int = SEED) -> dict[str, float]:
    urdf = pin.buildModelFromUrdf(str(OUT / "arm.urdf"))
    mjcf = mujoco.MjModel.from_xml_path(str(OUT / "arm.xml"))
    data, mj = urdf.createData(), mujoco.MjData(mjcf)
    rng = np.random.default_rng(seed)
    lower, upper = mjcf.jnt_range[:, 0], mjcf.jnt_range[:, 1]
    tcp_frame, tcp_site = urdf.getFrameId("tcp"), mjcf.site("tcp").id
    worst = {"tool_position_m": 0.0, "tool_rotation": 0.0, "joint_axis": 0.0, "joint_origin_m": 0.0}

    def record(key: str, a: np.ndarray, b: np.ndarray) -> None:
        worst[key] = max(worst[key], float(np.abs(a - b).max()))

    for _ in range(configurations):
        q = rng.uniform(lower, upper)
        q_pin = pin.neutral(urdf)
        for name, value in zip(JOINT_NAMES, q, strict=True):
            mj.joint(name).qpos = value
            q_pin[urdf.joints[urdf.getJointId(name)].idx_q] = value
        mujoco.mj_forward(mjcf, mj)
        pin.framesForwardKinematics(urdf, data, q_pin)

        record("tool_position_m", data.oMf[tcp_frame].translation, mj.site_xpos[tcp_site])
        record("tool_rotation", data.oMf[tcp_frame].rotation.ravel(), mj.site_xmat[tcp_site])
        for name in JOINT_NAMES[: len(ARM_JOINTS)]:
            joint = urdf.getJointId(name)
            local = np.array(mjcf.joint(name).axis)
            body = int(mjcf.joint(name).bodyid[0])
            axis = mj.xmat[body].reshape(3, 3) @ local
            record("joint_axis", data.oMi[joint].rotation @ local, axis)
            record("joint_origin_m", data.oMi[joint].translation, mj.xpos[body])

    urdf_mass = float(sum(inertia.mass for inertia in urdf.inertias))
    worst["total_mass_kg"] = abs(urdf_mass - float(mjcf.body_mass.sum()))
    return worst


def main() -> None:
    worst = compare()
    write_result(
        "model_agreement",
        {
            **provenance("calculated", SEED, ("mujoco", "pin", "numpy")),
            "configurations": CONFIGURATIONS,
            "max_tool_position_error_m": worst["tool_position_m"],
            "max_errors": worst,
        },
    )
    print(worst)


if __name__ == "__main__":
    main()
