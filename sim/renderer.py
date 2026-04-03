import mujoco
import mujoco.viewer


def run_passive_viewer(model, data) -> None:
    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            mujoco.mj_forward(model, data)
            viewer.sync()
