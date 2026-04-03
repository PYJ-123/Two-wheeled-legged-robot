from pathlib import Path
import mujoco


def default_mjcf_path() -> Path:
    root = Path(__file__).resolve().parent.parent
    return root / "robot_model_sample" / "twowheeled_robot_sample_closedloop.mjcf"


def load_model(mjcf_path: Path | None = None) -> tuple[mujoco.MjModel, mujoco.MjData]:
    path = mjcf_path or default_mjcf_path()
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    return model, data
