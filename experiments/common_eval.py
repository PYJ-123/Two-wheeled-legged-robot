from pathlib import Path


def ensure_output_dirs(root: Path) -> None:
    (root / "outputs" / "logs").mkdir(parents=True, exist_ok=True)
    (root / "outputs" / "plots").mkdir(parents=True, exist_ok=True)
    (root / "outputs" / "rollouts").mkdir(parents=True, exist_ok=True)
