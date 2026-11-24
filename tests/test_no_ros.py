"""Guard the architecture: the core library must never depend on ROS."""

from pathlib import Path

CORE = Path(__file__).resolve().parents[1] / "src" / "marsscout"
FORBIDDEN = ("rclpy", "rospy", "ament", "gz.", "gazebo")


def test_core_has_no_ros_imports() -> None:
    offenders = []
    for py in CORE.rglob("*.py"):
        for line in py.read_text(encoding="utf-8").splitlines():
            s = line.strip()
            if s.startswith(("import ", "from ")) and any(f in s for f in FORBIDDEN):
                offenders.append(f"{py.name}: {s}")
    assert not offenders, offenders
