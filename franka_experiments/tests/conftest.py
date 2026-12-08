"""FR3 model for the kinematics tests: an explicit file, the vendored franka_ros2 test URDF, or xacro."""
import os
import shutil
import subprocess
import tempfile

import pytest

_VENDORED = os.path.join(os.path.dirname(__file__), "..", "..", "external", "franka_ros2", "franka_hardware", "test", "fr3.urdf")


def _from_xacro():
    """Generate fr3.urdf from franka_description (ROS 2 environment) when the vendored file is not there."""
    if shutil.which("xacro") is None or shutil.which("ros2") is None:
        return None
    try:
        prefix = subprocess.run(["ros2", "pkg", "prefix", "franka_description"], capture_output=True, text=True,
                                check=True, timeout=30).stdout.strip()
        xacro = os.path.join(prefix, "share", "franka_description", "robots", "fr3", "fr3.urdf.xacro")
        out = os.path.join(tempfile.mkdtemp(), "fr3.urdf")
        with open(out, "w") as f:
            subprocess.run(["xacro", xacro, "hand:=false"], stdout=f, check=True, timeout=60)
        return out
    except (subprocess.SubprocessError, OSError):
        return None


@pytest.fixture(scope="session")
def fr3_urdf():
    for path in (os.environ.get("FR3_TEST_URDF"), _VENDORED):
        if path and os.path.isfile(path):
            return path
    path = _from_xacro()
    if path is None:
        pytest.skip("FR3 URDF not found: import deps.repos (external/franka_ros2) or source a workspace with "
                    "franka_description, or set FR3_TEST_URDF")
    return path
