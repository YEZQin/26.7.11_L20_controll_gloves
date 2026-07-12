"""Keep pytest temporary files isolated from stale Windows account ACLs."""

from __future__ import annotations

import os
from pathlib import Path
import tempfile


_SESSION_TEMP_ROOT = tempfile.mkdtemp(prefix=".pytest-tmp-", dir=Path.cwd())
os.environ["PYTEST_DEBUG_TEMPROOT"] = _SESSION_TEMP_ROOT

# On Windows, MuJoCo's DLL must load before Qt's OpenGL DLLs. Production does
# this through runtime lazy imports; pytest imports every test module up front.
import mujoco  # noqa: E402,F401
