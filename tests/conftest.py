"""Keep pytest temporary files isolated from stale Windows account ACLs."""

from __future__ import annotations

import os
from pathlib import Path
import tempfile


_SESSION_TEMP_ROOT = tempfile.mkdtemp(prefix=".pytest-tmp-", dir=Path.cwd())
os.environ["PYTEST_DEBUG_TEMPROOT"] = _SESSION_TEMP_ROOT
