"""
Where a result comes from: the version of the code and of the libraries
that computed it, and the commit of the repository when the package runs
from a clone. A replay stores this next to the scenario, so a run can be
repeated with the same code, and a difference can be traced to a change of
the code rather than of the inputs.
"""

import os
import platform
import subprocess
from functools import lru_cache
from importlib import metadata
from pathlib import Path


def _version(distribution):
    try:
        return metadata.version(distribution)
    except metadata.PackageNotFoundError:
        return None


def _git(*arguments):
    root = Path(__file__).resolve().parents[3]
    try:
        completed = subprocess.run(
            ["git", "-C", str(root), *arguments], capture_output=True, text=True, timeout=10, check=True,
        )
    except (OSError, subprocess.SubprocessError):
        return None
    return completed.stdout.strip()


@lru_cache(maxsize=1)
def provenance():
    """
    Versions of the code that produce a result.

    Returns
    -------
    dict
        package, version, git commit and whether the working tree had
        uncommitted changes (None outside a clone), and the versions of
        Python, NumPy, SciPy, heyoka.py and OSQP, and the platform.

    Author: Giovanni Facchinetti, 2026
    """

    # outside a clone (a Docker image) the commit can be given by the environment
    commit = _git("rev-parse", "HEAD") or os.environ.get("IOS_GIT_COMMIT") or None
    dirty = None
    if commit:
        status = _git("status", "--porcelain", "--untracked-files=no", "--", "src")
        dirty = bool(status) if status is not None else None

    try:
        import heyoka
        heyoka_version = heyoka.__version__
    except ImportError:
        heyoka_version = None

    return {
        "package": "ios-mission-planner",
        "version": _version("ios-mission-planner"),
        "git_commit": commit or None,
        "git_dirty": dirty,
        "python": platform.python_version(),
        "numpy": _version("numpy"),
        "scipy": _version("scipy"),
        "heyoka": heyoka_version,
        "osqp": _version("osqp"),
        "platform": platform.platform(),
    }
