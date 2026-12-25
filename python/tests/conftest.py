"""Builds the module with the library's simulated bench in it, and puts it where tests import it.

Run with `uv run --no-project --with numpy --with pytest pytest python/tests`. Without
`--no-project`, uv builds the package first, which needs maturin.
"""

import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

PACKAGE = Path(__file__).parents[1]
# macOS has to be told that Python's own symbols come from the Python that loads the module. maturin
# does the same for the wheel.
LINK = ["-Clink-args=-undefined dynamic_lookup"] if sys.platform == "darwin" else []


def build() -> Path:
    done = subprocess.run(
        ["cargo", "rustc", "--release", "--locked", "--features", "simulate"]
        + ["--message-format", "json-render-diagnostics", "--", *LINK],
        cwd=PACKAGE,
        env={**os.environ, "PYO3_BUILD_EXTENSION_MODULE": "1"},
        stdout=subprocess.PIPE,
        check=True,
    )
    messages = [json.loads(line) for line in done.stdout.splitlines()]
    [library] = [
        file
        for message in messages
        if message["reason"] == "compiler-artifact"
        and message["target"]["name"] == "escapement_verge_probe_python"
        for file in message["filenames"]
        # Windows adds files for a linker and a debugger.
        if Path(file).suffix in {".so", ".dylib", ".dll"}
    ]
    return Path(library)


@pytest.fixture(scope="session", autouse=True)
def module_path(tmp_path_factory):
    """The directory the module is in, for a test that starts a Python of its own."""
    directory = tmp_path_factory.mktemp("module")
    suffix = ".pyd" if sys.platform == "win32" else ".abi3.so"
    (directory / f"escapement_verge_probe{suffix}").write_bytes(build().read_bytes())
    sys.path.insert(0, str(directory))
    import escapement_verge_probe

    # A build without the bench would reach for USB.
    assert hasattr(escapement_verge_probe, "SimulatedBench")
    return directory


@pytest.fixture
def verge(module_path):
    import escapement_verge_probe

    return escapement_verge_probe


@pytest.fixture
def pro(verge):
    """An MCU-Link Pro that runs as fast as the computer can, its supply off."""
    return verge.SimulatedBench("ours-pro")
