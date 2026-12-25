"""The stub is written by hand, so this holds it to the module: the same names, arguments,
defaults and docstrings."""

import ast
import inspect
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

PACKAGE = Path(__file__).parents[1]
STUB = ast.parse((PACKAGE / "escapement_verge_probe.pyi").read_text())
# In the module but nobody's to use: the bench of a test build, and the iterator `chunks` returns.
UNLISTED = {"SimulatedBench", "Chunks"}
# Python fills in an operator's signature and docstring itself.
OPERATORS = {"__enter__", "__exit__", "__len__"}


def described(body):
    """Each public name in a stub's body, with what the stub says of it."""
    for node in body:
        if isinstance(node, ast.ClassDef):
            yield node.name, (ast.get_docstring(node), dict(described(node.body)))
        elif isinstance(node, ast.FunctionDef):
            doc = ast.get_docstring(node)
            if node.name in OPERATORS:
                yield node.name, None
            elif node.decorator_list:
                yield node.name, doc
            else:
                arguments = node.args.posonlyargs + node.args.args + node.args.kwonlyargs
                defaults = node.args.defaults + node.args.kw_defaults
                yield (
                    node.name,
                    (
                        doc,
                        [argument.arg for argument in arguments],
                        [ast.literal_eval(default) for default in defaults if default],
                    ),
                )


def actual(owner):
    """The same of the module, or of a class in it."""
    for name, value in vars(owner).items():
        if name in OPERATORS:
            yield name, None
        elif name.startswith("_") or name in UNLISTED:
            continue
        elif inspect.isclass(value):
            yield name, (inspect.getdoc(value), dict(actual(value)))
        elif inspect.isgetsetdescriptor(value) or inspect.ismemberdescriptor(value):
            yield name, inspect.getdoc(value)
        else:
            parameters = inspect.signature(value).parameters.values()
            yield (
                name,
                (
                    inspect.getdoc(value),
                    [parameter.name for parameter in parameters],
                    [p.default for p in parameters if p.default is not p.empty],
                ),
            )


def test_the_stub_says_what_the_module_does(verge):
    assert dict(described(STUB.body)) == dict(actual(verge))
    assert ast.get_docstring(STUB) == inspect.getdoc(verge)


@pytest.mark.skipif(not shutil.which("ty"), reason="needs the ty type checker")
def test_the_examples_fit_the_stub():
    packages = Path(np.__file__).parents[1]
    done = subprocess.run(
        # The Python these packages are for, rather than the oldest pyproject.toml allows.
        ["ty", "check", str(PACKAGE / "examples")]
        + ["--python-version", f"{sys.version_info.major}.{sys.version_info.minor}"]
        + ["--extra-search-path", str(PACKAGE), "--extra-search-path", str(packages)],
        capture_output=True,
        text=True,
        check=False,
    )
    assert done.returncode == 0, done.stdout
