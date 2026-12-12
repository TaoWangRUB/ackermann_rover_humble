"""Shared fixtures: the repository's course files and the package's scenario files."""

import os
import textwrap

import pytest

HERE = os.path.dirname(os.path.realpath(__file__))
PACKAGE = os.path.dirname(HERE)
REPO = os.path.dirname(os.path.dirname(PACKAGE))
COURSE_DIR = os.path.join(REPO, 'src', 'course_map', 'config', 'courses')
SCENARIO_DIR = os.path.join(PACKAGE, 'scenarios')


@pytest.fixture
def course_dir():
    return COURSE_DIR


@pytest.fixture
def write_scenario(tmp_path):
    """Write a scenario file (YAML text) as <name>.yaml and return its path."""
    def write(text: str, name: str = 'test_scenario') -> str:
        p = tmp_path / f'{name}.yaml'
        p.write_text(textwrap.dedent(text))
        return str(p)
    return write
