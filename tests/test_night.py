# SPDX-License-Identifier: GPL-3.0-only
"""Exercise the same append, restart, rotate, verify and dump code as the board."""
from pathlib import Path
import shutil
import subprocess
import pytest

ROOT=Path(__file__).resolve().parents[1]
@pytest.fixture(scope='module')
def journal(tmp_path_factory):
    if not shutil.which("g++"):pytest.skip("g++ required")
    exe=tmp_path_factory.mktemp('night')/'nor'
    subprocess.run(['g++','-std=c++14','-Isrc','-Wall','-Wextra','-O2',
                    'tests/mock/night.cpp','-o',str(exe)],cwd=ROOT,check=True)
    return exe

@pytest.mark.parametrize('case',['reset','power','wrap','corrupt','long'])
def test_journal(journal,case):
    subprocess.run([journal,case],check=True,timeout=10)
