# Copyright 2026 Daniel Foth
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Regression tests for the opt-in clang-tidy compilation database."""

import json
from pathlib import Path
import shutil
import subprocess
import sys

import pytest

CMAKE_DIR = Path(__file__).resolve().parent.parent / 'cmake'
SCRIPT = CMAKE_DIR / 'deduplicate_compile_commands.py'


def prepare(source, destination):
    """Run the same script used by CTest."""
    return subprocess.run(
        [sys.executable, str(SCRIPT), str(source), str(destination)],
        capture_output=True, text=True, check=False, timeout=30,
    )


def test_keeps_first_command_and_full_source_path(tmp_path):
    source = tmp_path / 'compile_commands.json'
    destination = tmp_path / 'lint' / 'compile_commands.json'
    first = {
        'file': 'src/example.cpp',
        'directory': str(tmp_path),
        'command': 'c++ -DFIRST -c src/example.cpp',
        'output': 'first.o',
    }
    duplicate = {
        'file': str(tmp_path / 'src' / 'example.cpp'),
        'directory': str(tmp_path / 'build'),
        'command': 'c++ -DSECOND -c src/example.cpp',
    }
    different = {
        'file': 'src/example.cpp',
        'directory': str(tmp_path / 'other'),
        'arguments': ['c++', '-c', 'src/example.cpp'],
    }
    original = json.dumps([first, duplicate, different])
    source.write_text(original)

    result = prepare(source, destination)
    assert result.returncode == 0, result.stderr
    assert json.loads(destination.read_text()) == [first, different]
    assert source.read_text() == original

    # A later build may remove or add files: do not keep a stale lint database.
    source.write_text(json.dumps([different]))
    result = prepare(source, destination)
    assert result.returncode == 0, result.stderr
    assert json.loads(destination.read_text()) == [different]


@pytest.mark.parametrize('content', ['not JSON', '[]', '[{}]'])
def test_invalid_database_fails(tmp_path, content):
    source = tmp_path / 'compile_commands.json'
    destination = tmp_path / 'lint' / 'compile_commands.json'
    source.write_text(content)
    result = prepare(source, destination)
    assert result.returncode != 0
    assert 'cannot prepare compilation database' in result.stderr
    assert not destination.exists()


def test_ctest_prepares_database_before_analysis(tmp_path):
    """Use CMake's actual generated DB and CTest's fixture selection."""
    source = tmp_path / 'src'
    source.mkdir()
    build = tmp_path / 'build'
    (source / 'shared.cpp').write_text('int shared() { return 0; }\n')
    (source / 'other.cpp').write_text('int other() { return 0; }\n')
    # Stand in for ament's registration function, without requiring ROS for
    # this CMake/CTest regression. The command checks the file ament would see.
    (source / 'Findament_cmake_clang_tidy.cmake').write_text(
        'function(ament_clang_tidy database)\n'
        '  add_test(NAME clang_tidy COMMAND "${Python3_EXECUTABLE}"\n'
        '    "${CMAKE_CURRENT_SOURCE_DIR}/probe.py" "${database}" ${ARGN})\n'
        'endfunction()\n'
    )
    (source / 'probe.py').write_text(
        'import json, pathlib, sys\n'
        'database = pathlib.Path(sys.argv[1])\n'
        'assert database.parent.name == "test_medkit"\n'
        'entries = json.loads(database.read_text())\n'
        'assert [pathlib.Path(e["file"]).name for e in entries] == '
        '["shared.cpp", "other.cpp"]\n'
        'assert "-DFIRST" in entries[0]["command"]\n'
        'assert sys.argv[2:] == ["CONFIG_FILE", '
        f'{str(CMAKE_DIR / ".clang-tidy")!r}, '
        '"HEADER_FILTER", "custom", "TIMEOUT", "60", "JOBS", "1"]\n'
    )
    (source / 'CMakeLists.txt').write_text(
        'cmake_minimum_required(VERSION 3.12)\n'
        'project(test_medkit CXX)\n'
        'enable_testing()\n'
        'list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}")\n'
        f'include("{CMAKE_DIR / "ROS2MedkitLinting.cmake"}")\n'
        'add_library(first OBJECT shared.cpp)\n'
        'target_compile_definitions(first PRIVATE FIRST)\n'
        'add_library(second OBJECT shared.cpp other.cpp)\n'
        'target_compile_definitions(second PRIVATE SECOND)\n'
        'ros2_medkit_clang_tidy(HEADER_FILTER custom TIMEOUT 60 JOBS 1)\n'
    )
    cmake = shutil.which('cmake') or 'cmake'
    ctest = shutil.which('ctest') or 'ctest'
    configure = [cmake, '-S', str(source), '-B', str(build), '-G', 'Unix Makefiles']
    subprocess.run(configure + ['-DENABLE_CLANG_TIDY=OFF'], check=True, timeout=60)
    result = subprocess.run(
        [ctest, '--test-dir', str(build), '-N'], capture_output=True, text=True,
        check=True, timeout=30,
    )
    assert 'Total Tests: 0' in result.stdout

    subprocess.run(configure + ['-DENABLE_CLANG_TIDY=ON'], check=True, timeout=60)
    original = (build / 'compile_commands.json').read_bytes()
    assert len(json.loads(original)) == 3
    command = [ctest, '--test-dir', str(build), '-R', '^clang_tidy$', '--output-on-failure']
    result = subprocess.run(command, capture_output=True, text=True, timeout=60)
    assert result.returncode == 0, result.stdout + result.stderr
    assert 'clang_tidy_prepare' in result.stdout
    assert '2/2' in result.stdout
    assert (build / 'compile_commands.json').read_bytes() == original

    # Even a stale deduplicated file cannot hide a missing input database.
    (build / 'compile_commands.json').unlink()
    result = subprocess.run(command, capture_output=True, text=True, timeout=60)
    assert result.returncode != 0
    assert 'Not Run' in result.stdout
