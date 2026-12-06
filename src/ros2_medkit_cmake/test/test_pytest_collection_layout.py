# Copyright 2026 bburda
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

"""A launch test must not sit in the directory of a plain pytest file or above it.

``launch_testing``'s collection hook imports every ``*.test.py`` that pytest
considers. The module name keeps the dot (``foo.test``), so the import fails
with ``ModuleNotFoundError: No module named 'foo'``. pytest reports it against
the directory, and every plain pytest file collected through that directory
fails with it. launch_testing on Humble and in the RoboStack Jazzy build lets
this error through.

pytest 8 and later collect each directory from the rootdir down to the file.
The rootdir is the common ancestor of the working directory and the file. Under
colcon the working directory is ``build/<package>``, so the rootdir is the
workspace root, and a launch test in any directory on the path breaks the file.

The check reads the layout, not ``CMakeLists.txt``: a bad shape fails even when
nothing points pytest at it yet. It knows a plain test only by its ``test_``
prefix. It does not follow ``python_files`` or a directory given to
``ament_add_pytest_test``.
"""

import pathlib

PACKAGE_ROOT = pathlib.Path(__file__).resolve().parent.parent

# Directories that hold no test sources of ours and would only add noise.
PRUNED = {'build', 'install', 'log', '__pycache__', '.git', 'node_modules'}


def find_source_root():
    """Return the directory the packages sit in, and whether it is the workspace.

    In a workspace that is ``src``. Without one - a package unpacked on its own,
    as the build farm does - the fallback is this package and nothing above it.
    Walking the parent instead would sweep whatever else that directory happens
    to hold, which on a packaging worker is other projects and their build
    output, and this check would then fail on a layout that is none of our
    business.
    """
    for candidate in PACKAGE_ROOT.parents:
        if (candidate / 'src' / PACKAGE_ROOT.name / 'package.xml').is_file():
            return candidate / 'src', True
    return PACKAGE_ROOT, False


def collect_by_directory(source_root):
    """Map each directory to its launch tests and its plain pytest files."""
    launch_tests = {}
    plain_tests = {}
    for path in source_root.rglob('*.py'):
        if PRUNED & set(path.parts):
            continue
        parent = path.parent
        if path.name.endswith('.test.py'):
            launch_tests.setdefault(parent, []).append(path.name)
        elif path.name.startswith('test_'):
            plain_tests.setdefault(parent, []).append(path.name)
    return launch_tests, plain_tests


def test_no_launch_test_is_on_the_collection_path_of_a_plain_pytest_file():
    """The layout that breaks pytest collection does not exist in the tree."""
    source_root, _ = find_source_root()
    launch_tests, plain_tests = collect_by_directory(source_root)

    described = []
    for directory in sorted(plain_tests):
        for above in (directory, *directory.parents):
            if above in launch_tests:
                described.append(
                    f'{above.relative_to(source_root)}: '
                    f'launch={sorted(launch_tests[above])} '
                    f'plain in {directory.relative_to(source_root)}='
                    f'{sorted(plain_tests[directory])}'
                )
            if above == source_root:
                break

    assert described == [], (
        'a launch test sits in the directory of a plain pytest file or above it, '
        'so pytest cannot collect the path to that file and it fails with '
        'ModuleNotFoundError before any of its assertions run. Move the '
        'launch test into an integration/ subdirectory. Offending '
        f'directories: {described}'
    )


def test_the_sweep_reaches_packages_other_than_this_one():
    """Guards the instrument: a sweep that finds nothing proves nothing.

    The assertion above passes trivially if the walk resolved to a directory
    holding no tests, and that failure mode looks exactly like success. Asking
    only whether this package's own tests were seen would not catch it: this
    file is itself one of them and sits in the directory the sweep starts from,
    so that answer is yes however badly the root resolved.

    What a correct workspace sweep can show and a broken one cannot is reach
    into OTHER packages. Without a workspace there are none to reach, and the
    honest report is then how far it did get.
    """
    source_root, is_workspace = find_source_root()
    launch_tests, plain_tests = collect_by_directory(source_root)

    packages = {
        directory.relative_to(source_root).parts[0]
        for directory in set(launch_tests) | set(plain_tests)
        if directory != source_root
    }
    others = sorted(packages - {PACKAGE_ROOT.name})

    if not is_workspace:
        assert source_root == PACKAGE_ROOT, (
            f'without a workspace the sweep must stay inside this package, but '
            f"it was rooted at '{source_root}'"
        )
        return

    assert len(others) >= 3, (
        f"the sweep rooted at '{source_root}' reached tests in {len(others)} "
        f'package(s) besides this one, so it is not covering the workspace and '
        f'its verdict says nothing about it; reached: {others}'
    )
