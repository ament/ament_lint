# Copyright 2025 Open Source Robotics Foundation, Inc.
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

import json
from pathlib import Path

from ament_clang_tidy.main import is_unittest_source
from ament_clang_tidy.main import main
from ament_clang_tidy.main import relative_path
from ament_lint.test_helpers import TempFileWriter


def test_is_unittest_source():
    package = 'ament_clang_tidy'
    assert is_unittest_source(
        package, r'C:\workspace\src\ament_clang_tidy\test\test_execution.cpp')
    assert is_unittest_source(
        package, '/workspace/src/ament_clang_tidy/test/test_execution.cpp')
    assert not is_unittest_source(
        package, r'C:\workspace\src\ament_clang_tidy\src\main.cpp')


def test_relative_path(monkeypatch):
    assert relative_path(str(Path.cwd() / 'src' / 'main.cpp')) == str(Path('src') / 'main.cpp')

    def raise_value_error(path):
        raise ValueError("path is on mount 'C:', start on mount 'W:'")

    # on Windows, relpath() raises if the path is on a different drive
    monkeypatch.setattr('os.path.relpath', raise_value_error)
    assert relative_path(r'C:\workspace\src\main.cpp') == r'C:\workspace\src\main.cpp'


def test_clang_tidy_execution():
    """Test that clang tidy can be executed on a simple C++ file, via ament_clang_tidy."""
    with TempFileWriter('int main() { return 0; }', 'test.cpp') as temp_file_path:
        temp_dir = Path(temp_file_path).parent

        # Create compile_commands.json
        compile_commands = [
            {
                'directory': str(temp_dir),
                'command': 'c++ -c test.cpp',
                'file': str(temp_file_path),
            }
        ]
        compile_commands_json = json.dumps(compile_commands)
        with TempFileWriter(
            compile_commands_json, 'compile_commands.json'
        ) as compile_commands_path:
            rc = main(argv=['ament_clang_tidy', str(compile_commands_path)])
            assert rc == 0, 'Clang tidy found issues'


def test_clang_tidy_extra_arg():
    """Test that --extra-arg is forwarded to the compiler command line."""
    source = (
        '#ifndef EXTRA_ARG_DEFINE\n'
        '#error "missing define"\n'
        '#endif\n'
        'int main() { return 0; }'
    )
    with TempFileWriter(source, 'test.cpp') as temp_file_path:
        temp_dir = Path(temp_file_path).parent

        compile_commands = [
            {
                'directory': str(temp_dir),
                'command': 'c++ -c %s' % temp_file_path,
                'file': str(temp_file_path),
            }
        ]
        with TempFileWriter(
            json.dumps(compile_commands), 'compile_commands.json'
        ) as compile_commands_path:
            rc = main(argv=[str(compile_commands_path)])
            assert rc == 1, 'Expected an error without the extra argument'

            rc = main(argv=[str(compile_commands_path), '--extra-arg=-DEXTRA_ARG_DEFINE'])
            assert rc == 0, 'Clang tidy found issues'


def test_clang_tidy_relative_path():
    """Test that issues reported with a relative path are not missed."""
    with TempFileWriter('#error "always fails"', 'test.cpp') as temp_file_path:
        temp_dir = Path(temp_file_path).parent

        compile_commands = [
            {
                'directory': str(temp_dir),
                'command': 'c++ -c test.cpp',
                'file': 'test.cpp',
            }
        ]
        with TempFileWriter(
            json.dumps(compile_commands), 'compile_commands.json'
        ) as compile_commands_path:
            xunit_file = Path(compile_commands_path).parent / 'result.xunit.xml'
            try:
                rc = main(argv=[str(compile_commands_path), '--xunit-file', str(xunit_file)])
                xml = xunit_file.read_text()
            finally:
                xunit_file.unlink(missing_ok=True)
            assert rc == 1, 'Expected clang tidy to find an issue'
            assert 'failures="1"' in xml
            assert 'tests="1"' in xml
            assert str(temp_file_path) in xml
