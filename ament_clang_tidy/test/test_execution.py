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

from ament_clang_tidy.main import has_clang_tidy_file
from ament_clang_tidy.main import is_unittest_source
from ament_clang_tidy.main import main
from ament_clang_tidy.main import relative_path
import pytest

NULL_DEREFERENCE = 'int main() { int *p = nullptr; return *p; }'


@pytest.fixture
def source_dir(tmp_path):
    """Return a directory for which clang-tidy does not find a .clang-tidy file."""
    if has_clang_tidy_file(str(tmp_path / 'test.cpp')):
        pytest.skip('There is a .clang-tidy file in a parent directory of %s' % tmp_path)
    return tmp_path


def write_compile_commands(directory, source, relative=False):
    """Write a source file and a compilation database for it into a directory."""
    source_file = directory / 'test.cpp'
    source_file.write_text(source)
    file_name = source_file.name if relative else str(source_file)
    compile_commands = [
        {
            'directory': str(directory),
            'command': 'c++ -c %s' % file_name,
            'file': file_name,
        }
    ]
    compile_commands_file = directory / 'compile_commands.json'
    compile_commands_file.write_text(json.dumps(compile_commands))
    return str(compile_commands_file)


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


def test_has_clang_tidy_file(source_dir):
    source_file = source_dir / 'package' / 'src' / 'main.cpp'
    assert not has_clang_tidy_file(str(source_file))

    (source_dir / 'package').mkdir()
    (source_dir / 'package' / '.clang-tidy').write_text("Checks: 'bugprone-*'\n")
    assert has_clang_tidy_file(str(source_file))


def test_clang_tidy_execution(source_dir):
    """Test that clang tidy can be executed on a simple C++ file, via ament_clang_tidy."""
    rc = main(argv=[write_compile_commands(source_dir, 'int main() { return 0; }')])
    assert rc == 0, 'Clang tidy found issues'


def test_clang_tidy_default_checks(source_dir, capfd):
    """Test that the default checks are used if there is no configuration."""
    # the static analyzer is not enabled by default in newer versions of clang-tidy
    rc = main(argv=[write_compile_commands(source_dir, NULL_DEREFERENCE)])
    assert rc == 1, 'Expected clang tidy to find an issue'
    assert 'clang-analyzer-core.NullDereference' in capfd.readouterr().out


def test_clang_tidy_file_overrides_default_checks(source_dir):
    """Test that the default checks are not added to the ones of a .clang-tidy file."""
    (source_dir / '.clang-tidy').write_text("Checks: '-*,bugprone-*'\n")
    rc = main(argv=[write_compile_commands(source_dir, NULL_DEREFERENCE)])
    assert rc == 0, 'Clang tidy found issues'


def test_clang_tidy_config_overrides_default_checks(source_dir, tmp_path_factory):
    """Test that the default checks are not added to the ones of a config file."""
    config_file = tmp_path_factory.mktemp('config') / 'clang-tidy.yaml'
    config_file.write_text("Checks: '-*,bugprone-*'\n")
    rc = main(argv=[
        write_compile_commands(source_dir, NULL_DEREFERENCE), '--config', str(config_file)])
    assert rc == 0, 'Clang tidy found issues'


def test_clang_tidy_failure(source_dir):
    """Test that a failure to run clang tidy is not reported as a success."""
    # clang-tidy refuses to run if no checks are enabled
    (source_dir / '.clang-tidy').write_text("Checks: '-*'\n")
    xunit_file = source_dir / 'result.xunit.xml'
    rc = main(argv=[
        write_compile_commands(source_dir, 'int main() { return 0; }'),
        '--xunit-file', str(xunit_file)])
    assert rc == 1, 'Expected the clang tidy failure to be reported'
    xml = xunit_file.read_text()
    assert 'failures="1"' in xml
    assert 'clang-tidy failed with error code' in xml


def test_clang_tidy_extra_arg(source_dir):
    """Test that --extra-arg is forwarded to the compiler command line."""
    source = (
        '#ifndef EXTRA_ARG_DEFINE\n'
        '#error "missing define"\n'
        '#endif\n'
        'int main() { return 0; }'
    )
    argv = [write_compile_commands(source_dir, source)]
    rc = main(argv=argv)
    assert rc == 1, 'Expected an error without the extra argument'

    rc = main(argv=argv + ['--extra-arg=-DEXTRA_ARG_DEFINE'])
    assert rc == 0, 'Clang tidy found issues'


def test_clang_tidy_relative_path(source_dir):
    """Test that issues reported with a relative path are not missed."""
    xunit_file = source_dir / 'result.xunit.xml'
    rc = main(argv=[
        write_compile_commands(source_dir, '#error "always fails"', relative=True),
        '--xunit-file', str(xunit_file)])
    assert rc == 1, 'Expected clang tidy to find an issue'
    xml = xunit_file.read_text()
    assert 'failures="1"' in xml
    assert 'tests="1"' in xml
    assert str(source_dir / 'test.cpp') in xml
