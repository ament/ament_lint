# Copyright 2026 Nobleo Autonomous Solutions B.V.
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

from pathlib import Path
import subprocess
import sys

from ament_clang_format.main import main
import pytest


CASES_PATH = Path(__file__).parent / 'cases'
CASES = sorted(path for path in CASES_PATH.iterdir() if path.is_dir())


@pytest.mark.parametrize('case', CASES, ids=lambda case: case.name)
def test_include_order(tmp_path, case):
    input_paths = sorted(
        path for path in (case / 'input').iterdir() if path.is_file())
    source_paths = [tmp_path / path.name for path in input_paths]
    expected = [
        (case / 'expected' / path.name).read_bytes() for path in input_paths]

    source_args = [str(source_path) for source_path in source_paths]

    # Unformatted inputs should be corrected once, then remain stable.
    for input_path, source_path in zip(input_paths, source_paths):
        source_path.write_bytes(input_path.read_bytes())
    assert main(['--reformat', *source_args]) == 1
    assert [path.read_bytes() for path in source_paths] == expected
    assert main(['--reformat', *source_args]) == 0
    assert [path.read_bytes() for path in source_paths] == expected

    # Check that the include order is correct according to ament_cpplint.
    result = subprocess.run(
        [
            sys.executable, '-c',
            'import sys; from ament_cpplint.main import main; sys.exit(main())',
            '--filters=-,+build/include_order',
            *source_args,
        ],
        capture_output=True, text=True,
    )
    assert result.returncode == 0, result.stdout + result.stderr
