# Copyright 2026 Open Source Robotics Foundation, Inc.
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

import hashlib
from pathlib import Path
import re

PACKAGE_DIR = Path(__file__).parents[1]
# SHA-256 of https://github.com/cpplint/cpplint/blob/2.0.2/cpplint.py
UPSTREAM_SHA256 = 'f3920e47d89eba739f866405745ce6b88db1395b8dacf83d880bac95043fa8d5'


def revert_patch(patched, patch):
    """Return the original lines, checking that every hunk matches exactly."""
    original = []
    position = 0
    hunks = re.split(r'^@@ -\S+ \+(\d+)\S* @@.*\n', patch, flags=re.MULTILINE)[1:]
    for start, body in zip(hunks[::2], hunks[1::2]):
        lines = body.splitlines(keepends=True)
        new = [line[1:] for line in lines if line[0] in ' +']
        old = [line[1:] for line in lines if line[0] in ' -']
        start = int(start) - 1
        assert patched[start:start + len(new)] == new, 'patch does not match cpplint.py'
        original += patched[position:start] + old
        position = start + len(new)
    return original + patched[position:]


def test_only_patched_changes_to_upstream():
    # read_text() normalizes line endings, so this also works on Windows checkouts
    patched = (PACKAGE_DIR / 'ament_cpplint' / 'cpplint.py').read_text(encoding='utf-8')
    patch = (PACKAGE_DIR / 'patches' / 'ament.patch').read_text(encoding='utf-8')

    original = ''.join(revert_patch(patched.splitlines(keepends=True), patch))

    assert hashlib.sha256(original.encode('utf-8')).hexdigest() == UPSTREAM_SHA256
