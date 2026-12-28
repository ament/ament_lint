#!/usr/bin/env python3

# Copyright 2019 Open Source Robotics Foundation, Inc.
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

import argparse
from collections import defaultdict
import json
from multiprocessing.pool import ThreadPool
import os
from pathlib import Path
import re
import subprocess
import sys
import time
from typing import Literal

from xml.sax.saxutils import escape
from xml.sax.saxutils import quoteattr

from ament_lint.filesystem_helpers import find_executable
import yaml


# The checks which are used when neither a config file is passed nor a
# .clang-tidy file is found for a source file.
# These used to be the default of clang-tidy itself before LLVM 22.
DEFAULT_CHECKS = 'clang-diagnostic-*,clang-analyzer-*'


def has_clang_tidy_file(file_path):
    """Return whether a .clang-tidy file exists in a parent directory of the file."""
    return any((d / '.clang-tidy').is_file() for d in Path(os.path.abspath(file_path)).parents)


def is_unittest_source(package, file_path):
    """Return whether a file is located in the package's test directory."""
    normalized_file_path = file_path.replace('\\', '/')
    return ('%s/test/' % package) in normalized_file_path


def main(argv: list[str] = sys.argv[1:]) -> Literal[None, 1]:
    extensions = ['c', 'cc', 'cpp', 'cxx', 'h', 'hh', 'hpp', 'hxx']

    parser = argparse.ArgumentParser(
        description='Check code style using clang_tidy.',
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    parser.add_argument(
        '--config',
        metavar='path',
        default=None,
        dest='config_file',
        help='The config file. If not passed, and no ".clang-tidy" file is found in '
             'a parent directory of a source file, the checks "%s" are used' %
             DEFAULT_CHECKS)
    parser.add_argument(
        'paths',
        nargs='*',
        default=[os.curdir],
        help='If <path> is a directory, ament_clang_tidy will recursively search it for'
             ' "compile_commands.json" files. If <path> is a file, ament_clang_tidy will'
             ' treat it as a "compile_commands.json" file')
    parser.add_argument(
        '--jobs',
        type=int,
        default=1,
        help='number of clang-tidy jobs to run in parallel')

    # not using a file handle directly
    # in order to prevent leaving an empty file when something fails early
    parser.add_argument(
        '--explain-config',
        action='store_true',
        help='Explain the enabled checks')
    parser.add_argument(
        '--export-fixes',
        help='Generate a DAT file of recorded fixes')
    parser.add_argument(
        '--fix-errors',
        action='store_true',
        help='Fix the suggested changes')
    parser.add_argument(
        '--header-filter',
        help='Accepts a regex and displays errors from the specified non-system headers')
    parser.add_argument(
        '--quiet',
        action='store_true',
        help='Suppresses printing statistics about ignored warnings '
             'and warnings treated as errors')
    parser.add_argument(
        '--system-headers',
        action='store_true',
        help='Displays errors from all system headers')
    parser.add_argument(
        '--extra-arg',
        action='append',
        metavar='ARG',
        help='Additional argument to append to the compiler command line. '
             'Can be passed multiple times. Use the "--extra-arg=<ARG>" form '
             'for values starting with a dash, e.g. --extra-arg=-std=c++17')
    parser.add_argument(
        '--packages-select', nargs='*', metavar='PKG_NAME',
        help='Only process a subset of packages')
    parser.add_argument(
        '--xunit-file',
        help='Generate a xunit compliant XML file')
    args = parser.parse_args(argv)

    if args.config_file is not None and not os.path.exists(args.config_file):
        print("Could not find config file '%s'" % args.config_file,
              file=sys.stderr)
        return 1

    if args.xunit_file:
        start_time = time.time()

    compilation_dbs = get_compilation_db_files(args.paths)

    if args.packages_select is not None:
        # Handle the case of a quoted list of space separated package names
        if len(args.packages_select) == 1:
            args.packages_select = args.packages_select[0].strip().split()
        compilation_dbs = filter_packages_select(compilation_dbs, args.packages_select)

    if not compilation_dbs:
        print('No compilation database files found', file=sys.stderr)
        return 1

    bin_names = [
        'clang-tidy',
        'clang-tidy-10',
        'clang-tidy-11',
        'clang-tidy-6.0',
    ]
    clang_tidy_bin = find_executable(bin_names)
    if not clang_tidy_bin:
        print('Could not find %s executable' %
              ' / '.join(["'%s'" % n for n in bin_names]), file=sys.stderr)
        return 1

    pool = ThreadPool(args.jobs)

    def invoke_clang_tidy(compilation_db_path):
        package_dir = os.path.dirname(compilation_db_path)
        package_name = os.path.basename(package_dir)

        cmd = [clang_tidy_bin,
               '-p', package_dir]

        if args.config_file is not None:
            with open(args.config_file, 'r') as h:
                content = h.read()
            data = yaml.safe_load(content)
            style = yaml.dump(data, default_flow_style=True, width=float('inf'))
            cmd.append('--config=%s' % style)
        if args.explain_config:
            cmd.append('--explain-config')
        if args.export_fixes:
            cmd.append('--export-fixes')
            cmd.append(args.export_fixes)
        if args.fix_errors:
            cmd.append('--fix-errors')
        cmd.append('--header-filter')
        if args.header_filter:
            cmd.append(args.header_filter)
        else:
            cmd.append('include/%s/.*' % package_name)
        if args.quiet:
            cmd.append('--quiet')
        if args.system_headers:
            cmd.append('--system-headers')
        for extra_arg in args.extra_arg or []:
            cmd.append('--extra-arg=%s' % extra_arg)

        def is_gtest_source(file_name):
            if file_name == 'gtest_main.cc' or file_name == 'gtest-all.cc' \
               or file_name == 'gmock_main.cc' or file_name == 'gmock-all.cc':
                return True
            return False

        def start_subprocess(full_cmd):
            returncode = 0
            output = ''
            errors = ''
            try:
                output = subprocess.check_output(
                    full_cmd,
                    stderr=subprocess.PIPE
                ).decode()
            except subprocess.CalledProcessError as e:
                print('The invocation of "%s" failed with error code %d: %s' %
                      (os.path.basename(clang_tidy_bin), e.returncode, e),
                      file=sys.stderr)
                returncode = e.returncode
                # Attempt to recover output, if any was found (eg - if
                # WarningsAsErrors was specified in the config file).
                output = e.output.decode('utf-8')
                errors = e.stderr.decode('utf-8')
            return (returncode, output, errors)

        files = []
        async_outputs = []
        db = json.load(open(compilation_db_path))
        for item in db:
            # exclude gtest sources from being checked by clang-tidy
            if is_gtest_source(os.path.basename(item['file'])):
                continue

            # exclude unit test sources from being checked by clang-tidy
            # because gtest macros are problematic
            if is_unittest_source(package_name, item['file']):
                continue

            # relative paths are relative to the directory of the entry
            file_path = os.path.normpath(os.path.join(item['directory'], item['file']))
            files.append(file_path)
            full_cmd = list(cmd)
            if args.config_file is None and not has_clang_tidy_file(file_path):
                # do not rely on the default checks of clang-tidy, which depend
                # on its version and may even be empty
                full_cmd.append('--checks=%s' % DEFAULT_CHECKS)
            full_cmd.append(file_path)
            async_outputs.append(
                (file_path, item['directory'], pool.apply_async(start_subprocess, (full_cmd,))))

        outputs = [
            (file_path, directory, async_output.get())
            for file_path, directory, async_output in async_outputs]

        return (files, outputs)

    files = []
    outputs = []
    for compilation_db in compilation_dbs:
        package_dir = os.path.dirname(compilation_db)
        package_name = os.path.basename(package_dir)
        print(f"found compilation database for package '{package_name}' at '{compilation_db}'")
        (source_files, package_outputs) = invoke_clang_tidy(compilation_db)
        files += source_files
        outputs += package_outputs
    pool.close()
    pool.join()

    # output errors
    report = defaultdict(list)
    for filename in files:
        report[filename] = []

    for file_path, directory, (returncode, output, errors) in outputs:
        if output:
            print(output)
        diagnostics = parse_diagnostics(output, extensions)
        for filename, file_errors in diagnostics.items():
            # clang-tidy reports paths as they appear in the compilation
            # database, which may be relative to the directory of the entry
            filename = os.path.normpath(os.path.join(directory, filename))
            report[filename].extend(file_errors)
        if not diagnostics and returncode != 0:
            # clang-tidy failed without reporting any issue (e.g. because no
            # checks are enabled), which means that the file was not checked
            print(errors, file=sys.stderr)
            report[file_path].append({
                'line_no': 0,
                'offset_in_line': 0,
                'error_msg': 'clang-tidy failed with error code %d: %s' %
                             (returncode, errors.strip()),
            })

    if args.xunit_file:
        folder_name = os.path.basename(os.path.dirname(args.xunit_file))
        file_name = os.path.basename(args.xunit_file)
        suffix = '.xml'
        if file_name.endswith(suffix):
            file_name = file_name[0:-len(suffix)]
            suffix = '.xunit'
            if file_name.endswith(suffix):
                file_name = file_name[0:-len(suffix)]
        testname = '%s.%s' % (folder_name, file_name)
        xml = get_xunit_content(report, testname, time.time() - start_time)
        path = os.path.dirname(os.path.abspath(args.xunit_file))
        if not os.path.exists(path):
            os.makedirs(path)
        with open(args.xunit_file, 'w') as f:
            f.write(xml)

    return 0 if all(len(v) == 0 for v in report.values()) else 1


def get_compilation_db_files(paths):
    files = []
    for path in paths:
        if os.path.isdir(path):
            for dirpath, dirnames, filenames in os.walk(path):
                # NOTE: here we don't check for the AMENT_IGNORE file.
                # This function tries to find compile_commands.json file in the build folders.
                # Build folders always include a AMENT_IGNORE file, so checking for it would
                # result in not finding any compilation db. The check would also be redundant
                # because if a source folder was marked with AMENT_IGNORE, then
                # the compile_commands.json will not be present in relevant build folder.

                # ignore folder starting with . or _
                dirnames[:] = [d for d in dirnames if d[0] not in ['.', '_']]
                dirnames.sort()

                # select files by extension
                for filename in filenames:
                    if filename == 'compile_commands.json':
                        files.append(os.path.join(dirpath, filename))
        elif os.path.isfile(path):
            files.append(path)
    return [os.path.normpath(f) for f in files]


def filter_packages_select(compilation_db_paths, packages):
    def package_test(compilation_db_paths):
        package_name = os.path.basename(os.path.dirname(compilation_db_paths))
        return (package_name in packages)
    return list(filter(package_test, compilation_db_paths))


def relative_path(path):
    """Return the path relative to the current directory, if there is one."""
    try:
        return os.path.relpath(path)
    except ValueError:
        # on Windows there is no relative path to a file on another drive
        return path


def parse_diagnostics(output, extensions):
    """Parse clang-tidy diagnostics and their associated context."""
    diagnostic_re = re.compile(
        r'^(.*\.(?:%s)):(\d+):(\d+): (?:warning|error): (.*)$' %
        '|'.join(extensions),
        re.IGNORECASE)

    report = defaultdict(list)
    current_file = None
    current_error = None
    for line in output.splitlines():
        match = diagnostic_re.match(line)
        if match:
            if current_error is not None:
                report[current_file].append(current_error)
            current_file = match.group(1)
            current_error = {
                'line_no': match.group(2),
                'offset_in_line': match.group(3),
                'error_msg': match.group(4),
            }
        elif current_error is not None:
            current_error['code_correct_rec'] = (
                current_error.get('code_correct_rec', '') + line + '\n')

    if current_error is not None:
        report[current_file].append(current_error)
    return report


def get_xunit_content(report, testname, elapsed):
    test_count = sum(max(len(r), 1) for r in report.values())
    error_count = sum(len(r) for r in report.values())
    data = {
        'testname': testname,
        'test_count': test_count,
        'error_count': error_count,
        'time': '%.3f' % round(elapsed, 3),
    }
    xml = """<?xml version="1.0" encoding="UTF-8"?>
<testsuite
  name="%(testname)s"
  tests="%(test_count)d"
  errors="0"
  failures="%(error_count)d"
  time="%(time)s"
>
""" % data

    for filename in sorted(report.keys()):
        errors = report[filename]

        if errors:
            # report each replacement as a failing testcase
            for error in errors:
                data = {
                    'quoted_location': quoteattr(
                        '%s:%d:%d' % (
                            filename, int(error['line_no']),
                            int(error['offset_in_line']))),
                    'testname': testname,
                    'quoted_message': quoteattr(
                        '%s' %
                        error['error_msg']),
                    'cdata': '\n'.join([
                        '%s:%d:%d' % (
                            filename, int(error['line_no']),
                            int(error['offset_in_line']))])
                }
                if 'code_correct_rec' in error:
                    data['cdata'] += '\n'
                    data['cdata'] += error['code_correct_rec']
                xml += """  <testcase
    name=%(quoted_location)s
    classname="%(testname)s"
  >
      <failure message=%(quoted_message)s><![CDATA[%(cdata)s]]></failure>
  </testcase>
""" % data

        else:
            # if there are no errors report a single successful test
            data = {
                'quoted_location': quoteattr(filename),
                'testname': testname,
            }
            xml += """  <testcase
    name=%(quoted_location)s
    classname="%(testname)s"/>
""" % data

    # output list of checked files
    data = {
        'escaped_files': escape(
            ''.join(['\n* %s' % r for r in sorted(map(
                relative_path, report.keys()
            ))])),
    }
    xml += """  <system-out>Checked files:%(escaped_files)s</system-out>
""" % data

    xml += '</testsuite>\n'
    return xml


if __name__ == '__main__':
    sys.exit(main())
