#!/usr/bin/env python3
"""Build the pinned LWTOOLS assembler with the host C compiler (including MSVC)."""
import argparse
import hashlib
import os
from pathlib import Path
import re
import shutil
import subprocess
import tarfile
import tempfile
import time
import urllib.error
import urllib.request

VERSION = '4.24'
SHA256 = 'b38a2baad15c017bb7cd8144218e7af61abccf21fd25f7b1a35e6529acd7b3dd'
URL = f'https://www.lwtools.ca/releases/lwtools/lwtools-{VERSION}.tar.gz'


def sources(makefile, variable, directory):
    # Use the release's source lists, including units absent from its old VS project.
    joined = makefile.replace('\\\n', ' ')
    match = re.search(r'^' + variable + r'\s*:=\s*(.*)$', joined, re.M)
    if not match:
        raise RuntimeError('missing LWTOOLS source list: ' + variable)
    return [directory + '/' + name for name in match[1].split()]


def download(archive):
    for attempt in range(4):
        try:
            with urllib.request.urlopen(URL, timeout=60) as response:
                archive.write_bytes(response.read())
            return
        except (urllib.error.URLError, OSError):
            if attempt == 3:
                raise
            time.sleep(2 ** attempt)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', type=Path, required=True)
    parser.add_argument('--archive', type=Path, help='use a previously downloaded archive offline')
    parser.add_argument('--github-path', action='store_true', help='export bin for later Actions steps')
    args = parser.parse_args()
    prefix = args.prefix.resolve()
    with tempfile.TemporaryDirectory(prefix='mc6809-lwtools-') as temporary:
        work = Path(temporary)
        archive = work / 'lwtools.tar.gz'
        if args.archive:
            shutil.copyfile(args.archive, archive)
        else:
            download(archive)
        actual = hashlib.sha256(archive.read_bytes()).hexdigest()
        if actual != SHA256:
            raise SystemExit(f'LWTOOLS checksum mismatch: expected {SHA256}, got {actual}')
        # The hash identifies the complete trusted release before extraction.
        with tarfile.open(archive) as tar:
            if hasattr(tarfile, 'data_filter'):
                tar.extractall(work, filter='data')
            else:
                tar.extractall(work)  # Python versions predating extraction filters.
        source = work / ('lwtools-' + VERSION)
        makefile = (source / 'Makefile').read_text()
        units = sources(makefile, 'lwasm_srcs', 'lwasm') + sources(makefile, 'lwlib_srcs', 'lwlib')
        units.append('lwlib/lw_win.c')
        (source / 'CMakeLists.txt').write_text('''cmake_minimum_required(VERSION 3.15)
project(mc6809_lwasm C)
set(CMAKE_MSVC_RUNTIME_LIBRARY MultiThreaded)
add_executable(lwasm\n''' + '\n'.join(units) + ''')
target_include_directories(lwasm PRIVATE lwlib common)
# lwasm tests WIN32, which no compiler predefines (they give _WIN32), to
# know that C:/x is a path on drive C rather than input of type "C".  So
# it is defined for any Windows build, whichever compiler makes it: a
# clang ahead of cl on the PATH once built an lwasm that could not open
# an absolute path.
if(WIN32)
  target_compile_definitions(lwasm PRIVATE WIN32 _CRT_SECURE_NO_WARNINGS)
endif()
if(MSVC)
  target_compile_options(lwasm PRIVATE /utf-8 /std:c11)
endif()
install(TARGETS lwasm RUNTIME DESTINATION bin)
''')
        build = work / 'build'
        subprocess.run(['cmake', '-S', str(source), '-B', str(build), '-G', 'Ninja',
                        '-DCMAKE_BUILD_TYPE=Release', '-DCMAKE_INSTALL_PREFIX=' + str(prefix)], check=True)
        subprocess.run(['cmake', '--build', str(build), '--parallel', '4'], check=True)
        subprocess.run(['cmake', '--install', str(build)], check=True)
    binary = prefix / 'bin' / ('lwasm.exe' if os.name == 'nt' else 'lwasm')
    version = subprocess.check_output([str(binary), '--version'], text=True).strip()
    if version != 'lwasm from lwtools ' + VERSION:
        raise SystemExit('unexpected assembler version: ' + version)
    print(version, flush=True)
    if args.github_path:
        with open(os.environ['GITHUB_PATH'], 'a', encoding='utf-8') as output:
            output.write((prefix / 'bin').as_posix() + '\n')


if __name__ == '__main__':
    main()
