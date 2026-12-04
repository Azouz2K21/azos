#!/usr/bin/env python3
"""Build the image generator's CIGI codec stand-alone with g++ and run its test against the golden
bytes of tools/cigi_golden.py (no Unreal Engine needed).

Usage:  python ig/unreal/tests/run_codec_test.py [--cxx g++]
"""
import argparse
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, '..', '..', '..'))
CODEC = os.path.join(ROOT, 'ig', 'unreal', 'AzosIG', 'Source', 'AzosIG', 'Private', 'Cigi')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--cxx', default='g++')
    a = ap.parse_args()
    out_dir = os.path.join(ROOT, 'build', 'ig')
    os.makedirs(out_dir, exist_ok=True)
    exe = os.path.join(out_dir, 'cigi_codec_test' + ('.exe' if os.name == 'nt' else ''))
    cmd = [a.cxx, '-std=c++17', '-O2', '-Wall', '-Wextra', '-Wshadow', '-Werror', '-I', CODEC,
           '-I', os.path.join(ROOT, 'tests', 'unit'), os.path.join(HERE, 'cigi_codec_test.cpp'),
           os.path.join(CODEC, 'CigiCodec.cpp'), os.path.join(CODEC, 'AzosScene.cpp'), '-o', exe]
    print(' '.join(cmd))
    if subprocess.call(cmd) != 0:
        return 1
    return subprocess.call([exe])


if __name__ == '__main__':
    sys.exit(main())
