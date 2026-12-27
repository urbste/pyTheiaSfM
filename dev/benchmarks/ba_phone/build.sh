#!/bin/bash
# Usage: build.sh <cmake build dir> <source.cc> [output name]
# Compiles one program with the flags of the build's own test binaries and links
# it against the libraries of that build. Run under the shared build lock.
set -e
B=$(cd "$1" && pwd); SRC=$(readlink -f "$2"); NAME=${3:-$(basename "$2" .cc)}
cd "$B"
python3 - "$B" "$SRC" "$NAME" <<'PY'
import json, shlex, subprocess, sys
B, SRC, NAME = sys.argv[1:]
db = json.load(open(B + '/compile_commands.json'))
e = next(c for c in db if c['file'].endswith('sfm/bundle_adjustment/bundle_adjustment.cc'))
a = shlex.split(e['command'])
obj = B + '/' + NAME + '.o'
i = a.index('-o'); a[i + 1] = obj
a[a.index('-c') + 1] = SRC
subprocess.check_call(a, cwd=B)
# Link with the flags of the pinhole camera test, without gtest.
link = subprocess.check_output(['ninja', '-t', 'commands', 'bin/pinhole_camera_model_test'], text=True).splitlines()[-1]
l = shlex.split(link)
if l[:2] == [':', '&&']:
    l = l[2:]
if l[-2:] == ['&&', ':']:
    l = l[:-2]
l = [x for x in l if not x.endswith('test_main.cc.o') and not x.endswith('_test.cc.o') and 'libgtest' not in x]
i = l.index('-o'); l[i + 1] = B + '/bin/' + NAME
l.insert(i, obj)
# One link job at a time; if the build uses LTO, at most two LTO jobs.
if any('clang' in x for x in l[:2]):
    l += ['-Wl,--threads=1']
else:
    l += ['-flto=2']
subprocess.check_call(l, cwd=B)
PY
