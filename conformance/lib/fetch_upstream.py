#!/usr/bin/env python3
"""Fetch the implementations under test at pinned commits into build/upstream.

Downloads GitHub source archives for each pinned commit, so no git checkout is
needed.  Standard library only.  Re-running skips anything already present.
"""

import http.client
import io
import os
import shutil
import sys
import tarfile
import urllib.request

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
UPSTREAM = os.path.join(HERE, 'build', 'upstream')

# name: (github repo, commit, destination relative to build/upstream)
PINS = [
    ('sfwa/DroneCAN-DSDL', 'a63c1cb6dc49d3950797f4eb61661f8f9677c0c2', 'DSDL'),
    ('dronecan/pydronecan', '092d09cb9e6b115e262efe4cb42f7b65e6054f26', 'pydronecan'),
    ('dronecan/dronecan_dsdlc', '431170fa4bfe2212b516b8f33bdc796267907f1c', 'dronecan_dsdlc'),
    ('dronecan/libcanard', '601ed35467e0ac38819df17cd7c918de19f62d58', 'libcanard'),
    ('dronecan/libuavcan', 'dce2d4e7d8f41348e571481cd2e4788ac8af900d', 'libuavcan'),
    # libuavcan's DSDL compiler imports the pydronecan parser from this submodule commit.
    ('dronecan/pydronecan', '19fdf2e5b383243ccdb1094edae0603cf11469e8',
     'libuavcan/libuavcan/dsdl_compiler/pyuavcan'),
]


def fetch(repo, commit, dest):
    path = os.path.join(UPSTREAM, dest)
    stamp = os.path.join(path, '.pinned-commit')
    if os.path.isfile(stamp) and open(stamp).read().strip() == commit:
        return
    if os.path.isdir(path):
        shutil.rmtree(path)
    url = 'https://codeload.github.com/%s/tar.gz/%s' % (repo, commit)
    for attempt in range(4):
        try:
            data = urllib.request.urlopen(url, timeout=120).read()
            break
        except (OSError, http.client.HTTPException):
            if attempt == 3:
                raise
    with tarfile.open(fileobj=io.BytesIO(data), mode='r:gz') as tar:
        members = tar.getmembers()
        prefix = members[0].name.split('/')[0] + '/'
        for m in members:
            if not m.name.startswith(prefix) or m.issym() or m.islnk():
                continue
            rel = m.name[len(prefix):]
            if not rel or rel.startswith('/') or '..' in rel.split('/'):
                continue
            if any(part.startswith('.git') for part in rel.split('/')):
                continue          # git metadata is not needed (and the sandbox refuses it)
            target = os.path.join(path, rel)
            if m.isdir():
                os.makedirs(target, exist_ok=True)
            elif m.isfile():
                os.makedirs(os.path.dirname(target), exist_ok=True)
                with open(target, 'wb') as out:
                    out.write(tar.extractfile(m).read())
                os.chmod(target, 0o755 if m.mode & 0o100 else 0o644)
    with open(stamp, 'w') as f:
        f.write(commit + '\n')


def main():
    os.makedirs(UPSTREAM, exist_ok=True)
    for repo, commit, dest in PINS:
        fetch(repo, commit, dest)
        print('%-45s %s' % (dest, commit))
    return 0


if __name__ == '__main__':
    sys.exit(main())
