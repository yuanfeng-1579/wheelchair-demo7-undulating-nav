#!/usr/bin/python3
"""Build the independently named, tunable Patchwork++ extension in the workspace."""

import hashlib
import json
import os
from pathlib import Path
import subprocess
import sysconfig
from tempfile import TemporaryDirectory


def main():
    workspace = Path(__file__).resolve().parents[1]
    upstream = workspace / 'external/patchwork_plusplus'
    output = workspace / 'build/patchwork_tunable'
    output.mkdir(parents=True, exist_ok=True)
    if output.resolve() != output:
        raise ValueError('the independent build directory must not be a symlink')
    binary_name = 'lidar3d_patchwork_tunable' + sysconfig.get_config_var('EXT_SUFFIX')
    binary = output / binary_name
    adapter = workspace / 'external/adapters/patchwork_tunable.cpp'
    command = ['/usr/bin/c++', '-O2', '-std=c++17', '-shared', '-fPIC', '-I/usr/include/eigen3',
               '-I/usr/include/pybind11', '-I' + sysconfig.get_path('include'),
               '-I' + str(upstream / 'cpp/patchworkpp/include'), '-I' + str(upstream / 'cpp/common/include'),
               str(adapter), str(upstream / 'cpp/patchworkpp/src/patchworkpp.cpp'),
               str(upstream / 'cpp/common/src/plane_fit.cpp')]
    with TemporaryDirectory(dir=output) as tmp:
        staged = Path(tmp) / binary_name
        subprocess.run([*command, '-o', str(staged)], cwd=workspace, env=os.environ | {'TMPDIR': tmp}, check=True)
        manifest = dict(command=[*command, '-o', str(binary)],
                        compiler=subprocess.check_output([command[0], '--version'], text=True).splitlines()[0],
                        binary=str(binary), binary_sha256=hashlib.sha256(staged.read_bytes()).hexdigest(),
                        adapter_sha256=hashlib.sha256(adapter.read_bytes()).hexdigest(),
                        upstream=json.loads((upstream / 'UPSTREAM.json').read_text()))
        staged_manifest = Path(tmp) / 'BUILD_MANIFEST.json'
        staged_manifest.write_text(json.dumps(manifest, indent=2) + '\n')
        staged.replace(binary)
        staged_manifest.replace(output / staged_manifest.name)
    print('BUILT ' + str(binary))


if __name__ == '__main__':
    main()
