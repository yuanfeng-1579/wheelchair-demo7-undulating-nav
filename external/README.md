# Independent algorithm dependencies

`patchwork_plusplus/` vendors the exact selected upstream C++ implementation,
README and BSD-2-Clause license at commit
`3e6903a1d5537a4cc2ace897b0bbb98a92d6014c`. See UPSTREAM.json for file hashes.
Upstream sources are unmodified. `adapters/patchwork_native.cpp` is our local
XYZ-only, 0.6m-height binding. Build with `/usr/bin/python3 scripts/build_patchwork.py`;
output stays in this workspace's `build/patchwork_native`, no global install.

TA-TOS is statically inspected only; see docs/TA_TOS_CODE_ANALYSIS.md. Its clone
is ignored under .cache and is not part of a build or a source distribution.
No original wheelchair project resources are copied here.
