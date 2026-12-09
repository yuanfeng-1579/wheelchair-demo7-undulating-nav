#!/usr/bin/env bash
# Demo 7：起伏路面 3D 激光感知与无效目标拒收自动导航（原 undulating_nav）。
# 默认使用 desktop 档位与双窗口 view:=both（墙面回波剔除与无效目标守卫均默认开启）；
# 仅看 RViz 可追加参数 view:=rviz。
set -euo pipefail
WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)"
exec "$WS/scripts/run_undulating_nav.sh" performance_profile:=desktop view:=both "$@"
