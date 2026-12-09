#!/usr/bin/env bash
# 一键构建 Demo 7 所需的 7 个 ROS 2 功能包及 Patchwork++ 可调原生扩展库。
set -euo pipefail
WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
echo "[1/2] 构建 Demo 7 全部 7 个 ROS 2 功能包（含 TF2 锁序兼容库）..."
"$WS/scripts/build.sh" "$@"
echo "[2/2] 构建 Patchwork++ 可调原生扩展库..."
/usr/bin/python3 "$WS/scripts/build_patchwork_tunable.py"
echo "构建完成！启动 Demo 7：bash ./demos/demo7_undulating_road_nav/start.sh"
