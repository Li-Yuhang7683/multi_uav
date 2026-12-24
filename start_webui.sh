#!/usr/bin/env bash
# 在 WSL 前台运行本机实机工作台。设备连接由网页单独发起。
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
umask 077

if [[ $# -ne 0 ]]; then
    echo '请直接运行 ./start_webui.sh，无需附加参数。' >&2
    exit 2
fi

python_bin="$HOME/miniforge3/envs/multi-uav/bin/python"
if [[ ${CONDA_DEFAULT_ENV:-} == multi-uav && -n ${CONDA_PREFIX:-} ]]; then
    python_bin="$CONDA_PREFIX/bin/python"
fi
if [[ ! -x "$python_bin" ]]; then
    echo '找不到 multi-uav 解释器，请先执行 conda activate multi-uav 再启动。' >&2
    exit 1
fi
if [[ ! -s web/frontend/dist/index.html ]]; then
    echo '缺少前端页面，请按 WebUI启动流程.md 中的步骤构建前端。' >&2
    exit 1
fi
if command -v ss >/dev/null && [[ -n $(ss -H -lnt 'sport = :8080') ]]; then
    echo '8080 端口已占用，本次未启动新进程。请按 WebUI启动流程.md 核对已有服务。' >&2
    exit 1
fi

export MULTI_UAV_LOCAL_FLIGHT=1
export MULTI_UAV_FLIGHT_TOKEN=''
echo '看到 Uvicorn running 后，在 Windows 浏览器打开 http://localhost:8080/'
exec "$python_bin" -B -m uvicorn web.app:app --host 127.0.0.1 --port 8080 \
    --workers 1 --no-proxy-headers
