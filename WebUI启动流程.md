# Multi-UAV 实机 WebUI 启动流程

日常使用只需启动一个服务。Windows 浏览器打开 [实机工作台](http://localhost:8080/)，本机免输访问码。**如果能看到「本机服务在线」或已有会话，可以直接使用，无需再次启动。**

## 首次克隆或换电脑

已有可用工作台的电脑可直接跳到第 1 步。新环境使用 WSL2、Ubuntu 24.04、Miniforge 或 Conda、Node.js 和 npm。以下命令从已检出的仓库根目录执行。本机使用 `/home/lyh/multi_uav`，其他电脑请按实际路径调整。先检查当前分支和环境。

```bash
git branch --show-current
git log -1 --oneline
conda env list
node --version
npm --version
```

交接分支为 `feature/v1-dual-visual-yaw`。仅在环境缺失时执行 `conda create -n multi-uav python=3.10 pip`。首次部署还需要构建前端，仓库不包含 `node_modules` 和 `dist`。

```bash
conda activate multi-uav
python -m pip install -r requirements.txt -r web/requirements.txt
python -m pip check
npm --prefix web/frontend install --no-package-lock
npm --prefix web/frontend run build
```

**启动前先决定是否需要恢复方案。** 若需保留选择和历史，按[方案库存档说明](archives/webui/README.md)恢复整库后再启动。若只想新增一套方案，启动后用「飞机配置 → 方案管理 → 导入 JSON」。缺少本机方案文件时工作台会载入项目默认配置，Git 中的四航点存档不会自动启用。

## 1. 启动服务

以下两种方式任选一种。

**在 Windows PowerShell 中直接启动**

以下为本机发行版和用户。其他电脑可用 `wsl.exe --list --verbose` 核对名称。

```powershell
wsl.exe -d Ubuntu-24.04 -u lyh --exec /home/lyh/multi_uav/start_webui.sh
```

**已经进入 WSL 的 Ubuntu 终端时**

```bash
cd /home/lyh/multi_uav
./start_webui.sh
```

看到 `Uvicorn running on http://127.0.0.1:8080` 后，保留这个终端窗口。脚本会切到项目根目录并使用本机 Miniforge 的 `multi-uav` 环境，无需每天安装依赖或重新编译。

## 2. 在 Windows 浏览器中检查

1. 打开 **[http://localhost:8080/](http://localhost:8080/)**。若浏览器显示旧界面，先保存草稿，再按 `Ctrl + F5`。
2. 确认顶部为「实机飞行」，检查当前方案、母机、子机和航点。首次启动时显示「未连接」属于正常状态。若恢复了 2026-12-24 整库，应看到「四航点视觉对接」v49、母机 `body_8` 和子机 `body_4`。新机的接管验证须按本机实际记录另行核对。
3. **只查看界面时到此为止。** 打开页面不会连接设备。「连接视觉板卡」会启动视觉预览。「一键连接地面遥测」会连接两架飞机和视觉板卡。任务启动需要另行确认。

服务只监听本机 `127.0.0.1:8080`。请在可信电脑上使用，保持单进程，不使用热重载、局域网地址或开发代理。

## 3. 停止和重启

- 先确认两机已安全落地上锁、没有运行中的任务，已结束地面连接、断开独立视觉预览并保存方案。不要在飞行中关闭终端或重启 WSL。
- 前台运行时，在启动窗口按 `Ctrl + C`，等服务退出后再执行第 1 步。关闭浏览器标签页不会结束服务或任务。
- 后台运行时，在 WSL 执行下方的端口检查。核对监听进程的命令行为本项目的 `uvicorn web.app:app`，工作目录为 `/home/lyh/multi_uav`，并再次确认空闲后，才可用 `kill -TERM <PID>` 正常结束该进程。将 `<PID>` 换成当前查到的进程号，不要沿用上一次的编号。

## 4. 打不开页面时

在 WSL 中执行以下只读检查。

```bash
ss -lntp 'sport = :8080'
curl --noproxy '*' --max-time 3 http://127.0.0.1:8080/api/flight-enabled
```

| 现象 | 处理 |
| --- | --- |
| 端口无人监听，或提示连接被拒绝 | 执行第 1 步，检查启动终端的最后几行输出。 |
| 提示 8080 已占用 | 先核对已有服务。进程号可在 `ss` 输出的 `pid=` 后找到，用 `ps -p <PID> -o args=` 和 `readlink /proc/<PID>/cwd` 核对。不要停止未知进程。 |
| 返回 `"enabled":true` 和 `"local_ui":true` | 实机入口已启用。`"busy":true` 表示实机会话正在运行，请勿重启。`false` 时仍需在页面核对独立视觉预览是否已断开。 |
| Windows 显示拒绝访问或无法连接 | 在本机直接打开 [备用回环地址](http://127.0.0.1:8080/)，检查浏览器代理是否绕过 `localhost` 和 `127.0.0.1`。 |
| 找不到 Python 解释器 | 在 WSL 中执行 `conda activate multi-uav`，再从项目根目录运行脚本。 |

## 5. 缺少前端页面或修改过前端源码时

服务空闲并已停止后，在 WSL 中重新构建。仅首次缺少前端依赖时才需要安装。

```bash
cd /home/lyh/multi_uav
if [ ! -x web/frontend/node_modules/.bin/vite ]; then
    npm --prefix web/frontend install --no-package-lock
fi
npm --prefix web/frontend run build && ./start_webui.sh
```

已保存方案位于 `web/.local/workbench.json`，接管验证记录位于 `web/.local/workbench.handover.json`，最近五次飞行日志在 `logs/flights/`。重启前请保存需要保留的草稿。设备配置、实机授权和日志说明见[工作台使用说明](web/README.md)。实际验证范围和未完成工作见[项目交接](docs/V1_PROJECT_HANDOVER.md)。
