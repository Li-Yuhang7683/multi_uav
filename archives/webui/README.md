# WebUI 飞行方案存档

这份存档来自 2026-12-24 保存的方案库，配套代码提交为 `c25e20c7`，方案存档提交为 `927e7427`。单方案格式为 11，当前选中 **四航点视觉对接 v49**。拉取代码不会更改本机正在使用的方案。v49 的导航参考速度为 1.3 m/s，最近一次有实飞记录的 v48 为 0.8 m/s。参见[实飞验证记录](../../docs/V1_FLIGHT_VALIDATION_HANDOVER.md)。

| 可从 WebUI 导入的单方案 | 保存版本 | 母机 | 子机 | 航点数 |
| --- | --- | --- | --- | --- |
| [四航点视觉对接](plans/四航点视觉对接.json) | v49 | body_8 | body_4 | 4 |
| [主方案](plans/主方案.json) | v1 | body_5 | body_4 | 4 |

## 导入单个方案

设备断开后，在「飞机配置 → 方案管理 → 导入 JSON」选择上表中对应的文件，核对机组、网络、航点和参数，填写未使用的名称后确认。WebUI 会新建并切换到该方案，其版本从 v1 开始。原方案及历史保留。

若从 Windows 浏览器选择 WSL 文件，本机目录为 `\\wsl.localhost\Ubuntu-24.04\home\lyh\multi_uav\archives\webui\plans`。要找 v44、v48 等较早的参数，请在完整方案库中打开「方案管理」，选择历史版本查看或导出。恢复到草稿后可另存为新方案。

## 恢复完整方案库

[workbench.json](workbench.json) 保存两套方案、共 50 个版本和当前选择。网页导入按钮只接受上表中的单方案文件。

**只需核对时**，在 WSL 项目根目录执行 `sha256sum archives/webui/workbench.json web/.local/workbench.json`。若摘要相同，无需覆盖。本机有新版本时优先使用上面的单方案导入。

**整库恢复会替换本机方案库。** 先保存草稿，确认没有任务、地面连接或视觉预览，停止所有使用该方案库的 WebUI 实例。下面的命令只适用于这份快照，在 WSL 项目根目录运行。它先核对存档，再将已有方案另存到用户主目录下的新建目录，最后替换目标文件。请保留终端打印的备份路径。

```bash
(
    set -eu
    umask 077
    src=archives/webui/workbench.json
    dst=web/.local/workbench.json
    printf '%s  %s\n' '7c0946cb6802eb2c69cda05b4c950bc7b5bfe27ab3a9c6fc4f77ef6f3444c56e' "$src" | sha256sum --check
    mkdir -p web/.local
    if [ -L "$dst" ] || [ -L web/.local ]; then
        echo '方案路径是符号链接，请先核对实际位置。' >&2
        exit 1
    fi
    if [ -e "$dst" ]; then
        backup=$(mktemp -d "$HOME/multi_uav_plans_XXXXXXXX")
        install -m 600 "$dst" "$backup/workbench.json"
        cmp "$dst" "$backup/workbench.json"
        printf '原方案已备份到 %s/workbench.json\n' "$backup"
    fi
    tmp=$(mktemp web/.local/workbench.restore.XXXXXXXX)
    install -m 600 "$src" "$tmp"
    cmp "$src" "$tmp"
    mv -T "$tmp" "$dst"
    cmp "$src" "$dst"
    echo '整库恢复完成'
)
```

只有看到「整库恢复完成」后才继续。按 [WebUI 启动流程](../../WebUI启动流程.md) 打开工作台，保持设备断开。核对「主方案」v1 和「四航点视觉对接」v49，以及母机 `body_8`、子机 `body_4`、末点坐标和实机参数。需要回退时，先停止空闲服务并另存当前文件，再将备份目录里的 `workbench.json` 以权限 600 复制回目标路径。

存档保留电脑和飞机的局域网地址、端口、系统编号及已保存的控制参数。未单独保存的参数沿用配套代码默认值。飞行日志、访问凭据、接管验证记录和单次任务授权均未收录。母机模式、Offboard 切换方式及卸力触发方式在连接前单独选择。

`web/.local/workbench.handover.json` 独立保存在本机，以上命令不会覆盖它。新电脑上 `body_8` 可能显示待验证，请按[接管验证流程](../../web/README.md#独立登记接管验证)核对对应实体机。恢复方案不会写入 PX4、设置视觉板卡或恢复浏览器中的动捕安装标定记录。
