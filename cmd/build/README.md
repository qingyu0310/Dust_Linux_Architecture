# 构建脚本

这几个脚本是对 `cmake` 与运行环境的薄封装。

| 脚本 | 作用 |
| --- | --- |
| `dust` | 子命令分发：`dust build` / `dust run` / `dust host` / `dust fw` / `dust auto` / `dust help` |
| `build.sh` | 执行 Kconfig 求值并构建到 `<repo>/project/build/project/dust_app` |
| `run.sh` | 仅运行 `project/build/project/dust_app`（默认 `DUST_OTA=0` 不触发 OTA；非 root 自动 `sudo` 提权） |
| `auto_run.sh` | 通过 `DUST_OTA` 显式控制下位机 OTA：`host`→`0`、`auto`→`1`（按指纹）、`fw`→`force`（强刷） |

## 用法

```bash
./cmd/build/build.sh            # 增量构建
./cmd/build/build.sh --clean    # 清理后全量重建
./cmd/build/run.sh              # 运行（可加 --build 先增量构建再运行）

# 或通过统一入口
./cmd/build/dust build
./cmd/build/dust run            # 仅运行，不更新
./cmd/build/dust host           # 仅更新上位机并运行
./cmd/build/dust fw             # 仅更新下位机固件并运行
./cmd/build/dust auto           # 上下位机都更新并运行
```

`build.sh` 参数：

| 参数 | 作用 |
| --- | --- |
| 无 | 增量构建 |
| `--clean` | 先删 `project/build/` 再全量重建 |
| `--config <file>` | 用指定 `.config` 覆盖 Kconfig 默认值（等价于 `-DKCONFIG_CONFIG=...`） |

`run.sh` 参数：

| 参数 | 作用 |
| --- | --- |
| 无 | 直接运行（加载 ROS 2 环境并设 `DUST_FW_DIR=<repo>/firmware`） |
| `--build` | 先增量构建再运行 |

`auto_run.sh`（`dust host` / `dust fw` / `dust auto`）常用参数：

| 参数 | 作用 |
| --- | --- |
| `--host-only` | 仅更新上位机（Git 拉取 + 编译），对应 `dust host` |
| `--fw-only` | 仅更新下位机固件（Release 下载），对应 `dust fw` |
| `--probe-timeout <sec>` | 远端版本探针超时（默认 `5`s，环境变量 `DUST_PROBE_TIMEOUT`） |
| `--pull-timeout <sec>` | 拉取更新超时（默认 `30`s，环境变量 `DUST_PULL_TIMEOUT`） |
| `--clean` | 触发更新编译时执行全量重建 |

## 等价手工命令

```bash
cmake -S . -B project/build
cmake --build project/build --parallel
sudo ./project/build/project/dust_app
```
