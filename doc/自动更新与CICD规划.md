# 自动更新与 CI/CD 规划

## 1. 背景与目标

当前工程（`Dust_Linux_Architecture`）通过 `./cmd/build/build.sh` 编译生成 `project/build/project/dust_app`，并通过 `./cmd/build/run.sh` 提权运行（EtherCAT 需要 `AF_PACKET` 原始套接字权限）。

为了减少人工拉代码、编译、部署的重复操作，需要实现：
1. **CI/CD 自动化流水线**：代码推送或打 Tag 后自动完成依赖准备、编译验证与产物打包发布。
2. **启动前自动版本检测与更新**：运行前自动比对本地与远端版本，有更新则自动更新（拉取源码重编或下载预编译包）后再运行；已是最新或离线时直接运行本地版本。

---

## 2. CI/CD 流水线设计（已完成基础配置）

流水线配置文件位于 [`.github/workflows/ci.yml`](../.github/workflows/ci.yml)，触发条件与职责如下：

| 触发事件 | 执行内容 | 产出 |
| --- | --- | --- |
| `push` / `pull_request`（`main`） | 安装 `Eigen3`、`yaml-cpp`、缓存并构建 `SOEM`，执行 `./cmd/build/build.sh --clean` | 构建验证结果 + `dust_app-linux-x86_64` Workflow Artifact（保留 14 天） |
| 推送 `v*` 标签（如 `v1.0.0`） | 同上 + 生成 `version.txt` 与 `SHA256SUMS` 并打包 | 自动创建 GitHub Release，附带 `dust_app-linux-x86_64.tar.gz`、`dust_app`、`version.txt`、`SHA256SUMS` |
| `workflow_dispatch` | 手动触发构建与打包 | Workflow Artifact |

> [!NOTE]
> `SOEM`（OpenEtherCATsociety/SOEM）在 CI 中通过 `actions/cache` 缓存到 `/usr/local/soem-install`，避免每次构建重复拉取和编译，加快 CI 速度。

---

## 3. 自动检测更新运行方案对比

针对“检测版本 → 更新 → 运行”的需求，提供两种方案，可根据使用阶段选择或组合：

### 方案 A：Git 源码检测 + 本地编译 + 运行

```
[启动脚本] -> git fetch origin main
                ├─ 本地 HEAD == origin/main -> 直接运行 dust_app
                └─ 本地 HEAD != origin/main -> git pull --ff-only
                                            -> ./cmd/build/build.sh
                                            -> 运行 dust_app
```

- **优点**：
  - 无需等待打 Tag / Release，推送到 `main` 后工控机立即可拉取最新代码。
  - 适合联调期频繁修改参数（如 `project/thread/` 下各线程配置或 `Kconfig`）的场景。
  - 利用 CMake 增量编译，改动少量文件时编译速度很快。
- **缺点**：
  - 目标机必须安装完整编译工具链和依赖（`cmake`、`g++`、`Eigen3`、`yaml-cpp`、`SOEM`）。
  - 如果本地有未提交修改，`git pull` 会冲突，需要明确策略（拒绝更新或提示）。

### 方案 B：GitHub Releases 预编译固件检测 + 下载校验 + 运行

```
[启动脚本] -> 请求 GitHub Releases latest API 获取最新 tag / version.txt
                ├─ 与本地记录的 .current_version 一致 -> 直接运行 dust_app
                └─ 不一致 -> 下载 dust_app-linux-x86_64.tar.gz 与 SHA256SUMS
                          -> sha256sum 校验通过
                          -> 备份旧版 dust_app.bak，原子替换 dust_app
                          -> 更新 .current_version -> 运行 dust_app
```

- **优点**：
  - 部署机**零编译耗时**，也不需要安装编译器，只需有运行期动态库（`libyaml-cpp`、`libsoem` 等）。
  - 版本严格对应 Git Tag 与 `SHA256SUMS`，适合多台机器人统一分发和版本回滚。
- **缺点**：
  - 需要仓库打 `v*` 标签触发 Release CD 生成安装包。
  - 若目标机与 CI（Ubuntu 22.04）的 glibc / 系统库版本差异较大，需保证运行环境一致或采用容器/同版本系统。

### 方案选型建议

| 场景 | 推荐方案 |
| --- | --- |
| 单机研发调试、高频改代码或调参 | **方案 A（Git 拉取 + 本地编译）** |
| 实车稳定部署、多机分发、无编译环境 | **方案 B（GitHub Release 下载固件）** |

> [!TIP]
> 两者可以统一封装进同一个启动入口脚本（例如 `cmd/build/auto_run.sh`），通过参数 `--mode git`（默认）和 `--mode release` 切换。

---

## 4. 关键工程细节与容错原则

1. **离线 / 弱网容错（不阻塞开机）**
   - `git fetch` 或 GitHub API 请求必须设置超时（如 `5~10s`）。
   - 如果网络不可达或认证失败，打印警告日志并**直接运行本地已有 `dust_app`**，确保机器人断网时仍能正常启动。
2. **本地脏工作区保护（方案 A）**
   - `git pull` 前先检查 `git status --porcelain`；若存在未提交改动，默认跳过自动拉取并提示用户处理，避免覆盖现场调试代码。
   - 若确认以远端为准，可提供 `--force-sync` 选项执行 `git reset --hard origin/main`。
3. **原子更新与快速回滚（方案 B）**
   - 先在临时目录 `/tmp/dust_update_xxx` 下载并执行 `sha256sum -c SHA256SUMS`。
   - 校验通过后，将现有可执行文件备份为 `dust_app.bak`，再通过 `mv` 原子替换。
   - 若新版启动失败或用户需要回退，可通过 `--rollback` 恢复 `dust_app.bak`。
4. **权限与运行环境衔接**
   - 更新/编译阶段应尽量以普通用户身份完成（保留用户的 `~/.ssh` 密钥和 git 权限），**最后运行 `dust_app` 时再通过 `cmd/build/run.sh` 提权**，避免产生 root 属主文件污染工作区或丢失 SSH 密钥路径。

---

## 5. 后续实施步骤

1. **验证 CI/CD**：将 `.github/workflows/ci.yml` 推送到 GitHub `main` 分支，确认 Actions 中 `Build dust_app (Ubuntu 22.04)` 构建绿灯；打一个测试 tag（如 `v0.1.0`）验证 Release 产物自动发布。
2. **实现自动更新启动脚本**（如 `cmd/build/auto_run.sh`）：
   - 第一阶段实现 **方案 A**（Git 版本检测 + 超时离线降级 + 增量编译 + 调用 `run.sh`）。
   - 第二阶段补齐 **方案 B**（Release API 查询 + `SHA256SUMS` 校验 + 备份回滚）。
3. **集成到日常命令**：在 `cmd/build/dust` 中增加子命令（如 `dust auto` / `dust update`），替代手动执行多条命令。
