# G2 Skydive Bridge

用浏览器控制 GenieSim 里的 G2 双臂机器人，把黄色圆柱放进积木盒的圆孔。你可以手动输入指令，也可以让能够操作桌面的助手（例如 Skydive）观察网页、逐条操作。

**[下载完整 ZIP](https://github.com/xibaniangde/g2-skydive-bridge/archive/refs/heads/main.zip)** · [运行真实仿真](#启动仿真) · [远程打开控制台](#远程打开控制台) · [指令速查](#指令速查)

| 想做什么 | 从哪里开始 | 需要准备 |
| --- | --- | --- |
| 看看界面，练习抓取和放置 | 解压后双击 `index.html` | 现代浏览器 |
| 操作仿真里的机器人 | 在 Linux 主机启动 `g2sky`，再打开网页 | GenieSim、对应资产、Docker、NVIDIA GPU |
| 在另一台电脑上操作仿真 | 主机运行仿真，操作端启动 `watch.py --ssh` | 操作端有 Python 和 OpenSSH，能登录仿真主机 |

> **使用许可**　允许非商业下载、学习和运行。商用或再发布需另行取得书面许可。请分享本仓库链接，详见 [使用许可](./LICENSE)。

## 一分钟上手

1. 下载上方 ZIP，**完整解压**。双击解压目录的 `index.html`，确认顶部显示「离线练习」。
2. 点击「执行建议动作」，每次只走一步。也可以在动作框依次输入下表的指令，每条按一次回车。
3. 观察示意图中的夹爪和黄色圆柱。出现「已放入」后，点击「重置本场」即可重来。

| 下降 | 夹住 | 抬起 | 移到圆孔 | 松开 |
| --- | --- | --- | --- | --- |
| `move 0 0 -110` | `close` | `move 0 0 150` | `move 0 -120 0` | `open` |

离线练习用本地示意图展示操作顺序，不联网，不运行物理引擎，不计分。表中的距离只适用于离线初始布局。真实仿真需要根据相机画面重新判断位置。

## 运行原理

```text
操作员 / Skydive
      ↕ 浏览器里的画面、读数和指令
watch.py（本地网页） ↔ 本机进程或 SSH 标准输入输出
      ↕ access.py
bridge.py（指令检查、运动学、三路图像）
      ↕ WebSocket + MessagePack
GenieSim / Isaac Sim（G2 物理仿真和任务评分）
```

实际仿真显示头部、左腕、右腕三路 RGB，并显示夹取中心、夹爪开度和当前操作手臂。每条指令对应一段关节动作。等待下一条指令时，仿真物理暂停。操作端只接受当前画面编号对应的一条动作。

这是用于仿真交互的工具。仓库不包含桌面助手、模型权重、第三方场景资产或远程账号。手动操作无须安装 Skydive。工具没有真机碰撞保护，请仅用于仿真。

## 准备仿真主机

已验证的组合为 Linux、Python 3.11、GenieSim 的 Isaac Sim 5.1 容器，以及 G2 omnipicker 的 `g2op_manip_place_block_into_box` 任务。建议先完成上游安装，再配置这个桥接工具。

1. 按 [GenieSim 源码和资产说明](https://github.com/AgibotTech/genie_sim/tree/bdecff390b60bfaa187d7a960b7e59b8d9e1e969) 准备工程和资产。对应的 [Benchmark 操作说明](https://github.com/AgibotTech/genie_sim/blob/bdecff390b60bfaa187d7a960b7e59b8d9e1e969/source/geniesim_benchmark/benchmark_test_docs.md) 包含 Docker 启动和容器内 ROS 构建步骤。
2. 在容器中确认 `geniesim status` 可用，资产目录已挂载，主机上的 GenieSim 工程以可读写方式挂入容器。容器须使用 host 网络，容器里的仿真用户需与宿主机操作用户有相同数字 UID，才能读取本次运行的私有目录。
3. 回到 **Linux 宿主机**，执行下面的命令。`GENIESIM_ROOT` 应指向包含 `source/` 的工程根目录。容器名、用户和路径按你自己的安装调整。

```bash
git clone https://github.com/xibaniangde/g2-skydive-bridge.git
cd g2-skydive-bridge
chmod +x g2sky
python3.11 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt

export GENIESIM_ROOT="$HOME/genie_sim"
export GENIESIM_CONTAINER=geniesim3
export GENIESIM_USER=isaac-sim
./g2sky doctor --relaxed
```

用 ZIP 也可以安装。进入解压目录后从 `chmod` 开始。新开终端时重新设置上述三个环境变量。默认使用仓库内的 `.venv/bin/python`，也可用 `G2_SKY_PYTHON` 指定解释器的绝对路径。只有对带畸变参数的相机使用 `aim` 时才可能需要额外安装 `opencv-python-headless`。

## 启动仿真

先在空闲的仿真主机上测试接口。此命令会真正启动两场仿真，依次检查左右手的图像、等待、末端关节小幅正反运动和场景结束信号。

```bash
./g2sky run --headless --instances 0,10 --check-link
```

看到 `FINISHED` 且进程正常退出，说明指令链路通了。联调使用 `end` 提前结束，输出中 `valid=false` 属于预期。它不测试自主抓取成功率。

**终端一**，开启交互练习，保持终端运行。

```bash
./g2sky run --headless --relaxed --instances 0,10 --seed 42 --idle 3600
```

**终端二**，在同一台 Linux 主机的桌面上，从本项目根目录打开操作台。

```bash
./g2sky view
```

如果主机没有桌面，请使用下一节的 SSH 方式。`--headless` 只关闭 Isaac Sim 独立窗口，网页仍显示三路真实仿真画面。容器支持桌面显示时，可将终端一的 `--headless` 改成 `--view`，同时观看引擎窗口。首次启动要等场景加载，看到「就绪」再发动作。

- `--instances 0,10` 依次运行左手 0、右手 10。也能只填一个编号，0–9 为左手，10–19 为右手。暂不接受其他多场组合。
- `--seed` 设置基准随机种子。换布局请换场景编号。重置保留本场编号和种子，并从本场开始继续余下场景。
- `--idle` 是等待单条指令的最长秒数，默认 1800。一个网页指令可能对应多个仿真动作步。
- `--relaxed` 用于交互练习。接口只在本次运行的独立目录内调整接近、抓起、入盒的阶段上限，从 200 / 200 / 400 步放宽到 1000 / 3000 / 3000 步。失败后保留结果并等待人工重置。需要原始预算时去掉该选项。两种模式的结果请分开统计。

## 远程打开控制台

操作电脑需有 Python 3.10+、OpenSSH，以及本仓库的 `watch.py` 和 `index.html`。仿真主机先按上一节启动仿真。先用自己的账号确认 SSH 主机指纹和密钥登录可用，再在**操作电脑**的项目目录执行以下命令，把示例地址替换成你的 SSH 别名或 `用户名@主机名`。

```bash
python watch.py --ssh user@sim-host --remote-dir "~/g2-skydive-bridge"
```

`--remote-dir` 是**仿真主机上的桥接项目目录**。可选 `--port 2222` 和 `--identity` 指定端口与本地密钥文件。无需将私钥复制进项目。用 `--status` 只看状态，用 `--no-open` 在本机终端打印临时访问地址。手动复制时要包含 `#` 后的内容。

网页只在操作电脑的 `127.0.0.1:18763` 上监听。主机使用 `127.0.0.1:18761` 和 `18762` 通信。仅在可信主机上运行。请分享 GitHub 仓库链接，保密本机会话地址和 `.access` 文件，无须对外开放这三个端口。

## 指令速查

夹取中心用基座坐标表示。+X 向前，+Y 向左，+Z 向上。平移单位为毫米，旋转单位为度。每次输入一条，等新画面和「就绪」。以下是独立示例。

| 指令 | 含义 |
| --- | --- |
| `down` 或 `down 15` | 让夹爪朝下，可选开合轴角度 |
| `move 0 0 45` | 相对抬高 45 mm。单次平移不超过 150 mm |
| `goto 350 80 850` | 到基座系绝对位置，同样受 150 mm 限制 |
| `turn 0 0 10` | 按基座轴旋转，单次不超过 30° |
| `joint 7 5` | 指定手臂的第 7 关节转 5°，单次不超过 25° |
| `close` / `open` | 夹紧或张开，后续移动保持目标开度 |
| `wait 30` | 原位推进 1–60 步，观察是否滑落或入盒 |
| `aim 320 200 750` | 用头部像素和自行估计的平面高度推算位置。需要标定，不移动 |
| `end` | 提前结束当前场景，交给原生评分 |

**让 Skydive 操作**时，先确认网页处于真实仿真的「就绪」状态，再点击「复制 Skydive 任务」并粘贴到你使用的桌面助手。保持网页可见。也可直接使用下面的简短指令。

> 只操作当前 G2 仿真网页。用页面指定的手臂把黄色圆柱通过圆孔放入盒内。根据三路画面判断，每次就绪只发一条动作，等新画面。夹住后先小幅抬起确认物体跟手，再移到圆孔上方松开。换场后重新观察，失败暂停时等我重置。不要操作其他程序。

## 状态、停止与结果

```bash
./g2sky status
./g2sky stop
```

`status` 查看当前状态，离线时会尝试显示上次记录。`stop` 结束该项目当前的仿真，不关闭公用 Docker 容器。操作电脑上按 Ctrl+C 只会退出查看器。点击网页「重置本场」后，新场景会在后台启动，结束时请用 `./g2sky stop`。

每次运行保存在主机的 `results/` 下，`latest` 指向最近一次。`status.json` 保存阶段，`events.jsonl` 记录动作，`native_*.log` 用于排错。正常结算后查看 `results.json` 和 `native_results.json`。`pickup` 为抓起，`inside` 为入盒，`e2e` 为整场完成。中途停止可能没有完整评分。

## 故障排查

| 现象 | 检查方法 |
| --- | --- |
| 只看见示意图 | 直接打开 HTML 会进入离线练习。真实仿真请用 `./g2sky view` 或 `watch.py` 打开的会话页面 |
| `doctor` 未通过 | 检查路径、容器名、用户 UID、读写挂载、资产和本地端口。请先让上游 benchmark 能独立启动 |
| 桌面在等画面 | 看 `./g2sky status` 和 `latest/native_*.log`。若 SSH 登录需要交互密码，请先按自己的账号配置密钥或 SSH agent |
| 网页拒绝动作 | 确认是最新会话和最新画面。一次只开一个操作窗口，提交后先确认结果，避免重复发送 |
| 宽松模式校验失败 | 核对所用 GenieSim 版本。可以省略 `--relaxed` 先跑标准场景，请勿绕过兼容性检查 |

## 开发验证

在项目根目录运行。前两条不需要 GPU，第三条还需要 GenieSim 的 G2 URDF。Node.js 仅用于运行网页测试。

```bash
.venv/bin/python -m unittest discover -s tests -v
node --test tests/preview.test.js
.venv/bin/python tests/check_kinematics.py
```

本项目按[有限使用许可](./LICENSE)公开，未授权商用或再发布。GenieSim、Isaac Sim、场景资产和桌面助手请分别从各自提供方获取，适用各自的使用条款。
