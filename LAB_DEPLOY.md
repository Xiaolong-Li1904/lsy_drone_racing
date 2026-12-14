# 实验室实飞手册（kappa 网络）

> 代码在两个地方，内容相同：fork `Xiaolong-Li1904/lsy_drone_racing`（`main`，实验室常用，目录 `~/lsy_drone_racing`）
> 和 `adr_project`（`real-flight`）。下文的 `~/adr_project` = 你实际 clone 的那个目录。

飞机：**cf2**（`config/level2.toml`：`id = 2`，`channel = 80`，`drone = "cf21B_500"`）。
控制器只有一个：`lsy_drone_racing/control/level2_rl_kappa_controller.py`（`level2.toml` 已设为默认，
`control_mode = "attitude"`）。换网络、调激进程度都**不用改代码**，只改环境变量和 `kappa.txt`。

## 0. 第一次在一台电脑上用（只做一次）

```bash
cd ~
git clone https://github.com/Xiaolong-Li1904/lsy_drone_racing.git      # fork（实验室用这个）
cd ~/lsy_drone_racing
# 或者：git clone -b real-flight --single-branch https://github.com/Xiaolong-Li1904/adr_project.git

git config --global user.name  "Xiaolong-Li1904"
git config --global user.email "Xiaolong-Li1904@users.noreply.github.com"
git config --global credential.helper store
```

- 没有 pixi：`curl -fsSL https://pixi.sh/install.sh | bash`，然后重开终端。
- 第一次 `pixi run -e deploy ...` 会自动安装环境（含 ROS2）并编译 `ros_ws`，需要联网，等几分钟。
- 第一次上传飞行记录时会问用户名和密码：用户名 `Xiaolong-Li1904`，密码填 **GitHub token**（不是登录密码）。
  之后不再问（token 明文存在本用户的 `~/.git-credentials`）。
  **第一圈之前先在前台输一次 token**（上传在后台进行，问密码时会卡住或混进飞行输出）：
  `./note.sh 开始测试` → `./fly.sh upload` → `git push https://github.com/Xiaolong-Li1904/adr_project.git flight-logs`
  （按提示输入用户名和 token）。之后 `cat .git/flight-logs-push.log` 最后一行 `ok ...` = 正常。
- 换另一台电脑登同一个用户：`ls ~/.git-credentials` 和代码目录都在 → 什么都不用做；
  不在（用户目录不共享）→ 重新做本节。
- 已经 clone 过：在代码目录里 `git pull` 更新代码。拉不下来（本地改过 `kappa.txt` 等）→ `git stash` 再 `git pull`，
  之后 `echo 0 > kappa.txt`。**不要** `git reset --hard`，**不要删** `flight_logs/`。

可选，确认这台电脑能跑：`pixi run python scripts/sim.py --config level2.toml --n_runs 1`，最后 `Finished: True` 即可。

## 1. 三个终端（每个都先 `cd ~/adr_project`）

```bash
# 终端1: Vicon → ROS2（一直开着）
pixi run -e deploy mocap
```

```bash
# 终端2: 状态估计器（一直开着）。名字 = cf + id，不补 0
pixi run -e deploy estimator --drone_name cf2 --estimator_type ukf
```

- **必须加 `--estimator_type ukf`**（部署规定用 ukf）。不加时默认是 `diff`，不要用。
  一天里只用 ukf，不要中途换（飞行记录里不会存这一项）。
- 估计器是官方依赖包（drone-estimators，装在 `.pixi/` 里），**不改它的代码**。
- 一直停在 `Waiting for initial measurement` = Vicon 没看到飞机（Vicon 软件里勾选 cf2）。

```bash
# 终端3: 起飞。前 4 行每次打开终端只做一次
pixi shell -e deploy
export ADR_RL_POLICY=artifacts/race_init/l3_kd1_tilt1.15.npz
export ADR_KAPPA_FILE=$PWD/kappa.txt
echo 0 > kappa.txt

./fly.sh                     # 每一圈只输入这一行（回车即起飞）
```

- `pixi shell -e deploy` = 让这个终端进入 deploy 环境（提示符前出现 `(lsy_drone_racing:deploy)`）。
  只在打开终端时做一次；换网络、改 kappa、连飞多圈都**不用重新进**。关了终端或 `exit` 后要重新进并重新 `export`。
- `./fly.sh` = 官方 `python scripts/deploy.py --config level2.toml` + 飞完自动上传飞行记录。
  两者二选一，**不要写在一起**。用官方命令也能飞，但只有 `.npz` 记录（存本地，事后 `./fly.sh upload` 补传），
  没有终端输出、`flights.csv` 和 rosbag —— **今天每圈都用 `./fly.sh`**。
- 注意是 `./fly.sh`（点、斜杠），不是 `.fly.sh`。
- **`./fly.sh` 回车就起飞，没有确认**：输入前先 `echo $ADR_RL_POLICY; cat kappa.txt` 看清网络和 kappa。
  飞行指令只由人手动输入，AI 助手不运行 `./fly.sh`。

- **rosbag 每圈自动录、自动上传**（`./fly.sh` 里，不用另开终端）：起飞前 1.5 秒开始录全部 ROS 话题
  （Vicon 原始数据、估计器输出、发给飞机的指令、tf…），deploy 结束后停止，存到 `flight_logs/bags/<日期>_<时间>/`，
  和 `.npz` 一起上传。mcap + zstd 压缩，按 50 MB 分文件（GitHub 单文件上限 100 MB）。
  - 需要终端3 在 `pixi shell -e deploy` 里（`ros2` 才能用）；否则打印 WARNING，照常起飞，只是这一圈没有 bag。
  - 录制在独立进程组：飞行中按 Ctrl+C 只急停飞机，bag 会正常收尾。
  - 第一圈飞完检查：`ls flight_logs/bags/`，以及 `cat flight_logs/bags/*_record.txt` 有没有报错。
  - 关掉：`export FLY_BAG=0`。
- 可选备份（一般不需要）：终端4 `./bag.sh` 整场录一个大 bag，存 `bags/`，只在本地、不上传；`./bag.sh --topics` 列出话题。

## 2. 按下回车后会发生什么（和官方完全一样）

1. 检查门/柱子位置（摆偏太多 → 报错退出，不起飞）
2. 检查飞机是否在起点附近（不在 → 报错退出，不起飞）
3. 连接飞机、解锁电机（1–2 秒）
4. **网络立刻开始控制，飞机直接起飞并比赛**（没有确认，也没有先悬停）
5. 结束：
   - 过完最后一个门 → 自动飞回起点上方，然后停桨。终端打印 `Track time: x.xxx s`
   - **Ctrl+C → 立即急停，电机停转，飞机会掉下来**（不飞回起点）
   - 撞了 / 飞出边界 / 断线 → `Task not completed`

用时 = 从网络发出第一个指令到穿过**最后一个门**（门顺序 `gate_order = [1, 2, 3, 4, 2]`，共 5 次过门，2 号门过两次）。

**按回车前**：飞机在起点、电池够（红灯闪 = 够，红灯常亮 = 没电）、场地没人、手放在 Ctrl+C 上。

**命令一次只粘贴一行。** 本手册里连着写的几行 `./fly.sh` 是“每圈输入什么”，整段粘贴会一圈结束马上开始下一圈。

## 3. 切换网络

在终端3改 `ADR_RL_POLICY`，下一次 `./fly.sh` 生效（不用重启终端1/2，不用重新 `pixi shell`）：

```bash
export ADR_RL_POLICY=artifacts/race_init/l2_delay1_tilt1.15.npz
echo 0 > kappa.txt
./fly.sh
```

| 网络 (`artifacts/race_init/`) | 说明 |
|---|---|
| `l3_kd1_tilt1.15.npz` | **2026-12-09 新，最推荐，默认网络**（不设 `ADR_RL_POLICY` 时用它）（原名 KD1_level3_kappa_policy_3000）。L3 通用 κ 网络（随机赛道训练，不限于 level2）。κ ≤ 0.5 倾角上限 1.0 rad，κ > 0.5 逐步放宽到 1.15。level2 赛道、延迟 0.45–0.75 步：κ 0 97 %/5.40 s，κ 0.5 96 %/5.23 s。L3 3000 条赛道 98.9 %/5.75 s（f10 98.6 %/5.87 s）；延迟 1.5 步 97.6 %（f10 95.8 %） |
| `l3_kg6bbb_tilt1.15.npz` | **2026-12-09 新，备选**（原名 KG6bbb_level3_kappa_policy_3000）。L3 通用 κ 网络，L2 风格赛道上最稳。倾角规则同 l3_kd1 |
| `l2_kp1_tilt1.15.npz` | （= kP1_level2_policy_12000）L2 专用，仿真里最快。按真机等效延迟约 **0.6 步**训练（延迟 0.4–0.8 步、推力 ±10 %）。延迟 0.6：kappa 0 98 %/3.84 s，kappa 1 93 %/3.64 s（比 l2_delay1 快约 0.25 s）。推力偏差超过 ±10 % 时退回 l2_robust |
| `l2_robust_tilt1.15.npz` | （= kFclr_level2_policy_4500）L2 专用，κ 0→1。延迟 0–2 步都训练过（kappa 1：无延迟 97 %/3.94 s，延迟1 98 %/4.07 s，延迟2 90 %/4.29 s） |
| `l2_delay1_tilt1.15.npz` | 专门针对 **1 步延迟**（20 ms）（kappa 0→1：100 %/4.11 → 99 %/3.88 s）；**无延迟时 kappa 1 只有 62 %**；延迟 0.6 时这一系 kappa 1 约 82 % |
| `general_tilt1.0.npz` | （= f10_policy_1500）通用保底基线（2026-12-09 前是默认网络）（level2、延迟 0.45–0.75：97 %/5.62 s），kappa 对它无效 |
| `l2_risky_tilt1.4.npz` | 倾角上限 1.4 rad，超过真机能维持高度的 1.15，kappa > 0.5 可能掉高，慎用 |

- 确认当前设置：`echo $ADR_RL_POLICY; cat kappa.txt`（`./fly.sh` 第一行也会打印 `[fly] policy=... kappa=...`）
- 只飞一次某个网络：`ADR_RL_POLICY=artifacts/race_init/general_tilt1.0.npz ./fly.sh`
- 回到默认网络（l3_kd1）：`unset ADR_RL_POLICY`
- 改代码里的默认网络：`level2_rl_kappa_controller.py` 的 `default_policy`（环境变量优先）。
- 文件名里的 `tilt` = 最大倾角（rad）。`l2_*` 网络是在 `level2.toml` 的赛道上训练的，**不要改门和柱子的位置**；
  `l3_*` 和 `general` 是随机赛道上训练的通用网络。
- 原始训练名（kFclr、kD1、kP1 等）和完整测试数据见 `artifacts/race_init/README.txt`。

## 4. 调激进程度 kappa（0 = 最稳，1 = 最快）

```bash
echo 0.3 > kappa.txt && ./fly.sh
```

`kappa.txt` 每次 `./fly.sh` 开始时读取。建议 0 → 0.3 → 0.5 → 0.7 → 1.0，每档飞稳再加；**换网络时 kappa 回到 0**。
优先级：`ADR_KAPPA_FILE` 文件 > 环境变量 `ADR_KAPPA` > 默认 0。

### 飞行计划（2026-12-09 确定）：每个网络 2 圈，κ = 0，结果不论都飞完、都上传

| 圈 | 网络 |
|---|---|
| 1–2 | `general_tilt1.0.npz`（f10 基线） |
| 3–4 | `l3_kd1_tilt1.15.npz` |
| 5–6 | `l3_kg6bbb_tilt1.15.npz` |
| 7–8 | `l2_robust_tilt1.15.npz` |
| 9–10 | `l2_kp1_tilt1.15.npz` |
| 11–12 | `l2_delay1_tilt1.15.npz` |
| 13–14 | `l2_risky_tilt1.4.npz`（最后） |

每个网络：先输一次 `export ADR_RL_POLICY=artifacts/race_init/<网络>`，然后 `./fly.sh` 两次（一次一行）。
`kappa.txt` 全程 = 0。坠毁 / 没完成也照样记录上传，摆回起点继续；只有飞机损坏或安全问题才停。
时间不够就按顺序飞到哪算哪。每圈后 `./note.sh 第N圈 结果 电池...`。

以后挑 l2 网络的参考（延迟见第 5 节 `equiv_delay_steps`）：约 0.4–0.8 步 → `l2_kp1`；约 1 步 → `l2_delay1`；接近 0 或 ≥ 1.5 → `l2_robust`。
（以后挑网络用；今天按上面的计划全部飞完，不因结果退回或跳过。）

连续多圈的 `--loop` 模式目前只在训练那台电脑的本地仓库里（改了官方 `deploy.py` / `real_race_env.py`），**本仓库没有**。

## 5. 飞行记录和上传

- 每次飞行自动记录全部数据（每步：时间、位置/速度/姿态/角速度、门和柱子、网络输入/输出、发出的指令），
  飞完或 Ctrl+C 时存到 `flight_logs/<日期>_<时间>_<网络>_k<kappa>.npz`（约 80 KB）。不影响控制（每步 +0.05 ms）。
  用官方命令飞也会记录。`export ADR_LOG_DIR=` 置空可关闭（**不要关**）。
  记录里的 meta 还会写结束方式：`end`（terminated / truncated；没有 = Ctrl+C）、`end_n_gates_passed`、`finished_track`。
- `./fly.sh` 每圈另外自动保存：
  - `flight_logs/<日期>_<时间>_console.txt`：这一圈终端的全部输出（含 `Track time` / `Task not completed` / 警告）
  - `flight_logs/flights.csv`：每圈一行（时间、网络、kappa、估计器、退出码、结果、对应文件）。估计器列默认写 `ukf`。
- `./fly.sh` 还会用 `scripts/deploy_cflog.py`（= 官方 deploy.py + 记录，不改官方文件）记录飞机内部数据：
  - `flight_logs/<时间>_<飞机>_cf.npz`：从连接到断开全程，50 Hz：电池电压、推力指令、4 个电机 PWM（补偿前/后）和实测转速（无刷电调回传）、
    IMU（加速度计、陀螺仪）、机载姿态估计和设定值、Mellinger 控制器内部量、机载状态估计；10 Hz：系统状态、无线电信号；
    还有固件版本和**全部固件参数**。
  - `flight_logs/<时间>_meta.json`：代码版本（git 提交、未提交的改动、策略和配置的 sha256）、全部 `ADR_*`/`FLY_*` 变量、
    配置文件全文、飞机（cf1 / cf2 都行，自动识别）、电池编号、起飞时 mocap 测到的门和柱子 + 给控制器的标称位置。
  - `flight_logs/<时间>_git.diff`：有未提交的代码改动时才有。
  - 起飞前终端打印 `[cflog] battery at rest: 4.05 V`（低于 3.8 V 提示换电池，不拦截），
    落地后打印电压最低值、电机饱和比例、每个日志块收到/应收的样本数（收到明显少于应收 = 无线电太忙）。
  - **记录量可调**（无线电越忙，指令越可能晚到）。档位 `export FLY_CFLOG=...`：
    `full`（默认，约 360 包/秒）、`lite`（控制器内部量和机载估计降到 10 Hz，约 230 包/秒）、
    `min`（只记电池和电机，约 100 包/秒）、`0`（完全用官方 deploy.py，不记机载数据）。
    单独调某一组（Hz，0 = 不记，最高 100）：`export FLY_CFLOG_HZ="imu=100,estimate=0"`；
    组名：power motors imu attitude ctrl estimate system。起飞前终端会打印实际的块数、包/秒和各组频率。
  - 出现新的 `Controller execution time exceeded` 警告、或落地后“收到/应收”明显偏少 → 降一档（`lite` → `min`）。
  - **正式计成绩的尝试建议用 `min` 或 `0`**；测试时用 `full`。
- **换电池后输入一次** `export FLY_BAT=<电池编号>`（电池上贴号），写进 flights.csv 的 battery 列和 meta.json。
  flights.csv 另有 drone 列（cf1 / cf2）。
- 手动备注（电池、发生了什么）：`./note.sh 电池红闪 擦到2号门` → 追加到 `flight_logs/notes.txt`；`./note.sh` 查看全部。
- `./fly.sh` 飞完把 `flight_logs/` 里的全部文件提交到本地 `flight-logs` 分支，并在后台推到
  **adr_project 的 `flight-logs` 分支**（固定这个仓库，不管从哪 clone 的；代码分支不受影响）。
- 上传失败（没网、token 不对）不影响飞行，下次 `./fly.sh` 一起补传。状态：`cat .git/flight-logs-push.log`（最后一行 `ok 时间` = 成功）。
- 只上传不起飞（备注之后、或用官方命令飞过的）：`./fly.sh upload`
- 手动补传：`git push https://github.com/Xiaolong-Li1904/adr_project.git flight-logs`
- 每圈的 rosbag 在 `flight_logs/bags/`，同样每圈自动上传（见第 1 节）。> 95 MB 的单个文件不上传、只留本地（会打印 WARNING）。
- **上传只去 `adr_project` 的 `flight-logs` 分支**，不会推到 fork（fork 只放代码）。
- **全部飞完**：最后的备注 `./note.sh ...` → `./fly.sh upload` → `cat .git/flight-logs-push.log` 看到 `ok` 再关电脑。

看结果 / 估计真机延迟：

```bash
python scripts/analyze_flight_log.py              # flight_logs/ 下全部记录，每次飞行一行 + 中位数
```

`equiv_delay_steps` = 相当于仿真里几步延迟（训练 delay 同一单位，1 步 = 20 ms，误差约 ±0.3 步；
仿真验证 0/1/2 步 → 0.00/1.02/1.90）。`duration_s` 比 `Track time` 少约 1 步。
`loop_steps_over_25ms` > 0 = 控制循环卡顿。

## 6. 起飞前检查

- `level2.toml`：`id = 2`，`channel = 80`
- RViz 里能看到 `cf2`（看不到 = Vicon 里没勾选）
- 终端2 在打印频率信息
- 电池、场地、Ctrl+C
- 终端2 用的是 `--estimator_type ukf`
- `echo $ADR_RL_POLICY` 和 `cat kappa.txt`（空 = 默认网络 l3_kd1）
- `pwd` 是代码目录（`~/lsy_drone_racing` 或 `~/adr_project`；在别的文件夹起飞 = 不是我们的网络，也没有记录）
- 不摆门空飞练习：`level2.toml` 里 `real_track_objects = false`
- 摆门参考：`python scripts/nominal_frame_publisher.py --config level2.toml`，RViz 添加 MarkerArray `/nominal_frames`

## 7. 换飞机

改 `config/level2.toml` 的 `id` / `channel`，终端2 的 `--drone_name` 改成 `cf<id>`（不补 0：`id = 2` → `cf2`）。

## 8. 本地仿真（Windows 也能跑）

```powershell
$env:ADR_RL_POLICY = "artifacts/race_init/l2_robust_tilt1.15.npz"
$env:ADR_KAPPA = "0.5"
pixi run python -W ignore scripts/sim.py --config level2.toml --render True --n_runs 3
```

仿真用时按“步数 ÷ 50 Hz”，也停在最后一个门。真机部署（`-e deploy`）只能在 Linux 上。

## 9. 系统辨识飞行（推力上限、推力-电压、响应、延迟）

一趟约 100 s，在场地内起飞点上方飞，不过门。和比赛网络走同一条指令链（姿态模式 → force2pwm → 固件电池补偿 → 电机），
所以测到的就是网络实际能拿到的推力。**和平常一样由人按回车起飞，Ctrl+C 急停。**

```bash
export FLY_BAT=3                                  # 电池编号（必填，推力-电压关系要靠它）
./fly.sh --controller sysid_controller.py         # 默认全部模块 A,B,C,D,E,F,G,H,I,A
```

| 模块 | 内容 | 看什么 |
|---|---|---|
| A | 0.9 m 悬停 5 s（开头结尾各一次） | 悬停推力、悬停电压、前后漂移 |
| B | 推力阶梯 0.5…1.0 × 最大，每级 0.25 s | 指令 → 实际推力曲线、上限 |
| C | 悬停中突然满推力 0.15/0.25/0.30 s | 电压跌落、电机上升时间 |
| D | 1.1 m 附近满/最小推力 bang-bang 3 s | 持续大负载下电压 |
| E | 推力切到最小 0.15/0.25 s | 电机下降时间 |
| F | 从 1.6 m 自由下落 0.20/0.27/0.33 s 再满推力刹车 | 比赛里的失败场景：真实上限能否刹住 |
| G | 朝最空的方向 30°/45° 倾斜满推力 0.2 s（空间不够自动跳过） | 倾斜时推力余量 |
| H | 横滚/俯仰 ±10°/±20°、偏航 ±30° 阶跃 | 姿态环、惯量 |
| I | 5 次 ±6° 0.08 s 横滚脉冲 | 端到端延迟 |

每个模块逐级加码，上一级离安全边界太近就不再加码。每一步都检查：0.30 m < z < 1.85 m、离测试点水平距离、
倾角 < 55°、下降速度 < 3.2 m/s、离门/障碍物/场地边界距离；任何一项越界 → 停止该模块、回测试点悬停、
做最后一次 A、结束（deploy 照常回起点降落）。

环境变量：
- `ADR_SYSID_MODULES="A,B,C,A"`：只飞部分模块（例如先飞一趟温和的，再飞 F/G）
- `ADR_SYSID_XY="-1.5,0.75"`：测试点（默认起飞点正上方）
- `ADR_SYSID_THRUST_MAX_FRAC=0.9`：所有开环推力封顶（第一趟不放心可以先 0.9）

建议顺序：满电先飞 `A,B,C,A`（看推力上限）→ 全套 → 同一块电池接着再飞全套直到低电（推力-电压关系）。
cf1、cf2 各至少一趟。

记录：`flight_logs/<stamp>_sysid.npz`（每步位置/速度/姿态/指令/阶段）+ 机载记录 `<stamp>_<drone>_cf.npz`
（电压、PWM、RPM 等），和平时一样自动上传。分析：

```bash
python scripts/analyze_sysid.py flight_logs/<stamp>_sysid.npz            # 自动找同一 stamp 的机载记录
python scripts/analyze_sysid.py <real>_sysid.npz --sim <sim>_sysid.npz   # 和仿真对比
```

仿真里先试（Windows 也行，不渲染）：`pixi run python scripts/sysid_sim.py --thrust-scale 0.86 --delay 1`
