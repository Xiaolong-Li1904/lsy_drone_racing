# 给实验室 Claude 的任务（2026-12-09 真机测试）

用户在实验室电脑上不能复制粘贴，所有指令请**一行一行**给出、让用户自己输入，越短越好。用中文回答。

**绝对不要自己起飞**：你**永远不能运行** `./fly.sh`（不带 upload）、`python scripts/deploy.py`，或任何会连接/解锁飞机的命令，
也不要用 `FLY_DEPLOY_CMD` 绕过。起飞只能由用户自己在终端3输入 `./fly.sh`，再看确认提示后按回车。
`fly.sh` 没有终端时会拒绝起飞（REFUSED）。你可以运行的：`git pull/stash/log/status`、`ls`、`cat`、
`python scripts/analyze_flight_log.py`、`./note.sh ...`、`./fly.sh upload`（只上传，不起飞）。

## 1. 更新代码（你来做）

- 用户在实验室是从 **fork `https://github.com/Xiaolong-Li1904/lsy_drone_racing`（分支 `main`）** 拉代码的；
  它和 `adr_project` 的 `real-flight` 分支是同一份代码。先找到这台电脑上那个 clone 的目录
  （`git remote -v` 显示 `Xiaolong-Li1904/lsy_drone_racing`，常见是 `~/lsy_drone_racing`），下面所有命令都在那个目录里做；
  本文件和 LAB_DEPLOY.md 里写的 `~/adr_project` 都换成那个目录。
- 飞行记录不管从哪个仓库 clone，都会上传到 `adr_project` 的 `flight-logs` 分支（`fly.sh` 里固定），不用改。
- `git pull`。如果因为本地改动拉不下来（通常是 `kappa.txt` 或 `config/level2.toml`），先 `git stash` 再 `git pull`。
  **不要** `git reset --hard`，**不要**删除或改动 `flight_logs/`（里面是真机飞行记录）。
- 确认：`artifacts/race_init/` 里有 `l3_kd1_tilt1.15.npz` 和 `l3_kg6bbb_tilt1.15.npz`，
  根目录有 `fly.sh`、`note.sh`、`bag.sh`（`ls -l *.sh` 应该是可执行的 `-rwxr-xr-x`）。
- 如果这台电脑上还没有 fork 的 clone：
  `cd ~ && git clone https://github.com/Xiaolong-Li1904/lsy_drone_racing.git`（目录 `~/lsy_drone_racing`）
- 然后完整阅读 `CLAUDE.md` 和 `LAB_DEPLOY.md`。

## 2. 检查旧飞行记录（你来做）

- 看 `flight_logs/` 有没有文件（当前目录，以及以前用过的 `~/adr_project/flight_logs/` 如果存在）：
  有 → 在对应目录里 `./fly.sh upload` 补传（只上传，不起飞）。
- GitHub 上目前还没有 `flight-logs` 分支 = 之前一条记录都没上传过。
- **起飞前先把上传账号弄好**：`ls ~/.git-credentials` 不存在 → 上传在后台进行，问密码时会卡住或混进飞行输出。
  所以第一圈之前：`./note.sh 开始测试` → `./fly.sh upload` → 再在前台手动推一次
  `git push https://github.com/Xiaolong-Li1904/adr_project.git flight-logs`，
  按提示输入用户名 `Xiaolong-Li1904`、密码 = GitHub token（用户自己输入，你不要保存或打印 token）。
  之后 `cat .git/flight-logs-push.log` 最后一行 `ok ...` = 上传正常。

## 3. 今天的规定

- 估计器**必须用 ukf**：`pixi run -e deploy estimator --drone_name cf2 --estimator_type ukf`
- 飞机 cf2（`level2.toml`：`id = 2`，`channel = 80`）。
- 每一圈都用 `./fly.sh` 起飞（自动记录 + 上传），不要用裸的 `python scripts/deploy.py`。
- 不要设置 `ADR_LOG_DIR`（置空会关闭记录）。
- 不要改官方文件；`--loop` 模式不在本仓库，不要加。

## 3b. 记录（全部自动，除了备注）

- `./fly.sh` 每圈自动保存并在飞完后上传：`.npz`（每步数据）、`<时间>_console.txt`（终端输出）、`flights.csv`（每圈汇总）、
  **rosbag**（`flight_logs/bags/<时间>/`，全部 ROS 话题，起飞前 1.5 s 开始录）。不需要终端4。
- **第一圈飞完检查 rosbag 真的录到了**：`ls flight_logs/bags/` 有新目录，`cat flight_logs/bags/*_record.txt` 没有报错。
  如果 `fly.sh` 打印 `ros2 not found` = 终端3 不在 `pixi shell -e deploy` 里。bag 出问题不影响飞行，告诉用户即可。
- 上传只去 `adr_project` 的 `flight-logs` 分支（不是 fork）。
- **每圈飞完问用户一句**：电池怎样、发生了什么，然后给他一条短命令，例如 `./note.sh 电池红闪 正常完成`。
  备注会跟下一圈一起上传；最后一圈之后用 `./fly.sh upload` 再传一次。

## 4. 飞行计划（用户已确定，2026-12-09）：每个网络飞 2 圈，κ 全部 = 0

**不管结果如何（完成、Task not completed、撞门、坠毁）都按顺序飞完、都记录上传，不因为结果跳过或改顺序。**
只有两种情况停下来问用户：飞机/桨损坏需要修，或者有安全问题。

终端3 先做一次：`pixi shell -e deploy`，`export ADR_KAPPA_FILE=$PWD/kappa.txt`，`echo 0 > kappa.txt`

| 圈 | 网络 | 换网络时输入（每个网络只输一次，然后 `./fly.sh` 两次） |
|---|---|---|
| 1–2 | general（f10 基线） | `export ADR_RL_POLICY=artifacts/race_init/general_tilt1.0.npz` |
| 3–4 | l3_kd1 | `export ADR_RL_POLICY=artifacts/race_init/l3_kd1_tilt1.15.npz` |
| 5–6 | l3_kg6bbb | `export ADR_RL_POLICY=artifacts/race_init/l3_kg6bbb_tilt1.15.npz` |
| 7–8 | l2_robust | `export ADR_RL_POLICY=artifacts/race_init/l2_robust_tilt1.15.npz` |
| 9–10 | l2_kp1 | `export ADR_RL_POLICY=artifacts/race_init/l2_kp1_tilt1.15.npz` |
| 11–12 | l2_delay1 | `export ADR_RL_POLICY=artifacts/race_init/l2_delay1_tilt1.15.npz` |
| 13–14 | l2_risky（最后，倾角大、可能掉高） | `export ADR_RL_POLICY=artifacts/race_init/l2_risky_tilt1.4.npz` |

- κ 全程保持 0（`cat kappa.txt` = 0），不要改。
- 14 圈、实验室约 1 小时：每圈（摆回起点 + 起飞 + 备注）尽量 3–4 分钟内。提前提醒用户换电池。
  时间不够时，按上表顺序飞到哪算哪，没飞到的告诉用户。
- 用户输入 `./fly.sh` 后会显示 `[fly] policy=... kappa=...` 和确认提示：网络对 → 按回车起飞；不对 → 输入 `n` 回车取消。
  第一圈时确认这个提示确实出现了（如果没有提示就直接起飞了，马上告诉用户，可能 fly.sh 不是最新版）。
- 坠毁 / 没完成：这一圈的记录照样保存上传（`fly.sh` 自动做）。把飞机摆回起点，检查桨，继续下一圈。

每圈飞完（你来做，尽量快）：
- 告诉用户 `[fly] result:` 那一行（Track time 或 Task not completed）。
- 问一句发生了什么 / 电池，给一条短命令：`./note.sh 第N圈 网络名 结果 电池...`
- 每个网络两圈飞完后：`python scripts/analyze_flight_log.py` 看 `equiv_delay_steps`，简短告诉用户。
- 偶尔看 `cat .git/flight-logs-push.log` 最后一行是 `ok ...`；不是就告诉用户（下一圈会自动补传）。

全部飞完：`./note.sh 结束` → `./fly.sh upload` → 确认 push log 是 `ok` 再关电脑。

安全：每次回车前确认飞机在起点、电池够、场地没人、手在 Ctrl+C 上（Ctrl+C = 急停，飞机会掉下来）。
