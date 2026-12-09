# 给实验室 Claude 的任务（2026-12-09 真机测试）

用户在实验室电脑上不能复制粘贴，所有指令请**一行一行**给出、让用户自己输入，越短越好。用中文回答。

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

## 4. 飞行顺序（命令见 LAB_DEPLOY.md 第 4 节）

终端3 先做一次：`pixi shell -e deploy`，`export ADR_KAPPA_FILE=$PWD/kappa.txt`

| 步 | 网络 | κ | 设置 |
|---|---|---|---|
| 1 | f10 基线 | — | `export ADR_RL_POLICY=artifacts/race_init/general_tilt1.0.npz`（默认网络已是 l3_kd1，f10 要显式指定） |
| 2 | **l3_kd1**（最推荐） | 0 | `export ADR_RL_POLICY=artifacts/race_init/l3_kd1_tilt1.15.npz`，`echo 0 > kappa.txt` |
| 3 | l3_kd1 | 0.5 | `echo 0.5 > kappa.txt`（第 2 步稳定才做） |
| 4 | l3_kg6bbb（备选） | 0 | `export ADR_RL_POLICY=artifacts/race_init/l3_kg6bbb_tilt1.15.npz`，`echo 0 > kappa.txt` |
| 5 | l2_robust | 0 → 1 | `export ADR_RL_POLICY=artifacts/race_init/l2_robust_tilt1.15.npz`（时间够再测） |

每步之后：`./fly.sh`。飞完：
- 看 `Track time`；`cat .git/flight-logs-push.log` 最后一行是 `ok ...` = 上传成功。
- `python scripts/analyze_flight_log.py` 看 `equiv_delay_steps`，把结果告诉用户。
- 晃动、过冲、掉高 → 退回上一个稳定的网络 / κ。

安全：每次回车前确认飞机在起点、电池够、场地没人、手在 Ctrl+C 上（Ctrl+C = 急停，飞机会掉下来）。
