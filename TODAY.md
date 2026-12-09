# 给实验室 Claude 的任务（2026-12-09 真机测试）

用户在实验室电脑上不能复制粘贴，所有指令请**一行一行**给出、让用户自己输入，越短越好。用中文回答。

## 1. 更新代码（你来做）

- 目录：`~/adr_project`，分支 `real-flight`。
- `git pull`。如果因为本地改动拉不下来（通常是 `kappa.txt` 或 `config/level2.toml`），先 `git stash` 再 `git pull`。
  **不要** `git reset --hard`，**不要**删除或改动 `flight_logs/`（里面是真机飞行记录）。
- 确认：`git log --oneline -1` 是 `418680e` 或更新；`artifacts/race_init/` 里有
  `l3_kd1_tilt1.15.npz` 和 `l3_kg6bbb_tilt1.15.npz`。
- 如果 `~/adr_project` 不存在：
  `cd ~ && git clone -b real-flight --single-branch https://github.com/Xiaolong-Li1904/adr_project.git`
- 然后完整阅读 `CLAUDE.md` 和 `LAB_DEPLOY.md`。

## 2. 检查旧飞行记录（你来做）

- `ls ~/adr_project/flight_logs/`：有文件 → 在 deploy 环境里 `FLY_DEPLOY_CMD=true ./fly.sh` 补传。
- GitHub 上目前还没有 `flight-logs` 分支 = 之前一条记录都没上传过。
- 第一次上传会问 GitHub 账号：用户名 `Xiaolong-Li1904`，密码 = GitHub token（用户自己输入，你不要保存或打印 token）。

## 3. 今天的规定

- 估计器**必须用 ukf**：`pixi run -e deploy estimator --drone_name cf2 --estimator_type ukf`
- 飞机 cf2（`level2.toml`：`id = 2`，`channel = 80`）。
- 每一圈都用 `./fly.sh` 起飞（自动记录 + 上传），不要用裸的 `python scripts/deploy.py`。
- 不要设置 `ADR_LOG_DIR`（置空会关闭记录）。
- 不要改官方文件；`--loop` 模式不在本仓库，不要加。

## 4. 飞行顺序（命令见 LAB_DEPLOY.md 第 4 节）

终端3 先做一次：`pixi shell -e deploy`，`export ADR_KAPPA_FILE=$PWD/kappa.txt`

| 步 | 网络 | κ | 设置 |
|---|---|---|---|
| 1 | f10 基线 | — | `unset ADR_RL_POLICY` |
| 2 | **l3_kd1**（最推荐） | 0 | `export ADR_RL_POLICY=artifacts/race_init/l3_kd1_tilt1.15.npz`，`echo 0 > kappa.txt` |
| 3 | l3_kd1 | 0.5 | `echo 0.5 > kappa.txt`（第 2 步稳定才做） |
| 4 | l3_kg6bbb（备选） | 0 | `export ADR_RL_POLICY=artifacts/race_init/l3_kg6bbb_tilt1.15.npz`，`echo 0 > kappa.txt` |
| 5 | l2_robust | 0 → 1 | `export ADR_RL_POLICY=artifacts/race_init/l2_robust_tilt1.15.npz`（时间够再测） |

每步之后：`./fly.sh`。飞完：
- 看 `Track time`；`cat .git/flight-logs-push.log` 最后一行是 `ok ...` = 上传成功。
- `python scripts/analyze_flight_log.py` 看 `equiv_delay_steps`，把结果告诉用户。
- 晃动、过冲、掉高 → 退回上一个稳定的网络 / κ。

安全：每次回车前确认飞机在起点、电池够、场地没人、手在 Ctrl+C 上（Ctrl+C = 急停，飞机会掉下来）。
