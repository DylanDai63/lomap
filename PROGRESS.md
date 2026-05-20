# LOMAP × VLFM-LTL 集成进度

**目标**：让 LOMAP（Py2.7）把 LTL 公式离线翻成 FSA YAML，再由 VLFM-LTL（Py3.9）在线加载执行。

**当前里程碑**：✅ Py2.7 离线生成 YAML 已打通

---

## 环境信息

| 项目 | 值 |
|---|---|
| 机器 | Win11 + WSL Ubuntu（用户 `dylan_ubuntu`） |
| 项目路径 (Windows) | `E:\Project_pycharm\lomap-fsa\lomap\` |
| 项目路径 (WSL) | `/mnt/e/Project_pycharm/lomap-fsa/lomap/` |
| 工作分支 | `claude/demo-fsa-generator-n10m2` |
| Python 2.7 env | `~/miniconda3/envs/lomap/` (Python 2.7.18) |
| Spot 二进制 env | `~/miniconda3/envs/spot-bin/` (Python 3.11 + spot 2.15.1) |
| IDE | PyCharm Community（暂不配 WSL 解释器，用命令行跑） |

---

## 已完成

### 1. 仓库与 SSH

- WSL 里没 SSH key → 从 Windows 拷贝 `~/.ssh/id_ed25519` / `id_rsa` 进 WSL `~/.ssh/`，`chmod 600`
- `ssh -T git@github.com` 通过
- `git clone git@github.com:DylanDai63/lomap.git` 成功
- 切到分支 `claude/demo-fsa-generator-n10m2`

### 2. Python 2.7 环境

```bash
conda create -n lomap python=2.7 -c conda-forge -y
conda activate lomap
conda install -c conda-forge -y "networkx=1.11" pyyaml six numpy
```

已装：
- networkx 1.11
- pyyaml 5.3.1
- six 1.16.0
- numpy 1.16.5

### 3. Spot（`ltl2tgba` 命令）

conda-forge 的 spot 强制要 Python 3，跟 Py2.7 环境冲突。解决：另开一个 env 装，**软链二进制**到 lomap env。

```bash
conda create -n spot-bin -c conda-forge -y python=3.11 spot
ln -sf ~/miniconda3/envs/spot-bin/bin/ltl2tgba ~/miniconda3/envs/lomap/bin/ltl2tgba
ln -sf ~/miniconda3/envs/spot-bin/bin/ltl2dstar ~/miniconda3/envs/lomap/bin/ltl2dstar
```

验证：
```bash
ltl2tgba --version          # ltl2tgba (spot) 2.15.1
ltl2tgba -B -D -s -f 'F a'  # 输出 neverclaim
```

### 4. FSA 生成测试

公式：`F(chair && F(bed && F toilet))`

```bash
cd /mnt/e/Project_pycharm/lomap-fsa/lomap/tools
python generate_fsa.py --formula "F(chair && F(bed && F toilet))" --output task_fsa.yaml -v
```

输出 `task_fsa.yaml`（3014 字节）：
- States: 4 (`T0_init`, `T0_S1`, `T0_S2`, `accept_all`)
- Transitions: 10
- Propositions: `chair`, `bed`, `toilet`

YAML 路径：`E:\Project_pycharm\lomap-fsa\lomap\tools\task_fsa.yaml`

也跑通了 `tools/fsa.py`（脚本里的硬编码公式 `F(take_salt & F(open_salt & F pour_salt))`）。

---

## 当前能力

- ✅ 任意 LTL 公式 → YAML（命令行）
- ✅ 支持目标集：chair / bed / toilet / couch / tv（以及任意 LTL 命题）
- ✅ YAML 包含：states / transitions / initial_state / accepting_states / propositions / guard 表达式

## 已知限制

- ❌ PyCharm Community **不能**配 WSL interpreter（Pro 独占功能），目前只能在 WSL 终端命令行跑
- ❌ `task_fsa.yaml` 用了 Py2 风格的 `!!python/unicode` 标签，Py3 端加载时需要 `yaml.UnsafeLoader` 或自定义构造器（`fsa_runner_py3.py` 据说已处理）

---

## 下一步待办

- [ ] Py3.9 端验证：建 Py3.9 conda env，跑 `fsa_runner_py3.py` 加载 `task_fsa.yaml`，确认 `should_stop_for_target` / `update` / `is_task_complete` 三个接口工作正常
- [ ] 跑几个不同形态的 LTL 压力测试（顺序 / 任意顺序 / 否定约束 / 5 目标）
- [ ] 把 `fsa_runner_py3.py` + 生成好的 yaml 接入 vlfm-ltl 实际项目
- [ ] （可选）IDE 改用 VS Code + WSL 扩展，免费获得 Run/Debug

---

## 关键命令速查

```bash
# 进入工作环境
conda activate lomap
cd /mnt/e/Project_pycharm/lomap-fsa/lomap/tools

# 生成 yaml
python generate_fsa.py --formula "<LTL>" --output task_fsa.yaml -v

# 例：示例脚本
python fsa.py

# 验证 spot
ltl2tgba -B -D -s -f 'F a'
```
