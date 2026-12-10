# smartcar-wheelleg

22 届智能汽车竞赛「鲤跃龙门」轮腿车项目：TC377 固件与控制算法。

## 平台版本

| 项 | 版本 |
|---|---|
| 主控 | TC377 |
| IDE | AURIX Development Studio 1.10.36 |
| 逐飞库 | TC377_Library V3.4.6（commit `60adaeb`） |
| 屏幕 | IPS200 2.0" SPI |

## 目录

| 路径 | 说明 |
|---|---|
| `code/` | 应用代码（自己写的） |
| `user/` | 逐飞框架 main 与中断 |
| `libraries/` | 逐飞库 + Infineon SDK，**只读** |
| `.project` / `.cproject` | ADS 工程配置，**不改工程名、不在 IDE 里改工程设置** |
| `Lcf_Tasking_Tricore_Tc.lsl` | 链接脚本 |
| `推荐IO分配.txt` | 逐飞推荐的引脚分配 |
| `尽量不要使用的引脚.txt` | 引脚避坑清单 |

## 红线

1. **不改工程名**：`.cproject` 的路径依赖 `${ProjName}`。
2. **不在 ADS 里改工程设置**：`.cproject` 是 154 KB XML，多人同改会产出无法人工解读的冲突。
3. **提交前确认 `Debug/` 未入库**：这是唯一会永久污染仓库的操作。
4. **`libraries/` 只读**：升级库由一人执行、单独提交，其他人只 pull。

## 上手

1. `git clone https://github.com/Logocceai/smartcar-wheelleg.git`
2. ADS：`File → Import → General → Existing Projects into Workspace`
3. root directory 选仓库根，勾 `Copy projects into workspace`，选 `wheelleg`
4. `Project → Clean`，再 `Build`
5. 期望 0 error；warning 与实测现象记录到 `docs/test/`

## 协作

- 开工先 `git pull`，编译通过就 `git push`，不攒一整天——改动越大冲突越难解。
- 改动集中在 `code/`；`user/` 只在加中断/任务时动；`libraries/` 不动。
- 提交信息用英文 Conventional Commits，如 `feat: add imu init`。

## 当前阶段

2026-12-10：仓库与 ADS 工程骨架建立；下一步基础初始化与 IPS200 菜单。