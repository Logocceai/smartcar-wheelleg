# smartcar-wheelleg

22 届智能汽车竞赛「鲤跃龙门」轮腿车项目：TC377 固件与控制算法。

## 平台版本

| 项 | 版本 |
|---|---|
| 主控 | TC377 |
| IDE | AURIX Development Studio 1.10.36 |
| 逐飞库 | TC377_Library V3.4.6（commit `60adaeb`） |
| 屏幕 | IPS200 2.0" SPI |

## 根目录

| 路径 | 说明 |
|---|---|
| `code/` | 应用代码（自己写的） |
| `user/` | 逐飞框架 main 与中断 |
| `libraries/` | 逐飞库 + Infineon SDK，**只读** |
| `docs/` | 测试记录与逐飞资料，索引见 `docs/README.md` |
| `.project` / `.cproject` | ADS 工程配置，**不改工程名、不在 IDE 里改工程设置** |
| `.settings/` | Eclipse 工程设置 |
| `Lcf_Tasking_Tricore_Tc.lsl` | 链接脚本 |
| `.gitignore` | Git 忽略规则 |
| `Debug/` | 编译产物，本地生成，**不入库** |

## 红线

1. **不改工程名**：`.cproject` 的路径依赖 `${ProjName}`。
2. **不在 ADS 里改工程设置**：`.cproject` 是 154 KB XML，多人同改会产出无法人工解读的冲突。
3. **提交前确认 `Debug/` 未入库**：这是唯一会永久污染仓库的操作。
4. **`libraries/`**：注意库文件的改动要确认，统一更改。

## 上手

1. `git clone https://github.com/Logocceai/smartcar-wheelleg.git`
2. ADS：`File → Import → General → Existing Projects into Workspace`
3. root directory 选仓库根，勾 `Copy projects into workspace`，选 `wheelleg`
4. `Project → Clean`，再 `Build`
5. 期望 0 error；warning 与实测现象记录到 `docs/test/`

## 协作

- 开工先 `git pull`；编译通过后按下面的“提交与上传规范”提交，push 前需本人确认。
- 改动集中在 `code/`；`user/` 只在加中断/任务时动；`libraries/` 不动。
- 提交信息用英文 Conventional Commits，如 `feat: add imu init`。

## 提交与上传规范

1. **提交前检查**：`git status` 只包含本次改动的 `code/`、`user/`、`docs/`、`README.md`；`Debug/` 不入库。
2. **敏感配置不提交**：`code/wifi.h` 的 SSID、密码、电脑 IP 只在本地保留；提交版保持 `YOUR_WIFI_SSID` / `YOUR_WIFI_PASSWORD` / `192.168.1.100` 占位符，提交后本地恢复现场值。
3. **编码**：`.c/.h` 用 GBK + CRLF、无 BOM；`.md` 用 UTF-8。
4. **注释**：每个自写函数写中文函数头注释，包含功能、参数、返回、调用上下文、实现来源。
5. **不改**：`libraries/`、`.cproject`、`.project`、链接脚本；确需修改先商讨。
6. **提交信息**：英文 Conventional Commits，如 `feat: add servo calibration`；提交前先确认信息。
7. **push**：必须由本人明确同意；推送前确认远端为私有仓库。
8. **验证**：提交前 Clean → Build，0 error；实测现象写入 `docs/test/`。

## 重要日志

- 2026-12-11 01:05:06：今晚完成了 AI 与 ADS 工作区规范、仓库的建立、单片机初始化、屏幕测试与点亮、IMU 的初始化和映射调整；明天准备电机的驱动和初始化，开始为小车直立做准备。
- 2026-12-14：闭环速度环已完成调试，加了变化率限制后效果好很多、使用学长的五连杆差分逆解、优化完成菜单，完成后腿的零点校准
- 12.15加上了惯导和打点导航
