<h1 align="center">SuperMimic · Booster K1</h1>
<p align="center"><strong>基于 MuJoCo Warp 的全身动作跟踪</strong><br>
22 个驱动关节 · 136,024 条训练片段 · 2,600 条测试片段</p>

<p align="center"><a href="README.md">English</a>　/　<a href="media/k1-400k.mp4">五段动作完整视频</a>　/　<a href="docs/experiment.md">训练与评估</a>　/　<a href="results/k1-400k.json">逐条测试记录</a></p>

部署代码见 [SuperMimic Deploy K1](https://github.com/stickysnack/supermimic_deploy_K1)（Private 仓库，需要访问权限）。

<p align="center"><a href="media/motion-studies.mp4"><img width="100%" src="media/hero.gif" alt="K1 舞蹈：复古迪斯科、Orange Justice 和牛仔舞"></a><br>
<a href="media/motion-studies.mp4"><strong>▶ Motion Studies · 33 秒有声主片</strong></a>　/　<a href="media/k1-400k.mp4">完整双栏回放</a></p>

从复古迪斯科的举臂到 Orange Justice 的交替屈膝，三段舞蹈都由同一套策略完成。**00:15.76** 进入牛仔舞双栏对照，左边是重定向到 K1 的参考轨迹，右边是 400k 策略控制的仿真机器人。**00:25.04** 再用半速回看 Orange Justice。

| 主片时间 | 动作 | 扣除根部平移后的位置误差 | 世界坐标足部误差 |
| --- | --- | ---: | ---: |
| 00:04 | 复古迪斯科 | 0.77 cm | 2.10 cm |
| 00:07.76 | Orange Justice | 2.14 cm | 5.02 cm |
| 00:15.76 | 牛仔舞 | 2.67 cm | 6.06 cm |

主片使用 [booster_mjlab](https://github.com/IntelligentRoboticsLab/booster_mjlab/tree/main/src/booster_mjlab/robots/booster_k1/xmls) 的分体躯干和材质，其余网格沿用训练模型。片头和片尾为半速回放。表中误差是完整测试片段的平均值，不是单步误差。[另外五段动作](media/k1-400k.mp4)提供更多双栏对照。

## 真机动作对照

| 慢走 · CMU 132_47 | 舞蹈 · LAFAN1 dance1_subject3 |
| :---: | :---: |
| ![慢走姿态对照](media/walk-telemetry.gif) | ![舞蹈姿态对照](media/dance-telemetry.gif) |
| 左：参考　右：实测姿态 | 左：参考　右：实测姿态 |

每组右侧都用早期 K1 实机实验的关节角和 IMU 姿态重建。为了比较四肢动作的时序，双方根部位置固定。这不是相机录像，也不是下方 400k 权重的实机测试，不能据此判断足底接触、位移漂移或平衡能力。

## 400k 仿真评估

2,600 条测试动作中，2,595 条没有触发根部高度或倾角终止。完成率衡量的是能否跟到结尾，落脚是否准确还要看位置误差。

| 测试指标 | 结果 |
| --- | ---: |
| 完成率 | **99.81%** |
| 平均轨迹覆盖率 | 99.89% |
| 23 个跟踪部位平均位置误差（扣除根部平移） | 1.58 cm |
| 平均位置误差（世界坐标） | 5.76 cm |
| 足部 / 手部误差（世界坐标） | 6.66 / 5.96 cm |

五次提前终止涉及踏上 50 cm 箱体及其镜像、倒立转换及其镜像，以及一次跑动转身。动作名称不能单独解释失败原因。运行 `python verify_results.py` 可以用随附的[逐条记录](results/k1-400k.json)复算指标并查看失败片段，不需要 GPU。

## 这份代码能做什么

K1 适配包括 22 关节顺序与执行器参数、基于 MJCF 的前向运动学、紧凑动作库和独立测试流程。策略分别接收 720 维历史观测和 540 维动作目标，未额外输入 9 维锚点位姿。

本仓库提供仿真训练源码、评估代码和实验记录。训练需自行准备匹配的机器人模型和动作库，重跑评估还需权重。这里没有打包原始数据、模型网格、权重或实机控制程序。仿真完成率不代表实机成功率。

## 来源与发布范围

代码参考并改编自 [CuboiLeo/SuperMimic-Reproduced](https://github.com/CuboiLeo/SuperMimic-Reproduced)，
并使用 [mjlab](https://github.com/mujocolab/mjlab)、
[booster_mjlab](https://github.com/IntelligentRoboticsLab/booster_mjlab) 的 K1 约定。
动作来源是 [BONES-SEED](https://huggingface.co/datasets/bones-studio/seed)；
感谢 BONES 团队公开动作来源和说明。这里的 K1 轨迹是**我们自行重定向生成的**，
没有把原始数据或完整重定向数据包重新分发。

| 内容 | 状态 |
| --- | --- |
| K1 SuperMimic 训练与评估源码 | 已开源 |
| 400k 评估记录和视频 | 已开源 |
| 410k 最终策略权重 | [下载 .pt · 32.7 MB](https://github.com/stickysnack/SuperMimic-K1/releases/download/v0.1.0/SuperMimic-K1-410k.pt) |
| K1 重定向动作库和重定向管线 | 未开源 |
| 原始 BONES-SEED、机器人网格和实机部署服务 | 未重新分发 |

[410k 权重](docs/experiment.md#final-policy)仅供推理和评估，不能直接续训。上方仿真视频和评估结果对应 **400k**，不代表 410k 的成绩。
请使用获授权的数据自行准备兼容的动作库。软件条款见 [MIT LICENSE](LICENSE)，
外部数据和机器人资产仍受其各自许可约束。
