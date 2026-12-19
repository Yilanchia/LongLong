# Project LongLong · 龙龙

**能不能把会点头、挥手、摆尾的龙娘，装进 30～35 cm 高的身体里？**

我正在做一台桌面尺寸的具身智能机器人。希望她有银白长发、浅紫色眼睛、白色龙角、双翼和鳞片尾巴，能听见声音、看向说话的人，再用动作回应。

**当前进度：机械 CAD 与运动学研究。** 还没有可运行的整机，也没有验证独立行走、语音或视觉交互。代码和模型使用 AI 辅助开发，欢迎独立复算。

[参与研发](CONTRIBUTING.md) · [支持首轮打样](SUPPORT.md) · [English](#english)

![屈膝时骨盆下降，后裙需要留出收褶空间](mechanical/assemblies/leg_fit.svg)

### 从一个具体问题开始

325 mm 方案里，双脚固定、屈膝增加 60° 时，骨盆会下降约 11.73 mm。若裙边初始离地 4.33 mm，想留出 1 mm 间隙，就需要收起约 8.40 mm 的后裙。怎么让龙龙蹲下时不踩裙子，站起来时又恢复原来的轮廓？

### 首批公开内容

| 入口 | 可以检查什么 |
| --- | --- |
| [骨架坐标](mechanical/skeleton/frame.csv) · [候选轴](interfaces/axes.csv) | 300 / 325 / 350 mm 三档比例。轴数不等于电机数量 |
| [尾段装配 STEP](mechanical/assemblies/tail_cad/assembled.step) · [参数](mechanical/assemblies/tail_cad/parameters.json) | 套筒、D 形插芯、横销和定位环。防脱性能尚未实测 |
| [下肢 CAD 源码](tools/leg_cad.py) · [姿态检查](mechanical/assemblies/leg_cad/pose_check.csv) | 27 个被动实体，7 个双足固定样点。未包括驱动器、鞋壳和衣料 |
| [已知碰撞](mechanical/assemblies/hip_cad/medial_check.csv) | 两腿内收时的膝端干涉，可用于验证检测程序 |

### 本地复现

在仓库副本根目录运行。脚本会重写对应的生成结果。以下计算仅需 Python 标准库。

```sh
python -B tools/skeleton.py
python -B tools/stance.py
python -B tools/lateral_stance.py
python -B tools/leg_fit.py
```

若已安装 OCP，按以下顺序生成 STEP 和本地交互页面。开发环境使用 Python 3.13 与 OCP 8.0.1.1。保留 Python 断言，避免使用优化模式。

```sh
python -B tools/tail_cad.py
python -B tools/pelvis_cad.py
python -B tools/hip_cad.py
python -B tools/leg_cad.py
```

生成后打开 `mechanical/assemblies/leg_cad/review.html`。长度单位为 mm，角度为度。X 向前，Y 向角色左，Z 向上。几何通过不代表强度、平衡或可制造性通过。请勿直接送厂。

### English

Project LongLong is a 30–35 cm dragon-girl robot in mechanical development. The long-term goal is to combine voice and vision with expressive motion. This first release covers skeleton geometry, lower-body CAD and a detachable tail joint. No working full robot or walking demonstration exists yet.

[Contribute a test or design](CONTRIBUTING.md) or [express interest in supporting prototype costs](SUPPORT.md). Please keep payment and personal details out of public issues.
