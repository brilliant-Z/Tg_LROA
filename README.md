<div align="center">

# LROA

**LiDAR-Only Region-Based Obstacle Avoidance**

单 2D 激光雷达 · 区域可配置 · 纯 C99 障碍检测算法库

[![License](https://img.shields.io/badge/License-MIT%20No%20Anthropic-blue.svg)](LICENSE)
[![Language](https://img.shields.io/badge/Language-C99-555.svg)](#编译与集成)
[![Version](https://img.shields.io/badge/Version-v1.5-brightgreen.svg)](#版本历史)

<sub>三极客智嵌社 TriGeek · brilliant</sub>

</div>

---

> 把雷达原始数据解析成 `{ang, dist}` 点流，喂给 `Tg_Lroa_Feed()`。算法内部自动攒圈、过滤、成段、判宽、做时域确认，只在「区域内存在宽度达标的障碍」时输出 `found = 1` 与最近距离 `dist_mm`。

<p align="center">
  <img src="docs/pipeline.svg" alt="LROA 单圈判定流程" width="94%">
</p>

---

## 特性一览

- **单传感器**：只依赖 2D 单线激光雷达一圈点云，不依赖 IMU / 里程计 / 轮速；
- **轻量**：纯 C99，无动态内存、无 RTOS / HAL 依赖，代码约 3 KB；
- **区域可配置**：主检测区支持扇形 / 矩形，另可配置最多 **4 个忽略区**（规则同主区，同样支持跨 0°）；
- **距离自适应判宽**：`w = (span + Δθ)·R_mean` 与 `thr = min_width·max(1, R/ref_dist)`，适配凹凸 / 曲面物体；
- **两种时域确认**：`CONT`（连续确认）与 `WINDOW`（N-of-M 窗口计数）；
- **流式接口**：解析层只负责「原始数据 → `Tg_LroaPoint`」，拼圈 / 判圈 / 网格落点 / 整圈评估全在算法层完成，换雷达只改解析层；
- **可裁剪日志**：`TG_LROA_DEBUG` 默认关闭，关闭时不生成任何日志代码与字符串。

| 适合 | 不适合 |
|---|---|
| 静态或相对速度 ≤ 1 m/s 的区域防撞 | 高速运动场景（无运动补偿） |
| 正前方 / 侧前方定点障碍监测 | 多目标定位、跟踪与测角 |
| 资源受限的 MCU（有无 RTOS 均可） | 3D 点云分割 / 建图导航 |

---

## 目录

- [特性一览](#特性一览)
- [快速开始](#快速开始)
- [数据约定](#数据约定)
- [判定流程](#判定流程)
- [配置说明](#配置说明)
- [API 一览](#api-一览)
- [调试日志](#调试日志)
- [编译与集成](#编译与集成)
- [资源占用](#资源占用)
- [版本历史](#版本历史)
- [已知限制](#已知限制)
- [License](#license)

---

## 快速开始

### 1. 集成

将 `Source/Tg_Lroa.h` 与 `Source/Tg_Lroa.c` 加入工程，头文件路径包含 `Source/`。移植时**只需这两个文件**。

```
Tg_LROA/
├── README.md
├── LICENSE
├── Source/
│   ├── Tg_Lroa.h        # 对外接口、配置 / 状态 / 输出结构
│   └── Tg_Lroa.c        # 算法实现（注释齐备，含参数说明）
├── example/             # 使用示例 / PC 回放测试（可自行添加）
└── docs/
    ├── pipeline.svg     # 判定流程总览
    └── confirm.svg      # CONT 模式时域确认时序
```

### 2. 初始化并喂点

```c
#include <string.h>
#include "Tg_Lroa.h"

static Tg_LroaRunner s_runner;          /* 约 14.6 KB，放静态区 / 全局 */
static Tg_LroaResult s_result;

void lroa_init(void)
{
    Tg_LroaConfig cfg;

    memset(&cfg, 0, sizeof(cfg));
    cfg.front_angle       = 18000;      /* 正前方 180° */
    cfg.cw                = 1;          /* 角度增大方向 = 右侧 */
    cfg.min_width_mm      = 100;        /* 最小障碍宽度 100mm */
    cfg.ref_dist_mm       = 1000;       /* 判宽基准距离 1m */
    cfg.jump_mm           = 350;        /* 径向跳变下限 */
    cfg.jump_pct          = 30;         /* 径向跳变比例 */
    cfg.confirm_mode      = TG_LROA_CONFIRM_CONT;
    cfg.hits              = 3;          /* 连续 3 圈命中确认 */
    cfg.window            = 5;          /* 连续 5 圈未命中释放 */

    cfg.main_area.shape   = TG_LROA_SHAPE_RECT;
    cfg.main_area.left    = 200;        /* 左 20cm */
    cfg.main_area.right   = 200;        /* 右 20cm */
    cfg.main_area.front   = 1000;       /* 前 1m */

    cfg.n_ignore          = 1;          /* 近处 0~40cm 忽略 */
    cfg.ignore[0].shape   = TG_LROA_SHAPE_RECT;
    cfg.ignore[0].left    = 200;
    cfg.ignore[0].right   = 200;
    cfg.ignore[0].front   = 400;

    (void)Tg_Lroa_RunnerInit(&s_runner, &cfg, TG_LROA_STEP_AUTO);
}

/* 每收到一批解析好的点（按扫描顺序）调用一次 */
void lroa_feed(const Tg_LroaPoint *pts, uint16_t count)
{
    if (Tg_Lroa_Feed(&s_runner, pts, count, &s_result) == TG_LROA_FEED_RING) {
        if (s_result.found) {
            /* 区域内存在障碍，最近距离 s_result.dist_mm (mm) */
        }
    }
}
```

- `TG_LROA_STEP_AUTO(0)`：由相邻点角度差自动识别步进（`10` → 0.1°/点，10Hz；`25` → 0.25°/点，30Hz），也可显式传 `10` 或 `25`；
- 上电后首次角度回绕只做同步（丢弃半圈），**从第二圈开始输出结果**；
- 单圈内点角度须按扫描顺序递增，**角度下降即视为新一圈开始**。

### 3. 整圈接口（PC 回放 / 已有整圈数据）

```c
Tg_LroaState  st;
Tg_LroaResult res;
Tg_LroaScan   scan = { ang, dist, 3600 };   /* 整圈 360° 网格 */

Tg_Lroa_Reset(&st);
if (Tg_Lroa_Eval(&cfg, &scan, &st, &res) == TG_LROA_OK) {
    if (res.found) {
        /* 障碍距离 res.dist_mm */
    }
}
```

---

## 数据约定

| 项目 | 约定 |
|---|---|
| 角度 | `uint16`，单位 **0.01°**，范围 0 ~ 35999（18000 = 180°） |
| 距离 | `uint16`，单位 **mm**；`0` 表示无效点（盲区 / 丢包 / 无效） |
| 整圈网格 `n` | **整圈 360° 网格点数**，不是有效点数：10Hz → 3600（0.1°/点），30Hz → 1440（0.25°/点）；要求 `36000 % n == 0` |
| 盲区 / 丢包 | 必须用 `dist = 0` 占位，**不得缩小 `n`**，否则 Δθ 与分段间隙都会算错 |
| 方向 | 原点为雷达本体；`cw = 1` 表示角度增大方向为右侧，左 = 角度减小方向 |
| 角度顺序 | 单圈内角度按扫描顺序递增；流式接口以「角度下降」判定新一圈 |

---

## 判定流程

每满一圈（`Tg_Lroa_Eval`）依次执行四步：

**1. 点过滤**
`dist == 0`、落在任一忽略区、不在主检测区的点一律剔除，并断开当前段。

**2. 连通成段**
相邻两个有效点同时满足以下条件才属于同一段，否则断段（单点段直接丢弃）：

```
角度间隙  gap  ≤ 2·Δθ                       （Δθ = 36000 / n）
径向跳变  jump ≤ max(jump_mm, r × jump_pct%)
```

**3. 判宽选最近**

```
段宽   w   = (span + Δθ) × R_mean
阈值   thr = min_width_mm × max(1, R_mean / ref_dist_mm)

通过 ⇔ w ≥ thr
```

| 符号 | 含义 |
|---|---|
| `span` | 段首末点的角度跨度（0.01°）；`+Δθ` 补回离散采样两端各缩进的半步 |
| `R_mean` | 段内**所有点**的平均距离，比首末两点均值更抗曲面 / 斜面 |
| `thr(R)` | `R ≤ ref_dist` 时按物理宽度 `min_width`；超过后随距离线性放大（远距等价于要求至少 N 个采样点） |
| `rmin` | 段内最近距离；所有通过判宽的段中只保留**最小的 `rmin`** 作为本圈候选（不输出角度） |

**4. 时域确认**

本圈只要有候选就记一次命中（不做跨圈角度 / 距离关联，新障碍、宽度或距离变化均在原计数上继续累计）：

- `TG_LROA_CONFIRM_CONT`：连续 `hits` 圈命中确认，连续 `window` 圈未命中释放；
- `TG_LROA_CONFIRM_WINDOW`：最近 `window` 圈内命中次数 ≥ `hits` 确认，`< hits` 释放（N-of-M）。

`found = 1` 后，`dist_mm` 跟随最近一次命中的候选。

<p align="center">
  <img src="docs/confirm.svg" alt="CONT 模式时域确认时序" width="94%">
</p>

---

## 配置说明

`Tg_LroaConfig` 字段（完整定义与注释见 `Source/Tg_Lroa.h`）：

| 字段 | 取值 / 默认 | 说明 |
|---|---|---|
| `front_angle` | 0.01°，< 36000 | 雷达正前方角度（矩形区域判定用），如 18000 = 180° |
| `cw` | 0 / 1 | 1 = 顺时针（角度增大为右侧），0 = 逆时针 |
| `min_width_mm` | > 0 | 最小障碍宽度；`R ≤ ref_dist` 时直接作为宽度门槛 |
| `ref_dist_mm` | > 0 | 判宽基准距离 x；超过后阈值按 `R/x` 线性放大 |
| `jump_mm` | 0 = 默认 250 | 段内相邻点径向跳变绝对下限，mm |
| `jump_pct` | 0~100，0 = 默认 25 | 段内相邻点径向跳变百分比 |
| `confirm_mode` | `CONT` / `WINDOW` | 时域确认模式 |
| `window` | 1 ~ 16 | 连续模式：释放所需连续未命中圈数；窗口模式：窗口圈数 |
| `hits` | 1 ~ `window` | 确认所需命中圈数 |
| `n_ignore` | 0 ~ 4 | 忽略区个数 |
| `main_area` | `Tg_LroaArea` | 主检测区 |
| `ignore[]` | `Tg_LroaArea[4]` | 忽略区列表（按 `n_ignore` 生效） |

`Tg_LroaArea` 区域定义：

| 字段 | 扇形（`TG_LROA_SHAPE_SECTOR`） | 矩形（`TG_LROA_SHAPE_RECT`） |
|---|---|---|
| `shape` | 0 | 1 |
| `a_start` / `a_end` | 起止角，0.01°，允许跨 0°（如 31500 → 4500） | — |
| `r_mm` | 半径，mm | — |
| `left` / `right` / `front` | — | 向左 / 向右 / 向前，mm（相对 `front_angle` 方向） |

> 30Hz 时建议 `window` 调到 15 左右，保持与 10Hz 相同的约 0.5 s 释放时间。

---

## API 一览

> 每个函数的 `@brief / @param / @retval` 说明位于 `Source/Tg_Lroa.c` 对应定义处，头文件仅保留声明。

| 函数 | 说明 |
|---|---|
| `void Tg_Lroa_Reset(Tg_LroaState *st)` | 清空时域状态或将状态复位 |
| `int Tg_Lroa_ConfigCheck(const Tg_LroaConfig *cfg)` | 校验配置，返回 `TG_LROA_OK` 或负错误码 |
| `int Tg_Lroa_Eval(const Tg_LroaConfig *cfg, const Tg_LroaScan *scan, Tg_LroaState *st, Tg_LroaResult *out)` | 整圈接口：处理一圈点云并更新状态与输出 |
| `int Tg_Lroa_RunnerInit(Tg_LroaRunner *r, const Tg_LroaConfig *cfg, uint16_t step_cdeg)` | 流式接口：初始化上下文（含配置副本） |
| `int Tg_Lroa_Feed(Tg_LroaRunner *r, const Tg_LroaPoint *pts, uint16_t count, Tg_LroaResult *out)` | 流式接口：喂入一批点，返回 `TG_LROA_FEED_RING(1)` / `TG_LROA_FEED_IDLE(0)` / 负错误码 |

错误码：

| 值 | 宏 | 含义 |
|---|---|---|
| 0 | `TG_LROA_OK` | 成功 |
| -1 | `TG_LROA_ERR_ARG` | 空指针参数 |
| -2 | `TG_LROA_ERR_SCAN` | `n < 2` 或 `36000 % n != 0` |
| -3 / -4 | `TG_LROA_ERR_WINDOW` / `TG_LROA_ERR_HITS` | `window` / `hits` 越界 |
| -5 / -6 | `TG_LROA_ERR_WIDTH` / `TG_LROA_ERR_REFDIST` | `min_width_mm` / `ref_dist_mm` 为 0 |
| -7 | `TG_LROA_ERR_MODE` | `confirm_mode` 非法 |
| -8 | `TG_LROA_ERR_IGNCNT` | `n_ignore > 4` |
| -9 | `TG_LROA_ERR_SHAPE` | 未知区域形状 |
| -10 | `TG_LROA_ERR_FRONT` | `front_angle >= 36000` |
| -11 | `TG_LROA_ERR_AREA` | 区域参数非法（角度 / 半径 / 矩形边） |
| -12 | `TG_LROA_ERR_STEP` | 步进不满足 `36000 % step == 0` 或 `n > 3600` |
| -13 | `TG_LROA_ERR_RUNNER` | Runner 未初始化 |
| -14 | `TG_LROA_ERR_JUMP` | `jump_pct > 100` |

---

## 调试日志

日志开关只有 `TG_LROA_DEBUG` 一个宏，位于 `Source/Tg_Lroa.h` 顶部，**默认 0（关闭）**：

| 取值 | 行为 |
|---|---|
| `0` | `TG_LROA_LOG(...)` 展开为空操作；不生成日志代码与字符串，不依赖任何打印库 |
| `1` | 输出全部算法日志（初始化、步进识别、判圈同步、分段、判宽、候选、时域评估） |

`TG_LROA_DEBUG = 1` 时默认调用 `DEBUG(...)`；如需替换为 RTT / 串口输出，在包含头文件前自定义：

```c
#define TG_LROA_DEBUG    1
#include "Com_debug.h"
#define TG_LROA_LOG(...) COM_DEBUG(__VA_ARGS__)
#include "Tg_Lroa.h"
```

> `Tg_Lroa.c` 与调用方使用的是同一份宏（取自 `Tg_Lroa.h`），只需改头文件一处。

---

## 编译与集成

**GCC / Clang：**

```bash
gcc -std=c99 -Wall -Wextra -Wpedantic -O2 -ISource your_app.c Source/Tg_Lroa.c -lm
```

**Keil / IAR：** 将 `Source/Tg_Lroa.c` 加入工程，头文件路径添加 `Source/`。

依赖仅两项：

```c
#include <math.h>     /* sinf / cosf，仅矩形区域判定使用 */
#include <string.h>   /* memset */
```

主区与忽略区全部使用扇形时，运行期不会调用 `sinf / cosf`。

---

## 资源占用

> 参考值：x86-64 gcc `-O2`；Cortex-M7 同量级。

| 项目 | 大小 |
|---|---|
| 代码 `.text` | 约 3.2 KB |
| 静态数据 `.data / .bss` | 0 B（无全局变量、无 `malloc`） |
| `Tg_LroaConfig` / `Tg_LroaState` / `Tg_LroaResult` | 约 90 B / 8 B / 4 B |
| `Tg_LroaRunner`（流式上下文） | 约 14.6 KB（主要为 `ang_grid[3600]` + `dist[3600]`） |
| 单次 `Tg_Lroa_Eval` 栈 | 约 0.3 KB |

---

## 版本历史

| 版本 | 变更 |
|---|---|
| v1.0 | 初版：纯 C99 算法库，四步判据（点过滤 → 分段 → 判宽 → 时域确认） |
| v1.1 | 新增流式接口 `Tg_Lroa_RunnerInit / Tg_Lroa_Feed`，解析层只输出点，算法层自动攒圈判圈 |
| v1.2 | 判宽量化修正 `(span+Δθ)·R`；距离自适应阈值 `ref_dist_mm`；窗口计数确认模式 |
| v1.3 | 可配置径向跳变阈值 `jump_mm / jump_pct`；判宽改用段内平均距离 `R_mean` |
| v1.4 | 输出去掉角度（`Tg_LroaResult { found, dist_mm }`）；跨圈关联改为仅按距离 |
| v1.5 | 去掉跨圈关联：本圈有候选即记命中，新障碍 / 距离或宽度变化继续累计；日志简化为一开关 `TG_LROA_DEBUG` |

---

## 已知限制

- 单点段无法判宽，永远丢弃（远距离窄目标受角分辨率限制）；
- 不做运动补偿 / 多帧点云累积 / 多目标跟踪；
- 只输出最近一个障碍的距离，不区分左右位置；
- 时域只统计「有 / 无候选」，不跟踪具体目标身份（新目标、宽度或距离变化均视为连续障碍）；
- 矩形区域判定每个点调用一次 `sinf / cosf`；无 FPU 平台建议只用扇形，或自行替换为查表实现。

---

## License

本项目采用 **MIT License**，并附加一项使用限制：**禁止 Anthropic 及其关联方**使用、复制、修改、分发或以其他方式利用本软件（包括用于训练、微调或评估机器学习模型）。

完整条款见 [LICENSE](LICENSE)。除上述限制对象外，其他个人或组织可按 MIT 条款自由使用。

<div align="center">
<sub>三极客智嵌社 TriGeek · brilliant</sub>
</div>
