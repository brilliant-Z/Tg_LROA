/**
 * @file    Tg_Lroa.h
 * @brief   LROA —— LiDAR-Only Region-Based Obstacle Avoidance
 *          单 2D 激光雷达、区域可配置的障碍检测算法（纯 C99，无 HAL / 无 RTOS / 无动态内存）
 * @author  三极客智嵌社 TriGeek · brilliant
 * @date    2026-12-19
 * @version v1.5
 *
 * 设计目标与适用范围（Scope）
 *   - 只依赖 2D 单线激光雷达的一圈点云，不依赖 IMU / 里程计 / 轮速等其他传感器；
 *   - 适用于静态场景或相对运动速度 ≤ 1 m/s 的场景；
 *   - 只输出“最近的一个障碍”是否存在及其距离（mm），不输出角度，也不包含绕行/制动等决策；
 *   - 区域可配置：主检测区支持扇形与矩形，另可配置最多 TG_LROA_MAX_IGNORE 个忽略区；
 *   - 每圈调用一次 Tg_Lroa_Eval()；内部只保留“上一圈”的状态，时域确认以“圈”为单位，
 *     不依赖时间戳，因此不存在时间戳回绕问题。
 *
 * 数据约定（重要）
 *   - 角度一律 0.01°（uint16，0 ~ 35999）；距离一律 mm，0 表示无效点。
 *   - scan 必须是“完整 360° 等间隔角度网格”的一圈点云，n 为网格总点数：
 *       10Hz：n = 3600（0.1°/点，步进 10）；  30Hz：n = 1440（0.25°/点，步进 25）
 *     要求 36000 % n == 0，即 Δθ = 36000 / n 为整数（单位 0.01°）。
 *     雷达扫描范围不足 360°（如 270° 盲区）或存在丢包时，缺的位置必须用 dist = 0 占位，
 *     不得因盲区/丢包缩小 n —— n 是“整圈角度网格点数”，不是“有效点数”。
 *   - 点按扫描顺序（角度递增）排列：ang[0] < ang[1] < ... < ang[n-1]，相邻索引即相邻角度。
 *     算法内部会自动旋转扫描起点，使跨 0° 的障碍不会被拆成两段。
 *   - 原点为雷达本体；cw = 1 表示角度增大方向为车的右侧，左 = 角度减小方向。
 *
 * 判定流程（每圈 Tg_Lroa_Eval() 内部按顺序执行）
 *   1. 点过滤：dist == 0、落在忽略区、不在主区的点一律剔除，并把点流断开；
 *   2. 连通成段：相邻两有效点同时满足
 *        角度差 ≤ gap_lim（2 个步进，允许中间漏 1 个点）
 *        且 距离跳变 ≤ jump_limit = max(jump_mm, r × jump_pct%)
 *          （默认 250mm / 25%，可由配置覆盖；曲面/凹凸物体可调大）
 *      才算同一段，否则断段；
 *   3. 判宽与选候选：
 *        段宽估计  w = (span + Δθ) × R_mean
 *          R_mean 为段内所有点距离的平均值（曲面/凹凸物体比首末两点均值更稳）
 *          span 为段首末点的角度跨度，+Δθ 用于补回离散采样在两端各缩进去的半个步进，
 *          否则真实宽度会被系统性低估约 Δθ·R（例如 30Hz 在 10m 处约 43.6mm）。
 *        宽度阈值  thr(R) = min_width × max(1, R / ref_dist)
 *          R ≤ ref_dist：按配置的最小物理宽度 min_width 判定；
 *          R > ref_dist：阈值随距离线性放大，等价于该距离外要求“至少 N 个采样点”，
 *                       避免远距离两个相邻小点被误当成宽障碍。
 *        仅当 w ≥ thr(R) 时该段入选；单点段（首末同一点）无法判宽，永远被丢弃。
 *        所有入选段中只保留“最近点”的距离作为本圈候选（不输出角度）。
 *   4. 时域确认：本圈只要存在通过判宽的候选（只记录最近距离）即记一次命中，
 *        不再与上一圈做距离/角度关联；出现新障碍、障碍物宽度/距离变化都继续累计。
 *        按 confirm_mode 输出：
 *        - TG_LROA_CONFIRM_CONT  （连续）：连续 hits 圈命中确认，连续 window 圈未命中释放；
 *        - TG_LROA_CONFIRM_WINDOW（窗口计数）：最近 window 圈内命中次数 ≥ hits 确认，
 *          < hits 释放（中间漏圈不重启计数，即 N-of-M）。
 *      found = 1 后，输出距离取自最近一次命中的候选（保持期间沿用最后一次的值）。
 *
 * 两种用法
 *   A. 整圈接口（Tg_Lroa_Eval）：调用方自己拼好一整圈 {ang, dist, n}，每圈调用一次；
 *      适合 PC 回放、测试、或其他已有整圈数据的场景。
 *   B. 流式接口（Tg_Lroa_RunnerInit + Tg_Lroa_Feed）：调用方只负责把雷达原始数据
 *      解析成“一个一个的点” Tg_LroaPoint 后成批喂入；算法层内部自动完成
 *      按角度落网格、方位角回绕判圈、整圈清零、圈满自动调用 Tg_Lroa_Eval。
 *      换雷达时只需改“原始数据 -> Tg_LroaPoint”的解析层，算法层与调用方式不变。
 *      约束：单圈内点角度按扫描顺序单调递增（角度下降视为新一圈开始）。
 */
#ifndef TG_LROA_H
#define TG_LROA_H

/* ======================== 调试日志（可整体裁剪） ========================
 * TG_LROA_DEBUG:
 *   0 = 关闭（默认）：TG_LROA_LOG 展开为空操作，不生成任何日志代码与字符串，
 *       不依赖任何打印库，移植到 MCU 可直接使用；
 *   1 = 打开：输出全部算法调试日志（初始化、步进识别、判圈、分段、判宽、时域确认等）。
 * TG_LROA_LOG(...):
 *   日志输出宏，仅 TG_LROA_DEBUG 非 0 时生效；默认使用 DEBUG(...)。
 *   - 使用默认：调用方需保证已定义 DEBUG(...) 宏（如工程自己的 DEBUG 输出）；
 *   - 替换为其他打印：在包含本头文件前自行定义 TG_LROA_LOG，例如：
 *         #define TG_LROA_DEBUG    1
 *         #include "Com_debug.h"
 *         #define TG_LROA_LOG(...) COM_DEBUG(__VA_ARGS__)
 *   关闭（TG_LROA_DEBUG = 0）时强制为空操作，之前的自定义定义也会被取消。
 *   注意：Tg_Lroa.c 与调用方使用的是同一份宏（都取自本头文件），只需改这里。
 */
#ifndef TG_LROA_DEBUG
#define TG_LROA_DEBUG   0
#endif

#if TG_LROA_DEBUG
#ifndef TG_LROA_LOG
#define TG_LROA_LOG(...) DEBUG(__VA_ARGS__)
#endif
#else
#undef  TG_LROA_LOG
#define TG_LROA_LOG(...) ((void)0)
#endif

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 整圈最大网格点数（10Hz = 3600；30Hz = 1440），也是 Runner 缓冲长度 */
#define TG_LROA_MAX_POINTS     3600u
/** 忽略区最大个数 */
#define TG_LROA_MAX_IGNORE     4u
/** 窗口计数模式的最大窗口圈数（由 uint16 位图承载） */
#define TG_LROA_MAX_WINDOW     16u

/** 区域形状：扇形 */
#define TG_LROA_SHAPE_SECTOR   0u
/** 区域形状：矩形（相对雷达正前方，左/右/前，单位 mm） */
#define TG_LROA_SHAPE_RECT     1u

/** 时域确认模式：连续 hits 圈命中确认，连续 window 圈未命中释放 */
#define TG_LROA_CONFIRM_CONT   0u
/** 时域确认模式：最近 window 圈内命中次数 ≥ hits 确认，< hits 释放 */
#define TG_LROA_CONFIRM_WINDOW 1u

/* 返回码 */
#define TG_LROA_OK               0
#define TG_LROA_ERR_ARG         -1   /* 空指针参数 */
#define TG_LROA_ERR_SCAN        -2   /* 输入点云 n 非法（n<2 或 36000 % n != 0） */
#define TG_LROA_ERR_WINDOW      -3   /* window 越界（1 ~ TG_LROA_MAX_WINDOW） */
#define TG_LROA_ERR_HITS        -4   /* hits 越界（1 ~ window） */
#define TG_LROA_ERR_WIDTH       -5   /* min_width_mm == 0 */
#define TG_LROA_ERR_REFDIST     -6   /* ref_dist_mm == 0 */
#define TG_LROA_ERR_MODE        -7   /* confirm_mode 非法 */
#define TG_LROA_ERR_IGNCNT      -8   /* n_ignore 超过 TG_LROA_MAX_IGNORE */
#define TG_LROA_ERR_SHAPE       -9   /* 未知区域形状 */
#define TG_LROA_ERR_FRONT      -10   /* front_angle >= 36000 */
#define TG_LROA_ERR_AREA       -11   /* 区域参数非法（角度/半径/矩形边） */
#define TG_LROA_ERR_STEP       -12   /* step_cdeg 非法（须满足 36000 % step == 0 且 n <= 3600） */
#define TG_LROA_ERR_RUNNER     -13   /* Runner 尚未成功初始化 */
#define TG_LROA_ERR_JUMP       -14   /* jump_pct 越界（须 0~100，0 表示用默认 25%） */

/** 流式接口 step_cdeg 特殊值：由相邻点角度差自动识别（10 → 10Hz，25 → 30Hz） */
#define TG_LROA_STEP_AUTO       0u

/** 流式接口 Tg_Lroa_Feed 返回值 */
#define TG_LROA_FEED_IDLE       0    /**< 本批点未凑满一圈，结果未更新（out 保持最近结果） */
#define TG_LROA_FEED_RING       1    /**< 本批至少完成一整圈并已评估，out 为本圈新结果 */

/**
 * @brief 一圈点云（整圈 360° 等间隔网格，盲区/丢包用 dist=0 占位）
 */
typedef struct {
    const uint16_t *ang;    /**< 角度，0.01°，按扫描顺序递增排列，范围 0 ~ 35999 */
    const uint16_t *dist;   /**< 距离，mm；0 表示无效点（盲区、丢包、被滤除） */
    uint16_t        n;      /**< 整圈角度网格总点数；须满足 36000 % n == 0 */
} Tg_LroaScan;

/**
 * @brief 一块几何区域
 *
 * 扇形区域使用 a_start / a_end / r_mm；矩形区域使用 left / right / front。
 * 扇形允许跨 0°（例：a_start=31500, a_end=4500 表示 315°→45° 绕 0° 的扇区）。
 */
typedef struct {
    uint8_t  shape;         /**< TG_LROA_SHAPE_SECTOR / TG_LROA_SHAPE_RECT */
    uint16_t a_start;       /**< 扇形起始角，0.01°（含）；允许跨 0° */
    uint16_t a_end;         /**< 扇形结束角，0.01°（含）；允许跨 0° */
    uint16_t r_mm;          /**< 扇形半径，mm */
    uint16_t left;          /**< 矩形：向左侧多少 mm */
    uint16_t right;         /**< 矩形：向右侧多少 mm */
    uint16_t front;         /**< 矩形：向前多少 mm */
} Tg_LroaArea;

/**
 * @brief 算法配置
 *
 * 判宽相关参数：
 *   min_width_mm 与 ref_dist_mm 共同定义宽度阈值 thr(R) = min_width × max(1, R / ref_dist)：
 *   - min_width_mm = 100 表示 100mm 宽以上的物体才算障碍；
 *   - ref_dist_mm  x：以 x 米处为基准，超过 x 米后阈值按距离线性放大。
 *     x 也决定了“允许通过的最小目标角宽” = atan(min_width / x)：
 *       30Hz（0.25°/点）下，x ≈ 7.6m 对应远处至少 3 点，x ≈ 11.5m 对应至少 2 点。
 *
 * 段内连续性（前后/径向）参数：
 *   jump_mm / jump_pct 共同定义相邻点允许的距离跳变
 *       jump_limit(r) = max(jump_mm, r × jump_pct / 100)
 *   - jump_mm  = 0 时取默认 250mm（绝对下限）；
 *   - jump_pct = 0 时取默认 25%（相对当前距离的百分比），合法范围 0~100；
 *   - 物体表面凹凸、曲面或阶梯状（如椅子靠背/座面/扶手不在同一深度）时，
 *     相邻点前后距离跳变可能大于 250mm，可调大 jump_mm/jump_pct 让整块物体连成一段；
 *     调得过大则会把前后相距较近的两个独立物体并成一段，需按场景取值。
 */
typedef struct {
    uint16_t    front_angle;  /**< 雷达正前方角度，0.01°（矩形判定用） */
    uint8_t     cw;           /**< 方向：1 = 顺时针（角度增大为车右侧）；0 = 逆时针 */
    uint16_t    min_width_mm; /**< 最小障碍宽度，mm；必须 > 0 */
    uint16_t    ref_dist_mm;  /**< 判宽基准距离 x，mm；必须 > 0；超过后阈值随距离放大 */
    uint16_t    jump_mm;      /**< 相邻点前后(径向)距离跳变绝对下限，mm；0 = 默认 250 */
    uint8_t     jump_pct;     /**< 相邻点前后(径向)距离跳变百分比(0~100)；0 = 默认 25 */
    uint8_t     confirm_mode; /**< TG_LROA_CONFIRM_CONT / TG_LROA_CONFIRM_WINDOW */
    uint8_t     window;       /**< 连续模式：连续未命中释放圈数；窗口模式：投票窗口圈数（1~16） */
    uint8_t     hits;         /**< 确认所需命中圈数（1 ~ window） */
    uint8_t     n_ignore;     /**< 忽略区个数（0 ~ TG_LROA_MAX_IGNORE） */
    Tg_LroaArea main_area;    /**< 主检测区 */
    Tg_LroaArea ignore[TG_LROA_MAX_IGNORE]; /**< 忽略区列表（按 n_ignore 生效） */
} Tg_LroaConfig;

/**
 * @brief 算法状态（由调用方持有，可多实例并行）
 *
 * 调用前先 Tg_Lroa_Reset() 一次；之后每圈调用 Tg_Lroa_Eval() 自动更新。
 */
typedef struct {
    uint16_t hist;      /**< 近 window 圈命中位图：bit0 为最近一圈（窗口计数模式用） */
    uint8_t  hit;       /**< 连续命中圈数（连续模式用，最大 255） */
    uint8_t  miss;      /**< 连续未命中圈数（连续模式用，最大 255） */
    uint8_t  found;     /**< 1 = 已确认有障碍 */
    uint8_t  has_last;  /**< 1 = 已有候选距离（用于 found=0 时保持最近输出） */
    uint16_t last_r;    /**< 最近一次有候选时的距离，mm */
} Tg_LroaState;

/**
 * @brief 算法输出（只输出是否存在障碍及最近距离，不输出角度）
 */
typedef struct {
    uint8_t  found;     /**< 1 = 确认存在障碍；0 = 无障碍/未确认 */
    uint16_t dist_mm;   /**< 最近障碍的距离，mm；found=0 时无意义 */
} Tg_LroaResult;

/**
 * @brief 流式输入的单点 —— 解析层（雷达相关）输出给算法层（雷达无关）的最小数据单元
 *
 * 解析层只需把雷达原始数据解码为按扫描顺序排列的 Tg_LroaPoint 数组，不需要拼圈、
 * 不需要判断圈边界、不需要维护状态；这些都由算法层 Tg_Lroa_Feed() 内部完成。
 */
typedef struct {
    uint16_t ang;       /**< 角度，0.01°，0 ~ 35999；单圈内按扫描顺序递增，跨 0° 回绕即新圈 */
    uint16_t dist;      /**< 距离，mm；0 = 无效点（盲区/丢包/无效），仍参与角度回绕判断 */
} Tg_LroaPoint;

/**
 * @brief 流式接口上下文：由调用方持有（约 14.6 KB），建议静态/全局分配
 *
 * 由 Tg_Lroa_RunnerInit() 初始化后，每收到一批点调用一次 Tg_Lroa_Feed()。
 * 内部自动完成：角度网格落位、方位角回绕判圈、整圈清零、圈满自动 Tg_Lroa_Eval()。
 * 带“内部”注释的字段请勿直接修改。
 */
typedef struct {
    Tg_LroaConfig cfg;                      /**< 配置副本（RunnerInit 时保存） */
    Tg_LroaState  state;                    /**< 跨圈时域确认状态 */
    Tg_LroaResult last;                     /**< 最近一次整圈评估结果（未满圈时保持） */
    uint16_t ang_grid[TG_LROA_MAX_POINTS];  /**< 内部：整圈角度网格 ang_grid[k] = k × step */
    uint16_t dist[TG_LROA_MAX_POINTS];      /**< 内部：当前圈距离缓冲，每圈开始清零 */
    uint16_t n;                             /**< 内部：整圈点数：0=未识别，3600 / 1440 */
    uint16_t step_cdeg;                     /**< 内部：每点角度步进：0=未识别，10 / 25 */
    uint16_t prev_ang;                      /**< 内部：流中上一点角度 */
    uint8_t  has_prev;                      /**< 内部：1 = 已有上一点角度 */
    uint8_t  synced;                        /**< 内部：1 = 已越过首次回绕（此前半圈已丢弃） */
    uint8_t  active;                        /**< 内部：1 = RunnerInit 成功 */
} Tg_LroaRunner;

/* 各函数说明（@brief / @param / @retval）见 Tg_Lroa.c 中对应定义处 */

void Tg_Lroa_Reset(Tg_LroaState *st);
int  Tg_Lroa_ConfigCheck(const Tg_LroaConfig *cfg);
int  Tg_Lroa_Eval(const Tg_LroaConfig *cfg, const Tg_LroaScan *scan,
                  Tg_LroaState *st, Tg_LroaResult *out);
int  Tg_Lroa_RunnerInit(Tg_LroaRunner *r, const Tg_LroaConfig *cfg, uint16_t step_cdeg);
int  Tg_Lroa_Feed(Tg_LroaRunner *r, const Tg_LroaPoint *pts, uint16_t count,
                  Tg_LroaResult *out);

#ifdef __cplusplus
}
#endif

#endif /* TG_LROA_H */
