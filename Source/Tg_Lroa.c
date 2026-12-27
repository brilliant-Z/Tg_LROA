/**
 * @file    Tg_Lroa.c
 * @brief   LROA —— LiDAR-Only Region-Based Obstacle Avoidance 算法实现
 * @author  三极客智嵌社 TriGeek · brilliant
 * @date    2026-12-19
 * @version v1.5
 *
 * 实现要点：
 *   - 纯 C99，无动态内存、无系统依赖；仅使用 math.h 的 sinf / cosf；
 *   - Δθ（角度步进）= 36000 / n，由整圈网格点数自动推出，10Hz / 30Hz 通用；
 *   - 扫描起点自动旋转到第一个“无效点”之后，跨 0° 的障碍保持为同一段；
 *   - 段内连续性：相邻点距离跳变容差 = max(jump_mm, r × jump_pct%)，默认 250mm/25%，
 *     可由配置调整，以适配凹凸/曲面物体（如椅子不同部位深度不一致）；
 *   - 判宽使用 (span + Δθ) × R_mean 补回量化偏差（R_mean 为段内平均距离），
 *     阈值按 min_width × max(1, R / ref_dist) 随距离自适应；
 *   - 时域确认支持连续（CONT）与窗口计数（WINDOW）两种模式，供上层按场景选择。
 */
#include "Tg_Lroa.h"
#include <math.h>
#include <string.h>


/* 0.01° 转弧度 */
#define TG_CDEG2RAD        0.00017453292519943296f

/* 相邻点距离跳变默认值：250mm / 25% */
#define TG_JUMP_MIN_MM     250
#define TG_JUMP_PCT_DEF    25


/**
 * @brief 角度差归一化到 (-180°, 180°]
 * @param a   被减角，0.01°
 * @param ref 基准角，0.01°
 * @retval 角度差，0.01°，范围 (-18000, 18000]
 */
static int32_t tg_ang_diff(int32_t a, int32_t ref)
{
    int32_t d = (a - ref) % 36000;      /* 角度差，0.01° */
    if (d < 0)     d += 36000;
    if (d > 18000) d -= 36000;
    return d;
}

/**
 * @brief 32 位整数绝对值
 * @param v 输入值
 * @retval 绝对值
 */
static int32_t tg_iabs32(int32_t v)
{
    return (v < 0) ? -v : v;
}

/**
 * @brief 统计 16 位位图中置 1 的位数
 * @param v 位图
 * @retval 置 1 位数（0 ~ 16）
 */
static uint8_t tg_popcount16(uint16_t v)
{
    uint8_t c = 0;                      /* 计数结果 */
    while (v != 0u) {
        v &= (uint16_t)(v - 1u);
        c++;
    }
    return c;
}

/**
 * @brief 相邻点允许的最大径向距离跳变
 * @param cfg 算法配置
 * @param r   前一点距离，mm
 * @retval 跳变上限，mm（jump_mm / jump_pct 为 0 时取默认 250mm / 25%）
 */
static int32_t tg_jump_limit(const Tg_LroaConfig *cfg, uint16_t r)
{
    int32_t floor_mm = (cfg->jump_mm != 0u) ? (int32_t)cfg->jump_mm : TG_JUMP_MIN_MM;     /* 绝对下限，mm */
    int32_t pct      = (cfg->jump_pct != 0u) ? (int32_t)cfg->jump_pct : TG_JUMP_PCT_DEF; /* 相对百分比，% */
    int32_t v        = (int32_t)r * pct / 100;                                          /* 按距离折算的上限，mm */
    return (v < floor_mm) ? floor_mm : v;
}

/**
 * @brief 判断点是否落在指定区域内
 * @param cfg 算法配置（矩形区域用 front_angle / cw）
 * @param z   区域（扇形用 a_start/a_end/r_mm，矩形用 left/right/front）
 * @param ang 点角度，0.01°
 * @param r   点距离，mm
 * @retval 1 = 在区域内；0 = 在区域外
 */
static int tg_pt_in_area(const Tg_LroaConfig *cfg, const Tg_LroaArea *z,
                         uint16_t ang, uint16_t r)
{
    if (z->shape == TG_LROA_SHAPE_SECTOR) {
        int32_t full;                       /* 扇区角度跨度，0.01° */
        int32_t half;                       /* 半跨度，0.01° */
        int32_t mid;                        /* 扇区中心角，0.01° */

        full = (tg_ang_diff((int32_t)z->a_end, (int32_t)z->a_start) + 36000) % 36000;
        half = full / 2;
        mid  = ((int32_t)z->a_start + half) % 36000;

        if (tg_iabs32(tg_ang_diff((int32_t)ang, mid)) > half) return 0;
        return (r <= z->r_mm) ? 1 : 0;
    } else {
        int32_t d;                          /* 相对正前方的角度差，0.01° */
        float   rd;                         /* 角度差，rad */
        float   rf;                         /* 点距离，mm */
        float   x;                          /* 横向偏移，mm：左负右正 */
        float   y;                          /* 纵向距离，mm：向前为正 */

        d = tg_ang_diff((int32_t)ang, (int32_t)cfg->front_angle);
        if (tg_iabs32(d) > 9000) return 0;      /* 只处理前半球 */

        rd = (float)d * TG_CDEG2RAD;
        rf = (float)r;
        x  = (cfg->cw ? 1.0f : -1.0f) * rf * sinf(rd);
        y  = rf * cosf(rd);

        if (x < -(float)z->left)  return 0;
        if (x >  (float)z->right) return 0;
        if (y < 0.0f)             return 0;
        return (y <= (float)z->front) ? 1 : 0;
    }
}

/**
 * @brief 判断点是否落在任一忽略区内
 * @param cfg 算法配置
 * @param ang 点角度，0.01°
 * @param r   点距离，mm
 * @retval 1 = 在某个忽略区内；0 = 不在
 */
static int tg_in_any_ignore(const Tg_LroaConfig *cfg, uint16_t ang, uint16_t r)
{
    uint8_t i;                              /* 忽略区遍历变量 */
    for (i = 0; i < cfg->n_ignore && i < TG_LROA_MAX_IGNORE; i++) {
        if (tg_pt_in_area(cfg, &cfg->ignore[i], ang, r)) return 1;
    }
    return 0;
}

/**
 * @brief 判断点是否为有效点（距离非 0、不在忽略区、在主检测区内）
 * @param cfg 算法配置
 * @param ang 点角度，0.01°
 * @param r   点距离，mm
 * @retval 1 = 有效；0 = 无效
 */
static int tg_pt_valid(const Tg_LroaConfig *cfg, uint16_t ang, uint16_t r)
{
    if (r == 0u) return 0;
    if (tg_in_any_ignore(cfg, ang, r)) return 0;
    return tg_pt_in_area(cfg, &cfg->main_area, ang, r);
}

/**
 * @brief 结算一个连通段：判宽通过则用段内最近距离更新候选
 * @param cfg       算法配置
 * @param scan      一圈点云
 * @param step_cdeg 角度步进 Δθ，0.01°
 * @param start     旋转后的扫描起始索引
 * @param k0        段起始位置（旋转顺序）
 * @param k1        段结束位置（旋转顺序）；k1 == k0 为单点段，直接丢弃
 * @param best_r    候选距离输出，mm；0xFFFF 表示尚无候选
 * @retval 无
 */
static void tg_close_seg(const Tg_LroaConfig *cfg, const Tg_LroaScan *scan,
                         uint16_t step_cdeg, uint32_t start,
                         int32_t k0, int32_t k1,
                         uint16_t *best_r)
{
    uint32_t n = scan->n;                   /* 整圈点数 */
    int32_t  i0;                            /* 段首点在原始数组中的索引 */
    int32_t  i1;                            /* 段尾点在原始数组中的索引 */
    int32_t  span;                          /* 段首末点角度跨度，0.01° */
    int32_t  k;                             /* 段内遍历变量 */
    uint32_t rsum;                          /* 段内距离累加，mm */
    uint32_t rcnt;                          /* 段内点数 */
    uint32_t rmean;                         /* 段内平均距离，mm */
    float    w;                             /* 段宽估计，mm */
    float    thr;                           /* 宽度阈值，mm */
    int32_t  rmin;                          /* 段内最近距离，mm */

    if (k1 <= k0) {                         /* 单点段：跨度为 0，无法判宽，丢弃 */
        TG_LROA_LOG("[LROA] seg skip single point k=%d\r\n", (int)k0);
        return;
    }

    i0 = (int32_t)((start + (uint32_t)k0) % n);
    i1 = (int32_t)((start + (uint32_t)k1) % n);

    span = tg_iabs32(tg_ang_diff((int32_t)scan->ang[i1], (int32_t)scan->ang[i0]));

    /* 统计段内平均距离与最近距离 */
    rsum = 0u;
    rcnt = 0u;
    rmin = 65535;
    for (k = k0; k <= k1; k++) {
        uint32_t idx = (start + (uint32_t)k) % n;   /* 当前点在原始数组中的索引 */
        uint32_t rr  = (uint32_t)scan->dist[idx];   /* 当前点距离，mm */

        rsum += rr;
        rcnt++;
        if ((int32_t)rr < rmin) {
            rmin = (int32_t)rr;
        }
    }
    if (rcnt == 0u || rsum == 0u) {         /* 理论不会发生：段内点均已通过有效点过滤 */
        TG_LROA_LOG("[LROA] seg skip empty k=%d..%d\r\n", (int)k0, (int)k1);
        return;
    }
    rmean = (rsum + rcnt / 2u) / rcnt;      /* 四舍五入的平均距离 */

    /* 宽度估计：角度跨度（补一个步进）换算成弧长（mm） */
    w = (float)(span + (int32_t)step_cdeg) * TG_CDEG2RAD * (float)rmean;

    /* 宽度阈值：超过基准距离后随距离线性放大 */
    thr = (float)cfg->min_width_mm;
    if (rmean > (uint32_t)cfg->ref_dist_mm) {
        thr = (float)cfg->min_width_mm * (float)rmean / (float)cfg->ref_dist_mm;
    }
    if (w < thr) {
        TG_LROA_LOG("[LROA] seg k=%d..%d ang=%u..%u span=%d Rmean=%u Rmin=%d w=%umm thr=%umm FAIL\r\n",
                     (int)k0, (int)k1,
                     (unsigned)scan->ang[i0], (unsigned)scan->ang[i1],
                     (int)span, (unsigned)rmean, (int)rmin,
                     (unsigned)(w + 0.5f), (unsigned)(thr + 0.5f));
        return;
    }
    TG_LROA_LOG("[LROA] seg k=%d..%d ang=%u..%u span=%d Rmean=%u Rmin=%d w=%umm thr=%umm PASS\r\n",
                 (int)k0, (int)k1,
                 (unsigned)scan->ang[i0], (unsigned)scan->ang[i1],
                 (int)span, (unsigned)rmean, (int)rmin,
                 (unsigned)(w + 0.5f), (unsigned)(thr + 0.5f));

    if (rmin < (int32_t)*best_r) {
        *best_r = (uint16_t)rmin;
    }
}

/**
 * @brief 校验单块区域参数
 * @param a 区域指针
 * @retval TG_LROA_OK 或 TG_LROA_ERR_SHAPE / TG_LROA_ERR_AREA
 */
static int tg_area_check(const Tg_LroaArea *a)
{
    if (a->shape == TG_LROA_SHAPE_SECTOR) {
        if (a->a_start >= 36000u || a->a_end >= 36000u) return TG_LROA_ERR_AREA;
        if (a->a_start == a->a_end)                     return TG_LROA_ERR_AREA;
        if (a->r_mm == 0u)                              return TG_LROA_ERR_AREA;
        return TG_LROA_OK;
    }
    if (a->shape == TG_LROA_SHAPE_RECT) {
        if (a->left == 0u || a->right == 0u || a->front == 0u) return TG_LROA_ERR_AREA;
        return TG_LROA_OK;
    }
    return TG_LROA_ERR_SHAPE;
}

/**
 * @brief 清空算法状态
 * @param st 状态指针（NULL 安全）
 * @retval 无
 */
void Tg_Lroa_Reset(Tg_LroaState *st)
{
    if (!st) return;
    st->hist     = 0u;
    st->hit      = 0u;
    st->miss     = 0u;
    st->found    = 0u;
    st->has_last = 0u;
    st->last_r   = 0u;
}

/**
 * @brief 校验配置参数
 * @param cfg 配置指针
 * @retval TG_LROA_OK 或负错误码
 */
int Tg_Lroa_ConfigCheck(const Tg_LroaConfig *cfg)
{
    uint8_t i;                              /* 忽略区遍历变量 */
    int     rc;                             /* 区域校验返回码 */

    if (!cfg) return TG_LROA_ERR_ARG;

    if (cfg->window < 1u || cfg->window > TG_LROA_MAX_WINDOW) return TG_LROA_ERR_WINDOW;
    if (cfg->hits < 1u || cfg->hits > cfg->window)            return TG_LROA_ERR_HITS;
    if (cfg->min_width_mm == 0u)                              return TG_LROA_ERR_WIDTH;
    if (cfg->ref_dist_mm == 0u)                               return TG_LROA_ERR_REFDIST;
    if (cfg->jump_pct > 100u)                                 return TG_LROA_ERR_JUMP;
    if (cfg->confirm_mode != TG_LROA_CONFIRM_CONT &&
        cfg->confirm_mode != TG_LROA_CONFIRM_WINDOW)          return TG_LROA_ERR_MODE;
    if (cfg->front_angle >= 36000u)                           return TG_LROA_ERR_FRONT;
    if (cfg->n_ignore > TG_LROA_MAX_IGNORE)                   return TG_LROA_ERR_IGNCNT;

    rc = tg_area_check(&cfg->main_area);
    if (rc != TG_LROA_OK) return rc;

    for (i = 0; i < cfg->n_ignore; i++) {
        rc = tg_area_check(&cfg->ignore[i]);
        if (rc != TG_LROA_OK) return rc;
    }
    return TG_LROA_OK;
}

/**
 * @brief 处理一圈点云并更新时域状态与输出
 * @param cfg  算法配置
 * @param scan 一圈点云（整圈 360° 等间隔网格，盲区/丢包用 dist=0 占位）
 * @param st   算法状态（跨圈保存）
 * @param out  本圈输出
 * @retval TG_LROA_OK 或负错误码
 * @note 输入校验失败时不修改 st。
 */
int Tg_Lroa_Eval(const Tg_LroaConfig *cfg, const Tg_LroaScan *scan,
                 Tg_LroaState *st, Tg_LroaResult *out)
{
    int32_t  n;                             /* 整圈网格点数 */
    int32_t  k;                             /* 循环变量 */
    int32_t  start;                         /* 旋转后的扫描起点索引 */
    int32_t  prev;                          /* 当前段上一点位置（旋转顺序），-1 = 无 */
    int32_t  seg_first;                     /* 当前段首点位置（旋转顺序），-1 = 无段 */
    int32_t  gap_lim;                       /* 相邻点允许的最大角度间隙，0.01° */
    uint16_t step_cdeg;                     /* 角度步进 Δθ，0.01° */
    uint16_t best_r = 0xFFFFu;              /* 本圈最近候选距离，mm；0xFFFF = 无候选 */
    int      hit_now;                       /* 本圈命中标志：1 = 有候选 */
    int      rc;                            /* 返回码 */

    if (!out) return TG_LROA_ERR_ARG;
    out->found   = 0u;
    out->dist_mm = 0u;

    if (!cfg || !scan || !st) {
        TG_LROA_LOG("[LROA] Eval arg error\r\n");
        return TG_LROA_ERR_ARG;
    }

    rc = Tg_Lroa_ConfigCheck(cfg);
    if (rc != TG_LROA_OK) {
        TG_LROA_LOG("[LROA] Eval cfg error rc=%d\r\n", rc);
        return rc;
    }

    if (!scan->ang || !scan->dist || scan->n < 2u) {
        TG_LROA_LOG("[LROA] Eval scan error (ang/dist/n=%u)\r\n", (unsigned)scan->n);
        return TG_LROA_ERR_SCAN;
    }
    n = (int32_t)scan->n;
    if ((36000 % n) != 0) {
        TG_LROA_LOG("[LROA] Eval scan error n=%u not divisor of 36000\r\n", (unsigned)scan->n);
        return TG_LROA_ERR_SCAN;
    }

    /* 角度步进 Δθ：由整圈网格点数自动推出（10Hz: 10，30Hz: 25） */
    step_cdeg = (uint16_t)(36000 / n);

    /* 相邻点允许的角度间隙：2 个点间距，即允许中间漏 1 个点 */
    gap_lim = 2 * (int32_t)step_cdeg;

    /* 扫描起点：第一个无效点的下一个点（整圈全有效时取 0） */
    start = 0;
    for (k = 0; k < n; k++) {
        if (!tg_pt_valid(cfg, scan->ang[k], scan->dist[k])) {
            start = (int32_t)((k + 1) % n);
            break;
        }
    }
    TG_LROA_LOG("[LROA] eval begin n=%u step=%u gap_lim=%d start=%d\r\n",
                 (unsigned)scan->n, (unsigned)step_cdeg, (int)gap_lim, (int)start);

    /* 按旋转顺序遍历一圈，逐点过滤并分段 */
    prev = -1;
    seg_first = -1;
    for (k = 0; k < n; k++) {
        int32_t  idx = (start + k) % n;     /* 当前点在原始数组中的索引 */
        uint16_t r   = scan->dist[idx];     /* 当前点距离，mm */

        if (!tg_pt_valid(cfg, scan->ang[idx], r)) {
            if (seg_first >= 0 && prev >= 0) {
                tg_close_seg(cfg, scan, step_cdeg, (uint32_t)start,
                             seg_first, prev, &best_r);
            }
            seg_first = -1;
            prev = -1;
            continue;
        }

        if (prev >= 0) {
            int32_t iprev = (start + prev) % n;                          /* 上一点在原始数组中的索引 */
            int32_t gap      = tg_iabs32(tg_ang_diff((int32_t)scan->ang[idx],
                                                     (int32_t)scan->ang[iprev])); /* 角度间隙，0.01° */
            int32_t jump     = tg_iabs32((int32_t)r - (int32_t)scan->dist[iprev]); /* 径向距离差，mm */
            int32_t jump_lim = tg_jump_limit(cfg, scan->dist[iprev]);    /* 径向跳变上限，mm */

            if (gap > gap_lim || jump > jump_lim) {
                TG_LROA_LOG("[LROA] split gap=%d jump=%d(limit=%d)\r\n",
                             (int)gap, (int)jump, (int)jump_lim);
                tg_close_seg(cfg, scan, step_cdeg, (uint32_t)start,
                             seg_first, prev, &best_r);
                seg_first = -1;
            }
        }
        if (seg_first < 0) seg_first = k;
        prev = k;
    }
    if (seg_first >= 0 && prev >= 0) {
        tg_close_seg(cfg, scan, step_cdeg, (uint32_t)start,
                     seg_first, prev, &best_r);
    }

    /* ---- 时域确认 ---- */

    /* 本圈有候选即记一次命中（不做跨圈关联） */
    hit_now = (best_r != 0xFFFFu) ? 1 : 0;
    if (hit_now) {
        TG_LROA_LOG("[LROA] candidate dist=%u\r\n", (unsigned)best_r);
        st->last_r   = best_r;              /* 始终跟随最近一次候选距离 */
        st->has_last = 1u;
    } else {
        TG_LROA_LOG("[LROA] candidate none\r\n");
    }

    /* 命中位图：每圈左移一位，bit0 = 最新一圈 */
    st->hist = (uint16_t)((st->hist << 1) | (hit_now ? 1u : 0u));

    if (cfg->confirm_mode == TG_LROA_CONFIRM_WINDOW) {
        /* 窗口计数（N-of-M）：最近 window 圈内命中次数 ≥ hits 确认，< hits 释放 */
        uint16_t mask = (uint16_t)((1u << cfg->window) - 1u);        /* 最近 window 圈的位掩码 */
        uint8_t  cnt  = tg_popcount16((uint16_t)(st->hist & mask));  /* 窗口内命中次数 */
        st->found = (cnt >= cfg->hits) ? 1u : 0u;
    } else {
        /* 连续模式：连续 hits 圈命中确认，连续 window 圈未命中释放 */
        if (hit_now) {
            st->miss = 0u;
            if (st->hit < 255u) st->hit++;
            if (!st->found && st->hit >= cfg->hits) st->found = 1u;
        } else {
            st->hit = 0u;
            if (st->found) {
                if (st->miss < 255u) st->miss++;
                if (st->miss >= cfg->window) {
                    st->found = 0u;
                    st->miss  = 0u;
                }
            }
        }
    }

    out->found = st->found;
    if (st->has_last) {
        out->dist_mm = st->last_r;
    }
    TG_LROA_LOG("[LROA] eval found=%u dist=%u hit=%u miss=%u hist=0x%x mode=%u\r\n",
                (unsigned)out->found, (unsigned)out->dist_mm,
                (unsigned)st->hit, (unsigned)st->miss, (unsigned)st->hist,
                (unsigned)cfg->confirm_mode);
    return TG_LROA_OK;
}

/* ============================ 流式接口（自动攒圈） ============================ */

/**
 * @brief 设置角度步进并生成整圈角度网格 ang_grid[k] = k × step
 * @param r         流式上下文
 * @param step_cdeg 角度步进，0.01°；0 或生成点数超过上限时不修改
 * @retval 无
 */
static void tg_runner_set_grid(Tg_LroaRunner *r, uint16_t step_cdeg)
{
    uint16_t i;                             /* 网格索引 */
    uint16_t n;                             /* 整圈点数 = 36000 / step_cdeg */

    if (step_cdeg == 0u) return;
    n = (uint16_t)(36000u / step_cdeg);
    if (n == 0u || n > TG_LROA_MAX_POINTS) return;

    r->step_cdeg = step_cdeg;
    r->n         = n;
    for (i = 0; i < n; i++) {
        r->ang_grid[i] = (uint16_t)(i * step_cdeg);
    }
}

/**
 * @brief 初始化流式上下文
 * @param r         流式上下文（调用方分配）
 * @param cfg       算法配置（内部保存副本）
 * @param step_cdeg 角度步进，0.01°；TG_LROA_STEP_AUTO(0) 为自动识别（10 → 10Hz / 25 → 30Hz）
 * @retval TG_LROA_OK 或负错误码
 * @note 显式步进须满足 36000 % step_cdeg == 0 且 n <= TG_LROA_MAX_POINTS。
 */
int Tg_Lroa_RunnerInit(Tg_LroaRunner *r, const Tg_LroaConfig *cfg, uint16_t step_cdeg)
{
    int rc;                                 /* 配置校验返回码 */

    if (!r) return TG_LROA_ERR_ARG;
    rc = Tg_Lroa_ConfigCheck(cfg);
    if (rc != TG_LROA_OK) {
        TG_LROA_LOG("[LROA] RunnerInit cfg error rc=%d\r\n", rc);
        return rc;
    }

    /* 步进校验：0 = AUTO；否则须整除 36000 且整圈点数不超过缓冲上限 */
    if (step_cdeg != TG_LROA_STEP_AUTO) {
        if ((36000u % step_cdeg) != 0u) {
            TG_LROA_LOG("[LROA] RunnerInit step error step=%u\r\n", (unsigned)step_cdeg);
            return TG_LROA_ERR_STEP;
        }
        if ((36000u / step_cdeg) > TG_LROA_MAX_POINTS) {
            TG_LROA_LOG("[LROA] RunnerInit step error step=%u too small\r\n",
                        (unsigned)step_cdeg);
            return TG_LROA_ERR_STEP;
        }
    }

    memset(r, 0, sizeof(*r));
    r->cfg    = *cfg;
    r->active = 1u;
    Tg_Lroa_Reset(&r->state);

    if (step_cdeg != TG_LROA_STEP_AUTO) {
        tg_runner_set_grid(r, step_cdeg);   /* 显式步进：立即生成网格 */
    }
    /* 步进为 0（AUTO）：n/step_cdeg 保持 0，在 Feed 中由相邻点角度差识别 */
    TG_LROA_LOG("[LROA] RunnerInit ok step=%u n=%u%s\r\n",
                (unsigned)step_cdeg, (unsigned)r->n,
                (step_cdeg == TG_LROA_STEP_AUTO) ? " (auto)" : "");
    return TG_LROA_OK;
}

/**
 * @brief 流式喂入一批点，凑满一整圈时自动评估
 * @param r     流式上下文（已 RunnerInit）
 * @param pts   本批点数组（单圈内角度按扫描顺序递增）
 * @param count 本批点数，可为任意数量
 * @param out   输出：最近一次评估结果（未评估时为保持中的结果）
 * @retval TG_LROA_FEED_RING(1) 本批完成了新一圈并已评估
 * @retval TG_LROA_FEED_IDLE(0) 本批未凑满一圈
 * @retval 负值                  TG_LROA_ERR_ARG / TG_LROA_ERR_RUNNER
 */
int Tg_Lroa_Feed(Tg_LroaRunner *r, const Tg_LroaPoint *pts, uint16_t count,
                 Tg_LroaResult *out)
{
    uint16_t i;                             /* 本批点循环变量 */
    int      evaluated = 0;                 /* 1 = 本批完成了新一圈并已评估 */

    if (!out) return TG_LROA_ERR_ARG;
    out->found   = 0u;
    out->dist_mm = 0u;
    if (!r || !pts) {
        TG_LROA_LOG("[LROA] Feed arg error\r\n");
        return TG_LROA_ERR_ARG;
    }
    if (!r->active) {
        TG_LROA_LOG("[LROA] Feed error: runner not initialized\r\n");
        return TG_LROA_ERR_RUNNER;
    }

    for (i = 0u; i < count; i++) {
        uint16_t a = pts[i].ang;            /* 当前点角度，0.01° */
        uint16_t d = pts[i].dist;           /* 当前点距离，mm */

        if (a >= 36000u) continue;              /* 非法角度：丢弃该点 */

        /* ---- AUTO 步进识别：相邻两点角度差 10 → 0.1°/点，25 → 0.25°/点 ---- */
        if (r->step_cdeg == 0u && r->has_prev && a > r->prev_ang) {
            uint16_t delta = (uint16_t)(a - r->prev_ang);   /* 相邻点角度步进，0.01° */
            if (delta == 10u) {
                tg_runner_set_grid(r, 10u);
                TG_LROA_LOG("[LROA] auto step=%u n=%u\r\n", 10u, (unsigned)r->n);
            } else if (delta == 25u) {
                tg_runner_set_grid(r, 25u);
                TG_LROA_LOG("[LROA] auto step=%u n=%u\r\n", 25u, (unsigned)r->n);
            }
        }

        /* ---- 方位角回绕：本点角度 < 上一点角度 → 新一圈开始 ---- */
        if (r->has_prev && a < r->prev_ang) {
            if (!r->synced) {
                /* 上电后首次回绕：只做同步，丢弃之前的不完整半圈 */
                r->synced = 1u;
                memset(r->dist, 0, sizeof(r->dist));
                TG_LROA_LOG("[LROA] wrap sync prev=%u ang=%u (partial ring dropped)\r\n",
                            (unsigned)r->prev_ang, (unsigned)a);
            } else if (r->step_cdeg != 0u) {
                /* 上一整圈已经填满 → 评估，保存结果，清空缓冲开新圈 */
                Tg_LroaScan   scan;     /* 整圈输入 */
                Tg_LroaResult res;      /* 本圈结果 */
                int           erc;      /* 评估返回码 */

                scan.ang  = r->ang_grid;
                scan.dist = r->dist;
                scan.n    = r->n;
                erc = Tg_Lroa_Eval(&r->cfg, &scan, &r->state, &res);
                if (erc == TG_LROA_OK) {
                    r->last   = res;
                    evaluated = 1;
                } else {
                    TG_LROA_LOG("[LROA] wrap eval error rc=%d\r\n", erc);
                }
                memset(r->dist, 0, sizeof(r->dist));
            } else {
                /* 步进仍未识别：丢弃残留并重新开始 */
                memset(r->dist, 0, sizeof(r->dist));
                TG_LROA_LOG("[LROA] wrap before step known, reset\r\n");
            }
        }
        r->prev_ang = a;
        r->has_prev = 1u;

        /* ---- 落点：无效距离保持 0；有效距离写入网格 ---- */
        if (r->step_cdeg != 0u && d != 0u && d != 0xFFFFu) {
            /* 网格索引：四舍五入 */
            uint16_t k = (uint16_t)(((uint32_t)a + (uint32_t)(r->step_cdeg / 2u)) /
                                    (uint32_t)r->step_cdeg);    /* 网格索引 */
            if (k >= r->n) k = 0u;              /* 359.99° 附近归回 0 */
            r->dist[k] = d;
        }
    }

    *out = r->last;                             /* 未评估时即“保持中的最近结果” */
    return evaluated ? TG_LROA_FEED_RING : TG_LROA_FEED_IDLE;
}
