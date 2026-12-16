/*
 * lm.h
 */
#ifndef LM_H
#define LM_H

#include "hal.h"

/* 按机型改这两个上限；改大直接增加静态 RAM 占用。
 * n_max = 3 * FLM_MAX_AIRCRAFT，H 矩阵占用 n_max^2 个 float。 */
#ifndef FLM_MAX_AIRCRAFT
#define FLM_MAX_AIRCRAFT 10
#endif
#ifndef FLM_MAX_EDGES
#define FLM_MAX_EDGES 64
#endif

#define FLM_MAX_PARAMS (3 * FLM_MAX_AIRCRAFT)

typedef struct {
    /* ---------- 输入 ---------- */
    uint16_t n_aircraft;                 /* 飞机数 */
    uint16_t n_edges;                    /* 测距边数 */

    float z[FLM_MAX_PARAMS];             /* 绝对定位观测，按 (x,y,z) 排列 */
    float sigma_pos[FLM_MAX_PARAMS];     /* 各轴先验标准差，必须 > 0 */

    uint16_t edge_i[FLM_MAX_EDGES];      /* 边端点（飞机编号） */
    uint16_t edge_j[FLM_MAX_EDGES];		 /*edge_i,edge_j与range一一对应, ij不需要重复填写*/
    float range[FLM_MAX_EDGES];          /* 实测距离 */
    float sigma_range[FLM_MAX_EDGES];    /* 测距标准差，必须 > 0 */

    float huber_k;                       /* Huber 阈值（白化残差单位）；<=0 关闭 */

    /* ---------- 输出 ---------- */
    float x[FLM_MAX_PARAMS];             /* 最优位置 */
    float cov_diag[FLM_MAX_PARAMS];      /* 后验方差对角，单位 m^2 */
    float cov_block[FLM_MAX_AIRCRAFT * 9]; /* 每机 3x3 协方差，行主序 */
    uint8_t converged;                   /* 1 = 满足收敛判据 */
    uint16_t iterations;                 /* 实际迭代次数 */
    float final_cost;                    /* 收敛时的代价 */
} flm_problem_t;

/*
 * 求解。
 *   max_iter : 最大外层迭代次数，建议 30~100
 *   tol      : 步长相对收敛阈值，建议 1e-4 ~ 1e-6
 * 返回：0 成功；-1 参数非法；-2 求解失败（矩阵始终奇异）
 */
int flm_solve(flm_problem_t *p, uint16_t max_iter, float tol);

/* 取第 aircraft 架的 3x3 协方差，cov 为 9 个 float，行主序。返回 0 成功。 */
int flm_get_cov_block(const flm_problem_t *p, uint16_t aircraft, float cov[9]);

#endif /* LM_H */
