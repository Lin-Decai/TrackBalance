#ifndef PID_H
#define PID_H

#include <stdint.h>

/* 位置式 PID，结构与江协科技平衡车「06-平衡车程序优化」保持一致：
 *   Error1 = Error0;  Error0 = Target - Actual;
 *   积分累加（带限幅）
 *   Out = Kp*Error0 + Ki*ErrorInt - Kd*(Actual - Actual1)   ← 微分取自测量值
 *   叠加 OutOffset（OutSoftZone=0 时固定补偿，>0 时在零点附近渐入）
 *   输出限幅
 *
 * 与参考程序的两处增补：
 *   1. 微分首拍屏蔽（primed），避免复位瞬间 Kd*ΔActual 爆冲；
 *   2. 条件积分抗饱和：输出已顶到限幅且误差还在同方向推时不再累加积分。
 *
 * 注意：增益不乘/不除 dt，参数以固定采样周期为前提，不能跨周期直接比较。 */
typedef struct {
    float Target;
    float Actual;
    float Actual1;
    float Out;
    float OutRaw;       /* 补偿和输出限幅之前的 PID 值 */

    float Kp;
    float Ki;
    float Kd;

    float Error0;
    float Error1;
    float ErrorInt;

    float ErrorIntMax;
    float ErrorIntMin;

    float OutMax;
    float OutMin;

    float OutOffset;
    float OutSoftZone;  /* 0=原固定补偿；>0=在 |OutRaw|<该值时线性渐入补偿 */

    uint8_t primed;   /* 复位后首拍不参与微分 */
} Pid;

void Pid_Init(Pid *pid);
void Pid_Reset(Pid *pid);
void Pid_Update(Pid *pid);

#endif /* PID_H */
