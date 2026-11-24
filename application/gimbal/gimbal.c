/**
 * @file    gimbal.c
 * @brief   云台 pitch 双环 + yaw 车体系角度环 + 枪口夹角
 * @note    2026-11-19 分层整理：以下内容从 remote/rc_dbus.c 原样搬迁，逻辑未改。
 *          改动仅限：文件头注释、include、以及跨文件共享变量的存储类。
 */
#include "gimbal.h"
#include "rc_dbus.h"
#include "bsp_time.h"
#include "rc_state.h"
#include "DJ_Motor.h"
#include "mecanum.h"
#include "ins.h"
#include "bsp_can.h"
#include <string.h>
#include <math.h>
/*绝对值*/
static float pitch_abs(float v)
 {
     return (v < 0.0f) ? -v : v;
 }

/*对值进行范围限定*/
 float pitch_clamp(float v, float lo, float hi)
{
    if (v < lo) v = lo;
    if (v > hi) v = hi;
    return v;
}

/* 把 cur 朝 tgt 限速推进一步（counts） */
static float pitch_step(float cur, float tgt, float max_step)
{
    float d = tgt - cur;

    if (d >  max_step) d =  max_step;
    if (d < -max_step) d = -max_step;
    return cur + d;
}
/*通过位置与速度环对pitch电机进行控制*/
/* 非 static：分层后由 application/robot.c 的 1 kHz 编排调用 */
float RC_Pitch_Control(uint8_t online, uint8_t armed, float stick)
{
    static float S_Ref = 0.0f;          /* 参考角（给定角度），连续量（counts） */
    static float S_I   = 0.0f;          /* 速度环积分（电压单位）   */
    static uint8_t  S_Stage = 0;        /*状态*/
    static uint8_t   S_Homed   = 0;     /*是否回中*/
    static uint32_t  S_Home_Since = 0;  /*回中时间判定基准*/
    static float     S_Stick_F = 0.0f;  /*滤波后的摇杆值*/
    static float     S_V = 0.0f;        /*手控参考速度*/


    const float lo = (float)(GM_PITCH_ANGLE_MIN + GM_PITCH_ANGLE_MARGIN);
    const float hi = (float)(GM_PITCH_ANGLE_MAX - GM_PITCH_ANGLE_MARGIN);
    const float home = (float)GM_PITCH_HOME_ANGLE;

    /*离线判断*/
 if (!GM_PITCH_CALIBRATED || !online || !armed)
    {
        S_Stage = 0;
        S_I     = 0.0f;
    
        return 0.0f;
    }


    float cur = (float)gim_pitch.angle;  /*获取当前角*/
    float rpm = GM_PITCH_RPM_SIGN * (float)gim_pitch.rpm;  //获取当前转速
    float err, rpm_des, volt;          //获取误差，目标转速，电压

/*安全判断*/
 if ((BSP_Now() - gim_pitch.last_tick) > GM_FEEDBACK_TIMEOUT_MS ||
        gim_pitch.temp > GM_PITCH_TEMP_LIMIT ||
        pitch_abs(rpm) > GM_RPM_LIMIT ||
        cur < (float)GM_PITCH_ANGLE_MIN ||
        cur > (float)GM_PITCH_ANGLE_MAX)
    {
        S_Stage = 0;
        S_I     = 0.0f;
        return 0.0f;
    }
   //低通滤波
     S_Stick_F += (stick - S_Stick_F) * 0.2f;

    /* ③ 接管条件：刚开始上电只看摇杆是否居中 */
    if (S_Stage == 0 && pitch_abs(stick) > GM_PITCH_STICK_DEAD)
    {
        return 0.0f;
    }
    /* 本拍参考角的起点，供下面的参考速度前馈使用 */
    const float S_Ref_Old = S_Ref;

  /*此时遥控器在线，开始进行判断*/
if(S_Stage == 0)
{
    S_Ref = cur;
    S_I   = 0.0f;
    S_V   = 0.0f;
    S_Home_Since = BSP_Now() | 1u;     /* 接管时记一次起点，供回中计时用 */
    S_Stage = ( GM_PITCH_HOME_ENABLE && !S_Homed) ? 1 : 2;
    return 0.0f;
}

/*在线之后进行判断，若未回中，开始回中*/
if(S_Stage == 1)
{
    S_V = 0.0f;
    /*若一直没符合下面置2的三个条件时触发*/
    if ((BSP_Now() - S_Home_Since) > GM_PITCH_HOME_TIMEOUT_MS)
    {
        /* 回中失败：就地按住，不反复顶、也不锁死，可控 */
        S_Ref        = cur;
        S_I          = 0.0f;
        S_Homed      = 1;
        S_Stage      = 2;
        S_Home_Since = 0;
        return 0.0f;
    }
      S_Ref = pitch_step(S_Ref, home,GM_PITCH_HOME_RATE * 0.001f );

      if (pitch_abs(S_Ref - home) <= 1.0f &&
          pitch_abs(rpm)        <  GM_PITCH_CATCH_RPM &&
          pitch_abs(cur - home) <= 60.0f)
    {
       S_Ref  = home;
       S_Homed = 1;
       S_Stage = 2;
       S_Home_Since = 0;
    }
}
else
{
      float v_tgt = S_Stick_F * GM_PITCH_MANUAL_RATE;
      //braking为0/1   反向或减速为0 用于判断下一行的加速度
      float braking = (v_tgt * S_V < 0.0f)  ||
      (pitch_abs(v_tgt) < pitch_abs(S_V)) ;

      float a = (braking) ? GM_PITCH_DECEL : GM_PITCH_ACCEL;
      float del_v = a * 0.001f;

      S_V = pitch_step(S_V, v_tgt, del_v);      /* 每拍最多变 del_v，够近就直接对齐 */

      //最终得到s_ref
      S_Ref += S_V * 0.001f;


}

if(S_Ref < lo) S_Ref = lo;
if(S_Ref > hi) S_Ref = hi;

    /* 参考速度前馈：参考角这一拍走了多少 → 折算成 rpm，直接叠加到 rpm_des。
     * 位置环只有 P，匀速跟踪时必然留下恒定滞后 err = RATE/(136.53*POS_KP)，
     * 这个非零误差会被速度环积分一路累积到 I_MAX；参考一停、积分却还满着，
     * 表现出来就是"冲过头 + 回调很慢"。加了前馈，跟踪误差归零，
     * 积分只负责扛重力那一点。
     * 136.53 = 8192/60，即 1 rpm 对应的 counts/s。 */
    {
        float v_ff = (S_Ref - S_Ref_Old) * 1000.0f / 136.53f;   /* counts/s → rpm */

        err     = S_Ref - cur;
        rpm_des = pitch_clamp(GM_PITCH_POS_KP * err + v_ff,
                              -GM_PITCH_RPM_MAX, GM_PITCH_RPM_MAX);
    }


err = rpm_des - rpm;
volt = GM_PITCH_SPD_KP * err + S_I + GM_PITCH_GRAV_FF;

//积分满时但要反向时允许积分
if(pitch_abs(volt) < GM_PITCH_VOLT_MAX || 
(volt >= GM_PITCH_VOLT_MAX && err < 0.0f) || 
(volt <= -GM_PITCH_VOLT_MAX && err > 0.0f))
{
S_I += GM_PITCH_SPD_KI * err * 0.001f;
S_I = pitch_clamp(S_I, -GM_PITCH_I_MAX,GM_PITCH_I_MAX);
}

volt = pitch_clamp(GM_PITCH_SPD_KP* err + S_I + GM_PITCH_GRAV_FF, -GM_PITCH_VOLT_MAX,GM_PITCH_VOLT_MAX);

    /* 软墙：距离边界 soft 以内，把"往外推"的力按比例衰减到 0，
       避免"出力/不出力"每毫秒硬切换导致的高频起振 */
    const float soft = 120.0f;

    if (cur <= lo)
    {
        /* 已经在墙外：只允许往回走的力 */
        if (volt < 0.0f) volt = 0.0f;
    }
    else if (cur >= hi)
    {
        if (volt > 0.0f) volt = 0.0f;
    }
    else if (cur < lo + soft && volt < 0.0f)
    {
        /* 靠近下限：往下推的力按比例减小，贴墙时正好为 0 */
        volt *= (cur - lo) / soft;
    }
    else if (cur > hi - soft && volt > 0.0f)
    {
        /* 靠近上限：往上推的力按比例减小 */
        volt *= (hi - cur) / soft;
    }

return GM_PITCH_SIGN * volt;

}
/* ======================= 云台 yaw 角度闭环 ======================= */
/*角度外环p + d  速度内环pi加前馈*/
float   S_Yaw_Ref   = 0.0f;   /* 目标角（counts） */
float   S_Yaw_I     = 0.0f;   /* 速度环积分（电压单位） */
uint8_t S_Yaw_Ready = 0u;
static float   S_Psi_Deg   = 0.0f;   /* 枪口世界航向角（度，陀螺积分） */
static float   S_Psi_Ref   = 0.0f;   /* 航向锁存基准（度） */
static float   S_Hold_I    = 0.0f;   /* 稳向积分（deg/s），只在底盘带着转时累加 */
/*使角度范围为  - 180 ~ 180*/
static float yaw_wrap(float d)
{
    while (d >  4096.0f) d -= 8192.0f;
    while (d < -4096.0f) d += 8192.0f;
    return d;
}

/* 把角度差折到 ±180（世界航向用）：累计角到 ±36000 会跳，差值必须先折 */
static float yaw_wrap180(float d)
{
    while (d >  180.0f) d -= 360.0f;
    while (d < -180.0f) d += 360.0f;
    return d;
}

/* 枪口相对车头的夹角 α（度，-180 ~ +180）
 * 逆时针（俯视）为正，即 α>0 表示枪口偏向车头左侧 */
volatile float RC_GunAngle = 0.0f;
/*得到相对夹角（度）*/
float RC_GetOffsetAngle(void)
{
    float d = yaw_wrap((float)gim6020.angle - GM_YAW_ALIGN_COUNT);
    d = d * 360.0f / 8192.0f;          /* counts → 度 */
    RC_GunAngle = d;
    return d;
}
float RC_Yaw_Control(uint8_t online, float stick)
{
    const float cur = (float)gim6020.angle;
    /* 反馈超时等同离线：目标/积分/接管状态一起清，恢复后按当时的实际角重新接管
     * （否则会拿最后一帧的旧角度当目标，恢复瞬间被拽一下） */
    const uint8_t fresh = ((BSP_Now() - gim6020.last_tick) <= GM_FEEDBACK_TIMEOUT_MS) ? 1u : 0u;
    float d_ref, err, rpm_d, err_v, volt;
    float hold_rate = 0.0f;      /* 稳向折算的关节角速度（deg/s），0=未介入 */

    /*控制安全判断*/
    if ((online == 0u) || (fresh == 0u) || (S_Yaw_Ready == 0u)) {
        S_Yaw_Ref   = cur;
        S_Yaw_I     = 0.0f;
        S_Yaw_Ready = (uint8_t)((online != 0u) && (fresh != 0u));
        S_Psi_Deg   = 0.0f;          /* 航向是相对量，离线时整段作废，恢复后重新锁 */
#if (GM_YAW_WORLD_FRAME == 1)
        S_Psi_Ref   = (float)INS_WorldYaw;   /* 世界系：恢复瞬间按当前朝向重新接管 */
#else
        S_Psi_Ref   = 0.0f;
#endif
        S_Hold_I    = 0.0f;
#if (GM_YAW_WORLD_FRAME == 1)
        RC_YawRef   = S_Psi_Ref;             /* 镜像：世界目标角（度） */
#else
        RC_YawRef   = S_Yaw_Ref;
#endif
        RC_YawErr    = 0.0f;
        RC_YawRpmDes = 0.0f;
        RC_YawVolt   = 0.0f;
        RC_YawI      = S_Yaw_I;
        return 0.0f;
    }

        /* ① 摇杆 → 目标角增量（松杆保持），沿用原开环手感 */
    d_ref      = GM6020_SIGN * GM_YAW_STICK_RATE * stick * 0.001f;

#if (GM_YAW_WORLD_FRAME == 1)
    /* === 世界系位置环：目标是世界航向，反馈是 INS_WorldYaw ===
     * 只换反馈量；下面“位置 P → 速度 PI → 斜坡”一行未动。
     * 目标不随底盘转动而移动 = 守住世界朝向，因此不再需要“稳向块”。 */
    {
        float alpha_deg;
        float w_chassis;

        S_Psi_Ref += d_ref * (360.0f / 8192.0f);            /* counts/ms → deg */
        if (S_Psi_Ref >  36000.0f) S_Psi_Ref -= 72000.0f;   /* 与 INS_WorldYaw 同域折返 */
        if (S_Psi_Ref < -36000.0f) S_Psi_Ref += 72000.0f;

        if (d_ref == 0.0f) {
            S_Yaw_I = 0.0f;                                  /* 松杆不攒积分 */
        }

        /* 姿态没就绪（Mahony 预热 1 s）时 WorldYaw 恒 0，不能拿它当反馈：
         * 否则摇杆推出去就是“追一个不动的假目标”，枪口会一直转。 */
        if (INS_AhrsReady == 0u) {
            S_Psi_Ref = (float)INS_WorldYaw;
        }

        /* 关节软限位：世界系下目标可以无限涨，用 α 兜底（滑环够长可放大此值） */
        alpha_deg = RC_GetOffsetAngle();
        if ((alpha_deg > GM_YAW_JOINT_LIMIT_DEG) || (alpha_deg < -GM_YAW_JOINT_LIMIT_DEG)) {
            S_Psi_Ref = (float)INS_WorldYaw;
        }

        /* 误差：度 → counts 量纲，沿用原 KP，标定工作量最小 */
        err = yaw_wrap180(S_Psi_Ref - (float)INS_WorldYaw) * GM_YAW_COUNT_PER_DEG;

        /* 底盘转速前馈：抵掉“被底盘拖走”的稳态滞后（否则 140°/s 时落后约 8°） */
        w_chassis = (float)INS_WorldYawRate - 6.0f * (float)gim6020.rpm;
        hold_rate = -w_chassis;                              /* 复用下面 ×(1/6) 通道：deg/s → rpm */

        RC_YawRef = S_Psi_Ref;                               /* 镜像：世界目标角（度） */
    }
#else
    S_Yaw_Ref += d_ref;

    /* ①.2 松杆就不攒积分
     * 云台 yaw 是水平轴，没有重力要顶；松杆后位置环的 P 项足够把角度按住。
     * 积分只在"主动推杆"时有用，松杆还留着它，就会慢慢把枪口顶偏再弹回来。 */
    if (d_ref == 0.0f) {
        S_Yaw_I = 0.0f;
    }

    /* ①.5 世界稳向 —— 2026-11-13 第四次修订：速度 P + 积分
     * 只有比例时残差 = ω/(1+K)：K=2 也还剩 33%，转 5 s 就丢掉 1/3 的角度，
     * "保持世界朝向"永远做不干净。这里在**枪口角速度**上串一个积分
     * （对象是 ω 不是角度，不构成第二个积分器，不会像上次那样自激），
     * 稳态把残差压到 0；条件积分 + 限幅，防止长时间旋转把积分灌满。 */
    {
        /*通过计算枪口角速度与摇杆控制的速度比较来进行速度补偿*/
        float wz_ms  = GM_YAW_HOLD_SIGN * -(float)INS_Gyro[0] * 57.2957795f;  /* 枪口世界角速度 deg/s */
        float wz_cmd = d_ref * 1000.0f / GM_YAW_COUNT_PER_DEG;               /* 操作手要的关节角速度 deg/s */
       
        float wz_err = wz_ms - wz_cmd;

        if ((wz_err > GM_YAW_HOLD_DEAD) || (wz_err < -GM_YAW_HOLD_DEAD))
        {   //rate为当前角速度补偿值
            float rate = -(GM_YAW_HOLD_K * wz_err + S_Hold_I);   /* deg/s */
           //先判断饱和再允许积分
            if (rate > GM_YAW_HOLD_RATE_MAX)
            {
                rate = GM_YAW_HOLD_RATE_MAX;
            } else if (rate < -GM_YAW_HOLD_RATE_MAX) 
            {
                rate = -GM_YAW_HOLD_RATE_MAX;
            } else  
            {
              S_Hold_I = pitch_clamp(S_Hold_I + GM_YAW_HOLD_KI * wz_err * 0.001f,
                       -GM_YAW_HOLD_RATE_MAX, GM_YAW_HOLD_RATE_MAX);
            }
 
            S_Yaw_Ref += rate * GM_YAW_COUNT_PER_DEG * 0.001f;
            hold_rate  = rate;     /* ★同时作为速度前馈：只挪目标角、不加转速前馈的话，
                                    *   位置环要靠"误差"才生得出转速，稳态滞后 = 转速/KP，
                                    *   转起来就跟不上目标 → 枪口还是被底盘拖着走 */
            RC_HoldWz   = wz_ms;
            RC_HoldRate = rate;
        } else 
        {
            S_Hold_I = 0.0f;   /* 不转就清积分，免得残留偏置让关节自己慢慢爬 */
        }
    }

    S_Yaw_Ref  = cur + yaw_wrap(S_Yaw_Ref - cur);   /* 折到 ±4096，防绕圈 */

    /* ② 位置 P + 速度前馈 */
    err   = yaw_wrap(S_Yaw_Ref - cur);
    RC_YawRef = S_Yaw_Ref;
#endif

    /* ②.5 到位清零积分
     * 防止震荡*/
    if ((err < GM_YAW_ARRIVE_CNT) && (err > -GM_YAW_ARRIVE_CNT) &&
        (gim6020.rpm < GM_YAW_ARRIVE_RPM) && (gim6020.rpm > -GM_YAW_ARRIVE_RPM)) {
        S_Yaw_I = 0.0f;
    }

    {
        /* D 项单独限幅：不封顶的话 250 rpm × 0.6 = 150 rpm，占满 RPM_MAX 的 60%，
         * 减速段 D 项一直满舵，冲过目标再被拉回 —— 就是"来回拟合"的根源（2026-11-13 结论） */
        float d_term;

#if (GM_YAW_WORLD_FRAME == 1)
        /* ★世界系下阻尼必须用“世界转速”，不能用关节转速：
         *   关节 rpm = (ω_枪口 − ω_底盘)/6。松杆后跟随环立刻把底盘甩到 140°/s，
         *   关节被反拖成 −23 rpm，可枪口在世界里其实没动 → D 项把它当成“枪口在转”，
         *   反手推一把 → 回摆。遥操作角度越大，α 越大、底盘甩得越猛，这一脚越重。 */
        {
            /* 机械阻力正反不对称（红线/滑环/轴承预紧），两个方向各用一个 KD */
            float w_rpm = (float)INS_WorldYawRate / 6.0f;
            float kd    = (w_rpm < 0.0f) ? GM_YAW_ANG_KD_NEG : GM_YAW_ANG_KD;

            d_term = -GM_YAW_POS_DIR * kd * w_rpm;
        }
#else
        d_term = -GM_YAW_POS_DIR * GM_YAW_ANG_KD * (float)gim6020.rpm;
#endif

        if (d_term >  GM_YAW_ANG_D_MAX) d_term =  GM_YAW_ANG_D_MAX;
        if (d_term < -GM_YAW_ANG_D_MAX) d_term = -GM_YAW_ANG_D_MAX;

        rpm_d = GM_YAW_POS_DIR * GM_YAW_ANG_KP * err
              + d_ref * 1000.0f / 136.53f
              + hold_rate * (1.0f / 6.0f)   /* deg/s → rpm：稳向的速度前馈 */
              + d_term;
    }
    if (rpm_d >  GM_YAW_RPM_MAX) rpm_d =  GM_YAW_RPM_MAX;
    if (rpm_d < -GM_YAW_RPM_MAX) rpm_d = -GM_YAW_RPM_MAX;

    /* ③ 速度 PI（条件积分 + 限幅） */
    err_v = rpm_d - (float)gim6020.rpm;
    volt  = GM_YAW_SPD_KP * err_v + S_Yaw_I;

    if ((volt < GM_YAW_VOLT_MAX) && (volt > -GM_YAW_VOLT_MAX)) 
    {
        S_Yaw_I += GM_YAW_SPD_KI * err_v * 0.001f;
        S_Yaw_I = pitch_clamp(S_Yaw_I, -GM_YAW_I_MAX, GM_YAW_I_MAX);
    }
    volt = pitch_clamp(GM_YAW_SPD_KP * err_v + S_Yaw_I , -GM_YAW_VOLT_MAX, GM_YAW_VOLT_MAX);

    /* 调试镜像（RC_YawRef 已在上面按参考系分别赋值） */
    RC_YawErr    = err;
    RC_YawRpmDes = rpm_d;
    RC_YawVolt   = volt;
    RC_YawI      = S_Yaw_I;

    return volt;
}
