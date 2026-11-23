#include "motor.h"
#include "app_config.h"

/* 电机转向修正开关的正式定义在 app_config.h「4b 节」。
 * 这里加一层 #ifndef 兜底：2026-11-17 踩过一次——VS Code 里开着的旧缓冲区
 * 被保存回磁盘，把 app_config.h 覆盖成旧版，这四个宏凭空消失，motor.c 直接
 * 报 4 个 undeclared。头文件在时这里不生效；头文件万一再被覆盖，值仍一致，
 * 车不会突然编译不过。要改方向请改 app_config.h，不要改这里。 */
#ifndef APP_MOTOR_FLIP_1
#define APP_MOTOR_FLIP_1   1     /* A 路 左上：翻 */
#define APP_MOTOR_FLIP_2   1     /* B 路 左下：翻 */
#define APP_MOTOR_FLIP_3   0     /* C 路 右下：不翻 */
#define APP_MOTOR_FLIP_4   0     /* D 路 右上：不翻 */
#endif

/* 每个轮子的两根方向脚 + 该轮电机线是否接反。
 *
 * 数组下标 i = Mecanum_Split 输出 out[i] 假定的位置：
 *   0=左前  1=右前  2=左后  3=右后
 * s_dir[i] / s_channel[i] / encoder.c 的 s_enc[i] 必须指向同一个物理轮子，
 * 否则就是「油门给这个轮、速度表读那个轮」，闭环立刻失控。
 *
 * ⚠️ 2026-11-20：6P 座是按【绕车一圈】插的，不是字母顺序：
 *   A 路 = 左上(电机1, 左前)   B 路 = 左下(电机2, 左后)
 *   C 路 = 右下(电机3, 右后)   D 路 = 右上(电机4, 右前)
 * 所以 out[i] 要送到：
 *   0 左前 → A 路  PA4/PA5    TIM3_CH1 (PA6)   编码器 1
 *   1 右前 → D 路  PB14/PB15  TIM3_CH4 (PB1)   编码器 4
 *   2 左后 → B 路  PB10/PB11  TIM3_CH2 (PA7)   编码器 2
 *   3 右后 → C 路  PB12/PB13  TIM3_CH3 (PB0)   编码器 3
 * 即三张表统一按 [A,D,B,C] 排。旧版按 [A,B,C,D] 时，直线帧四轮目标相同，
 * 看不出任何异常；但转头分量 [+,-,+,-] 落到实物上变成对角线同号，
 * 力矩互相抵消 → 弯道只平移不转弯。
 *
 * APP_MOTOR_FLIP_x / APP_ENC_FLIP_x 是按【通道 A/B/C/D】配的，不是按数组下标：
 * 换顺序时每行必须引用该通道对应的宏，宏值本身不用动。
 * app_config.h「4b 节」已同步为 [A,D,B,C]，两处接线表一致（2026-11-22）。
 * 若验证不成立（发 M0,0,100 不是原地转头），把三张表恢复 [A,B,C,D] 即可。 */
typedef struct {
    GPIO_TypeDef *p1;
    uint16_t      i1;
    GPIO_TypeDef *p2;
    uint16_t      i2;
    uint8_t       flip;
} DirPin_t;

static const DirPin_t s_dir[4] = {
    { APP_AIN1_PORT, APP_AIN1_PIN, APP_AIN2_PORT, APP_AIN2_PIN, APP_MOTOR_FLIP_1 }, /* out[0] 左前 → A 路 左上 */
    { APP_DIN1_PORT, APP_DIN1_PIN, APP_DIN2_PORT, APP_DIN2_PIN, APP_MOTOR_FLIP_4 }, /* out[1] 右前 → D 路 右上 */
    { APP_BIN1_PORT, APP_BIN1_PIN, APP_BIN2_PORT, APP_BIN2_PIN, APP_MOTOR_FLIP_2 }, /* out[2] 左后 → B 路 左下 */
    { APP_CIN1_PORT, APP_CIN1_PIN, APP_CIN2_PORT, APP_CIN2_PIN, APP_MOTOR_FLIP_3 }, /* out[3] 右后 → C 路 右下 */
};

static const uint32_t s_channel[4] = {
    TIM_CHANNEL_1,   /* A 路 → PA6 */
    TIM_CHANNEL_4,   /* D 路 → PB1 */
    TIM_CHANNEL_2,   /* B 路 → PA7 */
    TIM_CHANNEL_3,   /* C 路 → PB0 */
};

static void set_dir(uint8_t idx, uint8_t in1, uint8_t in2)
{
    HAL_GPIO_WritePin(s_dir[idx].p1, s_dir[idx].i1,
                      in1 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(s_dir[idx].p2, s_dir[idx].i2,
                      in2 ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void Motor_Init(void)
{
    HAL_TIM_PWM_Start(APP_PWM_TIM, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(APP_PWM_TIM, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(APP_PWM_TIM, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(APP_PWM_TIM, TIM_CHANNEL_4);

    /* STBY 不拉高，TB6612 会一直待机、电机不动。
     * 本车 PCB 已把 STBY 默认接高，无需 MCU 拉高，下面这行先注释掉。
     * 换了没有默认上拉的驱动板时，恢复它并解注释 app_config.h 里两个宏。 */
    // HAL_GPIO_WritePin(APP_STBY_PORT, APP_STBY_PIN, GPIO_PIN_SET);

    Motor_AllBrake();
}

//void Motor_Standby(uint8_t on)      /* 已停用：STBY 由 PCB 默认拉高 */
//{
//    HAL_GPIO_WritePin(APP_STBY_PORT, APP_STBY_PIN,
//                      on ? GPIO_PIN_RESET : GPIO_PIN_SET);
//}

void Motor_AllBrake(void)
{
    uint8_t i;
    for (i = 0; i < 4; i++) {
        __HAL_TIM_SET_COMPARE(APP_PWM_TIM, s_channel[i], 0);
        set_dir(i, 0, 0);              /* IN1=0, IN2=0 → 制动 */
    }
}

void Motor_Set(uint8_t idx, int16_t cmd)
{
    int32_t c = cmd;
    uint32_t arr;
    uint32_t ccr;
    uint32_t dead_ccr;
    int32_t mag;

    if (idx >= 4) return;

    if (c >  APP_WHEEL_CMD_MAX) c =  APP_WHEEL_CMD_MAX;
    if (c < -APP_WHEEL_CMD_MAX) c = -APP_WHEEL_CMD_MAX;

    /* 电机两根线接反的轮子：把命令取反，物理转向才和运动学一致。
     * 只翻这里、不翻编码器——翻完之后轮子按预期方向转，
     * 编码器数到的脉冲符号自然就对上了。 */
    if (s_dir[idx].flip) c = -c;

    /* 目标值 ±APP_WHEEL_CMD_MAX 映射到 PWM 占空比 DEAD ~ ARR（含死区补偿）。
     * 用运行时读 ARR，CubeMX 里改 PWM 频率不用回来改代码。
     *
     * 补偿公式：ccr = DEAD_CCR + |c| × (arr − DEAD_CCR) / APP_WHEEL_CMD_MAX
     *   意思是「先把死区那一截垫掉，剩下的按比例分」：
     *     |c| = 0     → 0（下面走制动，不给残余占空比）
     *     |c| = MAX   → arr（满占空比，和补偿前一致）
     * 补偿前 c 与占空比成正比，但扣掉固定死区后，有效驱动与 c 不再成正比：
     * 慢轮损失的比例远大于快轮，差速被放大（详见 app_config.h 的
     * APP_MOTOR_DEAD_PCT 注释）。补偿后有效驱动与 c 严格成正比。 */
    arr = APP_PWM_TIM->Instance->ARR;
    dead_ccr = arr * APP_MOTOR_DEAD_PCT / 100u;
    /* 防呆：DEAD_PCT 若被误配成 >=100，(arr - dead_ccr) 会无符号下溢成天文数字，
     * 后面除法再溢出，占空比直接乱掉。配置错时退化成「几乎满占空比」。 */
    if (dead_ccr >= arr) dead_ccr = arr - 1u;
    mag = (c < 0) ? -c : c;
    if (mag == 0) {
        ccr = 0;
    } else {
        ccr = dead_ccr
            + (uint32_t)(mag * (int32_t)(arr - dead_ccr) / APP_WHEEL_CMD_MAX);
    }
    __HAL_TIM_SET_COMPARE(APP_PWM_TIM, s_channel[idx], ccr);

    if (c > 0)       set_dir(idx, 0, 1);   /* 正转 */
    else if (c < 0)  set_dir(idx, 1, 0);   /* 反转 */
    else             set_dir(idx, 0, 0);   /* 制动 */
}
