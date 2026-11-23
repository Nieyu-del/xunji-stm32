#ifndef __APP_CONFIG_H
#define __APP_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

/* ==========================================================================
 * 巡线小车 STM32 侧 · 总配置文件
 * 板子：STM32F103C8T6（LQFP48）  HAL 库 + CMake
 * 所有「以后要调的数」都放这里，别散落在各个 .c 里。
 * ========================================================================== */

#include <stdint.h>
#include "stm32f1xx_hal.h"

/* --------------------------------------------------------------------------
 * 1. CubeMX 生成的句柄
 *    这三个名字是 CubeMX 默认命名。若你在 CubeMX 里改了名字，改这三行即可。
 *    huart2 = 串口2（收 K230）
 *    htim3  = 四路 PWM（TIM3 的 CH1~CH4）
 *    htim4  = 速度环的 5ms 节拍（TIM4 更新中断）
 * -------------------------------------------------------------------------- */
extern UART_HandleTypeDef huart2;
extern TIM_HandleTypeDef  htim3;
extern TIM_HandleTypeDef  htim4;

#define APP_UART            (&huart2)
#define APP_PWM_TIM         (&htim3)
#define APP_TICK_TIM        (&htim4)

/* --------------------------------------------------------------------------
 * 2. 串口协议（与 K230 侧 main.py 的约定，2026-11-12 定稿）
 *    一帧长这样：  M23,100,-7\n
 *    三个数都是 ±100 的整数，0 表示不动，M0,0,0 表示停车。
 *    K230 约 16fps，即每 62ms 一行；200ms 收不到就当通信断了。
 * -------------------------------------------------------------------------- */
#define APP_CMD_MAX            100      /* 每个数的量程上限 */
#define APP_FRAME_TIMEOUT_MS   200u     /* 超时自行停车，别等 K230 发停车帧 */
#define APP_FRAME_BUF_LEN      32       /* 一行最长字节数，够用 */

/* --------------------------------------------------------------------------
 * 3. 麦轮逆解
 *    K230 发来的三个「执行量」各 ±100，逆解后每个轮子的理论目标最大到 ±300。
 *    K230 侧的轮速预算会把它压在 ±WHEEL_MAX(=本宏) 以内，正常巡线不会撞上限。
 *    电机顺序：0=左前  1=右前  2=左后  3=右后
 *    麦轮 X 型 / O 型装法、电机线接反，都会让方向不对。
 *    不用改代码，把下面对应开关改成 1 就能整组翻符号（架空试一次就知道）。
 *
 *    APP_WHEEL_CMD_MAX 是「轮子目标值」的满量程，直接决定 100 这个数对应的占空比：
 *      300 → K230 发 100 只用 33% PWM（电机三分之二的力一直闲着）
 *      150 → K230 发 100 对应 66% PWM
 *    2026-11-22 从 300 改成 150 提速；K230 的 WHEEL_MAX 必须同步成同一个数。
 * -------------------------------------------------------------------------- */
#define APP_WHEEL_CMD_MAX      150

/* 电机死区，单位「% 占空比」。低于这个占空比，轮子只发热不转。
 * 2026-11-23 加：Motor_Set 会用它在占空比上做线性补偿，
 *   补偿后  占空比 = DEAD% + (|cmd| / WHEEL_CMD_MAX) × (100% − DEAD%)
 * 为什么要补：死区是个固定值，但它吃掉的百分比随转速变。
 *   cmd=50  → 33% 占空比，扣 18% 死区只剩 15%，损失 45%
 *   cmd=110 → 73% 占空比，扣 18% 死区还剩 55%，损失 25%
 * 慢轮损失得多、快轮损失得少 = 差速被放大 → K230 说转 2.2 倍，轮子给 3.2 倍
 * → 转过头 → 下一帧反向修 → 摆。补偿就是把这个固定偏置垫掉。
 *
 * ⚠️ 取值宁可偏大不可偏小：
 *   偏大 → 所有轮子整体快一点，但差速比例仍然精确（无害，K230 降 FORWARD 即可）
 *   偏小 → 低速轮仍过不了死区，问题原样还在
 * 18 这个数来自实测「WHEEL_MIN=25(17%) 落地不转、35(23%) 能转」夹出来的区间。 */
#define APP_MOTOR_DEAD_PCT     18

#define APP_FLIP_VX            0        /* 横移方向反了改 1 */
#define APP_FLIP_VY            0        /* 前进方向反了改 1 */
#define APP_FLIP_W             0        /* 转向方向反了改 1 */
#define APP_FLIP_ALL_WHEELS    0        /* 四个轮子整体反了改 1 */

/* --------------------------------------------------------------------------
 * 4. PWM 与方向脚（TIM3 四个通道，指南建议 1kHz）
 *    真值表（来自 TB6612 四驱模块使用指南）：
 *      IN1=0, IN2=1  正转
 *      IN1=1, IN2=0  反转
 *      IN1=0, IN2=0  制动      1,1 也是制动
 *    STBY 必须拉高，否则芯片一直待机、电机一动不动。
 *    用 APP_ 前缀是为了不和 CubeMX 生成的 main.h 里的宏重名。
 * -------------------------------------------------------------------------- */
#define APP_AIN1_PORT   GPIOA
#define APP_AIN1_PIN    GPIO_PIN_4
#define APP_AIN2_PORT   GPIOA
#define APP_AIN2_PIN    GPIO_PIN_5

#define APP_BIN1_PORT   GPIOB
#define APP_BIN1_PIN    GPIO_PIN_10
#define APP_BIN2_PORT   GPIOB
#define APP_BIN2_PIN    GPIO_PIN_11

#define APP_CIN1_PORT   GPIOB
#define APP_CIN1_PIN    GPIO_PIN_12
#define APP_CIN2_PORT   GPIOB
#define APP_CIN2_PIN    GPIO_PIN_13

#define APP_DIN1_PORT   GPIOB
#define APP_DIN1_PIN    GPIO_PIN_14
#define APP_DIN2_PORT   GPIOB
#define APP_DIN2_PIN    GPIO_PIN_15

/* PCB 已把 STBY 默认接高，MCU 不再驱动该脚（2026-11-16 同步自 Keil 版） */
//#define APP_STBY_PORT   GPIOA
//#define APP_STBY_PIN    GPIO_PIN_8

/* --------------------------------------------------------------------------
 * 4b. 实物编号 / 代码下标 / 接线映射 / 转向修正
 *
 *  ⚠️ 唯一权威是 motor.c 顶部注释与 s_dir[] / s_channel[] / encoder.c 的 s_enc[]；
 *  本节只是它们的文字说明。接线、改 FLIP 一律以那三张表为准（2026-11-22 同步）。
 *
 *  【实物编号（2026-11-20 确认）】电机1=左上 2=左下 3=右下 4=右上，绕车一圈。
 *  【代码下标固定不动】0=左前 1=右前 2=左后 3=右后 = Mecanum_Split 输出下标，
 *  四路 PI / 编码器 / 电机输出共用。两套编号不是一回事，别互相套。
 *
 *  【接线】A/B/C/D 是驱动板通道，按绕车一圈插，不等于代码下标：
 *    A 路=左上(电机1)  B 路=左下(电机2)  C 路=右下(电机3)  D 路=右上(电机4)
 *    下标0 左前 → A 路 PA4/PA5    TIM3_CH1(PA6)   编码器 A1 PA0  / B1 PB5
 *    下标1 右前 → D 路 PB14/PB15  TIM3_CH4(PB1)   编码器 A4 PA10 / B4 PB8
 *    下标2 左后 → B 路 PB10/PB11  TIM3_CH2(PA7)   编码器 A2 PA1  / B2 PB6
 *    下标3 右后 → C 路 PB12/PB13  TIM3_CH3(PB0)   编码器 A3 PA9  / B3 PB7
 *  即三张表统一 [A,D,B,C]，s_channel[] = [CH1,CH4,CH2,CH3]。
 *  同一轮的 6P 座 / 方向脚 / PWM / 编码器必须落在同一行；
 *  改接线时 s_dir[] / s_channel[] / s_enc[] 三张表必须同步改。
 *    A 相走 EXTI，四个脚号 0/1/9/10 互不相同；B 相只读电平（见 5 节）。
 *    PWM 由 TIM3 四路产生（1kHz），IN1/IN2 真值表见 4 节。
 *
 *  【FLIP】宏按【通道 A/B/C/D】命名，不是按代码下标，也不是按电机N。
 *    =1 表示该轮 M+/M- 极性反，Motor_Set 把送给它的命令取反；
 *    必须与 APP_ENC_FLIP_x 同值，否则编码器读数反号 → 正反馈 → 该轮飞快。
 *    各下标实际引用：0→FLIP_1(A)  1→FLIP_4(D)  2→FLIP_2(B)  3→FLIP_3(C)。
 *    与 APP_FLIP_VX/VY/W（整组运动学方向）无关，两套别混。
 *
 *  2026-11-20 定稿历程（每步都有打印撑着，别再凭「左边」「后边」整套猜）：
 *    [1,0,0,1] / ENC 全 0  → P=-8,1,1,-7  O=159,41,41,147，两路飞快
 *    ENC 同步 [1,0,0,1]    → P=2,2,2,2    O=39,39,39,39，速度齐
 *    该状态下反的是「左下 + 右上」→ 翻那两路，两组宏都变成全 1；
 *    烧录后反的却变成「右边两个（右上 + 右下）」。
 *    两次之间只翻了下标 1、2，而右上一直反着 → 右上不在 {1,2} 内，
 *    推得 6P 座实为绕圈插；真实极性「左列天然反、右列天然正」
 *    （麦轮左右镜像安装），故定值：左列翻、右列不翻 → 两组宏均 [1,1,0,0]。
 *
 *  ⚠️ 绕圈插结论仍未做纯横移实测：直线帧 M0,100,0 四轮目标相同，看不出错位。
 *  架空发 M100,0,0（纯横移），若车斜走 / 打转，说明下标与 Mecanum_Split 的
 *  0=左前 1=右前 2=左后 3=右后 约定错位，届时三张表要一起恢复 [A,B,C,D]。
 *  当前两组宏 [1,1,0,0]；换线 / 换驱动板要重新逐个验方向。
 *
 *  motor.c 顶部有一组 #ifndef 兜底值，防止本文件被旧缓冲区覆盖时编译失败；
 *  平时以这里的值为准，两边保持一致。
 *  另：本节「下标」一律指 0~3 代码下标，「电机N」指实物编号，
 *  「A/B/C/D」指驱动板通道；三套说法不要互相套用。
 *  本节刻意与旧版保持相同行数，避免后面所有参数的行号整体偏移。
 * -------------------------------------------------------------------------- */
#define APP_MOTOR_FLIP_1   1     /* A 路 左上：翻 */
#define APP_MOTOR_FLIP_2   1     /* B 路 左下：翻 */
#define APP_MOTOR_FLIP_3   0     /* C 路 右下：不翻 */
#define APP_MOTOR_FLIP_4   0     /* D 路 右上：不翻 */

/* --------------------------------------------------------------------------
 * 5. 编码器（方案②：外部中断数脉冲，定时器全留给 PWM）
 *
 *    ⚠️ 最重要的约束：F103 的 EXTI 线是按「引脚号」分的，
 *       PA0 和 PB0 共用 EXTI0，PA9 和 PB9 共用 EXTI9 ……
 *       所以四个 A 相必须落在【四个互不相同的引脚号】上，
 *       否则两路编码器会抢同一条中断线、永远只数到一路。
 *
 *    下面默认 A 相用 PA0 / PA1 / PA9 / PA10，引脚号 0/1/9/10，互不重复。
 *    B 相只读电平定方向，用普通输入即可，不走中断。
 *    A 相在 CubeMX 里配成 GPIO_MODE_IT_RISING_FALLING（上下沿都触发 = 2 倍分辨率）。
 *
 *    注意：PA9/PA10 是 USART1 的脚，本项目不用 USART1，可以当普通 IO。
 *          如果 USART1 被占用，就换引脚，但依然要保证四个 A 相引脚号互不相同。
 * -------------------------------------------------------------------------- */
#define APP_ENC_A1_PORT   GPIOA
#define APP_ENC_A1_PIN    GPIO_PIN_0
#define APP_ENC_B1_PORT   GPIOB
#define APP_ENC_B1_PIN    GPIO_PIN_5

#define APP_ENC_A2_PORT   GPIOA
#define APP_ENC_A2_PIN    GPIO_PIN_1
#define APP_ENC_B2_PORT   GPIOB
#define APP_ENC_B2_PIN    GPIO_PIN_6

#define APP_ENC_A3_PORT   GPIOA
#define APP_ENC_A3_PIN    GPIO_PIN_9
#define APP_ENC_B3_PORT   GPIOB
#define APP_ENC_B3_PIN    GPIO_PIN_7

#define APP_ENC_A4_PORT   GPIOA
#define APP_ENC_A4_PIN    GPIO_PIN_10
#define APP_ENC_B4_PORT   GPIOB
#define APP_ENC_B4_PIN    GPIO_PIN_8

/* 编码器账本符号。
 * Motor_Set() 会把 MOTOR_FLIP=1 的轮子命令取反，轮子实际朝反方向转，
 * 编码器读数也跟着反号；这里必须同步翻回来，否则 P 恒负，
 * 误差 = target - P 越算越大，油门顶死、该轮飞快（正反馈）。
 * 规律：APP_ENC_FLIP_x 与 APP_MOTOR_FLIP_x 取值保持一致。
 * 2026-11-20 实测 P=-8,1,1,-7 / O=159,41,41,147 后把下标 0/3 翻 1，
 * 得到 P=2,2,2,2 / O=39,39,39,39；此后 MOTOR_FLIP 每次调整，这两组宏
 * 都同步改，确保 P 始终全正。当前两组宏均为 [1,1,0,0]（左列翻、右列不翻）。 */
#define APP_ENC_FLIP_1     1
#define APP_ENC_FLIP_2     1
#define APP_ENC_FLIP_3     0
#define APP_ENC_FLIP_4     0

/* --------------------------------------------------------------------------
 * 6. 四个 PI 速度环
 *    速度环每 5ms 算一次（TIM4），K230 位置环约 62ms 一次，
 *    里层比外层快十来倍，节奏才不会撞。
 *
 *    APP_FULL_PULSES_PER_TICK 是唯一必须实测标定的数：
 *      「轮子跑满量程（cmd=APP_WHEEL_CMD_MAX）时，每 5ms 应该数到多少个脉冲」。
 *    标定方法见 README：架空、发 M0,100,0、看串口打印的实测脉冲数。
 *    2026-11-22 实测 cmd=100（当时满量程 300，即 33% PWM）稳态 P=2，
 *    按线性外推 100% PWM ≈ 6.0；KI 同步 0.05→0.3。
 *    ⚠️ 6.0 是外推值不是实测满速。若电机实际到不了 6.0，PI 会顶到输出上限，
 *    表现为「发 100 和发 90 一样快」——那时把 APP_PI_IMAX 加大再试。
 * -------------------------------------------------------------------------- */
#define APP_SPEED_TICK_MS           5
#define APP_FULL_PULSES_PER_TICK   6.0f
/* ⚠️ 2026-11-23 KP 12 → 3，必须和 App_SpeedTick 里的前馈一起看：
 *    现在输出 = 前馈(cmd 本身) + PI(残差)。
 *    前馈负责「该给多少」，PI 只修「差了多少」，P 不需要再那么大。
 *    留 12 的话起步第一拍会冲 +48%，3 是 +13%。
 *    KI 保持 0.3 未动：有前馈后稳态 I 项几乎归零，它大小已不敏感。 */
#define APP_PI_KP                  3.0f
#define APP_PI_KI                  0.3f
/* 这两个数必须满足两条约束，缺一条都会变成隐性故障：
 *
 * ① OUT_MAX 必须等于执行器量程 APP_WHEEL_CMD_MAX（150）。
 *    2026-11-23 之前是 300，而 Motor_Set 在 150 就截断——PI 输出 200 时
 *    以为自己给了 67% 占空比，实际早就是 100%。多出来的那半量程是死的，
 *    而且 PI 不知道自己饱和，积分照攒不误。
 *
 * ② KI × IMAX 必须 ≥ OUT_MAX，否则积分项自己撑不满输出。
 *    旧值 0.3 × 300 = 90，只有上限的 60%：稳态时 err→0，输出全靠 P 项硬顶，
 *    误差永远消不掉，变成约 20% 的恒差（发 100 和发 90 一样快）。
 *    现在 0.3 × 500 = 150 = OUT_MAX，积分一项就能顶到满输出。 */
#define APP_PI_IMAX                500.0f
#define APP_PI_OUT_MAX             150.0f

/* 调试开关：1 = 绕过四个速度环，直接把逆解结果送给电机（开环）。
 * 只在「验电机方向」和「标定 APP_FULL_PULSES_PER_TICK」时打开，
 * 正式跑车必须改回 0，否则四个轮子快慢不一是没人管的。 */
#define APP_OPEN_LOOP               0

/* 调试打印：1=每 200ms 借 USART2 的 TX(PA2) 打印四个轮子的目标与实测。
 * 标定时打开，跑顺后关；轮询发送占主循环约 10ms，会拖慢取帧。 */
#define APP_DEBUG_PRINT             0

#ifdef __cplusplus
}
#endif

#endif /* __APP_CONFIG_H */
