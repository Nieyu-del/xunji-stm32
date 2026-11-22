#include "encoder.h"
#include "app_config.h"

typedef struct {
    GPIO_TypeDef *a_port;
    uint16_t      a_pin;      /* 走 EXTI，四个必须互不相同 */
    GPIO_TypeDef *b_port;
    uint16_t      b_pin;      /* 普通输入，只读电平 */
    uint8_t       flip;       /* 方向反了置 1 */
    volatile int32_t acc;     /* 累计脉冲，中断里改 */
    int32_t       last;       /* 上次速度环读走时的值 */
} Enc_t;

/* 下标 i 必须是驱动 out[i] 的那个物理轮子的编码器，
 * 顺序跟 motor.c 的 s_dir[] / s_channel[] 严格一致（2026-11-20 同为 [A,D,B,C]）：
 *   A 路 = 左上(左前)  B 路 = 左下(左后)
 *   C 路 = 右下(右后)  D 路 = 右上(右前)
 * 四个 APP_ENC_FLIP_x / APP_ENC_x 宏按【通道】命名，换顺序时跟着通道走，
 * 值不用改。EXTI 回调靠 a_pin 唯一确定路数，四个脚号仍互不相同，重排无影响。 */
static Enc_t s_enc[4] = {
    { APP_ENC_A1_PORT, APP_ENC_A1_PIN, APP_ENC_B1_PORT, APP_ENC_B1_PIN, APP_ENC_FLIP_1, 0, 0 }, /* out[0] 左前 → A 路 */
    { APP_ENC_A4_PORT, APP_ENC_A4_PIN, APP_ENC_B4_PORT, APP_ENC_B4_PIN, APP_ENC_FLIP_4, 0, 0 }, /* out[1] 右前 → D 路 */
    { APP_ENC_A2_PORT, APP_ENC_A2_PIN, APP_ENC_B2_PORT, APP_ENC_B2_PIN, APP_ENC_FLIP_2, 0, 0 }, /* out[2] 左后 → B 路 */
    { APP_ENC_A3_PORT, APP_ENC_A3_PIN, APP_ENC_B3_PORT, APP_ENC_B3_PIN, APP_ENC_FLIP_3, 0, 0 }, /* out[3] 右后 → C 路 */
};

void Encoder_Init(void)
{
    uint8_t i;
    for (i = 0; i < 4; i++) {
        s_enc[i].acc  = 0;
        s_enc[i].last = 0;
    }
    /* GPIO / EXTI 的初始化由 CubeMX 生成的 MX_GPIO_Init() 完成，
     * 记得把四个 A 相配成 GPIO_MODE_IT_RISING_FALLING 并勾上对应 NVIC 中断。 */
}

/* --------------------------------------------------------------------------
 * HAL 的 EXTI 回调只给「引脚号」，不给端口。
 * 这正是 app_config.h 里要求四个 A 相引脚号互不相同的原因：
 * 只要不重复，光看 GPIO_Pin 就能唯一确定是哪一路编码器。
 * -------------------------------------------------------------------------- */
void Encoder_OnExti(uint16_t gpio_pin)
{
    uint8_t i;
    for (i = 0; i < 4; i++) {
        if (s_enc[i].a_pin != gpio_pin) continue;

        /* 正交 AB 解码：A 相上升/下降沿都进中断，
         * 方向看此刻 A、B 电平是否相同：
         *   正转 上升沿 A=1,B=0 / 下降沿 A=0,B=1 -> A!=B，两次都 +1
         *   反转 上升沿 A=1,B=1 / 下降沿 A=0,B=0 -> A==B，两次都 -1
         * 旧写法只读 B 相电平，正转的 +1 与 -1 相互抵消，反馈恒 0。
         * 2026-11-20 修正。 */
        uint8_t a = HAL_GPIO_ReadPin(s_enc[i].a_port, s_enc[i].a_pin);
        uint8_t b = HAL_GPIO_ReadPin(s_enc[i].b_port, s_enc[i].b_pin);
        int32_t step = (a != b) ? 1 : -1;
        if (s_enc[i].flip) step = -step;
        s_enc[i].acc += step;
        return;
    }
}

int32_t Encoder_TakePulses(uint8_t idx)
{
    int32_t now, delta;
    if (idx >= 4) return 0;

    now   = s_enc[idx].acc;
    delta = now - s_enc[idx].last;
    s_enc[idx].last = now;
    return delta;
}
