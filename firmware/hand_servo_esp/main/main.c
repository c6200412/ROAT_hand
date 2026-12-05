/*
 * hand_servo —— 实体机械手舵机固件（ESP-IDF 版，跑在 ESP32-S3）
 *
 * 作用：接收上位机（电脑 virtual_hand.py）发来的串口数据，驱动 5 路舵机。
 *
 * 注意：本固件【只接收角度数字，不接收相机数据】！
 *       相机连的是电脑；电脑识别完手、算出 5 个角度后，才通过串口把角度发过来。
 *
 * 协议：每帧一行 "拇指,食指,中指,无名指,小指\n"，如 "90,120,45,100,60\n"
 *       每个数 0~180（舵机角度），换行符 \n 作为帧尾。
 *
 * 接线：
 *   PCA9685       ESP32-S3
 *   VCC(逻辑)     3.3V          ← 必须 3.3V，不能 5V
 *   V+(舵机电源)   外部 5V 2A+
 *   GND           共地
 *   SDA           GPIO8
 *   SCL           GPIO9
 *   舵机信号线    PWM0~PWM4
 *
 * 串口：UART0，TX=GPIO43，RX=GPIO44（多数 ESP32-S3 开发板已接到板载 USB 转串口芯片）
 */

#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/i2c_master.h"

/* ---------------- UART 配置 ---------------- */
#define UART_PORT       UART_NUM_0
#define UART_BAUD       115200
#define UART_TX_PIN     43
#define UART_RX_PIN     44
#define UART_BUF_SIZE   256

/* ---------------- PCA9685 配置 ---------------- */
#define I2C_SDA_PIN        8
#define I2C_SCL_PIN        9
#define I2C_FREQ_HZ        100000
#define PCA9685_ADDR       0x40

#define PCA9685_MODE1      0x00
#define PCA9685_PRESCALE   0xFE   /* PRE_SCALE 寄存器地址 */
#define PCA9685_LED0_ON_L  0x06

#define NUM_SERVOS         5
#define SERVOMIN           150    /* 0°   对应的脉宽计数（需按舵机标定） */
#define SERVOMAX           600    /* 180° 对应的脉宽计数（需按舵机标定） */

/* I2C 句柄 */
static i2c_master_bus_handle_t s_bus = NULL;
static i2c_master_dev_handle_t s_pca = NULL;


/* ================= PCA9685 底层 ================= */

static void pca_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    i2c_master_transmit(s_pca, buf, 2, 100);
}

static void pca_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_NUM_0,
        .scl_io_num = I2C_SCL_PIN,
        .sda_io_num = I2C_SDA_PIN,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &s_bus));

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = PCA9685_ADDR,
        .scl_speed_hz = I2C_FREQ_HZ,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(s_bus, &dev_cfg, &s_pca));

    /* 复位 + 设置 PWM 频率为 50Hz（舵机标准频率）
     * 预分频值 = round(25MHz / (4096 * 50)) - 1 = 121 */
    pca_write_reg(PCA9685_MODE1, 0x00);
    pca_write_reg(PCA9685_MODE1, 0x10);   /* 进入 sleep 才能改 prescale */
    pca_write_reg(PCA9685_PRESCALE, 121);
    pca_write_reg(PCA9685_MODE1, 0x00);   /* 唤醒 */
    vTaskDelay(pdMS_TO_TICKS(5));
    pca_write_reg(PCA9685_MODE1, 0x20);   /* 打开 auto-increment，方便连续写 */
}

static void pca_set_pwm(uint8_t ch, uint16_t pulse)
{
    uint8_t buf[5];
    buf[0] = PCA9685_LED0_ON_L + 4 * ch;  /* 该通道的寄存器起始地址 */
    buf[1] = 0;                           /* ON_L */
    buf[2] = 0;                           /* ON_H */
    buf[3] = pulse & 0xFF;                /* OFF_L */
    buf[4] = (pulse >> 8) & 0x0F;         /* OFF_H（低 12 位有效） */
    i2c_master_transmit(s_pca, buf, 5, 100);
}

/* 角度 0~180 → 脉宽计数（线性映射，等价 Arduino 的 map()） */
static uint16_t angle_to_pulse(int angle)
{
    return (uint16_t)(SERVOMIN + (SERVOMAX - SERVOMIN) * angle / 180);
}


/* ================= UART（串口） ================= */

/* 配置串口【接收】通道：波特率 115200、8 数据位、无校验、1 停止位。
 * 装好驱动、指定好引脚后，就能用 uart_read_bytes() 读数据了。 */
static void uart_init(void)
{
    uart_config_t cfg = {
        .baud_rate = UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_PORT, UART_BUF_SIZE, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_PORT, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(UART_PORT, UART_TX_PIN, UART_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}


/* ================= 主任务 =================
 * 这个任务循环做三件事：
 *   ① 接收：uart_read_bytes() 从串口读字节
 *   ② 解析：把 "90,120,45,...\n" 拆成 5 个角度
 *   ③ 驱动：pca_set_pwm() 把角度转成 PWM 发给舵机
 */
static void servo_task(void *arg)
{
    uint8_t data[UART_BUF_SIZE];   /* 存放从串口读到的原始字节 */
    int angles[NUM_SERVOS];        /* 5 根手指的目标角度（0~180） */
    int idx = 0;                   /* 当前在解析第几根手指 */
    int value = 0;                 /* 正在拼的数字 */
    bool have_value = false;       /* 当前字段里有没有读到数字 */

    for (int i = 0; i < NUM_SERVOS; i++) {
        angles[i] = 90;   /* 上电默认 90°，避免乱甩 */
    }

    while (1) {
        /* ① 接收：从串口缓冲区读字节，最多等 10ms */
        int len = uart_read_bytes(UART_PORT, data, sizeof(data), pdMS_TO_TICKS(10));

        /* ② 解析：逐字符处理刚读到的数据 */
        for (int i = 0; i < len; i++) {
            char c = data[i];

            if (c >= '0' && c <= '9') {
                /* 是数字：拼进当前角度值，如 '1','2' -> 12 */
                value = value * 10 + (c - '0');
                have_value = true;

            } else if (c == ',' || c == '\n') {
                /* 是分隔符：把刚拼好的数存给当前手指 */
                if (have_value && idx < NUM_SERVOS) {
                    if (value > 180) value = 180;   /* 限幅，防止超范围 */
                    angles[idx] = value;
                    idx++;
                }
                value = 0;
                have_value = false;

                if (c == '\n') {
                    /* ③ 换行 = 一帧收完，统一刷新所有舵机 */
                    for (int k = 0; k < NUM_SERVOS; k++) {
                        pca_set_pwm(k, angle_to_pulse(angles[k]));
                    }
                    idx = 0;   /* 重置，准备收下一帧 */
                }
            }
        }
    }
}

void app_main(void)
{
    uart_init();   /* 初始化串口（接收角度用） */
    pca_init();    /* 初始化 I2C + PCA9685（驱动舵机用） */

    /* 上电先把 5 个舵机转到中间位置 */
    for (int k = 0; k < NUM_SERVOS; k++) {
        pca_set_pwm(k, angle_to_pulse(90));
    }

    /* 创建一个 FreeRTOS 任务，循环「接收 → 解析 → 驱动舵机」 */
    xTaskCreate(servo_task, "servo_task", 4096, NULL, 5, NULL);
}
