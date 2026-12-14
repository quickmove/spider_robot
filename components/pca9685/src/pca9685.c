#include "spider_pca9685.h"

#include "spider_pca9685_math.h"

#include <string.h>

#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"

static const char *TAG = "pca9685";

/* 写入：起始寄存器 + 数据 */
static esp_err_t write_reg(const pca9685_t *dev, uint8_t reg, const uint8_t *data, size_t len)
{
    uint8_t buf[8];
    if (len + 1 > sizeof(buf)) {
        return ESP_ERR_INVALID_SIZE;
    }
    buf[0] = reg;
    memcpy(&buf[1], data, len);
    return i2c_master_transmit(dev->dev, buf, len + 1, 100);
}

static esp_err_t write_reg8(const pca9685_t *dev, uint8_t reg, uint8_t val)
{
    return write_reg(dev, reg, &val, 1);
}

static esp_err_t read_reg8(const pca9685_t *dev, uint8_t reg, uint8_t *val)
{
    return i2c_master_transmit_receive(dev->dev, &reg, 1, val, 1, 100);
}

/*
 * MODE1 写入：始终保留 AI（寄存器地址自增）与 ALLCALL 位。
 *
 * 多字节写（LEDn 四连写、ALL_LED 四连写）依赖 AI=1；复位后 AI 默认为 0，
 * 若清掉它，后续 5 字节事务会把所有数据都写进同一个寄存器。
 */
static esp_err_t mode1_write(const pca9685_t *dev, uint8_t bits)
{
    return write_reg8(dev, PCA9685_REG_MODE1,
                      (uint8_t)(bits | PCA9685_MODE1_AI | PCA9685_MODE1_ALLCALL));
}

/* OE 是普通 GPIO，必须显式配成输出，否则 gpio_set_level() 不会真正驱动引脚 */
static esp_err_t oe_gpio_init(pca9685_t *dev, int oe_gpio)
{
    dev->oe_gpio = oe_gpio;
    if (oe_gpio < 0) {
        return ESP_OK;      /* 未接 OE：输出永久使能 */
    }

    gpio_config_t io = {
        .pin_bit_mask = 1ULL << oe_gpio,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&io), "spider", "配置 OE GPIO%d 失败", oe_gpio);
    gpio_set_level(oe_gpio, 1);     /* 高 = 关断全部输出 */
    return ESP_OK;
}

/* 通用呼叫软复位后需等待振荡器稳定 */
#define SWRESET_SETTLE_MS  2

esp_err_t pca9685_reset(const pca9685_t *dev)
{
    /*
     * SWRESET 必须发往 I2C 通用呼叫地址 0x00 并携带数据 0x06。
     * 直接对器件地址发一个 0x06 只会改寄存器指针，不会复位任何东西。
     */
    i2c_device_config_t gc_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = 0x00,
        .scl_speed_hz = dev->scl_speed_hz,
    };
    i2c_master_dev_handle_t gc = NULL;
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(dev->bus, &gc_cfg, &gc),
                        "spider", "注册通用呼叫设备失败");

    uint8_t swreset = 0x06;
    esp_err_t err = i2c_master_transmit(gc, &swreset, 1, 100);
    i2c_master_bus_rm_device(gc);

    ESP_RETURN_ON_ERROR(err, "spider", "SWRESET 失败");
    vTaskDelay(pdMS_TO_TICKS(SWRESET_SETTLE_MS));
    return ESP_OK;
}

esp_err_t pca9685_probe(const pca9685_t *dev, uint8_t *mode1_out)
{
    uint8_t v = 0;
    ESP_RETURN_ON_ERROR(read_reg8(dev, PCA9685_REG_MODE1, &v), "spider", "读 MODE1 失败");
    if (mode1_out) {
        *mode1_out = v;
    }
    return ESP_OK;
}

/*
 * 探测失败时把总线现状摊开：空闲电平 + 全地址扫描。
 *
 * 三种典型结论，直接对应三种修法：
 *   扫描为空              → VDD(3.3V)/GND/SDA/SCL 没接好，或模块没供电
 *   只有 0x40 有应答       → 板子用的是出厂默认地址，SPIDER_PCA9685_ADDR 要改
 *   配置地址有应答但读不通 → 400kHz 下时序余量不足，降速重试
 */
static bool pca9685_bus_diagnose(const pca9685_t *dev, int sda_gpio, int scl_gpio,
                                 uint8_t addr)
{
    ESP_LOGE(TAG, "I2C 空闲电平 SDA(GPIO%d)=%d SCL(GPIO%d)=%d（正常应为 1，0 表示被拉死）",
             sda_gpio, gpio_get_level(sda_gpio),
             scl_gpio, gpio_get_level(scl_gpio));

    bool addr_seen = false;
    int found = 0;
    for (uint16_t a = 0x08; a <= 0x77; a++) {
        if (i2c_master_probe(dev->bus, a, 10) == ESP_OK) {
            ESP_LOGE(TAG, "I2C 扫描: 0x%02x 有应答", a);
            found++;
            if (a == addr) {
                addr_seen = true;
            }
        }
    }

    if (found == 0) {
        ESP_LOGE(TAG, "I2C 扫描 0x08~0x77 无任何应答：先查 VDD(3.3V)/GND/SDA/SCL 接线，"
                      "以及模块自带的 10kΩ 上拉是否拉到 3.3V");
    } else if (!addr_seen) {
        ESP_LOGE(TAG, "配置地址 0x%02x 不在扫描结果中；若板子未改过地址，"
                      "默认通常是 0x40，请修改 SPIDER_PCA9685_ADDR", addr);
    }
    return addr_seen;
}

esp_err_t pca9685_set_freq(pca9685_t *dev, uint16_t freq_hz)
{
    uint8_t presc = 0;
    if (!pca9685_math_prescale(freq_hz, &presc)) {
        ESP_LOGE(TAG, "频率 %uHz 超出可设范围 [%u,%u]", freq_hz,
                 PCA9685_MIN_FREQ_HZ, PCA9685_MAX_FREQ_HZ);
        return ESP_ERR_INVALID_ARG;
    }

    /*
     * 改分频的正确顺序（数据手册 §7.3.5）：
     *   SLEEP=1 → 写 PRESCALE(0xFE) → 等振荡器稳定 → 清 SLEEP 并 RESTART。
     * 分频值不是 MODE1 的内容，不能写到 0x00。
     */
    ESP_RETURN_ON_ERROR(mode1_write(dev, PCA9685_MODE1_SLEEP),
                        "spider", "进入睡眠失败");
    ESP_RETURN_ON_ERROR(write_reg8(dev, PCA9685_REG_PRESCALE, presc),
                        "spider", "写分频失败");

    vTaskDelay(pdMS_TO_TICKS(1));
    ESP_RETURN_ON_ERROR(mode1_write(dev, PCA9685_MODE1_RESTART),
                        "spider", "重启振荡器失败");

    dev->freq_hz = freq_hz;
    dev->period_counts = 4096;

    ESP_LOGI(TAG, "PWM 频率 %uHz（prescale=%u，实测等效 %uHz，周期 %luµs，%u counts）",
             freq_hz, presc, pca9685_math_actual_freq(presc),
             (unsigned long)pca9685_math_period_us(freq_hz), dev->period_counts);
    return ESP_OK;
}

uint16_t pca9685_get_freq(const pca9685_t *dev)
{
    return dev->freq_hz;
}

esp_err_t pca9685_init(pca9685_t *dev, int sda_gpio, int scl_gpio,
                       uint32_t i2c_freq_hz, uint8_t addr, uint16_t pwm_freq_hz,
                       int oe_gpio)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    /*
     * OE 先配置为输出并置高（关断），再做一切 I2C 操作。
     * 上电与初始化期间舵机必须是瘫软态，否则 I2C 配置过程中就会按复位默认值
     * 输出脉冲。配成输出是必须的——只调 gpio_set_level() 不会驱动引脚。
     */
    ESP_RETURN_ON_ERROR(oe_gpio_init(dev, oe_gpio), "spider", "OE 初始化失败");

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = sda_gpio,
        .scl_io_num = scl_gpio,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_cfg, &dev->bus), "spider", "创建 I2C 总线失败");

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = i2c_freq_hz,
    };
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(dev->bus, &dev_cfg, &dev->dev),
                        "spider", "注册 I2C 设备失败");

    uint32_t speed_hz = i2c_freq_hz;
    uint8_t mode1 = 0;
    esp_err_t err = pca9685_probe(dev, &mode1);

    if (err != ESP_OK) {
        bool addr_seen = pca9685_bus_diagnose(dev, sda_gpio, scl_gpio, addr);

        /*
         * 地址对、但 400kHz 下读不回来：多半是跳线过长/上拉偏弱，时序余量不够。
         * 舵机 PWM 只关心寄存器写入的最终值，降速不影响功能，先降到 100kHz。
         */
        if (addr_seen && speed_hz > 100000) {
            ESP_LOGW(TAG, "0x%02x 有应答但 %uHz 读寄存器失败，降到 100kHz 重试",
                     addr, (unsigned)speed_hz);
            ESP_RETURN_ON_ERROR(i2c_master_bus_rm_device(dev->dev), "spider",
                                "移除 I2C 设备失败");
            speed_hz = 100000;
            dev_cfg.scl_speed_hz = speed_hz;
            ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(dev->bus, &dev_cfg, &dev->dev),
                                "spider", "重新注册 I2C 设备失败");
            err = pca9685_probe(dev, &mode1);
        }

        if (err != ESP_OK) {
            ESP_LOGE(TAG, "PCA9685 无响应 (addr 0x%02x)：检查接线与上拉", addr);
            return err;
        }
    }

    dev->scl_speed_hz = speed_hz;

    ESP_RETURN_ON_ERROR(pca9685_reset(dev), "spider", "软复位失败");

    /* MODE2：推挽输出（OUTDRV=1），极性保持正常（INV=0，脉宽为高电平段） */
    ESP_RETURN_ON_ERROR(write_reg8(dev, PCA9685_REG_MODE2, PCA9685_MODE2_OUTDRV),
                        "spider", "写 MODE2 失败");

    /* 保持睡眠、打开 AI，再一次性关断 16 路（多字节写依赖 AI） */
    ESP_RETURN_ON_ERROR(mode1_write(dev, PCA9685_MODE1_SLEEP),
                        "spider", "进入睡眠失败");
    ESP_RETURN_ON_ERROR(pca9685_all_channels_off(dev), "spider", "关闭全部通道失败");

    /* set_freq 负责写分频并唤醒振荡器 */
    ESP_RETURN_ON_ERROR(pca9685_set_freq(dev, pwm_freq_hz), "spider", "设置频率失败");

    /* 全部配置就绪后才使能输出：此前舵机一直处于硬件关断态 */
    pca9685_oe_set(dev, true);

    ESP_LOGI(TAG, "就绪 addr=0x%02x SDA=%d SCL=%d I2C=%uHz OE=%d MODE1=0x%02x",
             addr, sda_gpio, scl_gpio, (unsigned)speed_hz, oe_gpio, mode1);
    return ESP_OK;
}

void pca9685_oe_set(const pca9685_t *dev, bool enable)
{
    if (dev == NULL || dev->oe_gpio < 0) {
        return;
    }
    /* OE 低有效：高 = 关断全部 16 路输出 */
    gpio_set_level(dev->oe_gpio, enable ? 0 : 1);
}

esp_err_t pca9685_set_counts(const pca9685_t *dev, uint8_t ch, uint16_t counts)
{
    if (ch >= PCA9685_CH_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    if (counts > PCA9685_PWM_RES_MAX) {
        counts = PCA9685_PWM_RES_MAX;
    }

    /*
     * 四寄存器连续写：ON_L, ON_H, OFF_L, OFF_H。
     * ON 固定为 0，高电平从周期起点持续到 OFF 计数——这才是伺服要的正脉冲。
     * （ON 与 OFF 都写 counts 时两者相等，输出恒低，舵机不会动。）
     */
    uint8_t reg = PCA9685_REG_LED0_LED15 + (ch * 4);
    uint8_t lo = (uint8_t)(counts & 0xFF);
    uint8_t hi = (uint8_t)(counts >> 8);

    uint8_t buf[5];
    buf[0] = reg;
    buf[1] = 0x00;
    buf[2] = 0x00;
    buf[3] = lo;
    buf[4] = hi & 0x0F;

    return i2c_master_transmit(dev->dev, buf, sizeof(buf), 100);
}

esp_err_t pca9685_set_pulse_us(const pca9685_t *dev, uint8_t ch, uint16_t pulse_us)
{
    if (dev->freq_hz == 0) {
        return ESP_ERR_INVALID_STATE;   /* 尚未成功设置过频率 */
    }
    uint16_t counts = pca9685_math_counts_from_pulse(pulse_us, dev->freq_hz);
    return pca9685_set_counts(dev, ch, counts);
}

esp_err_t pca9685_channel_off(const pca9685_t *dev, uint8_t ch)
{
    if (ch >= PCA9685_CH_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    /* OFF_H 的 full-off 位（bit4）：与占空 0 不同，前者强制该路恒低 */
    uint8_t reg = PCA9685_REG_LED0_LED15 + (ch * 4);
    uint8_t buf[5] = { reg, 0x00, 0x00, 0x00, PCA9685_LED_H_FULL_OFF };
    return i2c_master_transmit(dev->dev, buf, sizeof(buf), 100);
}

esp_err_t pca9685_all_channels_off(const pca9685_t *dev)
{
    /* ALL_LED 寄存器一次写 16 路（0xFA~0xFD），避免 16 次 I2C 事务 */
    uint8_t buf[5] = {
        PCA9685_REG_ALLLED_ON_L, 0x00, 0x00, 0x00, PCA9685_LED_H_FULL_OFF
    };
    return i2c_master_transmit(dev->dev, buf, sizeof(buf), 100);
}

esp_err_t pca9685_sleep(const pca9685_t *dev, bool on)
{
    /* 保持 AI/ALLCALL，否则唤醒后多字节写会失效 */
    return mode1_write(dev, on ? PCA9685_MODE1_SLEEP : PCA9685_MODE1_RESTART);
}
