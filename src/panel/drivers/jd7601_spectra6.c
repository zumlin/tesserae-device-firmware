/*
 * JD7601 (EPD037A02) 3.7" 720x480 (native scan order) 6-color e-paper driver.
 *
 * Ported from OSPTEK's verified ESP-IDF driver (osptek/devkit-hueleaf_base:
 * screen_driver.c, panel_profile.h, panel_lut.h, axp2101.c, pin_map.h).
 * Implements Tesserae's epd_driver_t vtable (both full-frame display() and
 * low-RAM streaming stream_begin/stream_rows/stream_end), configures HueLeaf
 * Base's AXP2101 (disabling unused ALDO1/ALDO3/DLDO1 rails, setting 200 mA
 * charge limit, disabling TS pin fault for 2-wire LiPo cells, keeping VBAT
 * ADC active, and clearing IRQs before sleep), and manages deep-sleep pad
 * holds directly so src/pmic.c and src/main.c remain untouched.
 */
#include "app_config.h"

#if defined(PANEL_DRIVER_JD7601_SPECTRA6)

#include "drivers/jd7601_spectra6.h"
#include "../busy_sleep.h"
#include "diag_run.h"

#include <stdint.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/soc_caps.h"

#ifdef BOARD_HAS_PMIC
#include "driver/i2c_master.h"
#include "i2c_bus.h"
#include "pmic.h"
#endif

static const char *TAG = "epd_jd7601";

#define JD7601_CHUNK_BYTES       2048
#define JD7601_BUSY_TIMEOUT_MS   120000
#define JD7601_DRF_ASSERT_MS     150

/* AXP2101 registers and bitmasks */
#define AXP2101_REG_STATUS1      0x00
#define AXP2101_REG_STATUS2      0x01
#define AXP2101_REG_ADC_CTRL     0x30
#define AXP2101_REG_INTSTS1      0x48
#define AXP2101_REG_INTSTS3      0x4A
#define AXP2101_REG_TS_CTRL      0x50
#define AXP2101_REG_ICC_CHG      0x62
#define AXP2101_REG_BAT_DET      0x68
#define AXP2101_REG_LDO_ONOFF0   0x90

#define AXP2101_ADC_VBAT_BIT     0
#define AXP2101_ADC_TS_BIT       1
#define AXP2101_ADC_VBUS_BIT     2
#define AXP2101_ADC_VSYS_BIT     3
#define AXP2101_ADC_TDIE_BIT     4
#define AXP2101_ADC_KEEP_MASK    (1u << AXP2101_ADC_VBAT_BIT)
#define AXP2101_ADC_UNUSED_MASK  ((1u << AXP2101_ADC_TS_BIT)   | \
                                  (1u << AXP2101_ADC_VBUS_BIT) | \
                                  (1u << AXP2101_ADC_VSYS_BIT) | \
                                  (1u << AXP2101_ADC_TDIE_BIT))

#define AXP2101_ALDO1_EN_BIT     0
#define AXP2101_ALDO3_EN_BIT     2
#define AXP2101_DLDO1_EN_BIT     7
#define AXP2101_UNUSED_LDO_MASK  ((1u << AXP2101_ALDO1_EN_BIT) | \
                                  (1u << AXP2101_ALDO3_EN_BIT) | \
                                  (1u << AXP2101_DLDO1_EN_BIT))
#define AXP2101_ICC_200MA        0x08  /* 200 mA constant-current limit (500 mAh cell) */
#define AXP2101_TS_PIN_DISABLE   0x10  /* bit 4 = 1: ignore unconnected TS thermistor pin */

/* Fixed DMA-capable scratch buffer so SPI transfers never DMA from flash/stack */
static DMA_ATTR uint8_t s_spi_tx[JD7601_CHUNK_BYTES];

static spi_device_handle_t s_spi;
static bool s_port_inited = false;
static bool s_streaming   = false;

/* Verified EPD037A02 (JD7601) 720x480 six-ink init table (panel_profile.h) */
typedef struct {
    uint8_t cmd;
    uint8_t val;
} jd7601_reg_t;

static const jd7601_reg_t k_epd037_init[] = {
    { 0xE9, 0x01 },
    { 0x30, 0x04 },
    { 0x41, 0x00 },
    { 0xE0, 0x02 },
    { 0xE6, 0x19 },
};

/* Built-in six-ink OTP waveform selector (panel_lut.h) */
static const uint8_t k_lut_otp_setting[] = { 0x0F, 0x29 };

static void jd7601_release_holds(void)
{
    gpio_hold_dis(EPD_PIN_RST);
    gpio_hold_dis(EPD_PIN_CS);
    gpio_hold_dis(EPD_PIN_DC);
    gpio_hold_dis(EPD_PIN_MOSI);
    gpio_hold_dis(EPD_PIN_SCLK);
#ifdef JD7601_SLEEP_DRIVE_LOW_MASK
    for (int pin = 0; pin < 64; pin++) {
        if (JD7601_SLEEP_DRIVE_LOW_MASK & (1ULL << pin)) {
            gpio_hold_dis((gpio_num_t)pin);
        }
    }
#endif
}

#ifdef BOARD_HAS_PMIC
static void hueleaf_pmic_clear_irqs(i2c_master_dev_handle_t axp)
{
    uint8_t val = 0;
    for (uint8_t r = AXP2101_REG_INTSTS1; r <= AXP2101_REG_INTSTS3; r++) {
        if (i2c_master_transmit_receive(axp, &r, 1, &val, 1, 50) == ESP_OK && val != 0) {
            uint8_t wr[2] = { r, val };
            i2c_master_transmit(axp, wr, sizeof(wr), 50);
        }
    }
}

/* Self-contained AXP2101 setup for OSPTEK HueLeaf Base so stock src/pmic.c
 * needs zero modifications:
 *   1. Releases PMIC_PIN_IRQ (GPIO25) back to pull-up input after pmic_init()'s
 *      wake pulse so open-drain nIRQ never contends with a driven-HIGH pin.
 *   2. Adopts the live I2C0 bus and forces unused peripheral rails off:
 *      ALDO1 (bit 0, 1.8 V), ALDO3 (bit 2, TF card), and DLDO1 (bit 7, IMU/NFC).
 *   3. Sets constant-current charging to 200 mA (reg 0x62 = 0x08).
 *   4. Keeps only VBAT ADC enabled (reg 0x30 bit 0), clears unused TS/VBUS/
 *      VSYS/TDIE ADCs, sets bit 4 on TS_CTRL (0x50) so 2-wire LiPo charging
 *      ignores the unconnected TS pin, and keeps BAT_DET enabled (0x68 bit 0).
 *   5. Clears latched startup IRQs (INTSTS1..3 = 0x48..0x4A, W1C) so nIRQ
 *      deasserts cleanly. */
static void hueleaf_pmic_sync(void)
{
#ifdef PMIC_PIN_IRQ
    gpio_config_t irq_in = {
        .pin_bit_mask = (1ULL << PMIC_PIN_IRQ),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&irq_in);
#endif

    i2c_master_bus_handle_t bus = NULL;
    if (i2c_master_get_bus_handle(PMIC_I2C_PORT, &bus) != ESP_OK || !bus) {
        if (i2c_bus_get(PMIC_I2C_PORT, PMIC_I2C_SDA, PMIC_I2C_SCL, &bus) != ESP_OK || !bus) {
            ESP_LOGW(TAG, "could not adopt PMIC I2C bus");
            return;
        }
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = PMIC_AXP2101_ADDR,
        .scl_speed_hz    = PMIC_I2C_HZ,
    };
    i2c_master_dev_handle_t axp = NULL;
    if (i2c_master_bus_add_device(bus, &dev_cfg, &axp) != ESP_OK) {
        ESP_LOGW(TAG, "could not attach AXP2101 handle");
        return;
    }

    uint8_t val = 0;

    /* Force ALDO1 (bit 0), ALDO3 (bit 2), and DLDO1 (bit 7) OFF in LDO_ONOFF0 (0x90) */
    uint8_t reg_onoff = AXP2101_REG_LDO_ONOFF0;
    if (i2c_master_transmit_receive(axp, &reg_onoff, 1, &val, 1, 50) == ESP_OK) {
        uint8_t wr[2] = {
            AXP2101_REG_LDO_ONOFF0,
            (uint8_t)(val & ~AXP2101_UNUSED_LDO_MASK)
        };
        i2c_master_transmit(axp, wr, sizeof(wr), 50);
    }

    /* Set constant-current charging limit to 200 mA (reg 0x62[4:0] = 0x08) */
    uint8_t reg_icc = AXP2101_REG_ICC_CHG;
    if (i2c_master_transmit_receive(axp, &reg_icc, 1, &val, 1, 50) == ESP_OK) {
        uint8_t wr[2] = { AXP2101_REG_ICC_CHG, (uint8_t)((val & 0xE0) | AXP2101_ICC_200MA) };
        i2c_master_transmit(axp, wr, sizeof(wr), 50);
    }

    /* Keep VBAT ADC enabled; disable unused TS/VBUS/VSYS/TDIE ADCs */
    uint8_t reg_adc = AXP2101_REG_ADC_CTRL;
    if (i2c_master_transmit_receive(axp, &reg_adc, 1, &val, 1, 50) == ESP_OK) {
        uint8_t wr[2] = {
            AXP2101_REG_ADC_CTRL,
            (uint8_t)((val & ~AXP2101_ADC_UNUSED_MASK) | AXP2101_ADC_KEEP_MASK)
        };
        i2c_master_transmit(axp, wr, sizeof(wr), 50);
    }

    /* Disable TS pin thermal fault so 2-wire LiPo charging stays enabled */
    uint8_t reg_ts = AXP2101_REG_TS_CTRL;
    if (i2c_master_transmit_receive(axp, &reg_ts, 1, &val, 1, 50) == ESP_OK) {
        uint8_t wr[2] = { AXP2101_REG_TS_CTRL, (uint8_t)(val | AXP2101_TS_PIN_DISABLE) };
        i2c_master_transmit(axp, wr, sizeof(wr), 50);
    }

    /* Keep battery detection enabled (reg 0x68 bit 0) */
    uint8_t reg_det = AXP2101_REG_BAT_DET;
    if (i2c_master_transmit_receive(axp, &reg_det, 1, &val, 1, 50) == ESP_OK) {
        uint8_t wr[2] = { AXP2101_REG_BAT_DET, (uint8_t)(val | 0x01) };
        i2c_master_transmit(axp, wr, sizeof(wr), 50);
    }

    uint8_t st1 = 0, st2 = 0, ts_val = 0;
    uint8_t r0 = AXP2101_REG_STATUS1, r1 = AXP2101_REG_STATUS2;
    i2c_master_transmit_receive(axp, &r0, 1, &st1, 1, 50);
    i2c_master_transmit_receive(axp, &r1, 1, &st2, 1, 50);
    i2c_master_transmit_receive(axp, &reg_ts, 1, &ts_val, 1, 50);
    ESP_LOGI(TAG, "AXP2101 sync: STATUS1=0x%02X STATUS2=0x%02X TS=0x%02X (chg_state=%u)",
             st1, st2, ts_val, st2 & 0x07);

    hueleaf_pmic_clear_irqs(axp);
    i2c_master_bus_rm_device(axp);
}

/* Prepare AXP2101 for deep sleep without breaking next-wake battery readings
 * or unattended USB charging (keep VBAT ADC and BAT_DET active; disable
 * unused ADCs and clear IRQs so nIRQ stays HIGH). */
static void hueleaf_pmic_sleep(void)
{
    i2c_master_bus_handle_t bus = NULL;
    if (i2c_master_get_bus_handle(PMIC_I2C_PORT, &bus) != ESP_OK || !bus) {
        return;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = PMIC_AXP2101_ADDR,
        .scl_speed_hz    = PMIC_I2C_HZ,
    };
    i2c_master_dev_handle_t axp = NULL;
    if (i2c_master_bus_add_device(bus, &dev_cfg, &axp) != ESP_OK) {
        return;
    }

    uint8_t val = 0;
    uint8_t reg_onoff = AXP2101_REG_LDO_ONOFF0;
    if (i2c_master_transmit_receive(axp, &reg_onoff, 1, &val, 1, 50) == ESP_OK) {
        uint8_t wr[2] = {
            AXP2101_REG_LDO_ONOFF0,
            (uint8_t)(val & ~AXP2101_UNUSED_LDO_MASK)
        };
        i2c_master_transmit(axp, wr, sizeof(wr), 50);
    }

    uint8_t reg_adc = AXP2101_REG_ADC_CTRL;
    if (i2c_master_transmit_receive(axp, &reg_adc, 1, &val, 1, 50) == ESP_OK) {
        uint8_t wr[2] = {
            AXP2101_REG_ADC_CTRL,
            (uint8_t)((val & ~AXP2101_ADC_UNUSED_MASK) | AXP2101_ADC_KEEP_MASK)
        };
        i2c_master_transmit(axp, wr, sizeof(wr), 50);
    }

    hueleaf_pmic_clear_irqs(axp);
    i2c_master_bus_rm_device(axp);
}
#endif /* BOARD_HAS_PMIC */

/* Block while BUSY is LOW (panel busy); idle == BUSY HIGH */
static bool wait_busy(const char *label)
{
    uint32_t waited_ms = 0;
    while (gpio_get_level(EPD_PIN_BUSY) == 0) {
        waited_ms += epd_busy_sleep(EPD_PIN_BUSY, 1, 10);
        if (waited_ms >= JD7601_BUSY_TIMEOUT_MS) {
            ESP_LOGE(TAG, "%s BUSY timeout (%u ms)", label, (unsigned)waited_ms);
            diag_note_paint(DIAG_PAINT_READY_TIMEOUT);
            return false;
        }
    }
    return true;
}

/* Every DRF must produce an observed HIGH -> LOW -> HIGH BUSY cycle */
static bool wait_refresh(void)
{
    const TickType_t t0 = xTaskGetTickCount();
    while (gpio_get_level(EPD_PIN_BUSY) != 0) {
        if ((TickType_t)(xTaskGetTickCount() - t0) >= pdMS_TO_TICKS(JD7601_DRF_ASSERT_MS)) {
            ESP_LOGE(TAG, "DRF: no BUSY assertion observed");
            diag_note_paint(DIAG_PAINT_READY_TIMEOUT);
            return false;
        }
        vTaskDelay(1);
    }
    if (!wait_busy("DRF")) {
        return false;
    }
    ESP_LOGI(TAG, "DRF busy %u ms",
             (unsigned)((xTaskGetTickCount() - t0) * portTICK_PERIOD_MS));
    return true;
}

static void spi_pre_transfer_cb(spi_transaction_t *t)
{
    gpio_set_level(EPD_PIN_DC, (int)(intptr_t)t->user);
}

static bool write_cmd(uint8_t cmd)
{
    if (!s_spi) return false;
    spi_transaction_t t = {
        .flags   = SPI_TRANS_USE_TXDATA,
        .length  = 8,
        .tx_data = { cmd },
        .user    = (void *)0,
    };
    return spi_device_polling_transmit(s_spi, &t) == ESP_OK;
}

static bool write_data(const uint8_t *data, size_t len)
{
    if (!s_spi) return false;
    while (len > 0) {
        size_t chunk = len > JD7601_CHUNK_BYTES ? JD7601_CHUNK_BYTES : len;
        if (data != s_spi_tx) {
            memcpy(s_spi_tx, data, chunk);
        }
        spi_transaction_t t = {
            .length    = chunk * 8,
            .tx_buffer = s_spi_tx,
            .user      = (void *)1,
        };
        if (spi_device_polling_transmit(s_spi, &t) != ESP_OK) {
            return false;
        }
        data += chunk;
        len  -= chunk;
    }
    return true;
}

static bool write_data_byte(uint8_t val)
{
    return write_data(&val, 1);
}

static bool write_solid(uint8_t packed_byte, size_t count)
{
    memset(s_spi_tx, packed_byte, JD7601_CHUNK_BYTES);
    while (count > 0) {
        size_t n = count > JD7601_CHUNK_BYTES ? JD7601_CHUNK_BYTES : count;
        if (!write_data(s_spi_tx, n)) {
            return false;
        }
        count -= n;
    }
    return true;
}

/* Double hardware reset sequence from OSPTEK screen_driver.c */
static bool hw_reset(void)
{
    gpio_set_level(EPD_PIN_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(EPD_PIN_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(EPD_PIN_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(EPD_PIN_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(10));
    if (!wait_busy("reset")) {
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    return true;
}

static bool panel_init_registers(void)
{
    for (size_t i = 0; i < sizeof(k_epd037_init) / sizeof(k_epd037_init[0]); i++) {
        if (!write_cmd(k_epd037_init[i].cmd)) return false;
        if (!write_data_byte(k_epd037_init[i].val)) return false;
    }
    return true;
}

/* Six-ink pre-frame startup: double reset + 0xE9 = 0x01 */
static bool panel_six_color_start(void)
{
    if (!hw_reset()) return false;
    if (!write_cmd(0xE9)) return false;
    return write_data_byte(0x01);
}

static bool select_otp_lut(void)
{
    if (!write_cmd(0x00)) return false;
    return write_data(k_lut_otp_setting, sizeof(k_lut_otp_setting));
}

/* PON (0x04) -> DRF (0x12 0x00) -> POF (0x02 0x00) -> PSR OTP (0x00 0x0F 0x29) */
static bool trigger_refresh(void)
{
    if (!write_cmd(0x04)) return false;
    if (!wait_busy("PON")) return false;
    vTaskDelay(pdMS_TO_TICKS(10));

    if (!write_cmd(0x12)) return false;
    if (!write_data_byte(0x00)) return false;
    if (!wait_refresh()) return false;

    if (!write_cmd(0x02)) return false;
    if (!write_data_byte(0x00)) return false;
    if (!wait_busy("POF")) return false;
    vTaskDelay(pdMS_TO_TICKS(20));

    if (!select_otp_lut()) {
        ESP_LOGE(TAG, "OTP LUT restore failed");
        return false;
    }
    ESP_LOGI(TAG, "refresh complete");
    return true;
}

/* ---------- epd_driver_t vtable implementation ---------- */

static esp_err_t jd7601_port_init(void)
{
    if (s_port_inited) return ESP_OK;

#ifdef BOARD_HAS_PMIC
    pmic_init();
    pmic_rails_set(true);
    hueleaf_pmic_sync();
#endif

    /* Configure outputs and idle levels BEFORE releasing deep-sleep holds
     * so RST, CS, and parked lines never glitch or float on wake. */
    gpio_config_t out = {
        .pin_bit_mask = (1ULL << EPD_PIN_DC) | (1ULL << EPD_PIN_RST),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&out));

    gpio_set_level(EPD_PIN_RST, 1);
    gpio_set_level(EPD_PIN_DC, 1);

#ifdef JD7601_SLEEP_DRIVE_LOW_MASK
    /* Park unused board lines (e.g. TF_CS GPIO10, NFC_EN GPIO26) low */
    gpio_config_t park = {
        .pin_bit_mask = JD7601_SLEEP_DRIVE_LOW_MASK,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&park) == ESP_OK) {
        for (int pin = 0; pin < 64; pin++) {
            if (JD7601_SLEEP_DRIVE_LOW_MASK & (1ULL << pin)) {
                gpio_set_level((gpio_num_t)pin, 0);
            }
        }
    }
#endif

    gpio_config_t in = {
        .pin_bit_mask = (1ULL << EPD_PIN_BUSY),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&in));

    spi_bus_config_t bus = {
        .mosi_io_num     = EPD_PIN_MOSI,
#ifdef EPD_PIN_MISO
        .miso_io_num     = EPD_PIN_MISO,
#else
        .miso_io_num     = -1,
#endif
        .sclk_io_num     = EPD_PIN_SCLK,
        .quadwp_io_num   = -1,
        .quadhd_io_num   = -1,
        .max_transfer_sz = 4096,
    };
    esp_err_t err = spi_bus_initialize(EPD_SPI_HOST, &bus, SPI_DMA_CH_AUTO);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "spi_bus_initialize failed: %s", esp_err_to_name(err));
        return err;
    }

    spi_device_interface_config_t dev = {
        .clock_speed_hz = EPD_SPI_HZ,
        .mode           = 0,
        .spics_io_num   = EPD_PIN_CS,
        .queue_size     = 4,
        .pre_cb         = spi_pre_transfer_cb,
        .flags          = SPI_DEVICE_NO_DUMMY,
    };
    err = spi_bus_add_device(EPD_SPI_HOST, &dev, &s_spi);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_add_device failed: %s", esp_err_to_name(err));
        s_spi = NULL;
        return err;
    }

    jd7601_release_holds();

    s_port_inited = true;
    ESP_LOGI(TAG, "SPI2 initialized (MOSI=%d SCLK=%d CS=%d DC=%d RST=%d BUSY=%d)",
             EPD_PIN_MOSI, EPD_PIN_SCLK, EPD_PIN_CS,
             EPD_PIN_DC, EPD_PIN_RST, EPD_PIN_BUSY);
    return ESP_OK;
}

static void jd7601_init(void)
{
    if (!s_port_inited) {
        if (jd7601_port_init() != ESP_OK) {
            return;
        }
    } else {
#ifdef BOARD_HAS_PMIC
        pmic_rails_set(true);
        hueleaf_pmic_sync();
#endif
        /* Release pad holds if re-initializing after jd7601_sleep() in the same boot */
        jd7601_release_holds();
    }

    if (!hw_reset() || !panel_init_registers()) {
        ESP_LOGE(TAG, "panel init failed");
        return;
    }
    ESP_LOGI(TAG, "JD7601 init complete (%dx%d)", EPD_WIDTH, EPD_HEIGHT);
}

static void jd7601_clear(uint8_t color)
{
    uint8_t packed = (uint8_t)((color << 4) | (color & 0x0F));
    if (!panel_six_color_start()) return;
    if (!write_cmd(0x10)) return;
    if (!wait_busy("DTM")) return;
    if (!write_solid(packed, EPD_BUF_BYTES)) return;
    trigger_refresh();
}

static void jd7601_display(const uint8_t *image)
{
    if (!image) return;
    if (!panel_six_color_start()) return;
    if (!write_cmd(0x10)) return;
    if (!wait_busy("DTM")) return;
    if (!write_data(image, EPD_BUF_BYTES)) return;
    trigger_refresh();
}

/* Paint 6 bands across the 720-pixel native scanline in palette order:
 * Black, White, Yellow, Red, Blue, Green.
 * Each scanline is EPD_WIDTH / 2 = 360 bytes (60 bytes = 120 px per band),
 * repeated across all EPD_HEIGHT = 480 hardware scanlines. */
static void jd7601_show_color_bars(void)
{
    static const uint8_t palette[] = {
        EPD_COL_BLACK, EPD_COL_WHITE, EPD_COL_YELLOW,
        EPD_COL_RED,   EPD_COL_BLUE,  EPD_COL_GREEN,
    };
    enum { BANDS = sizeof(palette) };
    const size_t line_bytes = EPD_WIDTH / 2;           /* 360 bytes per scanline */
    const size_t band_bytes = line_bytes / BANDS;      /* 60 bytes (120 px) per band */
    uint8_t line[EPD_WIDTH / 2];

    for (int b = 0; b < BANDS; b++) {
        uint8_t packed = (uint8_t)((palette[b] << 4) | palette[b]);
        size_t offset  = (size_t)b * band_bytes;
        size_t count   = (b == BANDS - 1) ? (line_bytes - offset) : band_bytes;
        memset(line + offset, packed, count);
    }

    if (!panel_six_color_start()) return;
    if (!write_cmd(0x10)) return;
    if (!wait_busy("DTM")) return;
    for (int y = 0; y < EPD_HEIGHT; y++) {
        if (!write_data(line, sizeof(line))) return;
    }
    trigger_refresh();
}

/* Diagnostic: paint all 8 nibble values (0x0..0x7) as equal bands */
static void jd7601_show_palette_sweep(void)
{
    const size_t line_bytes = EPD_WIDTH / 2;           /* 360 bytes per scanline */
    const size_t band_bytes = line_bytes / 8;          /* 45 bytes (90 px) per nibble */
    uint8_t line[EPD_WIDTH / 2];

    for (uint8_t n = 0; n < 8; n++) {
        uint8_t packed = (uint8_t)((n << 4) | n);
        size_t offset  = (size_t)n * band_bytes;
        size_t count   = (n == 7) ? (line_bytes - offset) : band_bytes;
        memset(line + offset, packed, count);
    }

    if (!panel_six_color_start()) return;
    if (!write_cmd(0x10)) return;
    if (!wait_busy("DTM")) return;
    for (int y = 0; y < EPD_HEIGHT; y++) {
        if (!write_data(line, sizeof(line))) return;
    }
    trigger_refresh();
}

static void jd7601_sleep(void)
{
    s_streaming = false;
    if (write_cmd(0x07)) {
        write_data_byte(0xA5);
    }

#ifdef BOARD_HAS_PMIC
    hueleaf_pmic_sleep();
#endif

    /* Latch active-low RST and CS HIGH across deep sleep so the JD7601 stays in
     * deep sleep, and latch DC, MOSI, SCLK, and parked lines LOW. */
    gpio_set_level(EPD_PIN_RST, 1);
    gpio_hold_en(EPD_PIN_RST);
    gpio_hold_en(EPD_PIN_CS);

    gpio_set_level(EPD_PIN_DC, 0);
    gpio_hold_en(EPD_PIN_DC);
    gpio_set_level(EPD_PIN_MOSI, 0);
    gpio_hold_en(EPD_PIN_MOSI);
    gpio_set_level(EPD_PIN_SCLK, 0);
    gpio_hold_en(EPD_PIN_SCLK);

#ifdef JD7601_SLEEP_DRIVE_LOW_MASK
    for (int pin = 0; pin < 64; pin++) {
        if (JD7601_SLEEP_DRIVE_LOW_MASK & (1ULL << pin)) {
            gpio_set_level((gpio_num_t)pin, 0);
            gpio_hold_en((gpio_num_t)pin);
        }
    }
#endif
#if SOC_GPIO_SUPPORT_HOLD_IO_IN_DSLP && !SOC_GPIO_SUPPORT_HOLD_SINGLE_IO_IN_DSLP
    gpio_deep_sleep_hold_en();
#endif
}

/* Low-SRAM streaming hooks (used when TESSERAE_STREAM_FRAMES is active).
 * Each streamed row is EPD_WIDTH / 2 = 360 bytes, matching JD7601 native RAM. */
static bool jd7601_stream_begin(void)
{
    s_streaming = false;
    if (!panel_six_color_start()) return false;
    if (!write_cmd(0x10)) return false;
    if (!wait_busy("stream DTM")) return false;
    s_streaming = true;
    return true;
}

static bool jd7601_stream_rows(const uint8_t *rows, int y0, int nrows)
{
    (void)y0;
    if (!s_streaming || !rows || nrows <= 0) return false;
    size_t nbytes = (size_t)nrows * (EPD_WIDTH / 2);
    if (!write_data(rows, nbytes)) {
        s_streaming = false;
        return false;
    }
    return true;
}

static bool jd7601_stream_end(bool refresh)
{
    bool was_streaming = s_streaming;
    s_streaming = false;
    if (!was_streaming) return false;
    if (!refresh) return true;
    return trigger_refresh();
}

const epd_driver_t jd7601_spectra6_driver = {
    .info = {
        .name      = "JD7601 Spectra-6 (720x480)",
        .width     = EPD_WIDTH,
        .height    = EPD_HEIGHT,
        .bpp       = 4,
        .buf_bytes = EPD_BUF_BYTES,
        .grayscale = false,
    },
    .port_init          = jd7601_port_init,
    .init               = jd7601_init,
    .clear              = jd7601_clear,
    .display            = jd7601_display,
    .show_color_bars    = jd7601_show_color_bars,
    .show_palette_sweep = jd7601_show_palette_sweep,
    .sleep              = jd7601_sleep,
    .stream_begin       = jd7601_stream_begin,
    .stream_rows        = jd7601_stream_rows,
    .stream_end         = jd7601_stream_end,
};

#endif /* PANEL_DRIVER_JD7601_SPECTRA6 */