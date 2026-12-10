/*
 * Board: OSPTEK HueLeaf Base (osptek/devkit-hueleaf_base)
 *   - MCU:     ESP32-C5 (ESP32-C5HF4, RISC-V, 4 MB flash, no PSRAM, native USB)
 *   - Panel:   3.7" 720x480 6-color e-paper (EPD037A02, JD7601 controller)
 *   - Power:   AXP2101 PMIC over I2C0 (DCDC1 3.3 V main rail, VBAT + NTC ADC)
 *   - RTC:     PCF8563 over I2C0 (0x51, backed by always-on AXP2101 RTCLDO)
 *   - Unused:  microSD (ALDO3 off, slot empty), IMU/NFC (DLDO1 off)
 *
 * Pin map, JD7601 init registers, and AXP2101 configuration extracted from
 * osptek/devkit-hueleaf_base (pin_map.h, screen_driver.c, panel_profile.h,
 * panel_lut.h, axp2101.c, board.c).
 */
#pragma once

/* ------------------------------------------------------------------ */
/* Panel SPI2 pin map                                                 */
/* ------------------------------------------------------------------ */
#define EPD_PIN_MOSI    0    /* eink_sda / spi2_sdi */
#define EPD_PIN_SCLK    1    /* eink_clk / spi2_sck */
#define EPD_PIN_CS      5    /* eink_cs */
#define EPD_PIN_DC      6    /* eink_dc */
#define EPD_PIN_RST     7    /* eink_rst */
#define EPD_PIN_BUSY    8    /* eink_busy: active low (0 = busy, 1 = idle) */

#define EPD_SPI_HOST    SPI2_HOST
#define EPD_SPI_HZ      (2 * 1000 * 1000)   /* EPD037_SPI_HZ: 2 MHz */

/* Panel geometry: 720x480 native scan order, 4bpp packed = 172,800 bytes.
 * Each native scanline is 720 / 2 = 360 bytes. */
#define EPD_WIDTH       720
#define EPD_HEIGHT      480
#define TESSERAE_STREAM_FRAMES  1
#define EPD_STREAM_ROWS 16   /* 16 * 360 B = 5,760 B/strip; 480 / 16 = 30 exact strips */
#define EPD_BUF_BYTES   ((EPD_WIDTH * EPD_HEIGHT) / 2)

/* Six-ink Spectra palette nibble values (screen_driver.h) */
#define EPD_COL_BLACK   0x0
#define EPD_COL_WHITE   0x1
#define EPD_COL_YELLOW  0x2
#define EPD_COL_RED     0x3
#define EPD_COL_BLUE    0x5
#define EPD_COL_GREEN   0x6

/* ------------------------------------------------------------------ */
/* AXP2101 PMIC over I2C0: VBAT/NTC telemetry, unused LDOs disabled   */
/* ------------------------------------------------------------------ */
#define BOARD_HAS_PMIC          1
#define PMIC_I2C_PORT           0
#define PMIC_I2C_SDA            2
#define PMIC_I2C_SCL            3
#define PMIC_I2C_HZ             100000
#define PMIC_AXP2101_ADDR       0x34
#define PMIC_PIN_IRQ            25

/* Keep unused peripheral LDOs off (ALDO1 = 1.8 V, ALDO3 = TF card,
 * DLDO1 = IMU/NFC); e-paper runs off main 3.3 V DCDC1 and PCF8563 runs
 * off internal RTCLDO. */
#define PMIC_LDO_ONOFF0_MASK    0

/* Route battery_read_mv() through AXP2101 VBAT ADC (battery.c) */
#define BOARD_BATTERY_PMIC      1

/* Driver-scoped deep-sleep low-park mask so upstream src/main.c stays untouched:
 * GPIO10 (unpowered TF_CS) and GPIO26 (NFC_EN). */
#define JD7601_SLEEP_DRIVE_LOW_MASK  ((1ULL << 10) | (1ULL << 26))

/* ------------------------------------------------------------------ */
/* Tesserae device identity & relay catalog contract                  */
/* ------------------------------------------------------------------ */
#define TESSERAE_DEVICE_MODEL   "HueLeaf_Base"
#define TESSERAE_DEVICE_KIND    "hueleaf_base_3_7"
#define TESSERAE_RELAY_MODEL    "esp32_client"
#define TESSERAE_RELAY_GAMUT    "spectra_6"

/* Selected panel driver: JD7601 6-color single-controller SPI (EPD037A02) */
#define PANEL_DRIVER_JD7601_SPECTRA6 1