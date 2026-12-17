/*
 * Pin map for the lcdwiki 4.0" ESP32-32E display module (E32R40T / E32N40T).
 * Source: https://www.lcdwiki.com/4.0inch_ESP32-32E_Display
 *
 * MCU: ESP32-D0WD-V3 (original ESP32, dual-core LX6), 4 MB flash, no PSRAM.
 */
#pragma once

#include "driver/gpio.h"
#include "driver/spi_common.h"

/* ---- LCD: ST7796S, 320x480, 4-wire SPI (shared bus with touch) ---------- */
#define BOARD_LCD_SPI_HOST      SPI2_HOST       /* HSPI: IO_MUX pins below */
#define BOARD_LCD_SCLK          GPIO_NUM_14
#define BOARD_LCD_MOSI          GPIO_NUM_13
#define BOARD_LCD_MISO          GPIO_NUM_12     /* strapping pin (MTDI) */
#define BOARD_LCD_CS            GPIO_NUM_15     /* active low */
#define BOARD_LCD_DC            GPIO_NUM_2      /* high = data, low = command */
#define BOARD_LCD_RST           GPIO_NUM_NC     /* tied to EN (chip reset) */
#define BOARD_LCD_BL            GPIO_NUM_27     /* backlight, active high */
#define BOARD_LCD_H_RES         320             /* native (portrait) width */
#define BOARD_LCD_V_RES         480             /* native (portrait) height */

/* ---- Touch: XPT2046 resistive, on the LCD SPI bus ----------------------- */
#define BOARD_TOUCH_CS          GPIO_NUM_33     /* active low */
#define BOARD_TOUCH_IRQ         GPIO_NUM_36     /* low while touched (input only) */

/* ---- Audio: internal DAC -> FM8002E amplifier -> speaker ---------------- */
#define BOARD_AUDIO_DAC_GPIO    GPIO_NUM_26     /* DAC channel 1 (DAC_CHANNEL_MASK_CH1) */
#define BOARD_AMP_EN            GPIO_NUM_4      /* LOW = amp enabled, HIGH = shutdown */

/* ---- RGB LED: common anode, LOW = on ------------------------------------ */
#define BOARD_LED_R             GPIO_NUM_22
#define BOARD_LED_G             GPIO_NUM_16
#define BOARD_LED_B             GPIO_NUM_17

/* ---- Misc --------------------------------------------------------------- */
#define BOARD_BAT_ADC           GPIO_NUM_34     /* ADC1_CH6, input only */
#define BOARD_BOOT_BTN          GPIO_NUM_0      /* BOOT button, LOW = pressed */

/* ---- INMP441 microphone, I2S1 (SPI header; SD card unused) ------------ */
#define BOARD_MIC_SCK           GPIO_NUM_18
#define BOARD_MIC_WS            GPIO_NUM_19
#define BOARD_MIC_SD            GPIO_NUM_23

/* ---- Joystick: potentiometers on 3.3 V, switch to GND ------------------ */
#define BOARD_JOY_X             GPIO_NUM_35     /* ADC1_CH7, input only, 2-pin header */
#define BOARD_JOY_Y             GPIO_NUM_39     /* ADC1_CH3, input only, 2-pin header */
#define BOARD_JOY_SW            GPIO_NUM_32     /* LOW = pressed, I2C header, RTC */
#define BOARD_BTN1              GPIO_NUM_25     /* LOW = pressed, I2C header, RTC */
#define BOARD_BTN2              GPIO_NUM_21     /* LOW = pressed, SPI header */

/* ---- microSD (SPI3/VSPI), shared with the 4-pin SPI header -------------- */
#define BOARD_SD_CS             GPIO_NUM_5
#define BOARD_SD_MOSI           GPIO_NUM_23
#define BOARD_SD_SCLK           GPIO_NUM_18
#define BOARD_SD_MISO           GPIO_NUM_19

/*
 * Expansion wiring (see README "Expansion wiring"); SD card unused:
 *   INMP441 mic (I2S1), SPI header : SCK IO18, WS IO19, SD IO23
 *   Joystick, 2-pin header        : VRx IO35, VRy IO39 (ADC1, stick on 3.3 V)
 *   Joystick + buttons, I2C header: SW IO32, button 1 IO25 (pull-ups, RTC:
 *                                   can wake from deep sleep)
 *   Button 2, SPI header          : IO21 (pull-up, cannot wake)
 * I2S0 is used by the DAC audio path.
 */
