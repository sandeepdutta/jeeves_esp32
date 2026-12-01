// Minimal TI INA228 (85 V, 20-bit power monitor) driver using the IDF I2C master driver.
#include "ina228.h"

#include <stdbool.h>
#include "driver/i2c_master.h"
#include "esp_log.h"

static const char *TAG = "ina228";

#define REG_CONFIG     0x00
#define REG_SHUNT_CAL  0x02
#define REG_VSHUNT     0x04
#define REG_VBUS       0x05
#define REG_DIETEMP    0x06
#define REG_CURRENT    0x07
#define REG_POWER      0x08
#define REG_MFR_ID     0x3E
#define REG_DEVICE_ID  0x3F

#define MFR_ID_TI      0x5449
#define DEVICE_ID_228  0x228

#define I2C_TIMEOUT_MS 50

// ADCRANGE=0 (default): shunt full scale is +/-163.84 mV, 312.5 nV/LSB.
#define VSHUNT_FULL_SCALE 0.16384f
#define VSHUNT_LSB        312.5e-9f
#define VBUS_LSB          195.3125e-6f
#define DIETEMP_LSB       7.8125e-3f

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev;
static float s_current_lsb;

static esp_err_t read_reg(uint8_t reg, uint8_t *buf, size_t len)
{
	return i2c_master_transmit_receive(s_dev, &reg, 1, buf, len, I2C_TIMEOUT_MS);
}

static esp_err_t read_u16(uint8_t reg, uint16_t *val)
{
	uint8_t b[2];
	esp_err_t err = read_reg(reg, b, sizeof(b));
	if (err == ESP_OK) {
		*val = ((uint16_t)b[0] << 8) | b[1];
	}
	return err;
}

// 24-bit register whose upper 20 bits hold the value (bits 3:0 reserved).
static esp_err_t read_20bit(uint8_t reg, bool is_signed, int32_t *val)
{
	uint8_t b[3];
	esp_err_t err = read_reg(reg, b, sizeof(b));
	if (err != ESP_OK) {
		return err;
	}
	uint32_t raw = ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) | ((uint32_t)b[2] << 8);
	// Shift the 20-bit field down from bits 31:12; arithmetic shift sign-extends.
	*val = is_signed ? ((int32_t)raw >> 12) : (int32_t)(raw >> 12);
	return ESP_OK;
}

static esp_err_t write_u16(uint8_t reg, uint16_t val)
{
	uint8_t b[3] = { reg, (uint8_t)(val >> 8), (uint8_t)(val & 0xFF) };
	return i2c_master_transmit(s_dev, b, sizeof(b), I2C_TIMEOUT_MS);
}

esp_err_t ina228_init(int sda_gpio, int scl_gpio, uint8_t addr, float shunt_ohms)
{
	i2c_master_bus_config_t bus_cfg = {};
	bus_cfg.i2c_port = I2C_NUM_0;
	bus_cfg.sda_io_num = sda_gpio;
	bus_cfg.scl_io_num = scl_gpio;
	bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
	bus_cfg.glitch_ignore_cnt = 7;
	bus_cfg.flags.enable_internal_pullup = true;
	esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_bus);
	if (err != ESP_OK) {
		return err;
	}

	i2c_device_config_t dev_cfg = {};
	dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
	dev_cfg.device_address = addr;
	dev_cfg.scl_speed_hz = 400000;
	err = i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev);
	if (err != ESP_OK) {
		return err;
	}

	uint16_t mfr = 0, dev = 0;
	if ((err = read_u16(REG_MFR_ID, &mfr)) != ESP_OK || (err = read_u16(REG_DEVICE_ID, &dev)) != ESP_OK) {
		ESP_LOGE(TAG, "no response at 0x%02X: %s", addr, esp_err_to_name(err));
		return err;
	}
	if (mfr != MFR_ID_TI || (dev >> 4) != DEVICE_ID_228) {
		ESP_LOGE(TAG, "unexpected IDs: mfr=0x%04X dev=0x%04X", mfr, dev);
		return ESP_ERR_NOT_FOUND;
	}

	// Pick CURRENT_LSB so the full shunt range maps onto the 20-bit current register,
	// then SHUNT_CAL = 13107.2e6 * CURRENT_LSB * R_SHUNT (datasheet eq. 2, ADCRANGE=0).
	s_current_lsb = VSHUNT_FULL_SCALE / shunt_ohms / 524288.0f;
	uint16_t shunt_cal = (uint16_t)(13107.2e6f * s_current_lsb * shunt_ohms + 0.5f);
	if ((err = write_u16(REG_SHUNT_CAL, shunt_cal)) != ESP_OK) {
		return err;
	}
	ESP_LOGI(TAG, "INA228 rev %d at 0x%02X, shunt %.4f ohm, SHUNT_CAL=%u, current LSB %.3f uA",
			 dev & 0xF, addr, shunt_ohms, shunt_cal, s_current_lsb * 1e6f);
	return ESP_OK;
}

esp_err_t ina228_read(ina228_reading_t *out)
{
	int32_t vbus, vshunt, current;
	uint8_t p[3];
	uint16_t temp;
	esp_err_t err;
	if ((err = read_20bit(REG_VBUS, false, &vbus)) != ESP_OK ||
		(err = read_20bit(REG_VSHUNT, true, &vshunt)) != ESP_OK ||
		(err = read_20bit(REG_CURRENT, true, &current)) != ESP_OK ||
		(err = read_reg(REG_POWER, p, sizeof(p))) != ESP_OK ||
		(err = read_u16(REG_DIETEMP, &temp)) != ESP_OK) {
		return err;
	}
	uint32_t power = ((uint32_t)p[0] << 16) | ((uint32_t)p[1] << 8) | p[2];  // full 24 bits, unsigned

	out->bus_voltage = vbus * VBUS_LSB;
	out->shunt_voltage = vshunt * VSHUNT_LSB;
	out->current = current * s_current_lsb;
	out->power = power * 3.2f * s_current_lsb;
	out->die_temp = (int16_t)temp * DIETEMP_LSB;
	return ESP_OK;
}
