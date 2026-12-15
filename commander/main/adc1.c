#include "adc1.h"

#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "adc1";

#define ADC1_ATTEN ADC_ATTEN_DB_12

static adc_oneshot_unit_handle_t s_unit;
static adc_cali_handle_t s_cali;
static SemaphoreHandle_t s_lock;

esp_err_t adc1_init(void)
{
    if (s_unit) {
        return ESP_OK;
    }
    s_lock = xSemaphoreCreateMutex();
    ESP_RETURN_ON_FALSE(s_lock, ESP_ERR_NO_MEM, TAG, "mutex");
    const adc_oneshot_unit_init_cfg_t unit_cfg = { .unit_id = ADC_UNIT_1 };
    ESP_RETURN_ON_ERROR(adc_oneshot_new_unit(&unit_cfg, &s_unit), TAG, "adc unit");

#if ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    const adc_cali_line_fitting_config_t cali_cfg = {
        .unit_id = ADC_UNIT_1,
        .atten = ADC1_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_line_fitting(&cali_cfg, &s_cali) != ESP_OK) {
        ESP_LOGW(TAG, "no ADC calibration, mV readings are approximate");
        s_cali = NULL;
    }
#endif
    return ESP_OK;
}

esp_err_t adc1_add_channel(adc_channel_t ch)
{
    ESP_RETURN_ON_ERROR(adc1_init(), TAG, "init");
    const adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC1_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    xSemaphoreTake(s_lock, portMAX_DELAY);
    esp_err_t err = adc_oneshot_config_channel(s_unit, ch, &chan_cfg);
    xSemaphoreGive(s_lock);
    return err;
}

int adc1_read_raw(adc_channel_t ch, int n)
{
    if (!s_unit || n < 1) {
        return -1;
    }
    int sum = 0;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int i = 0; i < n; i++) {
        int raw;
        if (adc_oneshot_read(s_unit, ch, &raw) != ESP_OK) {
            xSemaphoreGive(s_lock);
            return -1;
        }
        sum += raw;
    }
    xSemaphoreGive(s_lock);
    return sum / n;
}

int adc1_read_mv(adc_channel_t ch, int n)
{
    int raw = adc1_read_raw(ch, n);
    if (raw < 0) {
        return -1;
    }
    int mv;
    if (s_cali && adc_cali_raw_to_voltage(s_cali, raw, &mv) == ESP_OK) {
        return mv;
    }
    return raw * 3100 / 4095;   /* rough, 12 dB attenuation */
}
