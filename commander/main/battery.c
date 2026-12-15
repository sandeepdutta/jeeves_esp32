#include "battery.h"

#include "adc1.h"

#define BAT_ADC_CHANNEL  ADC_CHANNEL_6      /* GPIO34 */

esp_err_t battery_init(void)
{
    return adc1_add_channel(BAT_ADC_CHANNEL);
}

int battery_pin_mv(void)
{
    return adc1_read_mv(BAT_ADC_CHANNEL, 8);
}
