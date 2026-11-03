#include "sdkconfig.h"

#include "driver/gpio.h"
#include "esp_log.h"

#include "antenna.h"
#include "config.h"

static const char TAG[] = "ANTENNA";

bool antenna_available(void)
{
    return CONFIG_ANTENNA_SWITCH_PIN >= 0;
}

esp_err_t antenna_apply(bool external)
{
#if CONFIG_ANTENNA_SWITCH_PIN >= 0
    constexpr gpio_num_t pin = (gpio_num_t)CONFIG_ANTENNA_SWITCH_PIN;
    esp_err_t err = gpio_set_direction(pin, GPIO_MODE_OUTPUT);
    if (err == ESP_OK)
        err = gpio_set_level(pin, external ? 1 : 0);
    if (err == ESP_OK)
        ESP_LOGI(TAG, "antenna: %s", external ? "external" : "onboard");
    return err;
#else
    (void)external;
    return ESP_OK;
#endif
}

void antenna_init(void)
{
    uint8_t external = 0;
    config_get_u8(CONFIG_INDEX_ANTENNA, &external); // getter falls back to the Kconfig default
    ESP_ERROR_CHECK(antenna_apply(external != 0));
}
