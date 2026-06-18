#include "sensor_task.hpp"
#include "app_config.hpp"
#include "app_context.hpp"
#include "messages.hpp"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

namespace App
{
    static const char *TAG = "SENSOR";

    static constexpr uint8_t MAX_FILTER_WINDOW = 32;

    static uint16_t median_u16(uint16_t *v, uint8_t n)
    {
        uint16_t sorted[MAX_FILTER_WINDOW];
        if (n > MAX_FILTER_WINDOW) n = MAX_FILTER_WINDOW;

        for (uint8_t i = 0; i < n; i++)
        {
            sorted[i] = v[i];
        }

        for (uint8_t i = 1; i < n; i++)
        {
            uint16_t key = sorted[i];
            int8_t j = i - 1;
            while (j >= 0 && sorted[j] > key)
            {
                sorted[j + 1] = sorted[j];
                j--;
            }
            sorted[j + 1] = key;
        }

        return sorted[n / 2];
    }

    static uint8_t target_from_ldr(uint16_t filtered)
    {
        if (filtered >= AppConfig::LDR_THRESHOLD_HIGH)
        {
            return AppConfig::SERVO_ANGLE_LIGHT;
        }

        if (filtered <= AppConfig::LDR_THRESHOLD_LOW)
        {
            return AppConfig::SERVO_ANGLE_DARK;
        }
        return (filtered > ((AppConfig::LDR_THRESHOLD_LOW + AppConfig::LDR_THRESHOLD_HIGH) / 2)) ? AppConfig::SERVO_ANGLE_LIGHT : AppConfig::SERVO_ANGLE_DARK;
    }

    void SensorTask::run(void *pvParameters)
    {
        auto *cfg = static_cast<SensorTaskConfig *>(pvParameters);

        adc_oneshot_unit_handle_t adc_handle;
        adc_oneshot_unit_init_cfg_t unit_cfg = { .unit_id = cfg->unit_id, .clk_src = (adc_oneshot_clk_src_t)0, .ulp_mode = ADC_ULP_MODE_DISABLE };
        ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &adc_handle));

        adc_oneshot_chan_cfg_t chan_cfg = { .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_12 };
        ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, cfg->channel, &chan_cfg));

        ESP_LOGI(TAG, "%s iniciado", cfg->name);

        // Ventana circular de muestras crudas para el filtro de mediana.
        uint16_t window[MAX_FILTER_WINDOW] = {};
        uint8_t win_size = cfg->filter_window;
        if (win_size < 1) win_size = 1;
        if (win_size > MAX_FILTER_WINDOW) win_size = MAX_FILTER_WINDOW;

        uint8_t write_idx = 0;
        uint8_t samples_collected = 0;

        while (true)
        {
            int raw_reading = 0;
            adc_oneshot_read(adc_handle, cfg->channel, &raw_reading);
            uint16_t raw = static_cast<uint16_t>(raw_reading);

            window[write_idx] = raw;
            write_idx = (write_idx + 1) % win_size;
            if (samples_collected < win_size) samples_collected++;

            uint16_t filtered = median_u16(window, samples_collected);
            uint8_t target = target_from_ldr(filtered);

            SensorMsg msg{ raw, filtered, target, xTaskGetTickCount() };
            xQueueOverwrite(g_queues.sensor, &msg);

            ESP_LOGI(TAG, "raw=%u filtered=%u target=%u (ventana=%u)",
                     raw, filtered, target, win_size);

            vTaskDelay(pdMS_TO_TICKS(cfg->period_ms));
        }
    }
}