#include "servo_task.hpp"
#include "app_context.hpp"
#include "messages.hpp"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include <cstdlib>

namespace App
{
    static const char *TAG = "SERVO";

    static uint32_t angle_to_duty(const ServoTaskConfig *cfg, uint8_t angle)
    {
        uint32_t max_duty = (1UL << cfg->resolution) - 1UL;
        uint32_t pulse_us = cfg->min_us + ((uint32_t)angle * (cfg->max_us - cfg->min_us)) / 180UL;
        return (pulse_us * max_duty * cfg->freq_hz) / 1000000UL;
    }

    static void servo_write_angle(const ServoTaskConfig *cfg, uint8_t angle)
    {
        uint32_t duty = angle_to_duty(cfg, angle);
        ledc_set_duty(cfg->mode, cfg->channel, duty);
        ledc_update_duty(cfg->mode, cfg->channel);
    }

    void ServoTask::run(void *pvParameters)
    {
        auto *cfg = static_cast<ServoTaskConfig *>(pvParameters);

        ledc_timer_config_t timer_cfg = {
            .speed_mode = cfg->mode,
            .duty_resolution = cfg->resolution,
            .timer_num = cfg->timer,
            .freq_hz = cfg->freq_hz,
            .clk_cfg = LEDC_AUTO_CLK,
            .deconfigure = false
        };
        ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

        ledc_channel_config_t ch_cfg = {
            .gpio_num = cfg->gpio,
            .speed_mode = cfg->mode,
            .channel = cfg->channel,
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = cfg->timer,
            .duty = 0,
            .hpoint = 0,
            .sleep_mode = LEDC_SLEEP_MODE_NO_ALIVE_NO_PD,
            .flags = {0},
            .deconfigure = false
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));

        uint8_t current_angle = 0;
        servo_write_angle(cfg, current_angle);

        ServoCmd cmd{};
        bool has_cmd = false;

        while (true)
        {
            /*implementar tarea :)*/

            // sin objetivo no hay nada que mover.
            if (!has_cmd)
            {
                xQueueReceive(g_queues.servo_cmd, &cmd, portMAX_DELAY);
                has_cmd = true;
            }
            else
            {
                // en movimient revisamos sin bloquear si llego un comando nuevo
                ServoCmd incoming;
                if (xQueueReceive(g_queues.servo_cmd, &incoming, 0) == pdTRUE)
                {
                    cmd = incoming;
                }
            }

            int16_t diff = static_cast<int16_t>(cmd.target_angle) - static_cast<int16_t>(current_angle);
            int16_t abs_diff = (diff < 0) ? -diff : diff;

            if (abs_diff <= cmd.tolerance_deg)
            {
                ServoStatusMsg status{ ServoStatusType::Reached, current_angle, cmd.target_angle, xTaskGetTickCount() };
                xQueueOverwrite(g_queues.servo_status, &status);

                has_cmd = false; // volvemos a esperar el siguiente comando
                continue;
            }

            if (abs_diff < cmd.step_deg)
            {
                current_angle = cmd.target_angle;
            }
            else if (diff > 0)
            {
                current_angle = static_cast<uint8_t>(current_angle + cmd.step_deg);
            }
            else
            {
                current_angle = static_cast<uint8_t>(current_angle - cmd.step_deg);
            }

            servo_write_angle(cfg, current_angle);

            ServoStatusMsg status{ ServoStatusType::Moving, current_angle, cmd.target_angle, xTaskGetTickCount() };
            xQueueOverwrite(g_queues.servo_status, &status);

            vTaskDelay(pdMS_TO_TICKS(cmd.step_delay_ms));
        }
    }
}