#include "task_manager.hpp"
#include "app_config.hpp"
#include "app_context.hpp"
#include "messages.hpp"
#include "sensor_task.hpp"
#include "button_task.hpp"
#include "servo_task.hpp"
#include "ready_led_task.hpp"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"

namespace App
{
    static const char *TAG = "MANAGER";

    static SensorTaskConfig sensor_cfg
    {
        /* CONFIGURACION DEL SENSOR :)*/
        AppConfig::LDR_ADC_UNIT,
        AppConfig::LDR_ADC_CHANNEL,
        AppConfig::SENSOR_PERIOD_MS,
        AppConfig::FILTER_WINDOW_SIZE,
        "Task_Sensor"
    };

    static ServoTaskConfig servo_cfg
    {
        /*CONFIGURACION DEL SERVO :)*/
        AppConfig::SERVO_GPIO,
        AppConfig::SERVO_PWM_CHANNEL,
        AppConfig::SERVO_PWM_TIMER,
        AppConfig::SERVO_PWM_MODE,
        AppConfig::SERVO_PWM_RES_BITS,
        AppConfig::SERVO_PWM_FREQ_HZ,
        AppConfig::SERVO_MIN_US,
        AppConfig::SERVO_MAX_US,
        "Task_Servo"
    };

    static ButtonTaskConfig start_btn_cfg
    {
        /* CONFIGURACION DEL BOTON DE INICIO :)*/
        AppConfig::START_BUTTON_GPIO,
        "Task_ButtonStart",
        ButtonEventType::Start,
        AppConfig::BUTTON_POLL_MS,
        true // solo reporta en flancos (cambios), no continuamente
    };

    static ButtonTaskConfig speed_btn_cfg
    {
        /* CONFIGURACION DEL BOTON DE VELOCIDAD :)*/
        AppConfig::SPEED_BUTTON_GPIO,
        "Task_ButtonSpeed",
        ButtonEventType::SpeedState,
        AppConfig::BUTTON_POLL_MS,
        true // solo reporta en flancos (presionado/soltado)
    };

    static ReadyLedTaskConfig ready_led_cfg
    {
        /* CONFIGURACION DEL LED LISTO :)*/
        AppConfig::READY_LED_GPIO,
        AppConfig::READY_LED_ON_MS,
        AppConfig::READY_LED_OFF_MS,
        "Task_ReadyLed"
    };

    static ManagerTaskConfig manager_cfg
    {
        /* CONFIGURACION DEL ADMINISTRADOR DE TAREAS :)*/
        AppConfig::HOLD_TARGET_MS,
        AppConfig::SERVO_TOLERANCE_DEG,
        AppConfig::SERVO_DELAY_SLOW_MS,
        AppConfig::SERVO_DELAY_FAST_MS,
        AppConfig::SERVO_STEP_DEG,
        "TaskManager"
    };

    static const char *state_text(eTaskState st)
    {
        switch (st)
        {
            case eRunning:
                return "RUNNING";
            case eReady:
                return "READY";
            case eBlocked:
                return "BLOCKED";
            case eSuspended:
                return "SUSPENDED";
            case eDeleted:
                return "DELETED";
            default:
                return "UNKNOWN";
        }
    }

    static void send_servo_cmd(uint8_t target, bool fast, const ManagerTaskConfig *cfg)
    {
        ServoCmd cmd
        {
            target,
            cfg->tolerance_deg,
            fast ? cfg->fast_delay_ms : cfg->slow_delay_ms,
            cfg->step_deg
        };
        xQueueOverwrite(g_queues.servo_cmd, &cmd);
    }

    static void print_states()
    {
        ESP_LOGI(TAG, "STATES sensor=%s servo=%s start=%s speed=%s ready=%s",
                 state_text(eTaskGetState(g_handles.sensor)),
                 state_text(eTaskGetState(g_handles.servo)),
                 state_text(eTaskGetState(g_handles.start_button)),
                 state_text(eTaskGetState(g_handles.speed_button)),
                 state_text(eTaskGetState(g_handles.ready_led)));
    }

    // Estados del ciclo de operacion. El sistema arranca en Idle.
    enum class SystemState
    {
        Idle,
        Operating,
        Holding
    };

    void TaskManager::run(void *pvParameters)
    {
        auto *cfg = static_cast<ManagerTaskConfig *>(pvParameters);

        bool fast_mode = false;
        bool operating = false;
        bool reached = false;
        uint8_t current_target = AppConfig::SERVO_ANGLE_DARK;
        TickType_t reached_tick = 0;

        vTaskSuspend(g_handles.sensor);
        vTaskSuspend(g_handles.servo);
        vTaskSuspend(g_handles.speed_button);
        vTaskResume(g_handles.ready_led);

        SystemState state = SystemState::Idle;

        bool target_locked = false;

        TickType_t last_log_tick = xTaskGetTickCount();

        while (true)
        {
            /* IMPLEMENTAR TAREA TASK MANAGER :)*/

            TickType_t now = xTaskGetTickCount();
            if ((now - last_log_tick) >= pdMS_TO_TICKS(3000))
            {
                print_states();
                last_log_tick = now;
            }

            ButtonMsg btn_msg;
            if (xQueueReceive(g_queues.buttons, &btn_msg, 0) == pdTRUE)
            {
                if (btn_msg.type == ButtonEventType::Start &&
                    btn_msg.pressed &&
                    state == SystemState::Idle)
                {
                    SensorMsg stale;
                    while (xQueueReceive(g_queues.sensor, &stale, 0) == pdTRUE) {}

                    target_locked = false;
                    reached = false;
                    fast_mode = false;

                    vTaskSuspend(g_handles.start_button);
                    vTaskSuspend(g_handles.ready_led);
                    vTaskResume(g_handles.sensor);
                    vTaskResume(g_handles.servo);
                    vTaskResume(g_handles.speed_button);

                    state = SystemState::Operating;
                }
                else if (btn_msg.type == ButtonEventType::SpeedState &&
                          state == SystemState::Operating &&
                          target_locked)
                {
                    fast_mode = btn_msg.pressed;
                    send_servo_cmd(current_target, fast_mode, cfg);
                }
            }

            if (state == SystemState::Operating && !target_locked)
            {
                SensorMsg sens_msg;
                if (xQueueReceive(g_queues.sensor, &sens_msg, 0) == pdTRUE)
                {
                    current_target = sens_msg.target_angle;
                    target_locked = true;

                    vTaskSuspend(g_handles.sensor);

                    send_servo_cmd(current_target, fast_mode, cfg);
                }
            }

            if (state == SystemState::Operating && target_locked)
            {
                // Revisa si el servo ya aviso que llego al objetivo
                ServoStatusMsg status;
                if (xQueueReceive(g_queues.servo_status, &status, 0) == pdTRUE)
                {
                    if (status.status == ServoStatusType::Reached &&
                        status.target_angle == current_target)
                    {
                        reached = true;
                        reached_tick = xTaskGetTickCount();
                        vTaskSuspend(g_handles.speed_button);
                        state = SystemState::Holding;
                    }
                }
            }

            if (state == SystemState::Holding && reached)
            {
                TickType_t elapsed = xTaskGetTickCount() - reached_tick;
                if (elapsed >= pdMS_TO_TICKS(cfg->hold_target_ms))
                {
                    // Termino la espera: vuelve a Idle, listo para una nueva operacion
                    vTaskSuspend(g_handles.sensor);
                    vTaskSuspend(g_handles.servo);
                    vTaskSuspend(g_handles.speed_button);

                    vTaskResume(g_handles.start_button);
                    vTaskResume(g_handles.ready_led);

                    reached = false;
                    target_locked = false;
                    state = SystemState::Idle;
                }
            }

            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }

    void app_tasks_create()
    {
        /* VERIFIQUEN LA PRIORIDAD DE LAS TAREAS y/o AJUSTENLAS EN FUNCION DE SUS RESULTADOS*/
        g_queues.sensor = xQueueCreate(1, sizeof(SensorMsg));
        g_queues.buttons = xQueueCreate(AppConfig::BUTTON_QUEUE_LEN, sizeof(ButtonMsg));
        g_queues.servo_cmd = xQueueCreate(1, sizeof(ServoCmd));
        g_queues.servo_status = xQueueCreate(1, sizeof(ServoStatusMsg));

        // Prioridades cambiadas: los valores originales eran negaitvos
        xTaskCreate(SensorTask::run, sensor_cfg.name, 4096, &sensor_cfg, 3, &g_handles.sensor);
        xTaskCreate(ServoTask::run, servo_cfg.name, 4096, &servo_cfg, 3, &g_handles.servo);
        xTaskCreate(ButtonTask::run, start_btn_cfg.name, 2048, &start_btn_cfg, 4, &g_handles.start_button);
        xTaskCreate(ButtonTask::run, speed_btn_cfg.name, 2048, &speed_btn_cfg, 4, &g_handles.speed_button);
        xTaskCreate(ReadyLedTask::run, ready_led_cfg.name, 2048, &ready_led_cfg, 1, &g_handles.ready_led);
        xTaskCreate(TaskManager::run, manager_cfg.name, 4096, &manager_cfg, 5, &g_handles.manager);
    }
}