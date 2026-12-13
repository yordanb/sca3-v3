#include <Arduino.h>
#include <math.h>
#include "esp_task_wdt.h"
#include "safetyTask.h"
#include "app_shared.h"
#include "app_config.h"
#include "fault.h"

// Arus di atas ambang ini saat SSR mati (>600ms streak) dianggap SSR welded.
static constexpr float SSR_WELD_THRESHOLD_A = 0.5f;

static uint8_t g_tempInvalidStreak[SLOT_COUNT] = {0, 0, 0, 0};
static uint8_t g_currInvalidStreak[SLOT_COUNT] = {0, 0, 0, 0};
static uint8_t g_pressInvalidStreak[SLOT_COUNT] = {0, 0, 0, 0};
static uint8_t g_weldedStreak[SLOT_COUNT] = {0, 0, 0, 0};

static void raiseSlotFault(uint8_t slot, fault_code_t code)
{
    if (fault_raise(code, FAULT_SCOPE_SLOT, slot, "SafetyTask", FAULT_SEV_TRIP_SLOT))
    {
        event_t evt{};
        evt.type = EVT_FAULT;
        evt.slot = slot;
        evt.faultCode = static_cast<uint8_t>(code);
        evt.faultScope = FAULT_SCOPE_SLOT;
        evt.ts = millis();
        xQueueSend(eventQueue, &evt, 0);
    }
}

static void raiseGlobalFault(fault_code_t code)
{
    if (fault_raise(code, FAULT_SCOPE_GLOBAL, -1, "SafetyTask", FAULT_SEV_LATCH_GLOBAL))
    {
        event_t evt{};
        evt.type = EVT_FAULT;
        evt.slot = -1;
        evt.faultCode = static_cast<uint8_t>(code);
        evt.faultScope = FAULT_SCOPE_GLOBAL;
        evt.ts = millis();
        xQueueSend(eventQueue, &evt, 0);
    }
}

static uint8_t bumpStreak(uint8_t& streak)
{
    if (streak < 255) streak++;
    return streak;
}

void safetyTask(void *pvParameters)
{
    (void)pvParameters;
    esp_task_wdt_add(nullptr);
    MachineSnapshot snap{};

    for (;;)
    {
        if (!appGetSnapshot(&snap, pdMS_TO_TICKS(50)))
        {
            esp_task_wdt_reset();
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }
        esp_task_wdt_reset();

        // Maintenance dan Simulation: skip safety trip
        // Production: safety aktif normal
        if (snap.systemMode == MODE_MAINTENANCE ||
            snap.systemMode == MODE_SIMULATION ||
            fault_is_active())
        {
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }

        uint32_t now = millis();

        for (uint8_t i = 0; i < SLOT_COUNT; ++i)
        {
            const SensorPoint &t = snap.sensors.tempC[i];
            const SensorPoint &c = snap.sensors.currentA[i];
            const SensorPoint &p = snap.sensors.pressureBar[i];

            bool running = (snap.jobs[i].state == JOB_RUNNING);

            if (!running)
            {
                g_tempInvalidStreak[i] = 0;
                g_currInvalidStreak[i] = 0;
                g_pressInvalidStreak[i] = 0;

                // Welded SSR: SSR mati (desired & actual) tapi arus tetap mengalir.
                bool currFresh = c.valid && (now - c.lastUpdateMs <= g_cfg.sensorStaleTimeoutMs);
                bool weldedSuspect = currFresh &&
                                     !snap.actuator.desiredSSR[i] &&
                                     !snap.actuator.actualSSR[i] &&
                                     fabsf(c.value) > SSR_WELD_THRESHOLD_A;
                if (weldedSuspect)
                {
                    if (bumpStreak(g_weldedStreak[i]) >= 3)
                    {
                        raiseSlotFault(i, FAULT_SSR_WELDED);
                        break;
                    }
                }
                else
                {
                    g_weldedStreak[i] = 0;
                }
                continue;
            }

            g_weldedStreak[i] = 0;

            bool tempInvalid = (!t.valid || (now - t.lastUpdateMs > g_cfg.sensorStaleTimeoutMs));
            bool currInvalid = (!c.valid || (now - c.lastUpdateMs > g_cfg.sensorStaleTimeoutMs));
            bool pressureInvalid = (!p.valid || (now - p.lastUpdateMs > g_cfg.sensorStaleTimeoutMs));

            if (tempInvalid) bumpStreak(g_tempInvalidStreak[i]); else g_tempInvalidStreak[i] = 0;
            if (currInvalid) bumpStreak(g_currInvalidStreak[i]); else g_currInvalidStreak[i] = 0;
            if (pressureInvalid) bumpStreak(g_pressInvalidStreak[i]); else g_pressInvalidStreak[i] = 0;

            if (g_tempInvalidStreak[i] >= 3)
            {
                raiseSlotFault(i, FAULT_SENSOR_LOST);
                break;
            }

            if (g_currInvalidStreak[i] >= 3)
            {
                raiseSlotFault(i, FAULT_SENSOR_LOST);
                break;
            }

            if (t.valid && (now - t.lastUpdateMs <= g_cfg.sensorStaleTimeoutMs) &&
                t.value > g_cfg.maxTempC)
            {
                raiseSlotFault(i, FAULT_OVERTEMP);
                break;
            }

            if (c.valid && (now - c.lastUpdateMs <= g_cfg.sensorStaleTimeoutMs) &&
                fabsf(c.value) > g_cfg.maxCurrentA)
            {
                raiseSlotFault(i, FAULT_OVERCURRENT);
                break;
            }

            if (g_pressInvalidStreak[i] >= 3)
            {
                raiseGlobalFault(FAULT_SENSOR_LOST);
                break;
            }

            if (p.valid && p.value > g_cfg.maxPressureBar)
            {
                raiseGlobalFault(FAULT_PRESSURE_HIGH);
                break;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(200));
    }
}
