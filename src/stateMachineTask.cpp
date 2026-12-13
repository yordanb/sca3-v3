#include <Arduino.h>
#include <math.h>
#include "esp_task_wdt.h"
#include "stateMachineTask.h"
#include "app_shared.h"
#include "app_config.h"
#include "fault.h"
#include "actuatorTask.h"
#include "logger.h"

static void sendAck(const event_t &evt, bool accepted, cmd_ack_reason_t reason) {
    if (!ackQueue) return;
    cmd_ack_t ack{};
    switch (evt.type) {
        case EVT_CMD_START:       ack.cmd = CMD_START; break;
        case EVT_CMD_STOP:        ack.cmd = CMD_STOP; break;
        case EVT_CMD_SET_MODE:    ack.cmd = CMD_SET_MODE; break;
        case EVT_CMD_RESET_FAULT: ack.cmd = CMD_RESET_FAULT; break;
        default: return;
    }
    ack.slot = static_cast<int8_t>(evt.slot);
    ack.accepted = accepted;
    ack.reason = reason;
    xQueueSend(ackQueue, &ack, 0);
}

static bool guardNoFault() {
    return !fault_is_active();
}

static bool guardSlotCanStartUnsafe(uint8_t slot, uint32_t durationMs) {
    if (slot >= SLOT_COUNT || durationMs == 0) return false;
    if (g_app.jobs[slot].state == JOB_RUNNING) return false;
    if (g_app.machineState == MACH_FAULT_LATCHED) return false;
    return true;
}

static bool guardPowerBudgetUnsafe(uint8_t newSlot) {
    float totalCurrent = 0.0f;
    bool anyRunning = false;
    uint32_t now = millis();

    for (uint8_t i = 0; i < SLOT_COUNT; ++i) {
        if (g_app.jobs[i].state != JOB_RUNNING) continue;
        anyRunning = true;
        const SensorPoint& point = g_app.sensors.currentA[i];
        bool currFresh = point.valid && !point.stale &&
                         (now - point.lastUpdateMs <= g_cfg.sensorStaleTimeoutMs);
        float ia = currFresh ? fabsf(point.value) : g_cfg.slotNominalCurrentA[i];
        if (g_app.systemMode == MODE_PRODUCTION && !currFresh) {
            return false;
        }
        totalCurrent += ia;
    }

    if (!anyRunning) return true;
    float projected = totalCurrent + g_cfg.slotNominalCurrentA[newSlot] + g_cfg.startMarginA;
    return projected <= g_cfg.maxTotalCurrentA;
}

static void stopSlotUnsafe(uint8_t slot, job_state_t finalState) {
    appSetJobStateUnsafe(slot, finalState, 0);
    appSetActuatorDesiredUnsafe(slot, false);
    actuatorRequestSlot(slot, false);
}

void stateMachineTask(void* pvParameters) {
    (void)pvParameters;
    esp_task_wdt_add(nullptr);
    event_t evt{};

    for (;;) {
        if (xQueueReceive(eventQueue, &evt, pdMS_TO_TICKS(500)) != pdTRUE) {
            esp_task_wdt_reset();
            continue;
        }
        esp_task_wdt_reset();

        if (evt.type == EVT_BOOT_RESTORE_DONE) {
            LOGI("FSM", "boot restore applied");
            continue;
        }

        if (evt.slot >= SLOT_COUNT && evt.slot != -1) {
            sendAck(evt, false, ACK_INVALID_PARAM);
            continue;
        }
        if (!xSemaphoreTake(sharedMutex, pdMS_TO_TICKS(100))) {
            sendAck(evt, false, ACK_BUSY);
            continue;
        }

        switch (evt.type) {
            case EVT_CMD_START: {
                if (!guardNoFault()) {
                    sendAck(evt, false, ACK_FAULT_ACTIVE);
                } else if (evt.slot < 0 || evt.slot >= SLOT_COUNT || evt.durationMs == 0) {
                    sendAck(evt, false, ACK_INVALID_PARAM);
                } else if (!guardSlotCanStartUnsafe(static_cast<uint8_t>(evt.slot), evt.durationMs)) {
                    sendAck(evt, false, ACK_ALREADY_RUNNING);
                } else if (!guardPowerBudgetUnsafe(static_cast<uint8_t>(evt.slot))) {
                    sendAck(evt, false, ACK_POWER_BUDGET);
                } else {
                    appSetJobStateUnsafe(evt.slot, JOB_RUNNING, evt.durationMs);
                    appSetActuatorDesiredUnsafe(evt.slot, true);
                    actuatorRequestSlot(evt.slot, true);
                    LOGI("FSM", "start slot=%d durationMs=%lu", evt.slot, static_cast<unsigned long>(evt.durationMs));
                    sendAck(evt, true, ACK_OK);
                }
                break;
            }

            case EVT_CMD_STOP:
                if (evt.slot >= 0 && evt.slot < SLOT_COUNT &&
                    g_app.jobs[evt.slot].state == JOB_RUNNING) {
                    stopSlotUnsafe(evt.slot, JOB_IDLE);
                    LOGI("FSM", "stop slot=%d", evt.slot);
                    sendAck(evt, true, ACK_OK);
                } else {
                    sendAck(evt, false, ACK_NOT_RUNNING);
                }
                break;

            case EVT_TIMER_EXPIRED:
                if (evt.slot >= 0 && evt.slot < SLOT_COUNT &&
                    g_app.jobs[evt.slot].state == JOB_RUNNING) {
                    stopSlotUnsafe(evt.slot, JOB_COMPLETED);
                    LOGI("FSM", "complete slot=%d", evt.slot);
                }
                break;

            case EVT_CMD_SET_MODE:
                if (!g_app.anyRunning && !fault_is_active())
                {
                    g_app.systemMode = evt.requestedMode;
                    LOGI("FSM", "mode=%s", modeToStr(evt.requestedMode));

                    if (evt.requestedMode == MODE_SIMULATION)
                    {
                        LOGW("FSM", "simulation mode active");
                    }
                    sendAck(evt, true, ACK_OK);
                }
                else
                {
                    LOGW("FSM", "set_mode rejected anyRunning=%u fault=%u",
                         g_app.anyRunning ? 1 : 0,
                         fault_is_active() ? 1 : 0);
                    sendAck(evt, false, fault_is_active() ? ACK_FAULT_ACTIVE : ACK_ANY_RUNNING);
                }
                break;

            case EVT_CMD_RESET_FAULT:
                if (!g_app.anyRunning && fault_reset()) {
                    for (uint8_t i = 0; i < SLOT_COUNT; ++i) {
                        g_app.jobs[i].state = JOB_IDLE;
                        g_app.jobs[i].remainingMs = 0;
                        g_app.jobs[i].endMs = 0;
                        g_app.actuator.desiredSSR[i] = false;
                    }
                    g_app.machineState = MACH_IDLE;
                    actuatorRequestAllOff();
                    LOGW("FSM", "fault reset -> machine idle");
                    sendAck(evt, true, ACK_OK);
                } else if (g_app.anyRunning) {
                    sendAck(evt, false, ACK_ANY_RUNNING);
                } else {
                    sendAck(evt, false, ACK_NO_FAULT);
                }
                break;

            case EVT_FAULT:
                // Fault apa pun menghentikan SEMUA job: fault manager adalah latch
                // global tunggal, jadi tidak ada job yang boleh lanjut tanpa panas.
                g_app.machineState = MACH_FAULT_LATCHED;
                for (uint8_t i = 0; i < SLOT_COUNT; ++i) {
                    stopSlotUnsafe(i, JOB_FAULT);
                }
                actuatorRequestAllOff();
                LOGE("FSM", "fault scope=%u slot=%d code=%u",
                     static_cast<unsigned>(evt.faultScope), evt.slot,
                     static_cast<unsigned>(evt.faultCode));
                break;

            default:
                break;
        }

        appRecomputeAnyRunningUnsafe();
        appUpdateMachineStateUnsafe();
        xSemaphoreGive(sharedMutex);
        esp_task_wdt_reset();
    }
}
