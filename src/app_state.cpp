#include <math.h>
#include <string.h>
#include "app_shared.h"
#include "logger.h"

SemaphoreHandle_t sharedMutex = nullptr;
SemaphoreHandle_t i2cMutex = nullptr;
QueueHandle_t eventQueue = nullptr;
QueueHandle_t actuatorQueue = nullptr;
QueueHandle_t ackQueue = nullptr;
MachineRuntime g_app = {};

static void initSensorPoint(SensorPoint& p) {
    p.value = NAN;
    p.valid = false;
    p.stale = true;
    p.lastUpdateMs = 0;
    p.faultFlags = 0;
}

bool appInitSharedObjects() {
    sharedMutex = xSemaphoreCreateMutex();
    i2cMutex = xSemaphoreCreateMutex();
    eventQueue = xQueueCreate(16, sizeof(event_t));
    actuatorQueue = xQueueCreate(16, sizeof(actuator_cmd_t));
    ackQueue = xQueueCreate(8, sizeof(cmd_ack_t));
    return sharedMutex && i2cMutex && eventQueue && actuatorQueue && ackQueue;
}

void appBootSafeDefaults() {
    if (!sharedMutex) return;
    xSemaphoreTake(sharedMutex, portMAX_DELAY);
    memset(&g_app, 0, sizeof(g_app));
    for (uint8_t i = 0; i < SLOT_COUNT; ++i) {
        g_app.jobs[i].state = JOB_IDLE;
        g_app.jobs[i].remainingMs = 0;
        g_app.jobs[i].endMs = 0;
        g_app.actuator.desiredSSR[i] = false;
        g_app.actuator.actualSSR[i] = false;
        g_app.actuator.lastChangeMs[i] = 0;
        initSensorPoint(g_app.sensors.tempC[i]);
        initSensorPoint(g_app.sensors.currentA[i]);
        initSensorPoint(g_app.sensors.pressureBar[i]);
    }
    // Langsung IDLE agar snapshot pertama tidak terjebak di MACH_BOOT.
    g_app.machineState = MACH_IDLE;
    g_app.systemMode = MODE_MAINTENANCE;
    g_app.anyRunning = false;
    xSemaphoreGive(sharedMutex);
}

const char* modeToStr(system_mode_t mode)
{
    switch (mode)
    {
    case MODE_PRODUCTION:
        return "production";
    case MODE_MAINTENANCE:
        return "maintenance";
    case MODE_SIMULATION:
        return "simulation";
    default:
        return "unknown";
    }
}

bool appGetSnapshot(MachineSnapshot* out, TickType_t timeout) {
    if (!out) return false;
    if (!xSemaphoreTake(sharedMutex, timeout)) return false;
    memcpy(out, &g_app, sizeof(MachineSnapshot));
    xSemaphoreGive(sharedMutex);
    return true;
}

void appRecomputeAnyRunningUnsafe() {
    g_app.anyRunning = false;
    for (uint8_t i = 0; i < SLOT_COUNT; ++i) {
        if (g_app.jobs[i].state == JOB_RUNNING) {
            g_app.anyRunning = true;
            break;
        }
    }
}

void appUpdateMachineStateUnsafe() {
    if (g_app.machineState == MACH_FAULT_LATCHED) return;
    g_app.machineState = g_app.anyRunning ? MACH_RUNNING : MACH_IDLE;
}

void appSetJobStateUnsafe(uint8_t slot, job_state_t state, uint32_t remainingMs) {
    if (slot >= SLOT_COUNT) return;
    g_app.jobs[slot].state = state;
    g_app.jobs[slot].remainingMs = remainingMs;
    // Timer berbasis deadline, bukan decrement — hindari drift.
    g_app.jobs[slot].endMs = (state == JOB_RUNNING && remainingMs > 0)
                                 ? static_cast<uint32_t>(millis() + remainingMs)
                                 : 0;
    appRecomputeAnyRunningUnsafe();
    appUpdateMachineStateUnsafe();
}

void appSetActuatorDesiredUnsafe(uint8_t slot, bool on) {
    if (slot >= SLOT_COUNT) return;
    g_app.actuator.desiredSSR[slot] = on;
}

void appSetActuatorActualUnsafe(uint8_t slot, bool on) {
    if (slot >= SLOT_COUNT) return;
    g_app.actuator.actualSSR[slot] = on;
    g_app.actuator.lastChangeMs[slot] = millis();
}

static void markPoint(SensorPoint& p, float value, bool valid, uint16_t faultFlags) {
    p.value = value;
    p.valid = valid;
    p.stale = false;
    p.lastUpdateMs = millis();
    p.faultFlags = faultFlags;
}

static void logMarkDrop(const char* what) {
    static uint32_t lastLogMs = 0;
    uint32_t now = millis();
    if (now - lastLogMs >= 5000) {
        lastLogMs = now;
        LOGW("APP", "mark %s dropped (mutex timeout)", what);
    }
}

void appMarkTemp(uint8_t slot, float value, bool valid, uint16_t faultFlags) {
    if (!xSemaphoreTake(sharedMutex, pdMS_TO_TICKS(20))) { logMarkDrop("temp"); return; }
    if (slot < SLOT_COUNT) markPoint(g_app.sensors.tempC[slot], value, valid, faultFlags);
    xSemaphoreGive(sharedMutex);
}

void appMarkCurrent(uint8_t slot, float value, bool valid, uint16_t faultFlags) {
    if (!xSemaphoreTake(sharedMutex, pdMS_TO_TICKS(20))) { logMarkDrop("current"); return; }
    if (slot < SLOT_COUNT) markPoint(g_app.sensors.currentA[slot], value, valid, faultFlags);
    xSemaphoreGive(sharedMutex);
}

void appMarkPressure(uint8_t slot, float value, bool valid, uint16_t faultFlags) {
    if (!xSemaphoreTake(sharedMutex, pdMS_TO_TICKS(20))) { logMarkDrop("pressure"); return; }
    if (slot < SLOT_COUNT) markPoint(g_app.sensors.pressureBar[slot], value, valid, faultFlags);
    xSemaphoreGive(sharedMutex);
}

void appForceBootFaultState(int slot, fault_scope_t scope) {
    if (!xSemaphoreTake(sharedMutex, pdMS_TO_TICKS(50))) return;
    g_app.machineState = MACH_FAULT_LATCHED;
    for (uint8_t i = 0; i < SLOT_COUNT; ++i) {
        g_app.jobs[i].remainingMs = 0;
        g_app.jobs[i].endMs = 0;
        g_app.actuator.desiredSSR[i] = false;
        g_app.actuator.actualSSR[i] = false;
        if (scope == FAULT_SCOPE_GLOBAL || i == slot) {
            g_app.jobs[i].state = JOB_FAULT;
        } else if (g_app.jobs[i].state != JOB_FAULT) {
            g_app.jobs[i].state = JOB_IDLE;
        }
    }
    g_app.anyRunning = false;
    xSemaphoreGive(sharedMutex);
}
