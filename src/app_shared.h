#pragma once

#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "app_config.h"

// ---- System / job states ----
enum job_state_t : uint8_t {
    JOB_IDLE = 0,
    JOB_RUNNING,
    JOB_COMPLETED,
    JOB_FAULT
};

enum machine_state_t : uint8_t {
    MACH_BOOT = 0,
    MACH_IDLE,
    MACH_RUNNING,
    MACH_FAULT_LATCHED
};

enum system_mode_t
{
    MODE_PRODUCTION = 0,
    MODE_MAINTENANCE = 1,
    MODE_SIMULATION = 2
};

enum fault_scope_t : uint8_t {
    FAULT_SCOPE_SLOT = 0,
    FAULT_SCOPE_GLOBAL = 1
};

enum event_type_t : uint8_t {
    EVT_NONE = 0,
    EVT_CMD_START,
    EVT_CMD_STOP,
    EVT_CMD_SET_MODE,
    EVT_CMD_RESET_FAULT,
    EVT_TIMER_EXPIRED,
    EVT_FAULT,
    EVT_BOOT_RESTORE_DONE
};

struct SensorPoint {
    float value;
    bool valid;
    bool stale;
    uint32_t lastUpdateMs;
    uint16_t faultFlags;
};

struct SensorSnapshot {
    SensorPoint tempC[SLOT_COUNT];
    SensorPoint currentA[SLOT_COUNT];
    SensorPoint pressureBar[SLOT_COUNT];
};

struct JobSlot {
    job_state_t state;
    uint32_t remainingMs;
    uint32_t endMs; // deadline millis() saat RUNNING; 0 jika tidak jalan
};

struct ActuatorState {
    bool desiredSSR[SLOT_COUNT];
    bool actualSSR[SLOT_COUNT];
    uint32_t lastChangeMs[SLOT_COUNT];
};

struct MachineSnapshot {
    JobSlot jobs[SLOT_COUNT];
    SensorSnapshot sensors;
    ActuatorState actuator;
    machine_state_t machineState;
    system_mode_t systemMode;
    bool anyRunning;
};

// Runtime adalah struct yang sama dengan snapshot (snapshot dibuat via memcpy).
using MachineRuntime = MachineSnapshot;

struct event_t {
    event_type_t type;
    int slot;
    uint32_t durationMs;
    system_mode_t requestedMode;
    uint8_t faultCode;
    fault_scope_t faultScope;
    uint32_t ts;
};

enum actuator_cmd_type_t : uint8_t {
    ACT_CMD_SET_SLOT = 0,
    ACT_CMD_FORCE_ALL_OFF
};

struct actuator_cmd_t {
    actuator_cmd_type_t type;
    int slot;
    bool on;
    uint32_t ts;
};

// ---- Command ack (FSM -> MQTT task) ----
enum cmd_type_t : uint8_t {
    CMD_START = 0,
    CMD_STOP,
    CMD_SET_MODE,
    CMD_RESET_FAULT
};

enum cmd_ack_reason_t : uint8_t {
    ACK_OK = 0,
    ACK_INVALID_PARAM,
    ACK_FAULT_ACTIVE,
    ACK_ALREADY_RUNNING,
    ACK_NOT_RUNNING,
    ACK_POWER_BUDGET,
    ACK_ANY_RUNNING,
    ACK_NO_FAULT,
    ACK_QUEUE_FULL,
    ACK_BUSY
};

struct cmd_ack_t {
    cmd_type_t cmd;
    int8_t slot;
    bool accepted;
    cmd_ack_reason_t reason;
};

extern SemaphoreHandle_t sharedMutex;
extern SemaphoreHandle_t i2cMutex;
extern QueueHandle_t eventQueue;
extern QueueHandle_t actuatorQueue;
extern QueueHandle_t ackQueue;
extern MachineRuntime g_app;

bool appInitSharedObjects();
void appBootSafeDefaults();
bool appGetSnapshot(MachineSnapshot* out, TickType_t timeout = pdMS_TO_TICKS(50));
void appRecomputeAnyRunningUnsafe();
void appUpdateMachineStateUnsafe();
void appSetJobStateUnsafe(uint8_t slot, job_state_t state, uint32_t remainingMs);
void appSetActuatorDesiredUnsafe(uint8_t slot, bool on);
void appSetActuatorActualUnsafe(uint8_t slot, bool on);
void appMarkTemp(uint8_t slot, float value, bool valid, uint16_t faultFlags);
void appMarkCurrent(uint8_t slot, float value, bool valid, uint16_t faultFlags);
void appMarkPressure(uint8_t slot, float value, bool valid, uint16_t faultFlags);
void appForceBootFaultState(int slot, fault_scope_t scope);
const char* modeToStr(system_mode_t mode);
