#ifndef CAN_SETTINGS_H
#define CAN_SETTINGS_H

#include <stdbool.h>
#include <stdint.h>

#define CAN_SETTINGS_BUS_COUNT 3U
#define CAN_SETTINGS_FDCAN_KERNEL_CLOCK_HZ 80000000U

typedef enum
{
    CAN_SETTINGS_CLASSIC = 0,
    CAN_SETTINGS_FD
} Can_SettingsMode;

typedef struct
{
    uint32_t nominal_bitrate;
    uint32_t data_bitrate;
    Can_SettingsMode mode;
    bool enabled;
    bool bitrate_switch;
    bool listen_only;
    bool auto_retransmission;
    bool accept_standard;
    bool accept_extended;
    bool accept_remote;
} Can_BusSettings;

typedef struct
{
    Can_BusSettings bus[CAN_SETTINGS_BUS_COUNT];
} Can_Settings;

void can_settings_defaults(Can_Settings *settings);
bool can_settings_validate(const Can_Settings *settings);
bool can_settings_apply(const Can_Settings *settings);

#endif
