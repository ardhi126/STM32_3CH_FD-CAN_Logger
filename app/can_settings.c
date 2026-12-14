#include "can_settings.h"

#include "main.h"
#include "uart.h"

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern FDCAN_HandleTypeDef hfdcan3;

static FDCAN_HandleTypeDef *const s_can[CAN_SETTINGS_BUS_COUNT] = {
    &hfdcan1, &hfdcan2, &hfdcan3
};
static Can_Settings s_current_settings;
static bool s_can_started[CAN_SETTINGS_BUS_COUNT];
static bool s_settings_initialized;

static bool can_timing_solve(uint32_t bitrate, bool data_phase,
                             uint32_t *prescaler, uint32_t *sjw,
                             uint32_t *segment1, uint32_t *segment2)
{
    const uint32_t max_prescaler = data_phase ? 32U : 512U;
    const uint32_t max_segment1 = data_phase ? 32U : 256U;
    const uint32_t max_segment2 = data_phase ? 16U : 128U;
    const uint32_t max_quanta = max_segment1 + max_segment2 + 1U;
    const uint32_t target_sample_permille = data_phase ? 750U : 800U;
    uint32_t best_quanta = 0U;
    uint32_t p;

    if (bitrate == 0U)
    {
        return false;
    }

    for (p = 1U; p <= max_prescaler; p++)
    {
        const uint64_t denominator = (uint64_t)bitrate * p;
        uint32_t quanta;
        uint32_t tseg1;
        uint32_t tseg2;

        if (((uint64_t)CAN_SETTINGS_FDCAN_KERNEL_CLOCK_HZ % denominator) != 0U)
        {
            continue;
        }
        quanta = (uint32_t)((uint64_t)CAN_SETTINGS_FDCAN_KERNEL_CLOCK_HZ /
                            denominator);
        if ((quanta < 3U) || (quanta > max_quanta) ||
            (quanta <= best_quanta))
        {
            continue;
        }

        tseg1 = (((quanta - 1U) * target_sample_permille) + 500U) / 1000U;
        if (tseg1 > max_segment1)
        {
            tseg1 = max_segment1;
        }
        if (tseg1 < 1U)
        {
            tseg1 = 1U;
        }
        tseg2 = quanta - 1U - tseg1;
        if ((tseg2 < 1U) || (tseg2 > max_segment2))
        {
            continue;
        }

        best_quanta = quanta;
        *prescaler = p;
        *segment1 = tseg1;
        *segment2 = tseg2;
        *sjw = (tseg2 < 4U) ? tseg2 : 4U;
    }
    return best_quanta != 0U;
}

static bool can_bus_settings_valid(const Can_BusSettings *bus)
{
    uint32_t prescaler;
    uint32_t sjw;
    uint32_t segment1;
    uint32_t segment2;

    if ((bus->mode != CAN_SETTINGS_CLASSIC) && (bus->mode != CAN_SETTINGS_FD))
    {
        return false;
    }
    if ((bus->nominal_bitrate < 10000U) || (bus->nominal_bitrate > 1000000U) ||
        (bus->data_bitrate < 10000U) || (bus->data_bitrate > 5000000U) ||
        (bus->bitrate_switch && (bus->mode != CAN_SETTINGS_FD)) ||
        !can_timing_solve(bus->nominal_bitrate, false, &prescaler, &sjw,
                          &segment1, &segment2) ||
        !can_timing_solve(bus->data_bitrate, true, &prescaler, &sjw,
                          &segment1, &segment2))
    {
        return false;
    }
    return true;
}

void can_settings_defaults(Can_Settings *settings)
{
    uint32_t i;

    if (settings == NULL)
    {
        return;
    }
    for (i = 0U; i < CAN_SETTINGS_BUS_COUNT; i++)
    {
        settings->bus[i].nominal_bitrate = 125000U;
        settings->bus[i].data_bitrate = 125000U;
        settings->bus[i].mode = CAN_SETTINGS_CLASSIC;
        settings->bus[i].enabled = true;
        settings->bus[i].bitrate_switch = false;
        settings->bus[i].listen_only = true;
        settings->bus[i].auto_retransmission = true;
        settings->bus[i].accept_standard = true;
        settings->bus[i].accept_extended = true;
        settings->bus[i].accept_remote = true;
    }
}

bool can_settings_validate(const Can_Settings *settings)
{
    uint32_t i;

    if (settings == NULL)
    {
        return false;
    }
    for (i = 0U; i < CAN_SETTINGS_BUS_COUNT; i++)
    {
        if (!can_bus_settings_valid(&settings->bus[i]))
        {
            return false;
        }
    }
    return true;
}

static bool can_configure_bus(uint32_t index, const Can_BusSettings *settings)
{
    FDCAN_HandleTypeDef *h = s_can[index];
    uint32_t nominal_prescaler;
    uint32_t nominal_sjw;
    uint32_t nominal_segment1;
    uint32_t nominal_segment2;
    uint32_t data_prescaler;
    uint32_t data_sjw;
    uint32_t data_segment1;
    uint32_t data_segment2;

    if (s_can_started[index])
    {
        if (HAL_FDCAN_Stop(h) != HAL_OK)
        {
            return false;
        }
        s_can_started[index] = false;
    }

    if (!can_timing_solve(settings->nominal_bitrate, false,
                          &nominal_prescaler, &nominal_sjw,
                          &nominal_segment1, &nominal_segment2) ||
        !can_timing_solve(settings->data_bitrate, true,
                          &data_prescaler, &data_sjw,
                          &data_segment1, &data_segment2))
    {
        return false;
    }

    h->Init.FrameFormat = (settings->mode == CAN_SETTINGS_CLASSIC)
                              ? FDCAN_FRAME_CLASSIC
                              : (settings->bitrate_switch
                                     ? FDCAN_FRAME_FD_BRS
                                     : FDCAN_FRAME_FD_NO_BRS);
    h->Init.Mode = settings->listen_only ? FDCAN_MODE_BUS_MONITORING
                                         : FDCAN_MODE_NORMAL;
    h->Init.AutoRetransmission = settings->auto_retransmission ? ENABLE : DISABLE;
    h->Init.NominalPrescaler = nominal_prescaler;
    h->Init.NominalSyncJumpWidth = nominal_sjw;
    h->Init.NominalTimeSeg1 = nominal_segment1;
    h->Init.NominalTimeSeg2 = nominal_segment2;
    h->Init.DataPrescaler = data_prescaler;
    h->Init.DataSyncJumpWidth = data_sjw;
    h->Init.DataTimeSeg1 = data_segment1;
    h->Init.DataTimeSeg2 = data_segment2;

    if (HAL_FDCAN_Init(h) != HAL_OK)
    {
        return false;
    }
    if (HAL_FDCAN_DisableTxDelayCompensation(h) != HAL_OK)
    {
        return false;
    }
    if ((settings->mode == CAN_SETTINGS_FD) && settings->bitrate_switch)
    {
        const uint32_t tdc_offset = h->Init.DataPrescaler * h->Init.DataTimeSeg1;
        /* TDCO is 7-bit; TDC is unnecessary for the slow configurations that
           would need an offset outside that range. */
        if (tdc_offset <= 127U)
        {
            if ((HAL_FDCAN_ConfigTxDelayCompensation(h, tdc_offset, 0U) != HAL_OK) ||
                (HAL_FDCAN_EnableTxDelayCompensation(h) != HAL_OK))
            {
                return false;
            }
        }
    }
    if ((HAL_FDCAN_ConfigTimestampCounter(h, FDCAN_TIMESTAMP_PRESC_1) != HAL_OK) ||
        (HAL_FDCAN_EnableTimestampCounter(h, FDCAN_TIMESTAMP_INTERNAL) != HAL_OK))
    {
        return false;
    }
    if (HAL_FDCAN_ConfigGlobalFilter(
            h,
            settings->accept_standard ? FDCAN_ACCEPT_IN_RX_FIFO0 : FDCAN_REJECT,
            settings->accept_extended ? FDCAN_ACCEPT_IN_RX_FIFO0 : FDCAN_REJECT,
            settings->accept_remote ? FDCAN_FILTER_REMOTE : FDCAN_REJECT_REMOTE,
            settings->accept_remote ? FDCAN_FILTER_REMOTE : FDCAN_REJECT_REMOTE) != HAL_OK)
    {
        return false;
    }

    if (!settings->enabled)
    {
        return true;
    }
    if ((HAL_FDCAN_Start(h) != HAL_OK) ||
        (HAL_FDCAN_ActivateNotification(
             h, FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST,
             0U) != HAL_OK))
    {
        (void)HAL_FDCAN_Stop(h);
        return false;
    }
    s_can_started[index] = true;
    return true;
}

bool can_settings_apply(const Can_Settings *settings)
{
    Can_Settings previous;
    uint32_t i;

    if (!can_settings_validate(settings))
    {
        return false;
    }

    if (!s_settings_initialized)
    {
        can_settings_defaults(&s_current_settings);
        s_settings_initialized = true;
    }
    previous = s_current_settings;

    for (i = 0U; i < CAN_SETTINGS_BUS_COUNT; i++)
    {
        if (!can_configure_bus(i, &settings->bus[i]))
        {
            uint32_t rollback;
            bool restored = true;
            for (rollback = 0U; rollback < CAN_SETTINGS_BUS_COUNT; rollback++)
            {
                if (!can_configure_bus(rollback, &previous.bus[rollback]))
                {
                    restored = false;
                    UART_Printf("[CAN] rollback failed on channel %lu\r\n",
                                (unsigned long)(rollback + 1U));
                }
            }
            if (!restored)
            {
                UART_Printf("[CAN] one or more channels may be unavailable\r\n");
            }
            return false;
        }
    }

    s_current_settings = *settings;
    return true;
}
