#include "main.h"
#include "uart.h"
#include <stdint.h>
#include "CAN.h"

extern FDCAN_HandleTypeDef hfdcan1;
FDCAN_RxHeaderTypeDef RxHeader;
FDCAN_TxHeaderTypeDef txHeader;

uint8_t RxData[64];
uint32_t rx_frame_count = 0U;
uint32_t max_fifo_level = 0U;
uint32_t rx_loss_event_count = 0U;
uint32_t rx_loss_blink_until = 0U;
uint32_t last_led_toggle_tick = 0U;
uint32_t last_report_tick;

uint8_t res = 0U;

#pragma pack(push, 1)
typedef struct {
    uint64_t timestamp_us; // CAN timestamp 8 bytes
    uint32_t id;           // CAN id 4 bytes
    uint8_t dlc;           // CAN Lenght 1 byte (0-64)
    uint8_t bus_id;        // CAN BUS id 1 byte (e.g., 1, 2, or 3)
    uint8_t data[64];      // CAN Payload 64 bytes for CAN FD
    uint8_t is_rtr;        // CAN Remote flag 1 byte
} CanFrame;                // Total: 79 bytes
#pragma pack(pop)

CanFrame buffA[512];
CanFrame buffB[512];

void initCAN(){
    txHeader.Identifier          = 123;
    txHeader.IdType              = FDCAN_STANDARD_ID;
    txHeader.TxFrameType         = FDCAN_DATA_FRAME;
    txHeader.DataLength          = FDCAN_DLC_BYTES_12;
    txHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    txHeader.BitRateSwitch       = FDCAN_BRS_ON;
    txHeader.FDFormat            = FDCAN_FD_CAN;
    txHeader.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    txHeader.MessageMarker       = 0U;

    /* 
    Configure global filter:
    No filter, accept all 
    */
    res = HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
    if ( res != HAL_OK)
    {
      UART_Printf("[CAN 1] Filter Config Fail: %d \r\n", res);
    }

    /* Start FDCAN controller */
    res = HAL_FDCAN_Start(&hfdcan1);
    if ( res != HAL_OK)
    {
      UART_Printf("[CAN 1] Start CAN 1 Fail: %d \r\n", res);
    }
    
    last_report_tick = HAL_GetTick();
}

void testCAN(){

    if (__HAL_FDCAN_GET_FLAG(&hfdcan1, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST) != RESET) {
      rx_loss_event_count++;
      __HAL_FDCAN_CLEAR_FLAG(&hfdcan1, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST);
    }

    // Check fill level of Rx FIFO 0 
    uint32_t fill_level = HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0);
    if (fill_level > max_fifo_level) {
      max_fifo_level = fill_level;
    }

    if (fill_level > 0) {
        // Read message out of Message RAM
        if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &RxHeader, RxData) == HAL_OK) {
          rx_frame_count++;
        }
    }

    uint32_t current_tick = HAL_GetTick();
    uint32_t elapsed_ms = current_tick - last_report_tick;

    if ((int32_t)(rx_loss_blink_until - current_tick) > 0) {
      if ((current_tick - last_led_toggle_tick) >= 100U) {
        HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
        last_led_toggle_tick = current_tick;
      }
    } else {
      HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
    }

    if (elapsed_ms >= 200U) {

      uint32_t frames_per_second = (rx_frame_count * 1000U) / elapsed_ms;

      UART_Printf("RX frames/s: %ld\r\n", (long)frames_per_second);
      UART_Printf("RX FIFO max: %ld\r\n", (long)max_fifo_level);
      UART_Printf("RX loss events: %ld\r\n", (long)rx_loss_event_count);
      rx_frame_count = 0U;
      max_fifo_level = 0U;
      rx_loss_event_count = 0U;

      last_report_tick = current_tick;
    }
}

void loopCAN(){
  
}
