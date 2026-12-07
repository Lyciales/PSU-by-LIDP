#include "rs485.h"
#include "serial.h"
#include "ad7606.h"
#include "fsm.h"
#include "control_loop.h"

static AppState_t app_state = APP_STATE_IDLE;
static uint32_t delay_start_time = 0;
static uint8_t pending_resp_cmd = 0;

static float RS485_UnpackFloatBE(const uint8_t *buf)
{
    uint32_t raw = ((uint32_t)buf[0] << 24) |
                   ((uint32_t)buf[1] << 16) |
                   ((uint32_t)buf[2] << 8)  |
                   ((uint32_t)buf[3]);
    float val = 0.0f;
    memcpy(&val, &raw, sizeof(val));
    return val;
}

static void RS485_PackStatusResponse(uint8_t resp[5])
{
    uint8_t  state = (uint8_t)FSM_GetCurrentState(); // 1 byte On/Off state
    uint16_t temp  = 0000;                           // 2 byte Nhiệt độ (tạm thời)

    float scaled = current_mean * 100.0f;
    if (scaled > 32767.0f) {
        scaled = 32767.0f;
    } else if (scaled < -32768.0f) {
        scaled = -32768.0f;
    }
    // Ép sang int16_t có dấu trước khi đổi sang uint16_t để bảo toàn mã bù 2 cho dòng âm
    int16_t  current_s16 = (int16_t)((scaled >= 0.0f) ? (scaled + 0.5f) : (scaled - 0.5f));
    uint16_t current     = (uint16_t)current_s16;

    resp[0] = state;
    resp[1] = (uint8_t)((temp >> 8) & 0xFFU);
    resp[2] = (uint8_t)(temp & 0xFFU);
    resp[3] = (uint8_t)((current >> 8) & 0xFFU);
    resp[4] = (uint8_t)(current & 0xFFU);
}

void APP_RS485_Task(UART_HandleTypeDef *huart)
{
    // Bước 1: Xử lý toàn bộ các bản tin hợp lệ đang có trong hàng đợi (tránh rơi 0x03 khi gửi sát sau 0x20)
    CustomFrame_t rx_frame;
    while (RS485_Pop_Frame(&rx_frame))
    {

        // --- NHÁNH A: Lệnh Broadcast điều khiển đồng thời (0x20) - KHÔNG phản hồi ---
        if (rx_frame.address == BROADCAST_ADDR &&
            rx_frame.command == CMD_BROADCAST_CONTROL &&
            rx_frame.length == 12)
        {
            uint8_t offset = (uint8_t)((SLAVE_ID - 1U) * 3U);
            if (SLAVE_ID >= 1U && ((uint16_t)offset + 2U) < rx_frame.length)
            {
                uint8_t target_state = rx_frame.payload[offset];
                uint16_t raw_unsigned = ((uint16_t)rx_frame.payload[offset + 1U] << 8) |
                                         rx_frame.payload[offset + 2U];
                int16_t current_raw = (int16_t)raw_unsigned;
                float target_current = (float)current_raw / 100.0f;

                FSM_SetCommand(target_state);
                Control_SetTarget(target_current);
            }
        }
        // --- NHÁNH A2: Lệnh cài đặt hệ số (0x11) ---
        // - Length = 20: [R_ohm, L_mH, Kp, Ki, Kd] (5 float Big-Endian) -> tự tính K_ff và K_ff_L
        // - Length = 16: [K_ff, Kp, Ki, Kd] (4 float Big-Endian, giữ tương thích bản cũ)
        // Hỗ trợ cả Broadcast (0x00 - không phản hồi) và Unicast (SLAVE_ID - phản hồi 0x91)
        else if ((rx_frame.address == BROADCAST_ADDR || rx_frame.address == SLAVE_ID) &&
                 rx_frame.command == CMD_SET_GAINS &&
                 (rx_frame.length == 20 || rx_frame.length == 16))
        {
            uint8_t valid_gains = 0U;

            if (rx_frame.length == 20)
            {
                float new_r  = RS485_UnpackFloatBE(&rx_frame.payload[0]);
                float new_l  = RS485_UnpackFloatBE(&rx_frame.payload[4]);
                float new_kp = RS485_UnpackFloatBE(&rx_frame.payload[8]);
                float new_ki = RS485_UnpackFloatBE(&rx_frame.payload[12]);
                float new_kd = RS485_UnpackFloatBE(&rx_frame.payload[16]);

                valid_gains = Control_SetGainsRL(new_r, new_l, new_kp, new_ki, new_kd);
            }
            else
            {
                float new_kff = RS485_UnpackFloatBE(&rx_frame.payload[0]);
                float new_kp  = RS485_UnpackFloatBE(&rx_frame.payload[4]);
                float new_ki  = RS485_UnpackFloatBE(&rx_frame.payload[8]);
                float new_kd  = RS485_UnpackFloatBE(&rx_frame.payload[12]);

                valid_gains = Control_SetGains(new_kff, new_kp, new_ki, new_kd);
            }

            if (valid_gains && rx_frame.address == SLAVE_ID)
            {
                pending_resp_cmd = RESP_SET_GAINS;
                delay_start_time = HAL_GetTick();
                app_state = APP_STATE_WAIT_TX;
            }
        }
        // --- NHÁNH A3: Lệnh tạo sóng sine tự động [state (1B), I_pp (4B), freq_hz (4B)] (0x12, Length = 9) ---
        // Hỗ trợ cả Broadcast (0x00 - không phản hồi) và Unicast (SLAVE_ID - phản hồi 0x92)
        else if ((rx_frame.address == BROADCAST_ADDR || rx_frame.address == SLAVE_ID) &&
                 rx_frame.command == CMD_SINE_CONTROL &&
                 rx_frame.length == 9)
        {
            uint8_t target_state = rx_frame.payload[0];
            float i_pp           = RS485_UnpackFloatBE(&rx_frame.payload[1]);
            float freq_hz        = RS485_UnpackFloatBE(&rx_frame.payload[5]);
            uint8_t valid_cmd    = 0U;

            if (target_state == 0U)
            {
                Control_StopSine();
                FSM_SetCommand(0U);
                valid_cmd = 1U;
            }
            else if (target_state == 1U)
            {
                if (Control_SetSine(i_pp, freq_hz))
                {
                    FSM_SetCommand(1U);
                    valid_cmd = 1U;
                }
            }

            if (valid_cmd && rx_frame.address == SLAVE_ID)
            {
                pending_resp_cmd = RESP_SINE_CONTROL;
                delay_start_time = HAL_GetTick();
                app_state = APP_STATE_WAIT_TX;
            }
        }
        // --- NHÁNH B: Lệnh unicast gửi đích danh SLAVE_ID ---
        else if (rx_frame.address == SLAVE_ID)
        {
            // CASE 1: Lệnh GHI điều khiển (0x10) - Bắt buộc Length = 5
            if (rx_frame.command == CMD_WRITE_CONTROL && rx_frame.length == 5)
            {
                uint8_t target_state = rx_frame.payload[0];
                uint16_t raw_unsigned = ((uint16_t)rx_frame.payload[3] << 8) | rx_frame.payload[4];
                int16_t current_raw = (int16_t)raw_unsigned;
                float target_current = (float)current_raw / 100.0f;

                FSM_SetCommand(target_state);
                Control_SetTarget(target_current);

                pending_resp_cmd = RESP_WRITE_CONTROL;
                delay_start_time = HAL_GetTick();
                app_state = APP_STATE_WAIT_TX;
            }
            // CASE 2: Lệnh ĐỌC trạng thái (0x03) - Bắt buộc Length = 0
            else if (rx_frame.command == CMD_READ_STATUS && rx_frame.length == 0)
            {
                pending_resp_cmd = RESP_READ_STATUS;
                delay_start_time = HAL_GetTick();
                app_state = APP_STATE_WAIT_TX;
            }
        }
    }

    // Bước 2: Gửi phản hồi sau khoảng trễ 2ms không chặn CPU (chỉ cho lệnh unicast)
    if (app_state == APP_STATE_WAIT_TX)
    {
        if ((uint32_t)(HAL_GetTick() - delay_start_time) >= 2U)
        {
            uint8_t resp[5];
            RS485_PackStatusResponse(resp);

            // Truyền huart vào hàm gửi để module không bị phụ thuộc vào biến toàn cục huart1
            HAL_StatusTypeDef tx_status = RS485_Send_Frame_DMA(huart, SLAVE_ID, pending_resp_cmd, resp, 5);
            if (tx_status != HAL_BUSY)
            {
                pending_resp_cmd = 0;
                app_state = APP_STATE_IDLE;
            }
        }
    }
}
