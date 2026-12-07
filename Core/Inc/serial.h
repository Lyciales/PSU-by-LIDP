#ifndef SERIAL_H_
#define SERIAL_H_

#include "main.h" // Khắc phục lỗi "GPIOA is undefined"
#include <stdint.h>
#include <string.h>



// ---------------- Cấu hình phần cứng ----------------
#define RS485_PORT GPIOA
#define RS485_DE_PIN GPIO_PIN_15

// ---------------- Cấu hình bản tin ------------------
#define FRAME_HEADER 0xAA
#define FRAME_FOOTER 0x0A
#define MAX_PAYLOAD_SIZE 64
#define RX_BUFFER_SIZE 128
#define RX_FRAME_QUEUE_SIZE 8U

// Định nghĩa mã lệnh (Command Code)
#define CMD_READ_STATUS       0x03    // Master yêu cầu đọc trạng thái
#define CMD_WRITE_CONTROL     0x10    // Master gửi lệnh điều khiển đơn lẻ
#define CMD_SET_GAINS         0x11    // Master cài đặt [R_ohm, L_mH, Kp, Ki, Kd] (20 byte) hoặc [K_ff, Kp, Ki, Kd] (16 byte)
#define CMD_SINE_CONTROL      0x12    // Master điều khiển sóng sine [state (1B), I_pp (4B float BE), freq_hz (4B float BE)] = 9 byte
#define CMD_BROADCAST_CONTROL 0x20    // Master gửi lệnh điều khiển đồng thời (không phản hồi)

#define RESP_READ_STATUS      0x83    // MCU phản hồi dữ liệu đọc (0x03 | 0x80)
#define RESP_WRITE_CONTROL    0x90    // MCU phản hồi xác nhận lệnh ghi (0x10 | 0x80)
#define RESP_SET_GAINS        0x91    // MCU phản hồi xác nhận cài đặt hệ số (0x11 | 0x80)
#define RESP_SINE_CONTROL     0x92    // MCU phản hồi xác nhận lệnh sóng sine (0x12 | 0x80)

// Định nghĩa ID cho MCU và địa chỉ Broadcast
#define SLAVE_ID              0x02
#define BROADCAST_ADDR        0x00    // Địa chỉ broadcast từ Master

// Trạng thái máy trạng thái nhận
typedef enum {
    STATE_WAIT_HEADER = 0,
    STATE_ADDRESS,
    STATE_COMMAND,
    STATE_LENGTH,
    STATE_PAYLOAD,
    STATE_CHECKSUM,
    STATE_FOOTER
} RxState_t;

// Cấu trúc khung bản tin
typedef struct {
    uint8_t address;
    uint8_t command;
    uint8_t length;
    uint8_t payload[MAX_PAYLOAD_SIZE];
} CustomFrame_t;

// Biến buffer nhận DMA (khai báo extern để main có thể truy cập)
extern uint8_t rxDataBuffer[RX_BUFFER_SIZE];

// ---------------- Các hàm giao tiếp API --------------
void RS485_Init(UART_HandleTypeDef *huart);
HAL_StatusTypeDef RS485_Send_Frame_DMA(UART_HandleTypeDef *huart, uint8_t addr, uint8_t cmd, const uint8_t *data, uint8_t len);
uint8_t RS485_Pop_Frame(CustomFrame_t *outFrame);
void RS485_Parse_Byte(UART_HandleTypeDef *huart, uint8_t rxByte);
void RS485_RxEvent_Handler(UART_HandleTypeDef *huart, uint16_t Size);
void RS485_TxCplt_Handler(void);
void RS485_Error_Handler(UART_HandleTypeDef *huart);

#endif /* SERIAL_H_ */
