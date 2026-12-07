#include "serial.h"

// Hàng đợi vòng (Ring Buffer) lưu các bản tin hợp lệ để không rơi frame khi Master gửi sát nhau (vd: 0x20 + 0x03)
static CustomFrame_t rxFrameQueue[RX_FRAME_QUEUE_SIZE];
static volatile uint8_t rxQueueHead = 0; // Chỉ ISR ghi
static volatile uint8_t rxQueueTail = 0; // Chỉ main loop ghi

// Biến nội bộ (chỉ file này nhìn thấy)
static RxState_t rxState = STATE_WAIT_HEADER;
static CustomFrame_t rxFrame;
static uint8_t payloadIndex = 0;
static uint8_t receivedChecksum = 0;

// Bộ đệm nhận của DMA
uint8_t rxDataBuffer[RX_BUFFER_SIZE];

// Hàm tính Checksum nội bộ
static uint8_t Calculate_Checksum(uint8_t addr, uint8_t cmd, uint8_t len, const uint8_t *payload) {
    uint8_t checksum = addr ^ cmd ^ len;
    for (uint8_t i = 0; i < len; i++) {
        checksum ^= payload[i];
    }
    return checksum;
}

static uint8_t Is_Broadcast_Address(uint8_t addr) {
    return (addr == BROADCAST_ADDR);
}

// Hàm khởi tạo ban đầu
void RS485_Init(UART_HandleTypeDef *huart) {
    rxState = STATE_WAIT_HEADER;
    payloadIndex = 0;
    rxQueueHead = 0;
    rxQueueTail = 0;

    // Đưa DE về mức THẤP (Chế độ nhận)
    HAL_GPIO_WritePin(RS485_PORT, RS485_DE_PIN, GPIO_PIN_RESET);

    // Xóa cờ lỗi cũ trước khi bắt đầu nhận
    __HAL_UART_CLEAR_OREFLAG(huart);

    // Kích hoạt DMA Rx IDLE
    HAL_UARTEx_ReceiveToIdle_DMA(huart, rxDataBuffer, RX_BUFFER_SIZE);
    __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
}

HAL_StatusTypeDef RS485_Send_Frame_DMA(UART_HandleTypeDef *huart, uint8_t addr, uint8_t cmd, const uint8_t *data, uint8_t len) {
    if (len > MAX_PAYLOAD_SIZE || (len > 0 && data == NULL)) {
        return HAL_ERROR;
    }

    // Ngăn chặn truyền nếu UART đang bận
    if (huart->gState != HAL_UART_STATE_READY) {
        return HAL_BUSY;
    }

    static uint8_t txBuffer[MAX_PAYLOAD_SIZE + 6];
    uint8_t idx = 0;

    txBuffer[idx++] = FRAME_HEADER;
    txBuffer[idx++] = addr;
    txBuffer[idx++] = cmd;
    txBuffer[idx++] = len;

    for (uint8_t i = 0; i < len; i++) {
        txBuffer[idx++] = data[i];
    }

    txBuffer[idx++] = Calculate_Checksum(addr, cmd, len, data);
    txBuffer[idx++] = FRAME_FOOTER;

    // Kéo DE lên mức CAO để phát
    HAL_GPIO_WritePin(RS485_PORT, RS485_DE_PIN, GPIO_PIN_SET);
    HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(huart, txBuffer, idx);
    if (status != HAL_OK) {
        // Nhả bus ngay nếu khởi động DMA phát thất bại
        HAL_GPIO_WritePin(RS485_PORT, RS485_DE_PIN, GPIO_PIN_RESET);
    }
    return status;
}


static void Process_Valid_Frame(UART_HandleTypeDef *huart, CustomFrame_t *frame) {
    (void)huart;
    uint8_t nextHead = (uint8_t)((rxQueueHead + 1U) % RX_FRAME_QUEUE_SIZE);
    if (nextHead != rxQueueTail) {
        memcpy(&rxFrameQueue[rxQueueHead], frame, sizeof(CustomFrame_t));
        __DMB();
        rxQueueHead = nextHead;
    }
}

uint8_t RS485_Pop_Frame(CustomFrame_t *outFrame) {
    if (outFrame == NULL || rxQueueTail == rxQueueHead) {
        return 0U;
    }
    memcpy(outFrame, &rxFrameQueue[rxQueueTail], sizeof(CustomFrame_t));
    __DMB();
    rxQueueTail = (uint8_t)((rxQueueTail + 1U) % RX_FRAME_QUEUE_SIZE);
    return 1U;
}

// Máy trạng thái
void RS485_Parse_Byte(UART_HandleTypeDef *huart, uint8_t rxByte) {
    switch (rxState) {
        case STATE_WAIT_HEADER:
            if (rxByte == FRAME_HEADER) rxState = STATE_ADDRESS;
            break;

        case STATE_ADDRESS:
            if (rxByte == SLAVE_ID || Is_Broadcast_Address(rxByte)) {
                rxFrame.address = rxByte;
                rxState = STATE_COMMAND;
            } else if (rxByte == FRAME_HEADER) {
                // Giữ nguyên STATE_ADDRESS nếu gặp 2 byte 0xAA liên tiếp để không bỏ sót header thật
                rxState = STATE_ADDRESS;
            } else {
                // Không phải gửi cho mình -> hủy bỏ
                rxState = STATE_WAIT_HEADER;
            }
            break;

        case STATE_COMMAND:
            rxFrame.command = rxByte;
            rxState = STATE_LENGTH;
            break;

        case STATE_LENGTH:
            if (rxByte <= MAX_PAYLOAD_SIZE) {
                rxFrame.length = rxByte;
                payloadIndex = 0;
                rxState = (rxByte > 0) ? STATE_PAYLOAD : STATE_CHECKSUM;
            } else {
                rxState = (rxByte == FRAME_HEADER) ? STATE_ADDRESS : STATE_WAIT_HEADER;
            }
            break;

        case STATE_PAYLOAD:
            rxFrame.payload[payloadIndex++] = rxByte;
            if (payloadIndex >= rxFrame.length) rxState = STATE_CHECKSUM;
            break;

        case STATE_CHECKSUM:
            receivedChecksum = rxByte;
            rxState = STATE_FOOTER;
            break;

        case STATE_FOOTER:
            if (rxByte == FRAME_FOOTER) {
                uint8_t calcCS = Calculate_Checksum(rxFrame.address, rxFrame.command, rxFrame.length, rxFrame.payload);
                if (calcCS == receivedChecksum) {
                    Process_Valid_Frame(huart, &rxFrame);
                }
                rxState = STATE_WAIT_HEADER;
            } else {
                rxState = (rxByte == FRAME_HEADER) ? STATE_ADDRESS : STATE_WAIT_HEADER;
            }
            break;
    }
}

// Hàm xử lý khi ngắt Rx Event (IDLE) xảy ra
void RS485_RxEvent_Handler(UART_HandleTypeDef *huart, uint16_t Size) {
    HAL_UART_RxEventTypeTypeDef eventType = HAL_UARTEx_GetRxEventType(huart);

    for (uint16_t i = 0; i < Size; i++) {
        RS485_Parse_Byte(huart, rxDataBuffer[i]);
    }

    // Khi đường truyền về IDLE (kết thúc khung), reset parser để tránh kẹt trạng thái do nhiễu
    if (eventType == HAL_UART_RXEVENT_IDLE) {
        rxState = STATE_WAIT_HEADER;
        payloadIndex = 0;
    }

    // Tái khởi động DMA
    HAL_UARTEx_ReceiveToIdle_DMA(huart, rxDataBuffer, RX_BUFFER_SIZE);
    __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
}

// Hàm xử lý khi gửi xong (Tx Complete)
void RS485_TxCplt_Handler(void) {
    // Kéo DE xuống thấp
    HAL_GPIO_WritePin(RS485_PORT, RS485_DE_PIN, GPIO_PIN_RESET);
}

// Hàm phục hồi khi có lỗi UART (ORE, FE, NE, PE, DMA)
void RS485_Error_Handler(UART_HandleTypeDef *huart) {
    // Xóa cờ lỗi phần cứng (đọc SR -> DR trên STM32F4)
    __HAL_UART_CLEAR_OREFLAG(huart);

    // Reset parser để tránh lệch khung
    rxState = STATE_WAIT_HEADER;
    payloadIndex = 0;

    // Nhả bus RS-485 nếu không còn phiên truyền nào đang hoạt động
    if (huart->gState == HAL_UART_STATE_READY) {
        HAL_GPIO_WritePin(RS485_PORT, RS485_DE_PIN, GPIO_PIN_RESET);
    }

    // Khởi động lại DMA nhận nếu luồng nhận đã bị HAL dừng do lỗi
    if (huart->RxState == HAL_UART_STATE_READY) {
        HAL_UARTEx_ReceiveToIdle_DMA(huart, rxDataBuffer, RX_BUFFER_SIZE);
        __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
    }
}
