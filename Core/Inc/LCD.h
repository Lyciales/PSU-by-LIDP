#ifndef _UI_SYSTEM_H_
#define _UI_SYSTEM_H_

#include "stm32f4xx_hal.h"
#include "fsm.h"
/* =========================================================
 * ĐỊNH NGHĨA CÁC TRẠNG THÁI CỦA HỆ THỐNG (STATE MACHINE)
 * ========================================================= */

/* =========================================================
 * CÁC HÀM GIAO TIẾP LCD CHUẨN
 * ========================================================= */
void lcd_init(void);
void lcd_send_cmd(char cmd);
void lcd_send_data(char data);
void lcd_send_string(char *str);
void lcd_put_cur(int row, int col);
void lcd_clear(void);

/* =========================================================
 * CÁC HÀM ỨNG DỤNG GIAO DIỆN (UI APP)
 * ========================================================= */
#define LCD_UPDATE_PERIOD_MS  200U

// Hàm khởi tạo UI ban đầu
void UI_System_Init(void);

// Đưa nội dung 2x16 mục tiêu vào bộ đệm RAM (không chặn CPU)
void UI_System_Update(SystemState_t current_state, float measured_current);

// Gửi tối đa 1 giao dịch I2C mỗi lần gọi để cập nhật phần ký tự thay đổi
void UI_System_Process(void);

#endif /* _UI_SYSTEM_H_ */
