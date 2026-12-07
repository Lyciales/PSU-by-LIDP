#include "LCD.h"
#include <stdio.h> // Hỗ trợ hàm snprintf
#include <string.h>

extern I2C_HandleTypeDef hi2c1;
#define SLAVE_ADDRESS_LCD           0x4E
#define LCD_ROWS                    2U
#define LCD_COLS                    16U
#define LCD_I2C_INIT_TIMEOUT_MS     100U
#define LCD_I2C_RUNTIME_TIMEOUT_MS  10U

static char lcd_target[LCD_ROWS][LCD_COLS];
static char lcd_displayed[LCD_ROWS][LCD_COLS];
static uint8_t lcd_dirty = 0U;
static uint8_t lcd_scan_row = 0U;
static uint8_t lcd_scan_col = 0U;
static uint8_t lcd_cursor_row = 0xFFU;
static uint8_t lcd_cursor_col = 0xFFU;

static void lcd_invalidate_cache(void)
{
    memset(lcd_displayed, 0, sizeof(lcd_displayed));
    lcd_cursor_row = 0xFFU;
    lcd_cursor_col = 0xFFU;
}
/* =========================================================
 * HÀM ĐIỀU KHIỂN MÀN HÌNH LCD (Đã sửa lỗi thiếu ngoặc)
 * ========================================================= */

static HAL_StatusTypeDef lcd_write_init_nibble(uint8_t nibble)
{
    uint8_t data = (uint8_t)((nibble & 0x0F) << 4);
    uint8_t tx[3];

    tx[0] = data | 0x08;  // EN=0, RW=0, RS=0, đèn nền bật
    tx[1] = data | 0x0C;  // EN=1
    tx[2] = data | 0x08;  // EN=0: LCD chốt dữ liệu

    return HAL_I2C_Master_Transmit(
        &hi2c1, SLAVE_ADDRESS_LCD, tx, sizeof(tx), 100);
}

static HAL_StatusTypeDef lcd_send_cmd_ex(char cmd, uint32_t timeout_ms)
{
    char data_u, data_l;
    uint8_t data_t[4];
    data_u = (cmd & 0xf0);
    data_l = ((cmd << 4) & 0xf0);
    data_t[0] = data_u | 0x0C;  // en=1, rs=0
    data_t[1] = data_u | 0x08;  // en=0, rs=0
    data_t[2] = data_l | 0x0C;  // en=1, rs=0
    data_t[3] = data_l | 0x08;  // en=0, rs=0
    return HAL_I2C_Master_Transmit(&hi2c1, SLAVE_ADDRESS_LCD, (uint8_t *) data_t, 4, timeout_ms);
}

static HAL_StatusTypeDef lcd_send_data_ex(char data, uint32_t timeout_ms)
{
    char data_u, data_l;
    uint8_t data_t[4];
    data_u = (data & 0xf0);
    data_l = ((data << 4) & 0xf0);
    data_t[0] = data_u | 0x0D;  // en=1, rs=1
    data_t[1] = data_u | 0x09;  // en=0, rs=1
    data_t[2] = data_l | 0x0D;  // en=1, rs=1
    data_t[3] = data_l | 0x09;  // en=0, rs=1
    return HAL_I2C_Master_Transmit(&hi2c1, SLAVE_ADDRESS_LCD, (uint8_t *) data_t, 4, timeout_ms);
}

void lcd_send_cmd (char cmd) {
    lcd_send_cmd_ex(cmd, LCD_I2C_INIT_TIMEOUT_MS);
    lcd_invalidate_cache();
}

void lcd_send_data (char data) {
    lcd_send_data_ex(data, LCD_I2C_INIT_TIMEOUT_MS);
    lcd_invalidate_cache();
}

void lcd_clear (void) {
    lcd_send_cmd(0x01);
    HAL_Delay(2);
}

void lcd_put_cur(int row, int col) {
    switch (row) {
        case 0: col |= 0x80; break;
        case 1: col |= 0xC0; break;
    }
    lcd_send_cmd(col);
}

//void lcd_init (void) {
//    HAL_Delay(50);
//    lcd_send_cmd(0x30); HAL_Delay(5);
//    lcd_send_cmd(0x30); HAL_Delay(1);
//    lcd_send_cmd(0x30); HAL_Delay(10);
//    lcd_send_cmd(0x20); HAL_Delay(10);
//    lcd_send_cmd(0x28); HAL_Delay(1);
//    lcd_send_cmd(0x08); HAL_Delay(1);
//    lcd_send_cmd(0x01); HAL_Delay(1);
//    lcd_send_cmd(0x06); HAL_Delay(1);
//    lcd_send_cmd(0x0C);
//}
void lcd_init(void)
{
    /* Cho nguồn LCD và backpack có thời gian ổn định.
     * Đây là khoảng chờ thử nghiệm, cần kiểm tra trên mạch thực tế.
     */
    HAL_Delay(500);

    /* Thử khởi tạo tối đa 3 lần nếu giao tiếp I2C báo lỗi. */
    for (uint8_t attempt = 0; attempt < 3; attempt++)
    {
        if (HAL_I2C_IsDeviceReady(
                &hi2c1, SLAVE_ADDRESS_LCD, 3, 100) != HAL_OK)
        {
            HAL_Delay(100);
            continue;
        }

        /* Đồng bộ LCD về trạng thái 8-bit bằng từng nibble riêng. */
        if (lcd_write_init_nibble(0x03) != HAL_OK)
            continue;
        HAL_Delay(5);

        if (lcd_write_init_nibble(0x03) != HAL_OK)
            continue;
        HAL_Delay(1);

        if (lcd_write_init_nibble(0x03) != HAL_OK)
            continue;
        HAL_Delay(1);

        /* Chuyển sang giao tiếp 4-bit. */
        if (lcd_write_init_nibble(0x02) != HAL_OK)
            continue;
        HAL_Delay(1);

        /* Từ đây, mỗi lệnh được gửi bằng 2 nibble. */
        const uint8_t commands[] = {
            0x28,  // 4-bit, 2 dòng, font 5x8
            0x08,  // Tắt hiển thị trong lúc cấu hình
            0x01,  // Xóa màn hình
            0x06,  // Tăng địa chỉ, không dịch màn hình
            0x0C   // Bật hiển thị, tắt con trỏ và nhấp nháy
        };

        uint8_t success = 1;

        for (uint8_t i = 0; i < sizeof(commands); i++)
        {
            if (lcd_write_init_nibble(commands[i] >> 4) != HAL_OK)
            {
                success = 0;
                break;
            }

            if (lcd_write_init_nibble(commands[i] & 0x0F) != HAL_OK)
            {
                success = 0;
                break;
            }

            HAL_Delay((commands[i] == 0x01) ? 3 : 1);
        }

        if (success)
        {
            lcd_invalidate_cache();
            return;
        }

        HAL_Delay(100);
    }

    lcd_invalidate_cache();

    /* Nếu cả 3 lần thất bại, đặt breakpoint tại đây để kiểm tra:
     * hi2c1.ErrorCode và nguồn/SDA/SCL.
     */
}
void lcd_send_string (char *str) {
    while (*str) lcd_send_data(*str++);
}

/* =========================================================
 * LOGIC GIAO DIỆN & STATE MACHINE
 * ========================================================= */

void UI_System_Init(void) {
    lcd_init();
    lcd_clear();
}

static void lcd_format_row(char dst[LCD_COLS], const char *src)
{
    uint8_t i = 0U;

    while (i < LCD_COLS && src[i] != '\0')
    {
        dst[i] = src[i];
        i++;
    }
    while (i < LCD_COLS)
    {
        dst[i] = ' ';
        i++;
    }
}

void UI_System_Update(SystemState_t current_state, float measured_current) {
    char lcd_buffer[LCD_COLS + 1U];

    // 1. Cập nhật Dòng 1: Hiển thị Trạng thái (State) trong bộ đệm RAM
    switch (current_state) {
        case STATE_INIT:
            lcd_format_row(lcd_target[0], "STATE: INIT");
            break;
        case STATE_READY:
            lcd_format_row(lcd_target[0], "STATE: READY");
            break;
        case STATE_RUN:
            lcd_format_row(lcd_target[0], "STATE: RUN");
            break;
        case STATE_FAULT:
            lcd_format_row(lcd_target[0], "STATE: FAULT");
            break;
        default:
            lcd_format_row(lcd_target[0], "STATE: UNKNOWN");
            break;
    }

    // 2. Cập nhật Dòng 2: Hiển thị Dòng điện trong bộ đệm RAM
    if (current_state == STATE_READY || current_state == STATE_RUN || current_state == STATE_FAULT) {
        snprintf(lcd_buffer, sizeof(lcd_buffer), "I: %+06.2f A", measured_current);
        lcd_format_row(lcd_target[1], lcd_buffer);
    } else {
        lcd_format_row(lcd_target[1], "");
    }

    if (memcmp(lcd_target, lcd_displayed, sizeof(lcd_target)) != 0) {
        lcd_scan_row = 0U;
        lcd_scan_col = 0U;
        lcd_dirty = 1U;
    } else {
        lcd_dirty = 0U;
    }
}

void UI_System_Process(void)
{
    if (!lcd_dirty)
    {
        return;
    }

    for (uint8_t r = lcd_scan_row; r < LCD_ROWS; r++)
    {
        uint8_t start_col = (r == lcd_scan_row) ? lcd_scan_col : 0U;

        for (uint8_t c = start_col; c < LCD_COLS; c++)
        {
            char want = lcd_target[r][c];
            if (want == lcd_displayed[r][c])
            {
                continue;
            }

            lcd_scan_row = r;
            lcd_scan_col = c;

            if (lcd_cursor_row != r || lcd_cursor_col != c)
            {
                uint8_t cmd = (r == 0U) ? (uint8_t)(0x80U | c) : (uint8_t)(0xC0U | c);
                if (lcd_send_cmd_ex((char)cmd, LCD_I2C_RUNTIME_TIMEOUT_MS) != HAL_OK)
                {
                    lcd_cursor_row = 0xFFU;
                    lcd_cursor_col = 0xFFU;
                    lcd_dirty = 0U;
                    return;
                }
                lcd_cursor_row = r;
                lcd_cursor_col = c;
                return;
            }

            if (lcd_send_data_ex(want, LCD_I2C_RUNTIME_TIMEOUT_MS) != HAL_OK)
            {
                lcd_cursor_row = 0xFFU;
                lcd_cursor_col = 0xFFU;
                lcd_dirty = 0U;
                return;
            }

            lcd_displayed[r][c] = want;
            lcd_scan_col++;
            lcd_cursor_col++;

            if (lcd_scan_col >= LCD_COLS)
            {
                lcd_scan_col = 0U;
                lcd_scan_row++;
                lcd_cursor_row = 0xFFU;
                lcd_cursor_col = 0xFFU;
            }
            return;
        }
    }

    lcd_dirty = 0U;
    lcd_scan_row = 0U;
    lcd_scan_col = 0U;
}
