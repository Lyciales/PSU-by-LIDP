//#include "control_loop.h"
//#include "ad7606.h"
//#include "pwm_control.h"
//#include "fsm.h"
//
//// --- CÁC THÔNG SỐ CỦA BỘ ĐIỀU KHIỂN ---
//// Tần số trích mẫu 25kHz -> Ts = 40us
//#define DT 0.00004f
//
//// Hệ số PID (Cần dò (tuning) trên mô hình thực tế)
//static float Kp = 0.05f;
//static float Ki = 0.0f;
//static float Kd = 0.0f;
//
//// Hệ số Feed-Forward
//// Với tải thuần trở-cảm (R-L), V = R*I + L*di/dt. Ở chế độ tĩnh, V_ff = R*I_setpoint.
//static float K_ff = 0.045833f; //R 2.2ohm
//
//// Các biến trạng thái của bộ điều khiển số
//static float integral = 0.0f;
//static float prev_error = 0.0f;
//float total_duty = 0;
//// Giới hạn bão hòa đầu ra (Saturation)
//// Đặt max 0.95 (95%) để chừa lại dead-time cho phần cứng mạch cầu (nếu có)
//#define DUTY_MAX  0.95f
//#define DUTY_MIN -0.95f
//
//// Biến lưu giá trị mong muốn (Setpoint)
//volatile float current_setpoint = 0.0f;
//
//void Control_SetTarget(float target) {
//    current_setpoint = target;
//}
//
//// Hàm nội bộ tính Feed-Forward
//static float FF_Calc(float setpoint) {
//    // Có thể thay bằng một phương trình mô hình toán phức tạp hơn nếu tải là động cơ (bù sức điện động - EMF)
//    return setpoint * K_ff;
//}
//
//// Hàm gọi trong Ngắt DMA ADC (chu kỳ 40us / 25kHz)
//void Control_UpdateLoop_ISR(void) {
//    // CHỈ ĐIỀU KHIỂN KHI HỆ THỐNG ĐANG Ở TRẠNG THÁI RUN
//    if (FSM_GetCurrentState() == STATE_RUN) {
//
//        // 1. Đọc giá trị hồi tiếp (Kênh 0: Dòng điện)
//        float i_feedback = current_mean;
//
//        // 2. Tính toán sai số e(k)
//        float error = current_setpoint - i_feedback;
//
//        // 3. Khâu Tích phân I (Integral) - Tích lũy sai số
//        integral += error * DT;
//
//        // 4. Khâu Vi phân D (Derivative)
//        float derivative = (error - prev_error) / DT;
//
//        // 5. Khâu Tỷ lệ P (Proportional)
//        float proportional = Kp * error;
//
//        // 6. Tính đầu ra bộ PID: u_pid(k)
//        float pid_out = proportional + (Ki * integral) + (Kd * derivative);
//
//        // 7. Tính đầu ra Feed-Forward: u_ff(k)
//        float ff_out = FF_Calc(current_setpoint);
//
//        // 8. Tổng hợp tín hiệu điều khiển: u(k) = u_pid(k) + u_ff(k)
//        total_duty = pid_out + ff_out;
//
//        // 9. Khâu Bão hòa (Saturation) & Clamping Anti-Windup
//        if (total_duty > DUTY_MAX) {
//            total_duty = DUTY_MAX;
//            // Nếu đã chạm trần, ngừng tích lũy I theo chiều dương để tránh Windup
//            integral -= error * DT;
//        }
//        else if (total_duty < DUTY_MIN) {
//            total_duty = DUTY_MIN;
//            // Nếu đã chạm đáy, ngừng tích lũy I theo chiều âm
//            integral -= error * DT;
//        }
//
//        // Cập nhật biến trạng thái cho chu kỳ k+1
//        prev_error = error;
//
//        // 10. Xuất PWM
//        PWM_SetDuty(total_duty);
//
//    } else {
//        // NẾU HỆ THỐNG CHUYỂN SANG FAULT HOẶC READY
//        PWM_Stop();
//
//        // Reset bộ tích phân (I) và sai số cũ (D) về 0.
//        // Vô cùng quan trọng để tránh giật cục (Jolt) khi bấm Start lại
//        integral = 0.0f;
//        prev_error = 0.0f;
//    }
//}
#include "control_loop.h"
#include "ad7606.h"
#include "pwm_control.h"
#include "fsm.h"
#include "serial.h"
#include <math.h>

// --- CÁC THÔNG SỐ CỦA BỘ ĐIỀU KHIỂN ---
// Tần số trích mẫu 25kHz -> Ts = 120us
//#define DT 0.00004f
#define DT 0.00012f
// Hệ số PID (Cần dò (tuning) trên mô hình thực tế)
static volatile float Kp = 0.55f;
static volatile float Ki = 14.6f;
static volatile float Kd = 0.0f;

// Điện áp bus danh định và thông số tải cuộn dây DEMA (R theo Ohm, L theo mH)
#define V_BUS_NOMINAL_V 48.0f
#define COIL_R_OHM      1.0f
#if (SLAVE_ID == 0x02)
#define COIL_L_MH       11.55f  // Cuộn DEMA 2: 11.55 mH
#else
#define COIL_L_MH       11.87f  // Cuộn DEMA 1: 11.87 mH
#endif
#define MAX_COIL_R_OHM  100.0f
#define MAX_COIL_L_MH   1000.0f

static volatile float coil_r_ohm = COIL_R_OHM;
static volatile float coil_l_mh  = COIL_L_MH;

// Hệ số Feed-Forward: V = R*I + L*di/dt -> duty_ff = (R/V_bus)*I + (L/V_bus)*di/dt
static volatile float K_ff   = (COIL_R_OHM / V_BUS_NOMINAL_V);
static volatile float K_ff_L = ((COIL_L_MH * 0.001f) / V_BUS_NOMINAL_V);

// --- CẤU HÌNH SLEW RATE LIMITER ---
#define SLEW_RATE_A_PER_SEC 10000.0f      // Tốc độ tăng dòng tối đa (50A/giây)
static float internal_setpoint = 0.0f; // Setpoint "mềm" dùng cho PID để tránh sốc
static float prev_internal_setpoint = 0.0f;

// Các biến trạng thái của bộ điều khiển số
static float integral = 0.0f;
static float prev_error = 0.0f;
float total_duty = 0;

// Giới hạn bão hòa đầu ra (Saturation)
// Đặt max 0.95 (95%) để chừa lại dead-time cho phần cứng mạch cầu (nếu có)
#define DUTY_MAX  0.95f
#define DUTY_MIN -0.95f

// Biến lưu giá trị mong muốn (Setpoint)
volatile float current_setpoint = 0.0f;

// --- CẤU HÌNH BỘ TẠO SÓNG SINE TỰ ĐỘNG ---
// Chu kỳ lấy mẫu thực tế của ADC/Control ISR: TIM1 = 25kHz, chia 3 trong TIM1_UP_TIM10_IRQHandler -> 120us
#define SINE_SAMPLE_DT       0.00012f
#define SINE_PI              3.14159265358979323846f
#define SINE_TWO_PI          6.28318530717958647692f
#define SINE_MAX_IPP_A       30.0f     // Tương ứng biên độ đỉnh ±15A (MAX_CURRENT_LIMIT)
#define SINE_MAX_FREQ_HZ     1000.0f

static volatile uint8_t sine_enabled = 0U;
static volatile float sine_amplitude = 0.0f; // I_peak = I_pp / 2
static volatile float sine_freq_hz   = 0.0f;
static float sine_phase              = 0.0f;

void Control_SetTarget(float target) {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    sine_enabled     = 0U;
    sine_phase       = 0.0f;
    current_setpoint = target;
    __set_PRIMASK(primask);
}

uint8_t Control_SetSine(float i_pp, float freq_hz) {
    if (!isfinite(i_pp) || !isfinite(freq_hz)) {
        return 0U;
    }
    if (i_pp < 0.0f || i_pp > SINE_MAX_IPP_A || freq_hz < 0.0f || freq_hz > SINE_MAX_FREQ_HZ) {
        return 0U;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (!sine_enabled) {
        // Bắt đầu từ pha 0 (0A) để tránh nhảy bậc dòng khi mới bật sóng sine
        sine_phase = 0.0f;
    }
    sine_amplitude = i_pp * 0.5f;
    sine_freq_hz   = freq_hz;
    sine_enabled   = 1U;
    __set_PRIMASK(primask);
    return 1U;
}

void Control_StopSine(void) {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    sine_enabled     = 0U;
    sine_amplitude   = 0.0f;
    sine_freq_hz     = 0.0f;
    sine_phase       = 0.0f;
    current_setpoint = 0.0f;
    __set_PRIMASK(primask);
}

uint8_t Control_IsSineEnabled(void) {
    return sine_enabled;
}

uint8_t Control_SetGains(float k_ff, float kp, float ki, float kd) {
    if (!isfinite(k_ff) || !isfinite(kp) || !isfinite(ki) || !isfinite(kd)) {
        return 0U;
    }
    if (k_ff < 0.0f || kp < 0.0f || ki < 0.0f || kd < 0.0f) {
        return 0U;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    K_ff       = k_ff;
    coil_r_ohm = k_ff * V_BUS_NOMINAL_V;
    Kp         = kp;
    Ki         = ki;
    Kd         = kd;
    if (ki == 0.0f) {
        integral = 0.0f;
    }
    __set_PRIMASK(primask);
    return 1U;
}

uint8_t Control_SetGainsRL(float r_ohm, float l_mh, float kp, float ki, float kd) {
    if (!isfinite(r_ohm) || !isfinite(l_mh) || !isfinite(kp) || !isfinite(ki) || !isfinite(kd)) {
        return 0U;
    }
    if (r_ohm < 0.0f || r_ohm > MAX_COIL_R_OHM ||
        l_mh < 0.0f  || l_mh > MAX_COIL_L_MH  ||
        kp < 0.0f    || ki < 0.0f || kd < 0.0f) {
        return 0U;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    coil_r_ohm = r_ohm;
    coil_l_mh  = l_mh;
    K_ff       = r_ohm / V_BUS_NOMINAL_V;
    K_ff_L     = (l_mh * 0.001f) / V_BUS_NOMINAL_V;
    Kp         = kp;
    Ki         = ki;
    Kd         = kd;
    if (ki == 0.0f) {
        integral = 0.0f;
    }
    __set_PRIMASK(primask);
    return 1U;
}

void Control_GetGains(float *k_ff, float *kp, float *ki, float *kd) {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (k_ff != NULL) *k_ff = K_ff;
    if (kp   != NULL) *kp   = Kp;
    if (ki   != NULL) *ki   = Ki;
    if (kd   != NULL) *kd   = Kd;
    __set_PRIMASK(primask);
}

void Control_GetRL(float *r_ohm, float *l_mh) {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (r_ohm != NULL) *r_ohm = coil_r_ohm;
    if (l_mh  != NULL) *l_mh  = coil_l_mh;
    __set_PRIMASK(primask);
}

// Hàm nội bộ tính Feed-Forward theo cả điện trở thuần (R*I) và cảm kháng (L*dI/dt)
static float FF_Calc(float setpoint, float di_ref_dt) {
    return (setpoint * K_ff) + (di_ref_dt * K_ff_L);
}

// Hàm gọi trong Ngắt DMA ADC (chu kỳ 120us / 8.333kHz)
void Control_UpdateLoop_ISR(void) {
    // CHỈ ĐIỀU KHIỂN KHI HỆ THỐNG ĐANG Ở TRẠNG THÁI RUN
    if (FSM_GetCurrentState() == STATE_RUN && AD7606_IsReady()) {

        // --- BỘ TẠO XUNG VUÔNG TỰ ĐỘNG (±I_peak = ±I_pp/2, duty cycle 50%) ---
        // (Nếu đổi sang sóng sin sine_amplitude * sinf(sine_phase), có thể tính giải tích trực tiếp
        //  di_ref_dt = SINE_TWO_PI * sine_freq_hz * sine_amplitude * cosf(sine_phase) không gây nhiễu đạo hàm)
        if (sine_enabled) {
            current_setpoint = (sine_phase < SINE_PI) ? sine_amplitude : -sine_amplitude;
            sine_phase += SINE_TWO_PI * sine_freq_hz * SINE_SAMPLE_DT;
            if (sine_phase >= SINE_TWO_PI) {
                sine_phase -= SINE_TWO_PI;
            }
        }

        // --- KHÂU SLEW RATE LIMITER (RAMP GENERATOR) ---
        // Tính bước tăng/giảm tối đa cho phép trong 1 chu kỳ (40us)
        float max_step = SLEW_RATE_A_PER_SEC * DT;

        // Cập nhật điểm đặt nội bộ bám theo điểm đặt yêu cầu (current_setpoint)
        if (internal_setpoint < current_setpoint) {
            internal_setpoint += max_step;
            if (internal_setpoint > current_setpoint) internal_setpoint = current_setpoint;
        }
        else if (internal_setpoint > current_setpoint) {
            internal_setpoint -= max_step;
            if (internal_setpoint < current_setpoint) internal_setpoint = current_setpoint;
        }

        float di_ref_dt = (internal_setpoint - prev_internal_setpoint) / DT;
        prev_internal_setpoint = internal_setpoint;

        // 1. Đọc giá trị hồi tiếp (Kênh 0: Dòng điện)
        float i_feedback = current_mean;

        // 2. Tính toán sai số e(k) THEO INTERNAL_SETPOINT
        float error = internal_setpoint - i_feedback;

        // 3. Khâu Tích phân I (Integral) - Tích lũy sai số
        integral += error * DT;

        // 4. Khâu Vi phân D (Derivative)
        float derivative = (error - prev_error) / DT;

        // 5. Khâu Tỷ lệ P (Proportional)
        float proportional = Kp * error;

        // 6. Tính đầu ra bộ PID: u_pid(k)
        float pid_out = proportional + (Ki * integral) + (Kd * derivative);

        // 7. Tính đầu ra Feed-Forward: u_ff(k) THEO INTERNAL_SETPOINT VÀ dI_ref/dt
        float ff_out = FF_Calc(internal_setpoint, di_ref_dt);

        // 8. Tổng hợp tín hiệu điều khiển: u(k) = u_pid(k) + u_ff(k)
        total_duty = pid_out + ff_out;

        // 9. Khâu Bão hòa (Saturation) & Clamping Anti-Windup
        if (total_duty > DUTY_MAX) {
            total_duty = DUTY_MAX;
            if (error > 0.0f) {
                integral -= error * DT;
            }
        }
        else if (total_duty < DUTY_MIN) {
            total_duty = DUTY_MIN;
            if (error < 0.0f) {
                integral -= error * DT;
            }
        }

        // Cập nhật biến trạng thái cho chu kỳ k+1
        prev_error = error;

        // 10. Xuất PWM
        PWM_SetDuty(total_duty);

    } else {
        // NẾU HỆ THỐNG CHUYỂN SANG FAULT HOẶC READY
        PWM_Stop();

        // Reset bộ tích phân (I) và sai số cũ (D) về 0.
        // Vô cùng quan trọng để tránh giật cục (Jolt) khi bấm Start lại
        integral = 0.0f;
        prev_error = 0.0f;

        // Reset internal_setpoint theo dòng thực tế để tránh nhảy bậc khi khởi động lại
        internal_setpoint = current_mean;
        prev_internal_setpoint = current_mean;
        sine_phase = 0.0f;
    }
}
