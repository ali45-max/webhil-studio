// ============================================================================
// WebHIL Studio - Bare-Metal STM32F407VGTx USB-CDC Autonomy + VCU Firmware
// Zero HAL, 168 MHz PLL + 48 MHz USB_OTG_FS (PA11/PA12 Micro-USB CN5):
// - Receives browser $HIL sensor/route frames (v, fMin, lMin, rMin, alphaDeg)
// - Runs on-chip Pure Pursuit + obstacle swerve/reverse recovery on Cortex-M4F
// - Drives real PA4 (DAC1_OUT1: 0..56000 -> 0..2.56V for DMM!) & PA6 (Dir)
// - Syncs Discovery LEDs PD12..PD15 with car signals/headlights/brakes/USB
// - Streams $VCU,<dac>,<steer_cur>,<brake_cur>,<enc>,<estop>,<dir> @ 50 Hz
// ============================================================================

#include <cstdint>
#include <cmath>
#include "stm32f4xx.h"
#include "usb_cdc_fs.hpp"

extern "C" __attribute__((weak)) void SystemInit(void) {
    // Enable full access to Cortex-M4F Hardware FPU (CP10 + CP11)
    SCB->CPACR |= (0xFu << 20);
}

namespace {

constexpr uint16_t DAC_ZERO            = 0u;
constexpr uint16_t DAC_DEADBAND_JUMP   = 23200u;
constexpr uint16_t DAC_MIN_RUN         = 24000u;
constexpr uint16_t DAC_MAX_CLAMP       = 56000u;
constexpr uint16_t DAC_SLEW_STEP       = 320u;
constexpr uint16_t DAC_DECEL_STEP      = 450u;
constexpr uint32_t WDG_TIMEOUT_MS      = 1500u;

constexpr int32_t  STEER_LIMIT_STEPS   = 6400;
constexpr int32_t  BRAKE_PRELOAD_STEPS = 4000;
constexpr int32_t  BRAKE_MAX_STEPS     = 4800;

constexpr uint8_t  DIR_FORWARD = 0u;
constexpr uint8_t  DIR_REVERSE = 1u;

volatile uint32_t g_ms_ticks = 0u;
uint32_t g_sysclk_hz = 16000000u;

extern "C" void SysTick_Handler(void) {
    ++g_ms_ticks;
}

uint32_t millis() {
    uint32_t t;
    do { t = g_ms_ticks; } while (t != g_ms_ticks);
    return t;
}

bool clock_init_168mhz_usb48() {
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    PWR->CR |= PWR_CR_VOS;

    RCC->CR |= RCC_CR_HSEON;
    uint32_t timeout = 1000000u;
    while (((RCC->CR & RCC_CR_HSERDY) == 0u) && (--timeout > 0u)) {}
    if (timeout == 0u) return false;

    FLASH->ACR = FLASH_ACR_LATENCY_5WS | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
    RCC->CFGR |= RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2;

    // HSE 8 MHz -> PLL M=8, N=336, P=2 (168 MHz SYSCLK), Q=7 (48 MHz USB_OTG_FS)
    RCC->PLLCFGR = (8u << RCC_PLLCFGR_PLLM_Pos) |
                   (336u << RCC_PLLCFGR_PLLN_Pos) |
                   (0u << RCC_PLLCFGR_PLLP_Pos) |
                   (7u << RCC_PLLCFGR_PLLQ_Pos) |
                   RCC_PLLCFGR_PLLSRC_HSE;

    RCC->CR |= RCC_CR_PLLON;
    timeout = 1000000u;
    while (((RCC->CR & RCC_CR_PLLRDY) == 0u) && (--timeout > 0u)) {}
    if (timeout == 0u) return false;

    RCC->CFGR &= ~RCC_CFGR_SW;
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {}

    g_sysclk_hz = 168000000u;
    return true;
}

void systick_init_1ms() {
    SysTick->LOAD = (g_sysclk_hz / 1000u) - 1u;
    SysTick->VAL  = 0u;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;
}

void hw_io_init() {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIODEN;

    // PA4 = DAC1_OUT1 (Analog mode = 3)
    GPIOA->MODER &= ~(3u << (4u * 2u));
    GPIOA->MODER |=  (3u << (4u * 2u));
    GPIOA->PUPDR &= ~(3u << (4u * 2u));

    // PA6 = Motor Direction Output (0=Forward, 1=Reverse)
    GPIOA->MODER &= ~(3u << (6u * 2u));
    GPIOA->MODER |=  (1u << (6u * 2u));
    GPIOA->BSRR   =  (1u << (6u + 16u));

    // PD12 (Green/Left), PD13 (Orange/Front), PD14 (Red/Brake+Right), PD15 (Blue/Rev+USB)
    GPIOD->MODER &= ~(0xFFu << 24u);
    GPIOD->MODER |=  (0x55u << 24u);
    GPIOD->BSRR   =  (0xFu << (12u + 16u));

    // Enable DAC1 Channel 1 on PA4
    RCC->APB1ENR |= RCC_APB1ENR_DACEN;
    DAC->DHR12L1 = 0u;
    DAC->CR &= ~(DAC_CR_BOFF1);
    DAC->CR |=  DAC_CR_EN1;
}

// Fast minimal float/int ASCII parsing (zero malloc, zero stdio bloat)
float parse_f(const char* s, const char** next_out) {
    while (*s == ' ') ++s;
    float sign = 1.0f;
    if (*s == '-') { sign = -1.0f; ++s; }
    else if (*s == '+') { ++s; }
    float val = 0.0f;
    while (*s >= '0' && *s <= '9') {
        val = val * 10.0f + static_cast<float>(*s - '0');
        ++s;
    }
    if (*s == '.') {
        ++s;
        float frac = 0.1f;
        while (*s >= '0' && *s <= '9') {
            val += static_cast<float>(*s - '0') * frac;
            frac *= 0.1f;
            ++s;
        }
    }
    while (*s && *s != ',' && *s != '\n' && *s != '\r') ++s;
    if (*s == ',') ++s;
    if (next_out) *next_out = s;
    return sign * val;
}

int32_t parse_i(const char* s, const char** next_out) {
    return static_cast<int32_t>(parse_f(s, next_out));
}

char* append_str(char* dst, const char* src) {
    while (*src) *dst++ = *src++;
    return dst;
}

char* append_int(char* dst, int32_t v) {
    if (v < 0) {
        *dst++ = '-';
        v = -v;
    }
    char rev[12];
    int n = 0;
    do {
        rev[n++] = static_cast<char>('0' + (v % 10));
        v /= 10;
    } while (v > 0 && n < 12);
    while (n > 0) *dst++ = rev[--n];
    return dst;
}

struct HilInput {
    float v = 0.0f;
    float fmin = 28.0f;
    float lmin = 28.0f;
    float rmin = 28.0f;
    float alpha_deg = 0.0f;
    float dist_goal = 50.0f;
    uint8_t host_estop = 0u;
    uint32_t last_rx_ms = 0u;
    bool ever_rx = false;
};

struct VcuState {
    uint8_t  cmd = 'B';
    uint8_t  rpm_step = 1u;
    uint8_t  target_dir = DIR_FORWARD;
    uint8_t  actual_dir = DIR_FORWARD;
    uint16_t target_dac = 0u;
    uint16_t current_dac = 0u;
    int32_t  steer_target_steps = 0;
    int32_t  steer_cur_steps = 0;
    int32_t  brake_target_steps = BRAKE_PRELOAD_STEPS;
    int32_t  brake_cur_steps = BRAKE_PRELOAD_STEPS;
    float    enc_accum_m = 0.0f;
    int32_t  enc_count = 0;
    uint8_t  estop_active = 1u;
    uint8_t  signals = 0u; // bit0=Left, bit1=Right
    bool     brake_lamp = true;
    bool     headlights = false;
    uint32_t rev_timer_ms = 0u;
    int8_t   rev_dir = 1;
};

void step_autonomy_and_vcu(const HilInput& hil, VcuState& vcu, uint32_t now_ms) {
    const uint32_t rx_age = hil.ever_rx ? (now_ms - hil.last_rx_ms) : WDG_TIMEOUT_MS + 1u;
    const bool wdg_tripped = (rx_age > WDG_TIMEOUT_MS);

    if (wdg_tripped || hil.host_estop != 0u || hil.dist_goal < 3.5f) {
        vcu.cmd = 'B';
        vcu.rpm_step = 1u;
        vcu.steer_target_steps = 0;
        vcu.estop_active = (wdg_tripped || hil.host_estop != 0u) ? 1u : 0u;
        vcu.signals = vcu.estop_active ? 3u : 0u;
        vcu.headlights = false;
    } else {
        vcu.estop_active = 0u;
        // On-chip STM32F407 Autonomy Brain (Pure Pursuit + LiDAR Swerve + Reverse Recovery)
        if (vcu.rev_timer_ms > 0u) {
            vcu.rev_timer_ms = (vcu.rev_timer_ms > 10u) ? (vcu.rev_timer_ms - 10u) : 0u;
            vcu.cmd = 'S';
            vcu.rpm_step = 20u;
            vcu.steer_target_steps = -static_cast<int32_t>(vcu.rev_dir) * 5600;
            vcu.signals = 3u;
            vcu.headlights = false;
        } else if (hil.fmin < 3.0f) {
            vcu.rev_timer_ms = 1100u;
            vcu.rev_dir = (hil.lmin >= hil.rmin) ? -1 : 1;
            vcu.cmd = 'B';
            vcu.rpm_step = 1u;
            vcu.steer_target_steps = 0;
            vcu.signals = 3u;
            vcu.headlights = false;
        } else {
            float steer_deg = hil.alpha_deg * 0.72f;
            if (hil.fmin < 10.5f) {
                const float avoid = (hil.lmin >= hil.rmin) ? -24.0f : 24.0f;
                steer_deg = steer_deg * 0.35f + avoid * 0.65f;
            }
            if (hil.lmin < 2.8f) steer_deg += 16.0f;
            if (hil.rmin < 2.8f) steer_deg -= 16.0f;
            if (steer_deg > 34.0f) steer_deg = 34.0f;
            if (steer_deg < -34.0f) steer_deg = -34.0f;

            vcu.steer_target_steps = static_cast<int32_t>((steer_deg / 34.0f) * static_cast<float>(STEER_LIMIT_STEPS));
            const float turn_ratio = fabsf(steer_deg) / 34.0f;
            float spd_cap = 8.2f * (1.0f - 0.56f * turn_ratio);
            if (hil.fmin < 9.5f && (hil.fmin * 0.85f) < spd_cap) spd_cap = hil.fmin * 0.85f;
            if (spd_cap < 2.6f) spd_cap = 2.6f;

            float norm = spd_cap / 9.2f;
            if (norm < 0.08f) norm = 0.08f;
            if (norm > 1.0f)  norm = 1.0f;

            vcu.cmd = 'W';
            vcu.rpm_step = static_cast<uint8_t>(1 + static_cast<int>(norm * 49.0f));
            vcu.signals = (steer_deg < -8.0f ? 1u : 0u) | (steer_deg > 8.0f ? 2u : 0u);
            vcu.headlights = true;
        }
    }

    // TIM4 Stepper tracking simulation inside firmware (~280 steps / 10ms)
    const int32_t sdiff = vcu.steer_target_steps - vcu.steer_cur_steps;
    if (sdiff > 280) vcu.steer_cur_steps += 280;
    else if (sdiff < -280) vcu.steer_cur_steps -= 280;
    else vcu.steer_cur_steps = vcu.steer_target_steps;

    // TIM3 Quadrature Encoder tick accumulation from HIL velocity
    vcu.enc_accum_m += hil.v * 0.01f;
    const int32_t dticks = static_cast<int32_t>(vcu.enc_accum_m / 0.0185f);
    if (dticks != 0) {
        vcu.enc_count += dticks;
        vcu.enc_accum_m -= static_cast<float>(dticks) * 0.0185f;
    }

    // Real motor/core DAC1 + PA6 hardware output (exact motor/main.cpp safety logic!)
    if (vcu.estop_active || vcu.cmd == 'B') {
        vcu.target_dac = DAC_ZERO;
        vcu.current_dac = DAC_ZERO;
        vcu.brake_target_steps = BRAKE_MAX_STEPS;
        vcu.brake_lamp = true;
    } else {
        vcu.brake_target_steps = BRAKE_PRELOAD_STEPS;
        const uint32_t step_idx = (vcu.rpm_step < 1u) ? 1u : (vcu.rpm_step > 50u ? 50u : vcu.rpm_step);
        const uint16_t calc_dac = static_cast<uint16_t>(
            DAC_MIN_RUN + ((step_idx - 1u) * (DAC_MAX_CLAMP - DAC_MIN_RUN)) / 49u
        );
        if (vcu.cmd == 'W') {
            vcu.target_dir = DIR_FORWARD;
            vcu.target_dac = calc_dac;
        } else if (vcu.cmd == 'S') {
            vcu.target_dir = DIR_REVERSE;
            vcu.target_dac = calc_dac;
        } else {
            vcu.target_dac = DAC_ZERO;
        }

        if (vcu.target_dir != vcu.actual_dir) {
            if (vcu.current_dac > DAC_DEADBAND_JUMP) {
                vcu.current_dac -= DAC_DECEL_STEP;
                if (vcu.current_dac < DAC_DEADBAND_JUMP) vcu.current_dac = DAC_ZERO;
            } else {
                vcu.current_dac = DAC_ZERO;
                vcu.actual_dir = vcu.target_dir;
                GPIOA->BSRR = (vcu.actual_dir == DIR_FORWARD) ? (1u << (6u + 16u)) : (1u << 6u);
            }
            vcu.brake_lamp = true;
        } else {
            bool decel = false;
            if (vcu.target_dac > vcu.current_dac) {
                if (vcu.current_dac < DAC_DEADBAND_JUMP) vcu.current_dac = DAC_DEADBAND_JUMP;
                else {
                    const uint16_t diff = vcu.target_dac - vcu.current_dac;
                    vcu.current_dac += (diff > DAC_SLEW_STEP) ? DAC_SLEW_STEP : diff;
                }
            } else if (vcu.target_dac < vcu.current_dac) {
                decel = true;
                if (vcu.current_dac > DAC_DEADBAND_JUMP + DAC_DECEL_STEP) vcu.current_dac -= DAC_DECEL_STEP;
                else vcu.current_dac = DAC_ZERO;
            }
            vcu.brake_lamp = decel && (vcu.current_dac > 0u);
        }
    }

    const int32_t bdiff = vcu.brake_target_steps - vcu.brake_cur_steps;
    if (bdiff > 100) vcu.brake_cur_steps += 100;
    else if (bdiff < -100) vcu.brake_cur_steps -= 100;
    else vcu.brake_cur_steps = vcu.brake_target_steps;

    // Physical DAC1 output on PA4! (Measure PA4 <-> GND with DMM!)
    if (vcu.current_dac > DAC_MAX_CLAMP) vcu.current_dac = DAC_MAX_CLAMP;
    DAC->DHR12L1 = vcu.current_dac;
}

void update_discovery_leds(const VcuState& vcu, const HilInput& hil, uint32_t now_ms, uint32_t rx_flash_until) {
    uint32_t mask = 0u;
    const bool blink_sig = ((now_ms / 140u) & 1u) == 0u;
    const bool blink_warn = ((now_ms / 75u) & 1u) == 0u;

    // PD12 (Green / Left): Left turn indicator or Hazard
    if (blink_sig && ((vcu.signals & 1u) != 0u || vcu.estop_active)) mask |= (1u << 12u);

    // PD13 (Orange / Front): Headlights when driving forward (flickers fast if obstacle < 5m)
    if (vcu.headlights) {
        if (hil.fmin < 5.0f ? blink_warn : true) mask |= (1u << 13u);
    }

    // PD14 (Red / Brake+Right): Bright solid Brake Lamp / E-Stop, or Right turn indicator
    if (vcu.brake_lamp || vcu.estop_active) mask |= (1u << 14u);
    else if (blink_sig && (vcu.signals & 2u) != 0u) mask |= (1u << 14u);

    // PD15 (Blue / Rear): Reverse lamp or live USB packet pulse
    if (vcu.actual_dir == DIR_REVERSE && vcu.current_dac > 0u) mask |= (1u << 15u);
    else if (now_ms < rx_flash_until) mask |= (1u << 15u);

    GPIOD->BSRR = (0xFu << (12u + 16u)) | mask;
}

} // namespace

int main() {
    SCB->CPACR |= (0xFu << 20);
    if (!clock_init_168mhz_usb48()) {
        g_sysclk_hz = 16000000u;
    }
    systick_init_1ms();
    hw_io_init();
    usb_cdc_fs::init();

    HilInput hil;
    VcuState vcu;

    char rx_line[128];
    uint32_t rx_len = 0u;
    char tx_line[64];

    uint32_t last_ctrl_ms = millis();
    uint32_t last_tx_ms = millis();
    uint32_t last_idle_ms = millis();
    uint32_t rx_flash_until = 0u;

    while (true) {
        const bool usb_ready = usb_cdc_fs::is_configured();
        const uint32_t now = millis();

        uint8_t b = 0u;
        while (usb_cdc_fs::read_byte(&b)) {
            if (b == '\n' || b == '\r') {
                if (rx_len > 6u && rx_line[0] == '$' && rx_line[1] == 'H' && rx_line[2] == 'I' && rx_line[3] == 'L' && rx_line[4] == ',') {
                    rx_line[rx_len] = '\0';
                    const char* p = &rx_line[5];
                    hil.v = parse_f(p, &p);
                    hil.fmin = parse_f(p, &p);
                    hil.lmin = parse_f(p, &p);
                    hil.rmin = parse_f(p, &p);
                    hil.alpha_deg = parse_f(p, &p);
                    hil.dist_goal = parse_f(p, &p);
                    (void)parse_i(p, &p); // hb
                    while (*p && *p != ',') ++p;
                    if (*p == ',') ++p; // cmd
                    (void)parse_i(p, &p); // rpm
                    (void)parse_i(p, &p); // steer_steps
                    (void)parse_i(p, &p); // sig
                    hil.host_estop = static_cast<uint8_t>(parse_i(p, &p) != 0);
                    hil.last_rx_ms = now;
                    hil.ever_rx = true;
                    rx_flash_until = now + 25u;
                }
                rx_len = 0u;
            } else if (rx_len + 1u < sizeof(rx_line)) {
                rx_line[rx_len++] = static_cast<char>(b);
            } else {
                rx_len = 0u;
            }
        }

        if ((now - last_ctrl_ms) >= 10u) {
            last_ctrl_ms += 10u;
            if ((now - last_ctrl_ms) > 50u) last_ctrl_ms = now;
            step_autonomy_and_vcu(hil, vcu, now);
            if (usb_ready) {
                update_discovery_leds(vcu, hil, now, rx_flash_until);
            } else if ((now - last_idle_ms) >= 400u) {
                last_idle_ms = now;
                DAC->DHR12L1 = 0u;
                GPIOD->ODR ^= (1u << 12u); // Waiting for USB CDC host heartbeat
            }
        }

        if (usb_ready && (now - last_tx_ms) >= 20u) {
            last_tx_ms = now;
            char* out = tx_line;
            out = append_str(out, "$VCU,");
            out = append_int(out, static_cast<int32_t>(vcu.current_dac)); *out++ = ',';
            out = append_int(out, vcu.steer_cur_steps); *out++ = ',';
            out = append_int(out, vcu.brake_cur_steps); *out++ = ',';
            out = append_int(out, vcu.enc_count); *out++ = ',';
            out = append_int(out, static_cast<int32_t>(vcu.estop_active)); *out++ = ',';
            out = append_int(out, static_cast<int32_t>(vcu.actual_dir));
            *out++ = '\n';
            usb_cdc_fs::write_bytes(reinterpret_cast<const uint8_t*>(tx_line), static_cast<uint32_t>(out - tx_line));
        }
    }
}
