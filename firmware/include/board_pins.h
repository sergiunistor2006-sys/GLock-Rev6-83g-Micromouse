#pragma once
/**
 * ECHIPA 6 — MAZE REV 6: ULTRALIGHT HYBRID IR+ToF CHAMPIONSHIP EDITION (~83.5 g)
 * Exact 64-Pin STM32G474RET6 Map verified 1:1 against rev6_spec.py & ST DS12288!
 */
#include <cstdint>

namespace rev6 {

inline constexpr const char* TEAM_NAME       = "G-Lock";
inline constexpr const char* ROBOT_REV_TAG   = "GLOCK-REV6-83G";

// ==================== ROBOT PHYSICAL CONSTANTS (VERIFIED CAD + DATASHEET) ====================
constexpr float WHEEL_DIAMETER_MM            = 24.40f;
constexpr float WHEEL_CIRCUMFERENCE_MM       = 3.14159265f * WHEEL_DIAMETER_MM;  // 76.655 mm
constexpr float WHEEL_TRACK_MM               = 73.00f;
constexpr float GEAR_RATIO_4787              = 15.25f;                           // Pololu #4787 15:1 HPCB
constexpr float GEAR_RATIO_3071_FALLBACK     = 9.96f;                            // Pololu #3071 10:1 HPCB fallback
constexpr float ENCODER_CPR_3081             = 12.0f;                            // Pololu #3081 12 CPR (4x quad)
constexpr float TICKS_PER_WHEEL_REV          = GEAR_RATIO_4787 * ENCODER_CPR_3081; // 183.0 ticks/rev
constexpr float MM_PER_ENCODER_TICK          = WHEEL_CIRCUMFERENCE_MM / TICKS_PER_WHEEL_REV; // 0.41888 mm/tick

constexpr float CELL_SIZE_RRC_MM             = 300.0f;  // Relativity Robotics Challenge 2027 (Buzau)
constexpr float CELL_SIZE_IEEE_MM            = 180.0f;  // Classic IEEE Micromouse

// ==================== ELECTRICAL & DRV8874 SHIELD CONSTANTS ====================
constexpr float ADC_VREF_V                   = 3.30f;
constexpr float ADC_FULL_SCALE               = 4095.0f;
constexpr float VBAT_DIVIDER_RATIO           = (20.0f + 10.0f) / 10.0f;  // 3.000
constexpr float VBAT_LOW_CUTOFF_V            = 6.90f;                    // 3.45 V/cell safe floor

constexpr float DRV8874_A_IPROPI             = 0.000455f;
constexpr float DRV8874_R_IPROPI_OHM         = 4020.0f;
constexpr float DRV8874_V_PER_AMP            = DRV8874_A_IPROPI * DRV8874_R_IPROPI_OHM; // 1.8291 V/A
constexpr float DRV8874_ITRIP_HW_A           = ADC_VREF_V / DRV8874_V_PER_AMP;          // 1.804 A

// Control Loop & Pulsed IR Timing
constexpr uint32_t CONTROL_LOOP_HZ           = 4000U;   // 250 us deterministic loop synced to ICM-42688-P INT1
constexpr float    CONTROL_DT_S              = 1.0f / static_cast<float>(CONTROL_LOOP_HZ);
constexpr uint32_t MOTOR_PWM_HZ              = 64000U;  // 64 kHz Slow-Decay
constexpr uint32_t IR_PULSE_SETTLE_US        = 35U;     // 77.5 mA from 5V buck via 47R 0805 + 2N7002
constexpr uint32_t BLACKBOX_FAST_HZ          = 500U;    // Every 8th 4kHz tick (2.0 ms)

// Front Dual VL53L4CD Addresses on Single I2C1 Bus (PA15 SCL / PB7 SDA):
constexpr uint8_t TOF_I2C_ADDR_0L            = 0x30;    // Assigned via Open-Drain PC2 XSHUT_0L
constexpr uint8_t TOF_I2C_ADDR_0R            = 0x31;    // Assigned via Open-Drain PC3 XSHUT_0R

// ==================== EXACT STM32G474RET6 (LQFP-64) PIN MAP ====================
// Motors:       PC0/PC1 (TIM1 Left), PC8/PC9 (TIM8 Right), PC13 (M_NSLEEP), PC14 (M_NFAULT)
// Encoders:     PA0/PA1 (TIM2 32b Left), PC6/PC7 (TIM3 16b Right)
// Motor/VBAT:   PA2 (ADC1_IN3 IPROPI_L), PB12 (ADC1_IN11 IPROPI_R), PA3 (ADC1_IN4 VBAT_ADC)
// IMU:          PA4 (CS), PA5/PA6/PA7 (SPI1 24MHz), PC4 (EXTI4 INT1 4kHz)
// EDF:          PB14 (TIM15_CH1 DMA DShot600 -> FlyingRC 40A AM32)
// Front 2x ToF: PA15 (I2C1_SCL), PB7 (I2C1_SDA), PC2 (XSHUT_0L OD), PC3 (XSHUT_0R OD), PB2 (EXTI2 TOF_INT0)
// 4x IR TX:     PA8 (90L), PA9 (45L), PA10 (45R), PB3 (90R) -> 2N7002 on 5V rail
// 4x IR RX ADC: PC5 (ADC2_IN11 90L), PB1 (ADC1_IN12 45L), PB15 (ADC2_IN15 45R), PB0 (ADC1_IN15 90R)
// Annex A Kill: PB13 (EXTI13 <10us Hardware Emergency Stop + JP_KILL)
// Blackbox/BLE: PB10 (USART3_TX), PB11 (USART3_RX) -> Physical 4-Pin J_UART Header (921600 baud)
// UI & USB:     PA11/PA12 (USB-C), PC10 (BTN_START), PC11 (BTN_MODE), PC12/PD2/PC15 (LEDs), PB4 (WS2812B), PB6 (BZ1)

} // namespace rev6
