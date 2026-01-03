#pragma once

#include <stdint.h>

#ifndef ENABLE_SMART_SESSION_CONTROLLER
#define ENABLE_SMART_SESSION_CONTROLLER 1
#endif

// Temperature / session targets
constexpr uint8_t TEMP_FAULT_MAX = 5; // próg tolerowanych błędów temp (5x ~1s)
constexpr float PREHEAT_TARGET_C = 250.0f;  // bazowa temp. preheat/sesji (°C)
constexpr float PREHEAT_PEAK_PCT = 0.05f;   // +5% ponad bazę w preheat/soak
constexpr float PREHEAT_PEAK_C = PREHEAT_TARGET_C * (1.0f + PREHEAT_PEAK_PCT);
constexpr float SESSION_TEMP_TARGET_C = PREHEAT_TARGET_C;  // bazowa temp. sesji (°C)
constexpr float SESSION_TEMP_LONG_PREHEAT_C = PREHEAT_TARGET_C; // stały cel po timeout preheatu
constexpr float SESSION_TEMP_STEP_PCT = 0.01f;  // spadek celu na każdy pull (% od PREHEAT_TARGET_C)
constexpr float SESSION_TEMP_DROP_MAX_PCT = 0.125f; // maksymalny spadek celu (% od PREHEAT_TARGET_C)
constexpr float SESSION_TEMP_MIN_C = PREHEAT_TARGET_C * (1.0f - SESSION_TEMP_DROP_MAX_PCT);  // minimalny cel (°C)

// Battery / thresholds
constexpr float BATTERY_USABLE_WH_EST = 16.0f; // zgodne z energią P50B (użyteczna)
constexpr float SAG_SOFT = 0.70f;
constexpr float SAG_HARD = 0.90f;
constexpr float V_REST_LOW_EXIT = 3.35f; // wyjście / pozwolenie na start
constexpr float SOC_CRIT_EXIT = 7.5f;    // minimalny SOC do startu sesji
constexpr float I_MAX_BMS = 16.0f;       // A

// Flow / pressure
constexpr float FLOW_DELTA_P_MAX_PA     = 1000.0f; // ~10 mbar = jeszcze trudniej dobić do 1.0
constexpr float FLOW_BASELINE_ALPHA     = 0.05f;   // szybsze doganianie bazowego ciśnienia
constexpr float FLOW_FILTER_ALPHA       = 1.0f;    // filtr IIR na flowNorm (maks. szybka reakcja)
constexpr float FLOW_ACTIVITY_THRESHOLD = 0.044f;  // przeskalowane 0.07
constexpr float FLOW_DETECT_THRESHOLD   = 0.0125f; // przeskalowane 0.02
constexpr uint32_t FLOW_RELEASE_HOLD_MS = 0;       // histereza zwolnienia zaciągu (natychmiastowe gaśnięcie pull)
constexpr float FLOW_PULL_UNDER_ON      = 0.0125f; // niewykorzystywane w prostym trybie progowym (przeskalowane)
constexpr float FLOW_PULL_UNDER_OFF     = 0.009f;  // niewykorzystywane w prostym trybie progowym (przeskalowane)
constexpr uint8_t PULL_DEBOUNCE_ON      = 2;       // ile kolejnych próbek poniżej progu, by uznać pull
constexpr uint8_t PULL_DEBOUNCE_OFF     = 2;       // ile kolejnych próbek powyżej progu, by puścić pull
constexpr float AUTO_START_FLOW_MIN     = 0.075f;  // przeskalowane 0.12 (wyżej niż próg pull)
constexpr uint32_t AUTO_START_HOLD_MS   = 200;     // czas ciągłego pulla wymagany do auto-startu

// Sanity checks
constexpr float V_CELL_MIN_SANITY    = 2.5f;   // poniżej = nielogiczne, twardy błąd
constexpr float V_CELL_MAX_SANITY    = 4.5f;   // powyżej = nielogiczne, twardy błąd
constexpr float SOC_GAUGE_MIN_SANITY = 0.0f;   // MAX17043 nie powinien zejść poniżej 0%
constexpr float SOC_GAUGE_MAX_SANITY = 110.0f; // safety margin powyżej 100%

// Timing / filters / sleep
constexpr uint32_t LOOP_DT_MS = 50;    // ~20 Hz
constexpr float ALPHA_VREST   = 0.2f;
constexpr float BETA_SOC_SLOW = 0.1f;
constexpr uint32_t REST_SAMPLE_INTERVAL_MS = 500;
constexpr uint32_t REST_SAMPLE_DURATION_MS = 3;
constexpr uint32_t PREHEAT_TIME_MS = 30000;
constexpr uint32_t FADEOUT_TIME_MS = 2000;
constexpr uint32_t LOWV_CUT_HOLD_MS = 80;
constexpr uint32_t SOC_REST_RECALC_DELAY_MS = 14000; // 14 s
constexpr uint32_t SLEEP_TIMEOUT_MS = 10000;         // brak ruchu -> deep sleep
constexpr int WOM_THRESHOLD_MG = 200;                // próg WoM (mg) – mniej czułe wybudzenie

// Session learning
constexpr float LAMBDA_C = 0.1f;
constexpr float LAMBDA_SESSION_DURATION = 0.2f;
constexpr float C_MIN = 1.0f;
constexpr float C_MAX = 15.0f;
constexpr float DELTA_SOC_MIN = 0.5f;
constexpr float DELTA_SOC_MAX = 20.0f;
constexpr float PREHEAT_TEMP_LIMIT_PIXEL_C = PREHEAT_PEAK_C; // zgodny z preheat peak, do bramkowania NeoPixela
constexpr float SESSION_TEMP_AFTER_PULL_C = SESSION_TEMP_TARGET_C; // bazowy cel w sesji (dalsze korekty per pull)

// Session timing
constexpr uint32_t SOAK_DURATION_MS = 20000UL; // trwanie soak; trzymaj w parze z PREHEAT_SOAK_TIME_S
constexpr uint32_t PULLDOG_DURATION_MS = 42000UL; // pulldog: czas od startu/ostatniego pulla do końca sesji

// Safety limits
constexpr float TEMP_HARD_CUTOFF_C = 400.0f;
constexpr float INA_HARD_CUTOFF_A  = 14.5f;
constexpr float BAT_CAPACITY_AH   = 5.0f;  // do kalkulacji TTF
constexpr float TTF_TARGET_SOC_PCT = 95.0f;
constexpr float TTF_AVG_CHARGE_V   = 4.20f;

// UI / misc
constexpr uint32_t LOWBATT_BLINK_MS = 100;
constexpr float PWM_MAX_DELTA_UP = 1.0f;

// Motion/orientation
constexpr float NOISE_THRESHOLD = 0.03f;      // g (margines ~3% żeby drobne błędy nie wyłączały)
constexpr float UPSIDE_ENTER_THRESH = -0.60f; // Y poniżej ~-0.6g => uznaj "odwrócone"
constexpr float UPSIDE_EXIT_THRESH  = -0.45f; // histereza wyjścia
constexpr uint32_t UPSIDE_CONFIRM_MS = 1000;  // potwierdzenie upside przed zablokowaniem
// BikeWorkshop - VLAPS ver. b@ta 1.01
