#pragma once

#include <Arduino.h>
#include <math.h>
#include <QuickPID.h>

#include "app_constants.h"

// Główne stany wysokopoziomowe
enum class VapeState : uint8_t {
    IDLE_READY,
    PREHEAT,
    PREHEAT_SOAK,
    SESSION_IDLE,
    SESSION_PULL,
    COOLDOWN,
    CHARGE,
    FAULT
    // DEEPSLEEP zostawiamy po Twojej stronie (możesz go dodać, jeśli chcesz)
};
// BikeWorkshop - VLAPS ver. b@ta 1.01

// Wejścia do maszyny stanów – wypełniasz w loop() na podstawie tego, co już masz
struct SessionInputs {
    uint32_t nowMs = 0;         // millis()

    bool firePressed = false;   // pojedynczy klik (edge)
    bool fireHeld    = false;   // stan: przycisk wciśnięty

    bool pullDetected     = false; // z czujnika / heurystyki
    bool chargerConnected = false; // USB / ładowarka
    bool pressureFault    = false; // awaria czujnika ciśnienia (pulldog wstrzymany)

    bool sensorFault   = false; // MAX17043 / INA / temp itp.
    bool overTempBlock = false; // jak później dodasz model temp. bloku

    bool lowBattWarn = false;   // próg ostrzegawczy
    bool lowBattCut  = false;   // twardy próg low batt

    // Telemetria z zasilania (INA260 + MAX17043)
    float battVoltage_V = 0.0f; // napięcie pod obciążeniem
    float battSoc_pct   = 0.0f; // % z MAX17043 (0–100)
    float battCurrent_A = 0.0f; // prąd całkowity (dodatni = rozładowanie)
    float battPower_W   = 0.0f; // moc całkowita (dodatnia = pobór z ogniwa)
    float sessionsLeftExt = NAN; // zewnętrzny licznik sesji (np. z C_avg, procentowo)

    float flowNorm            = 0.0f;  // 0..1 normalizowany przepływ/podciśnienie
    float heaterTemp_C        = NAN;   // zmierzona temperatura grzałki/bloku
    float heaterTempTarget_C  = NAN;   // zadana temperatura (np. 180–270°C)
};

// Wyjścia z maszyny stanów – na ich podstawie sterujesz PWM, ekranem itd.
struct SessionOutputs {
    VapeState state = VapeState::IDLE_READY;

    // Grzałka
    bool  heaterEnable        = false; // czy w ogóle grzać
    float heaterPowerTarget_W = 0.0f;  // docelowa moc (feed-forward / PID w Twoim kodzie)

    // Wentylator
    bool  fanEnable = false;
    float fanDuty   = 0.0f;            // 0.0–1.0 (sam zamieniasz na PWM)

    // Ekran / UI
    bool displayOn       = true;
    float preheatProgress = 0.0f;      // 0–1 (ile % smart-preheatu zrobione)
    bool preheatTimedOut = false;
    uint32_t pulldogRemainingMs = 0;  // ms do końca pulldoga (0 = nieaktywny)

    // Cooldown
    bool fastCooldown = false;         // możesz tym włączyć mocniejszy nawiew w FAULT

    // Zdarzenia / diagnostyka
    bool  endSessionEvent        = false; // true tylko w klatce, gdy sesja się zakończyła
    float sessionsLeftEstimate   = 0.0f;  // ile sesji wg energii zostało (szacunek)
    float lastSessionEnergy_J    = 0.0f;  // energia ostatniej sesji
    float avgSessionEnergy_J     = 0.0f;  // średnia energia sesji (EMA)
};

class SessionController {
public:
    void begin(uint32_t nowMs);
    SessionOutputs update(const SessionInputs &in);

private:
    // Konfiguracja (dopasujesz później pod realne testy)
    static constexpr float PREHEAT_TEMP_LIMIT_C    = PREHEAT_PEAK_C;  // zakończ preheat przy peak (+5%)
    static constexpr float PREHEAT_TIMEOUT_S       = 240.0f;  // wymuś przejście do SOAK po 4 min
    static constexpr float PREHEAT_SOAK_TIME_S     = 20.0f;   // czas wyrównania temp po preheat
    static constexpr float PREHEAT_SOAK_POWER_W    = 20.0f;    // delikatne podtrzymanie w soak
    static constexpr float DEFAULT_SESSION_ENERGY_J= 6600.0f;  // startowy punkt EMA energii sesji (nie do sessionsLeft)
    static constexpr float SESSION_MAX_HARD_S      = 0.0f;     // twardy limit sesji wyłączony
    static constexpr float COOLDOWN_MIN_TIME_S     = 10.0f;    // minimalny cooldown
    static constexpr uint32_t SESSION_VALID_MIN_MS = 20000UL;  // minimalny czas sesji od pierwszego pulla

    static constexpr float NORMAL_PREHEAT_W        = 90.0f;     // mocny preheat dla szybszego dojścia do celu
    static constexpr float NORMAL_SESSION_W        = 35.0f;
    static constexpr float ECO_SCALE               = 0.7f;     // ECO ~70% mocy NORMAL
    static constexpr float SESSION_POWER_MAX_W     = 100.0f;   // miękki limit mocy sesji
    static constexpr float FLOW_FEEDFORWARD_W      = SESSION_POWER_MAX_W; // pełny zaciąg = pełny dostępny boost
    static constexpr float FLOW_FULL_SCALE         = 0.4f;     // powyżej 0.4 uznajemy „pełny zaciąg” (saturacja FF)
    static constexpr float TEMP_FEEDBACK_K_W       = 0.25f;    // W/°C dla korekty temperatury (fallback)
    static constexpr float TEMP_FEEDBACK_MAX_W     = 12.0f;    // saturacja korekcji temperatury (fallback)

    // Idle power skaling między buchami
    static constexpr uint32_t SOFT_IDLE_AFTER_MS   = 3000;     // po 3 s od ostatniego pulla
    static constexpr uint32_t DEEP_IDLE_AFTER_MS   = 15000;    // po 15 s od ostatniego pulla
    static constexpr float SOFT_IDLE_SCALE         = 0.6f;     // ~200°C na rubinach (obniżenie mocy)
    static constexpr float DEEP_IDLE_SCALE         = 0.3f;     // ~150°C na rubinach

    // PID temperatury (delikatny, pod MAX6675 ~4–5 Hz)
    static constexpr float PID_KP              = 0.12f;
    static constexpr float PID_KI              = 0.04f;
    static constexpr float PID_KD              = 0.01f;
    static constexpr float PID_OUT_LIMIT_W     = 12.0f;   // maks korekcja +/- W
    static constexpr uint32_t PID_SAMPLE_US    = 200000;  // ~200 ms (tempo MAX6675)
    static constexpr float POWER_RAMP_UP_MAX_W = 100.0f; // pozwala szybciej wejść na pełną moc w preheat

    static constexpr uint32_t IDLE_TO_SLEEP_MS     = 5UL * 60UL * 1000UL; // 5 min
    static constexpr uint32_t SOAK_SESSION_TIMEOUT_MS   = 390000UL; // twardy limit ~6 min 30 s od końca soak

    // Wentylator – końcówka preheatu
    static constexpr float   PREHEAT_PUFF_DUTY     = 0.15f;    // ~15% PWM
    static constexpr uint8_t PREHEAT_PUFF_COUNT    = 0;        // pufy wyłączone
    static constexpr uint32_t PREHEAT_PUFF_LEN_MS  = 0;
    static constexpr uint32_t PREHEAT_PUFF_GAP_MS  = 0;

    // Wentylator – w trakcie pulla
    static constexpr float SESSION_FAN_DUTY        = 0.25f;    // 25% PWM

    // Stan wewnętrzny
    VapeState state               = VapeState::IDLE_READY;
    VapeState prevState           = VapeState::IDLE_READY;

    uint32_t lastUpdateMs         = 0;
    uint32_t stateEnterMs         = 0;
    uint32_t lastUserActivityMs   = 0;
    uint32_t sessionEndMs         = 0;   // dynamiczny limit czasu sesji
    uint32_t soakSessionHardEndMs = 0;   // twardy limit 5 min po zakończeniu soak
    uint32_t lastPullMs           = 0;   // ostatni wykryty zaciąg (ms)
    bool     preheatTimedOut      = false;

    // Licznik utrzymania temp > limit (debounce na preheat)
    float    tempHoldTime_s       = 0.0f;

    // Energia
    float E_preheat_J             = 0.0f;
    float E_session_J             = 0.0f;
    float avgSessionEnergy_J      = DEFAULT_SESSION_ENERGY_J;
    float lastSessionEnergy_J     = 0.0f;
    bool  hadPullInSession        = false;
    uint32_t firstPullMs          = 0;

    // Wentylator – logika pufów w preheacie
    uint8_t  preheatPuffIndex     = 0;
    uint32_t preheatPuffEndMs     = 0;
    uint32_t preheatNextPuffMs    = 0;

    bool     endSessionEventPending = false;

    // PID stan
    float pidInput    = 0.0f;
    float pidOutput   = 0.0f;
    float pidSetpoint = 0.0f;
    bool   pidReady    = false;
    QuickPID tempPid   = QuickPID(&pidInput, &pidOutput, &pidSetpoint,
                                   PID_KP, PID_KI, PID_KD, QuickPID::Action::direct);
    float   lastPowerTarget_W = 0.0f;

    // Pomocnicze
    float dtSeconds(uint32_t nowMs);
    void  enterState(VapeState newState, uint32_t nowMs);
    float temperatureCorrection(const SessionInputs &in);
    float flowFeedForward(float flowNorm) const;
    float clampSessionPower(float target) const;
    bool  isHeatingState(VapeState st) const;
    void  resetPid();
};
