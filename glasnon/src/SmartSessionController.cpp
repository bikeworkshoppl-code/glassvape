#include "SmartSessionController.h"
#include "app_state.h"
#include "app_globals.h"

// Sygnały do części .ino

// Proste ograniczenie float do zakresu
static inline float clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}
// BikeWorkshop - VLAPS ver. b@ta 1.01

static inline void setFinishCode(char code) {
    if (code == 0) return;
    if (gLastFinishCode == 'U') return;
    gLastFinishCode = code;
    gFinishSleepCount = 0;
}

void SessionController::begin(uint32_t nowMs) {
    state             = VapeState::IDLE_READY;
    prevState         = state;
    lastUpdateMs      = nowMs;
    stateEnterMs      = nowMs;
    lastUserActivityMs= nowMs;
    E_preheat_J       = 0.0f;
    E_session_J       = 0.0f;
    avgSessionEnergy_J= DEFAULT_SESSION_ENERGY_J;
    lastSessionEnergy_J = 0.0f;
    soakSessionHardEndMs = 0;
    preheatTimedOut = false;
    firstPullMs = 0;

    preheatPuffIndex  = 0;
    preheatPuffEndMs  = 0;
    preheatNextPuffMs = 0;

    endSessionEventPending = false;
    resetPid();
}

float SessionController::dtSeconds(uint32_t nowMs) {
    uint32_t dtMs = nowMs - lastUpdateMs;
    lastUpdateMs = nowMs;

    // Bezpieczne granice dt (np. po wybudzeniu / lagach)
    if (dtMs > 1000UL) dtMs = 1000UL; // max 1 s
    return dtMs * 0.001f;
}

float SessionController::temperatureCorrection(const SessionInputs &in) {
    if (isnan(in.heaterTemp_C) || isnan(in.heaterTempTarget_C)) {
        return 0.0f;
    }

    // Ustaw wejścia PID
    pidInput    = in.heaterTemp_C;
    pidSetpoint = in.heaterTempTarget_C;

    // Inicjalizacja PID przy pierwszym użyciu lub po resecie
    if (!pidReady) {
        tempPid.SetOutputLimits(-PID_OUT_LIMIT_W, PID_OUT_LIMIT_W);
        tempPid.SetSampleTimeUs(PID_SAMPLE_US);
        tempPid.SetMode(QuickPID::Control::automatic);
        tempPid.SetTunings(PID_KP, PID_KI, PID_KD);
        pidReady = true;
    }

    // Oblicz korekcję; gdy Compute() zwróci false (za wcześnie), użyj ostatniego wyjścia
    if (tempPid.Compute()) {
        return (float)pidOutput;
    } else {
        // fallback: delikatny P, by nie stać w miejscu
        float tempErr = in.heaterTempTarget_C - in.heaterTemp_C;
        float delta   = tempErr * TEMP_FEEDBACK_K_W;
        delta = clampf(delta, -TEMP_FEEDBACK_MAX_W, TEMP_FEEDBACK_MAX_W);
        return delta;
    }
}

float SessionController::flowFeedForward(float flowNorm) const {
    // Skalowanie: 0..FLOW_FULL_SCALE → 0..100% boost, powyżej 0.4 saturacja do max
    float flow = clampf(flowNorm, 0.0f, 1.0f);
    float scaled = (FLOW_FULL_SCALE > 0.0f) ? clampf(flow / FLOW_FULL_SCALE, 0.0f, 1.0f) : flow;
    return FLOW_FEEDFORWARD_W * scaled;
}

float SessionController::clampSessionPower(float target) const {
    if (target < 0.0f) return 0.0f;
    if (target > SESSION_POWER_MAX_W) return SESSION_POWER_MAX_W;
    return target;
}

// Ogranicz przyrost mocy w górę, spadki bez limitu
static inline float rampPowerUp(float target, float last, float maxDeltaUp) {
    if (target > last + maxDeltaUp) {
        return last + maxDeltaUp;
    }
    return target;
}

bool SessionController::isHeatingState(VapeState st) const {
    return (st == VapeState::PREHEAT ||
            st == VapeState::PREHEAT_SOAK ||
            st == VapeState::SESSION_IDLE ||
            st == VapeState::SESSION_PULL);
}

void SessionController::resetPid() {
    pidReady = false;
    pidInput = 0.0;
    pidOutput = 0.0;
    pidSetpoint = 0.0;
    tempPid.SetMode(QuickPID::Control::manual);
}

void SessionController::enterState(VapeState newState, uint32_t nowMs) {
    prevState     = state;
    state         = newState;
    stateEnterMs  = nowMs;

    // Reset stanów per-stan
    if (newState == VapeState::PREHEAT) {
        E_preheat_J      = 0.0f;
        E_session_J      = 0.0f;
        preheatPuffIndex = 0;
        preheatPuffEndMs = 0;
        preheatNextPuffMs= 0;
        sessionEndMs     = 0;
        soakSessionHardEndMs = 0;
        lastPowerTarget_W = 0.0f;
        tempHoldTime_s    = 0.0f;
        preheatTimedOut   = false;
        firstPullMs       = 0;
    } else if (newState == VapeState::PREHEAT_SOAK) {
        // używamy zgromadzonej energii, tylko reset czasu wejścia już ustawiony
    } else if (newState == VapeState::SESSION_IDLE || newState == VapeState::SESSION_PULL) {
        bool wasSession = (prevState == VapeState::SESSION_IDLE || prevState == VapeState::SESSION_PULL);
        if (!wasSession) {
            // Wejście w sesję – resetuj zegar aktywności, żeby nie kończyć natychmiast
            lastUserActivityMs = nowMs;
	            sessionEndMs = nowMs + PULLDOG_DURATION_MS; // pulldog 42 s od startu/ostatniego pulla
            lastPullMs   = nowMs;
            hadPullInSession = false;
            soakSessionHardEndMs = 0; // ustawimy na pierwszym pullu
            lastPowerTarget_W = 0.0f;
            firstPullMs = 0;
        }
    } else if (newState == VapeState::COOLDOWN) {
        // Zapisz energię sesji i zaktualizuj średnią
        bool sessionValid = (hadPullInSession && firstPullMs != 0 &&
                             (nowMs - firstPullMs) >= SESSION_VALID_MIN_MS);
        if (sessionValid) {
            lastSessionEnergy_J = E_session_J;
            // EMA np. 1/8 nowej sesji
            constexpr float alpha = 0.125f;
            avgSessionEnergy_J = (1.0f - alpha) * avgSessionEnergy_J + alpha * E_session_J;
        }

        // Flaga zdarzenia zakończenia sesji
        if (prevState == VapeState::SESSION_IDLE ||
            prevState == VapeState::SESSION_PULL ||
            prevState == VapeState::PREHEAT) {
            endSessionEventPending = true;
        }
        lastPowerTarget_W = 0.0f;
        soakSessionHardEndMs = 0;
    }

    // PID tylko w stanach grzania; poza nimi wyłącz i zresetuj integrator
    if (!isHeatingState(newState)) {
        resetPid();
    }
}

// Główna funkcja wywoływana z loop()
SessionOutputs SessionController::update(const SessionInputs &in) {
    SessionOutputs out{};
    out.state = state;

    float dt_s = dtSeconds(in.nowMs);

    // Aktywność użytkownika (klik / pull / trzymanie fire)
    bool userActive = in.firePressed || in.fireHeld || in.pullDetected;
    if (userActive) {
        lastUserActivityMs = in.nowMs;
    }
    if (in.pressureFault &&
        (state == VapeState::SESSION_IDLE || state == VapeState::SESSION_PULL)) {
        // Gdy czujnik ciśnienia padnie, nie kończ sesji przez pulldog.
	        sessionEndMs = in.nowMs + PULLDOG_DURATION_MS;
    }
    if (in.pullDetected && !in.pressureFault) {
        if (!hadPullInSession) {
            // Hard timeout liczony od pierwszego pulla
            soakSessionHardEndMs = in.nowMs + SOAK_SESSION_TIMEOUT_MS;
            firstPullMs = in.nowMs;
        }
        lastPullMs = in.nowMs;
        hadPullInSession = true;
	        // Pulldog: każde wykrycie pulla resetuje czas do końca sesji
	        sessionEndMs = in.nowMs + PULLDOG_DURATION_MS;
    }

    // Estymacja ile sesji zostało – podawana z zewnątrz (na bazie C_avg/SOC)
    float sessLeft = isfinite(in.sessionsLeftExt) ? in.sessionsLeftExt : 0.0f;
    out.sessionsLeftEstimate = sessLeft;
    out.lastSessionEnergy_J  = lastSessionEnergy_J;
    out.avgSessionEnergy_J   = avgSessionEnergy_J;

    // Domyślne wartości wyjść
    out.heaterEnable        = false;
    out.heaterPowerTarget_W = 0.0f;
    out.fanEnable           = false;
    out.fanDuty             = 0.0f;
    out.displayOn           = true;
    out.fastCooldown        = false;
    out.preheatProgress     = 0.0f;

    // Wspólne warunki krytyczne → FAULT
    if (in.sensorFault || in.lowBattCut || in.overTempBlock) {
        if (isHeatingState(state)) {
            setFinishCode('?');
        }
        enterState(VapeState::FAULT, in.nowMs);
    }

    float timeInState_s = (in.nowMs - stateEnterMs) * 0.001f;

    switch (state) {
    case VapeState::IDLE_READY: {
        // żadnego grzania
        if (in.chargerConnected && !in.lowBattCut) {
            enterState(VapeState::CHARGE, in.nowMs);
            break;
        }

        // auto-wygaśnięcie do COOLDOWN/DEEPSLEEP obsłużysz w .ino
        if ((in.nowMs - lastUserActivityMs) > IDLE_TO_SLEEP_MS) {
            // możesz tu podjąć decyzję o przejściu do DEEPSLEEP po stronie .ino
        }

        // start sesji
        if ((in.fireHeld || in.firePressed) && !in.lowBattCut && !in.sensorFault) {
            enterState(VapeState::PREHEAT, in.nowMs);
        }
    } break;

    case VapeState::PREHEAT: {
        // integracja energii tylko z dodatniej mocy (rozładowanie)
        if (in.battPower_W > 0.0f) {
            E_preheat_J += in.battPower_W * dt_s;
            E_session_J += in.battPower_W * dt_s;
        }

        // wybór NORMAL / ECO wg sessionsLeft
        bool eco = (sessLeft <= 3.0f); // ostatnie ~3 sesje → ECO
        float P_preheat = eco ? (NORMAL_PREHEAT_W * ECO_SCALE)
                              : NORMAL_PREHEAT_W;

        out.heaterEnable        = true;
        out.heaterPowerTarget_W = P_preheat;
        // Postęp preheatu oparty o realną temperaturę (0..0.8), reszta to soak
        constexpr float START_TEMP_C = 30.0f;
        float currentTemp = in.heaterTemp_C;
        float targetTemp  = (!isnan(in.heaterTempTarget_C) ? in.heaterTempTarget_C : PREHEAT_TEMP_LIMIT_C);
        float range = targetTemp - START_TEMP_C;
        if (range < 1.0f) range = 1.0f; // uniknij dzielenia przez zbyt mały zakres
        float heatProg = clampf((currentTemp - START_TEMP_C) / range, 0.0f, 1.0f);
        out.preheatProgress     = heatProg * 0.80f;
        // Stabilizacja temperatury: wymagaj utrzymania progu przez min. 1.5 s
        bool rawTempReached = (!isnan(in.heaterTemp_C) && in.heaterTemp_C >= PREHEAT_TEMP_LIMIT_C);
        if (rawTempReached) {
            tempHoldTime_s += dt_s;
        } else {
            tempHoldTime_s = 0.0f;
        }
        bool preheatTempConfirmed = (tempHoldTime_s >= 1.5f);

        // warunki zakończenia preheatu
        bool preheatTimeout = (PREHEAT_TIMEOUT_S > 0.0f && timeInState_s >= PREHEAT_TIMEOUT_S);
        if ((preheatTempConfirmed || preheatTimeout) && !in.lowBattCut && !in.sensorFault) {
            if (preheatTimeout) {
                preheatTimedOut = true;
            }
            const char* reason = preheatTimeout ? "timeout" : "temp stable";
            Serial.printf("ENERGY: preheat=%.0f J total=%.0f J (%s)\n", E_preheat_J, E_session_J, reason);
            enterState(VapeState::PREHEAT_SOAK, in.nowMs);
        } else if (in.lowBattCut || in.sensorFault) {
            Serial.printf("ENERGY: preheat=%.0f J total=%.0f J (fault)\n", E_preheat_J, E_session_J);
            // za słaba bateria / błąd – od razu cooldown / fault
            enterState(VapeState::COOLDOWN, in.nowMs);
        }

    } break;

    case VapeState::PREHEAT_SOAK: {
        if (in.battPower_W > 0.0f) {
            E_preheat_J += in.battPower_W * dt_s;
            E_session_J += in.battPower_W * dt_s;
        }
        out.heaterEnable        = true;
        out.heaterPowerTarget_W = PREHEAT_SOAK_POWER_W;
        float soakTime = (in.nowMs - stateEnterMs) * 0.001f;
        // Obliczamy postęp czasu w SOAK i mapujemy go na zakres 0.8 - 1.0 (80-100%)
        float soakProg = clampf(soakTime / PREHEAT_SOAK_TIME_S, 0.0f, 1.0f);
        out.preheatProgress = 0.80f + (soakProg * 0.20f);
        bool soakDone  = (soakTime >= PREHEAT_SOAK_TIME_S);
        bool sessionTimedOut = false;

        // logi energii wyłączone na czas prac nad gestami

        if (soakDone) {
            // start sesji po soak
            enterState(in.pullDetected ? VapeState::SESSION_PULL : VapeState::SESSION_IDLE, in.nowMs);
        } else if (sessionTimedOut || in.lowBattCut || in.sensorFault) {
            enterState(VapeState::COOLDOWN, in.nowMs);
        }
    } break;

    case VapeState::SESSION_IDLE: {
        float pSess = (in.battPower_W > 0.0f) ? in.battPower_W : 0.0f;
        if (pSess > 0.0f) {
            E_session_J += pSess * dt_s;
        }
        // logi energii wyłączone na czas prac nad gestami

        bool eco = (sessLeft <= 3.0f);
        float P_sess = eco ? (NORMAL_SESSION_W * ECO_SCALE)
                           : NORMAL_SESSION_W;

        // Skalowanie mocy w idle zależnie od czasu od ostatniego pulla
        uint32_t sincePull = in.nowMs - lastPullMs;
        if (sincePull >= DEEP_IDLE_AFTER_MS) {
            P_sess *= DEEP_IDLE_SCALE;
        } else if (sincePull >= SOFT_IDLE_AFTER_MS) {
            P_sess *= SOFT_IDLE_SCALE;
        }

        float dP_T     = temperatureCorrection(in);
        float dP_flow  = flowFeedForward(in.flowNorm);
        float P_target = clampSessionPower(P_sess + dP_T + dP_flow);
        P_target = rampPowerUp(P_target, lastPowerTarget_W, POWER_RAMP_UP_MAX_W);
        lastPowerTarget_W = P_target;

        out.heaterEnable        = true;
        out.heaterPowerTarget_W = P_target;

        // brak auto-exitu na bezruch – tylko twardy limit / błędy
        bool inactivityEnd = false;
        bool sessionTimedOut = (sessionEndMs > 0 && in.nowMs >= sessionEndMs);
        bool soakTimeout     = (soakSessionHardEndMs > 0 && in.nowMs >= soakSessionHardEndMs);

        if (in.pullDetected) {
            enterState(VapeState::SESSION_PULL, in.nowMs);
        } else if (sessionTimedOut || soakTimeout || inactivityEnd || in.lowBattCut || in.sensorFault) {
            if (soakTimeout || sessionTimedOut) {
                gDeepSleepAfterSession = true; // po twardym lub pulldogu -> cooldown + deep sleep
            }
            if (soakTimeout) {
                setFinishCode('T');
            } else if (sessionTimedOut) {
                setFinishCode('P');
            } else {
                setFinishCode('?');
            }
            float sessionOnly = E_session_J - E_preheat_J;
            const char* reason = soakTimeout ? "SOAK_TIMEOUT" :
                                   (sessionTimedOut ? "PULLDOG_TIMEOUT" :
                                   (in.lowBattCut ? "LOW_BATT" :
                                   (in.sensorFault ? "SENSOR_FAULT" : "INACTIVITY")));
            Serial.printf("ENERGY: preheat=%.0f J session=%.0f J total=%.0f J reason=%s\n",
                          E_preheat_J, sessionOnly, E_session_J, reason);
            enterState(VapeState::COOLDOWN, in.nowMs);
        }
    } break;

    case VapeState::SESSION_PULL: {
        float pSess = (in.battPower_W > 0.0f) ? in.battPower_W : 0.0f;
        if (pSess > 0.0f) {
            E_session_J += pSess * dt_s;
        }
        // logi energii wyłączone na czas prac nad gestami

        bool eco = (sessLeft <= 3.0f);
        float P_sess = eco ? (NORMAL_SESSION_W * ECO_SCALE)
                           : NORMAL_SESSION_W;

        float dP_T     = temperatureCorrection(in);
        float dP_flow  = flowFeedForward(in.flowNorm);
        float P_target = clampSessionPower(P_sess + dP_T + dP_flow);
        P_target = rampPowerUp(P_target, lastPowerTarget_W, POWER_RAMP_UP_MAX_W);
        lastPowerTarget_W = P_target;
        out.heaterEnable        = true;
        out.heaterPowerTarget_W = P_target;

        // Wentylator delikatnie pomaga
        out.fanEnable = true;
        out.fanDuty   = SESSION_FAN_DUTY;

        bool sessionTimedOut = (sessionEndMs > 0 && in.nowMs >= sessionEndMs);
        bool soakTimeout     = (soakSessionHardEndMs > 0 && in.nowMs >= soakSessionHardEndMs);
        if (SESSION_MAX_HARD_S > 0.0f) {
            uint32_t hardEndMs = stateEnterMs + (uint32_t)(SESSION_MAX_HARD_S * 1000.0f);
            if (in.nowMs >= hardEndMs) {
                sessionTimedOut = true;
            }
        }

        // brak pulla długo → powrót do SESSION_IDLE
        if (!in.pullDetected) {
            // brak pulla → wróć do SESSION_IDLE
            enterState(VapeState::SESSION_IDLE, in.nowMs);
        } else if (sessionTimedOut || soakTimeout || in.lowBattCut || in.sensorFault) {
            if (soakTimeout || sessionTimedOut) {
                gDeepSleepAfterSession = true; // po twardym lub pulldogu -> cooldown + deep sleep
            }
            if (soakTimeout) {
                setFinishCode('T');
            } else if (sessionTimedOut) {
                setFinishCode('P');
            } else {
                setFinishCode('?');
            }
            float sessionOnly = E_session_J - E_preheat_J;
            const char* reason = soakTimeout ? "SOAK_TIMEOUT" :
                                   (sessionTimedOut ? "PULLDOG_TIMEOUT" :
                                   (in.lowBattCut ? "LOW_BATT" :
                                   (in.sensorFault ? "SENSOR_FAULT" : "UNKNOWN")));
            Serial.printf("ENERGY: preheat=%.0f J session=%.0f J total=%.0f J reason=%s\n",
                          E_preheat_J, sessionOnly, E_session_J, reason);
            enterState(VapeState::COOLDOWN, in.nowMs);
        }
    } break;

    case VapeState::COOLDOWN: {
        // Grzałka OFF, fan opcjonalnie (fast cooldown po FAULT)
        out.heaterEnable        = false;
        out.heaterPowerTarget_W = 0.0f;

        bool minCooldownDone = (timeInState_s >= COOLDOWN_MIN_TIME_S);

        // Możesz wykorzystać fastCooldown, jeśli COOLDOWN jest po błędzie
        if (prevState == VapeState::FAULT || in.overTempBlock) {
            out.fastCooldown = true;
            out.fanEnable    = true;
            out.fanDuty      = 0.6f; // Ty decydujesz, jak mocno
        }

        // Normalny powrót do IDLE_READY
        if (minCooldownDone && !in.chargerConnected) {
            enterState(VapeState::IDLE_READY, in.nowMs);
        } else if (minCooldownDone && in.chargerConnected) {
            enterState(VapeState::CHARGE, in.nowMs);
        }
    } break;

    case VapeState::CHARGE: {
        // pełne ładowanie – zero grzania
        out.heaterEnable        = false;
        out.heaterPowerTarget_W = 0.0f;
        out.fanEnable           = false;
        out.fanDuty             = 0.0f;

        // jeśli ładowanie się skończy / odłączysz USB → IDLE_READY
        if (!in.chargerConnected) {
            enterState(VapeState::IDLE_READY, in.nowMs);
        }
    } break;

    case VapeState::FAULT: {
        // WSZYSTKO OFF
        out.heaterEnable        = false;
        out.heaterPowerTarget_W = 0.0f;
        out.fanEnable           = false;
        out.fanDuty             = 0.0f;

        // tutaj możesz na ekranie pokazać typ błędu – logikę masz w .ino
        // wyjście z FAULT np. po kliknięciu FIRE i ustąpieniu przyczyny
        if (!in.sensorFault && !in.lowBattCut && !in.overTempBlock && in.firePressed) {
            enterState(VapeState::IDLE_READY, in.nowMs);
        }
    } break;
    }

    // Po ewentualnych przejściach w trakcie case'ów dopilnuj, by stany pasywne miały grzanie OFF
    if (state == VapeState::COOLDOWN || state == VapeState::CHARGE || state == VapeState::FAULT) {
        out.heaterEnable        = false;
        out.heaterPowerTarget_W = 0.0f;
        if (state != VapeState::COOLDOWN) {
            out.fanEnable = false;
            out.fanDuty   = 0.0f;
            out.fastCooldown = false;
        }
    }

    // Emituj zdarzenie końca sesji natychmiast po przejściu do COOLDOWN
    out.endSessionEvent    = endSessionEventPending;
    endSessionEventPending = false;

    // Pulldog: czas do końca (ms) dla UI/LED, tylko w trakcie sesji
    if (state == VapeState::SESSION_IDLE || state == VapeState::SESSION_PULL) {
        out.pulldogRemainingMs = (sessionEndMs > in.nowMs) ? (sessionEndMs - in.nowMs) : 0;
    } else {
        out.pulldogRemainingMs = 0;
    }

    out.preheatTimedOut = preheatTimedOut;
    out.state = state;
    return out;
}
