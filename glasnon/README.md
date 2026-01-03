# vapglass
<!-- BikeWorkshop - VLAPS ver. b@ta 1.01 -->

## Error Codes (E##)

These are the error log codes stored in NVS and shown on the HUD in IDLE.
Hold BOOT (GPIO0) for ~0.5s in IDLE to clear the error log.

- E01 GaugeFault: MAX17043 read failed too many times; gaugeFaultActive set (I2C/gauge unstable).
- E02 PressureFault: BMP280 pressure read failed repeatedly; gPressureFaultActive set.
- E03 TempFault: MAX6675 reading invalid (NaN/out of range) for TEMP_FAULT_MAX samples.
- E04 TempStale: temperature sample stale > 500 ms while heater is on.
- E05 PressureStale: pressure sample stale > 500 ms while heater is on (and no pressure fault).
- E06 TempHardCut: temperature above TEMP_HARD_CUTOFF_C; heater forced off and cooldown.
- E07 InaOvercurrent: INA current above INA_HARD_CUTOFF_A; heater forced off.
- E08 LowVCut: V_load below V_EMPTY_LOAD for LOWV_CUT_HOLD_MS; session forced to LOW_BATT.
- E09 BatterySanity: V_cell or SOC out of sanity bounds; safetyCriticalError triggers restart.
- E10 GaugeMissing: MAX17043 not detected at boot; firmware enters fault mode (heating disabled).
- E11 PressureSensorMissing: BMP280 not detected during init/retry; pressure subsystem offline.
- E12 MotionSensorMissing: QMI8658 not detected; wake-on-motion disabled.
- E13 HeaterInvalidState: heater ON outside PREHEAT/SESSION; forced OFF and cooldown.
- E14 HeaterDisableFail: safety tried to turn heater OFF but state still read as ON (critical).
- E15 LoopOverrun: loop time exceeded 20x LOOP_DT_MS while heater was ON.
- E16 INA260_MISSING: charge HUD couldn’t detect the INA260 power monitor at 0x40, so current/power telemetry is unavailable.
- E17 I2C_RECOVER_MAX17043: I2C recovery was triggered while talking to the MAX17043 fuel gauge (0x36).
- E18 I2C_RECOVER_BMP280: I2C recovery was triggered while talking to the BMP280 pressure sensor (last detected address saved in RAM).
- E19 I2C_RECOVER_INA260: I2C recovery was triggered while talking to the INA260 HUD monitor (0x40).
- E20 I2C_RECOVER_QMI8658: I2C recovery was triggered while talking to the QMI8658 motion sensor (0x6B).

Notes:
- The error log keeps up to 16 entries in NVS; use `ERRLOG` on serial to dump them.
- Only errors recorded via `errorLogAdd()` are listed here; other warnings may only appear in serial logs.
