#include <Arduino.h>
#include <Wire.h>
#include "nrf_gpio.h"

#include "RAK4631Board.h"

#ifdef ETHERNET_ENABLED
// Drive WB_IO2 HIGH as early as possible using direct register access.
// WB_IO2 (P1.02, Arduino pin 34) controls the WisBlock slot power switch.
// With POE through RAK13800, this must be enabled before the framework
// initializes or the board will brownout from insufficient power delivery.
// Priority 102 runs just after SystemInit.
static void __attribute__((constructor(102))) rak4631_early_poe_power() {
  nrf_gpio_cfg_output(NRF_GPIO_PIN_MAP(1, 2));  // WB_IO2 = P1.02
  nrf_gpio_pin_set(NRF_GPIO_PIN_MAP(1, 2));
}
#endif

#ifdef NRF52_POWER_MANAGEMENT
// Static configuration for power management
// Values set in variant.h defines
const PowerMgtConfig power_config = {
  .lpcomp_ain_channel = PWRMGT_LPCOMP_AIN,
  .lpcomp_refsel = PWRMGT_LPCOMP_REFSEL,
  .voltage_bootlock = PWRMGT_VOLTAGE_BOOTLOCK
};

void RAK4631Board::initiateShutdown(uint8_t reason) {
  // Disable LoRa module power before shutdown
  digitalWrite(SX126X_POWER_EN, LOW);

  if (reason == SHUTDOWN_REASON_LOW_VOLTAGE ||
      reason == SHUTDOWN_REASON_BOOT_PROTECT) {
    configureVoltageWake(power_config.lpcomp_ain_channel, power_config.lpcomp_refsel);
  }

  enterSystemOff(reason);
}

// Runtime low-voltage protection: if the battery stays below
// PWRMGT_VOLTAGE_SHUTDOWN for PWRMGT_SHUTDOWN_LOW_SAMPLES consecutive checks
// while not externally powered, enter SYSTEMOFF with LPCOMP voltage wake armed.
void RAK4631Board::loop() {
  NRF52BoardDCDC::loop();
#if defined(PWRMGT_VOLTAGE_SHUTDOWN) && PWRMGT_VOLTAGE_SHUTDOWN > 0
  uint32_t now = millis();
  if ((uint32_t)(now - last_volt_check_ms) < PWRMGT_SHUTDOWN_CHECK_MS) return;
  last_volt_check_ms = now;

  if (isExternalPowered()) {
    low_volt_samples = 0;
    return;
  }

  uint16_t mv = getBattMilliVolts();
  // Ignore implausible readings (ADC glitch / no battery), same rule as boot check
  if (mv > 1000 && mv < PWRMGT_VOLTAGE_SHUTDOWN) {
    low_volt_samples++;
    MESH_DEBUG_PRINTLN("PWRMGT: Low voltage %u mV (%u/%u)", mv, low_volt_samples,
                       (unsigned)PWRMGT_SHUTDOWN_LOW_SAMPLES);
    if (low_volt_samples >= PWRMGT_SHUTDOWN_LOW_SAMPLES) {
      MESH_DEBUG_PRINTLN("PWRMGT: Runtime low voltage - entering protective shutdown");
      initiateShutdown(SHUTDOWN_REASON_LOW_VOLTAGE);  // does not return
    }
  } else {
    low_volt_samples = 0;
  }
#endif
}
#endif // NRF52_POWER_MANAGEMENT

void RAK4631Board::begin() {
  NRF52BoardDCDC::begin();
  pinMode(PIN_VBAT_READ, INPUT);
#ifdef PIN_USER_BTN
  pinMode(PIN_USER_BTN, INPUT_PULLUP);
#endif

#ifdef PIN_USER_BTN_ANA
  pinMode(PIN_USER_BTN_ANA, INPUT_PULLUP);
#endif


#if defined(PIN_BOARD_SDA) && defined(PIN_BOARD_SCL)
  Wire.setPins(PIN_BOARD_SDA, PIN_BOARD_SCL);
#endif

  Wire.begin();

  pinMode(SX126X_POWER_EN, OUTPUT);
#ifdef NRF52_POWER_MANAGEMENT
  // Boot voltage protection check (may not return if voltage too low)
  // We need to call this after we configure SX126X_POWER_EN as output but before we pull high
  checkBootVoltage(&power_config);
#endif
  digitalWrite(SX126X_POWER_EN, HIGH);
  delay(10);   // give sx1262 some time to power up
}