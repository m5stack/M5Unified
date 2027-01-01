// Copyright (c) M5Stack. All rights reserved.
// Licensed under the MIT license. See LICENSE file in the project root for full license information.
#ifndef M5UNIFIED_IMPLEMENTATION
#error "Power_Class.inl is part of M5Unified.cpp and is not meant to be included on its own"
#endif

#include "../M5Unified.hpp"
#include "Power_Class.hpp"
#include "m5unified_i2c_addr.hpp"
#include "M5IOE1_Class.hpp"

#include <cmath>

#if defined (M5UNIFIED_PC_BUILD)
#include <cassert>
#endif

#if !defined (M5UNIFIED_PC_BUILD)

#include <esp_log.h>
#include <esp_sleep.h>
#include <driver/rtc_io.h>
#if defined (CONFIG_IDF_TARGET_ESP32S3)
#include <driver/gpio.h>
#include <esp_attr.h>
#endif
#include <sdkconfig.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include <soc/soc_caps.h>
#include <soc/gpio_reg.h>
#if defined (CONFIG_IDF_TARGET_ESP32S3)
#include <soc/gpio_struct.h>
#endif

// ESP-IDF v4 defines only the generic SOC_PM_SUPPORT_EXT_WAKEUP; the split into
// SOC_PM_SUPPORT_EXT0_WAKEUP / SOC_PM_SUPPORT_EXT1_WAKEUP came later.
// Without these fallbacks both wakeup branches below vanish when building with such an
// ESP-IDF, and the wakeup pin is then silently ignored on every board.
#if defined (SOC_PM_SUPPORT_EXT0_WAKEUP)
 #define M5UNIFIED_PM_SUPPORT_EXT0 SOC_PM_SUPPORT_EXT0_WAKEUP
#elif defined (SOC_PM_SUPPORT_EXT_WAKEUP) \
   && (defined (CONFIG_IDF_TARGET_ESP32) || defined (CONFIG_IDF_TARGET_ESP32S2) || defined (CONFIG_IDF_TARGET_ESP32S3))
 #define M5UNIFIED_PM_SUPPORT_EXT0 1
#else
 #define M5UNIFIED_PM_SUPPORT_EXT0 0
#endif

#if defined (SOC_PM_SUPPORT_EXT1_WAKEUP)
 #define M5UNIFIED_PM_SUPPORT_EXT1 SOC_PM_SUPPORT_EXT1_WAKEUP
#elif defined (SOC_PM_SUPPORT_EXT_WAKEUP)
 #define M5UNIFIED_PM_SUPPORT_EXT1 1
#else
 #define M5UNIFIED_PM_SUPPORT_EXT1 0
#endif
#include <soc/adc_channel.h>

// On Arduino builds the core owns the ADC driver (analogRead). Creating a
// separate adc_oneshot unit for the battery ADC makes both owners fight over
// the same unit and one side permanently reads 0, so the battery ADC must be
// read through the Arduino API instead. (analogReadMilliVolts: core v2.0.0+)
#if defined (ARDUINO) && __has_include (<esp_arduino_version.h>)
 #include <esp_arduino_version.h>
 #if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(2, 0, 0)
  #include <esp32-hal-adc.h>
  #define M5UNIFIED_BATADC_USE_ARDUINO
 #endif
#endif

#if __has_include (<esp_idf_version.h>)
 #include <esp_idf_version.h>
 #if ESP_IDF_VERSION_MAJOR >= 4
  #define NON_BREAK ;[[fallthrough]];
 #endif
#endif

#endif

#ifndef NON_BREAK
#define NON_BREAK ;
#endif

namespace m5
{
  // Adding a model requires its begin() case, these three capability tables,
  // and the hardware procedure in each applicable setter.
  /// These tables describe reportable states and control/output paths for each
  /// (pmic, board) pair; begin() may probe the PMIC for boards with multiple variants.
  /// The caps getters read them directly. getChargeState() reads the hardware via
  /// _getChargeState() and checks its result against the state table in debug builds.
  static charge_state_set_t _charge_state_caps(Power_Class::pmic_t pmic, board_t board)
  {
    switch (pmic)
    {
#if defined (CONFIG_IDF_TARGET_ESP32C3)
#elif defined (CONFIG_IDF_TARGET_ESP32C6)
    case Power_Class::pmic_t::pmic_aw32001:
      return charge_state_t::charging | charge_state_t::not_charging
           | charge_state_t::full     | charge_state_t::disabled;
#elif defined (CONFIG_IDF_TARGET_ESP32C61)
    case Power_Class::pmic_t::pmic_m5pm1:
      if (board == board_t::board_M5CoreMatrix)
      {
        return charge_state_t::charging | charge_state_t::not_charging;
      }
      break;
#elif defined (CONFIG_IDF_TARGET_ESP32P4)
    case Power_Class::pmic_t::pmic_m5pm1:
      /// CoreP4X. The Hub has no charger status input.
      if (board == board_t::board_M5CoreP4X)
      {
        return charge_state_t::charging | charge_state_t::not_charging;
      }
      break;
#else
#if !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32)
    case Power_Class::pmic_t::pmic_ip5306:
      return charge_state_t::charging | charge_state_t::not_charging
           | charge_state_t::full     | charge_state_t::disabled;

    case Power_Class::pmic_t::pmic_axp192:
      /// no full: REG01H bit6 means "not charging or charge complete", which
      /// does not report completion on its own.
      return charge_state_t::charging | charge_state_t::not_charging | charge_state_t::disabled;

#endif

    case Power_Class::pmic_t::pmic_axp2101:
      return charge_state_t::charging    | charge_state_t::not_charging
           | charge_state_t::full        | charge_state_t::disabled
           | charge_state_t::discharging | charge_state_t::idle;

#endif

    default:
      break;
    }

    /// Models whose state is not decided by _pmic. (see getChargeState: a
    /// pmic_m5pm1 case placed above these would make them unreachable without
    /// any diagnostic)
    switch (board)
    {
#if defined (CONFIG_IDF_TARGET_ESP32S3)
    case board_t::board_M5StickS3:      // PM1 G0
    case board_t::board_M5PaperDIY:     // PM1 G3
    case board_t::board_M5StopWatch:    // PM1 G2
    case board_t::board_M5StampS3Bat:   // PM1 G2
    case board_t::board_M5ChainCaptain: // IOE1 G3
    case board_t::board_M5PaperColorMax: // IP2312U D1 via G18
    case board_t::board_M5PaperS3:      // MCU GPIO
    case board_t::board_M5PaperMono:    // IP2315 0xC7 bit7
    case board_t::board_M5PowerHub:     // battery current
      /// no disabled: whether the CHG_EN these boards write is actually wired
      /// to the charger is unconfirmed, and the PaperColor shows it can be
      /// writable and read back while not being connected at all.
      return charge_state_t::charging | charge_state_t::not_charging;

    case board_t::board_M5Roller72:     // MCU GPIO
      return charge_state_t::charging | charge_state_t::not_charging;

    case board_t::board_M5PaperColor:
      /// only the negative side is answerable: the charger status reaches
      /// neither the PM1 nor the MCU.
      return charge_state_set_t() | charge_state_t::not_charging;
#endif

#if defined (CONFIG_IDF_TARGET_ESP32P4)
    case board_t::board_M5Tab5:
    case board_t::board_M5Tab5X:
      /// current based: "no charging" is observed as idle, never as not_charging.
      return charge_state_t::charging | charge_state_t::discharging | charge_state_t::idle;
#endif

#if defined (CONFIG_IDF_TARGET_ESP32C5)
    case board_t::board_M5ToughC5:
      return charge_state_t::charging | charge_state_t::not_charging;
#endif

    default:
      break;
    }
    return charge_state_set_t();
  }

  static std::uint8_t _charge_control_caps(Power_Class::pmic_t pmic, board_t board)
  {
    switch (pmic)
    {
#if defined (CONFIG_IDF_TARGET_ESP32C3)
#elif defined (CONFIG_IDF_TARGET_ESP32C6)
    case Power_Class::pmic_t::pmic_aw32001:
      /// No voltage path: AW32001 step selection below the lowest step corrupts
      /// neighbouring fields, so its voltage setter is not wired up here.
      return Power_Class::cap_set_charge_enable | Power_Class::cap_set_charge_current;
#elif defined (CONFIG_IDF_TARGET_ESP32C61)
    case Power_Class::pmic_t::pmic_m5pm1:
      if (board == board_t::board_M5CoreMatrix)
      {
        return Power_Class::cap_set_charge_enable | Power_Class::cap_set_charge_current;
      }
      break;
#elif defined (CONFIG_IDF_TARGET_ESP32P4)
    case Power_Class::pmic_t::pmic_m5pm1:
      /// CoreP4X: PM1 CHG_EN only. On the Hub that pin switches Grove12 (see setGroveOutput).
      if (board == board_t::board_M5CoreP4X)
      {
        return Power_Class::cap_set_charge_enable;
      }
      break;
#else
#if !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32)
    case Power_Class::pmic_t::pmic_ip5306:
      return Power_Class::cap_set_charge_enable | Power_Class::cap_set_charge_current | Power_Class::cap_set_charge_voltage;

    case Power_Class::pmic_t::pmic_axp192:
      return Power_Class::cap_set_charge_enable | Power_Class::cap_set_charge_current | Power_Class::cap_set_charge_voltage;

#endif

    case Power_Class::pmic_t::pmic_axp2101:
      return Power_Class::cap_set_charge_enable | Power_Class::cap_set_charge_current | Power_Class::cap_set_charge_voltage;

#if defined (CONFIG_IDF_TARGET_ESP32S3)
    case Power_Class::pmic_t::pmic_m5pm1:
      switch (board)
      {
      case board_t::board_M5StampS3Bat:
        return Power_Class::cap_set_charge_enable | Power_Class::cap_set_charge_current;

      case board_t::board_M5PaperColor:
        /// CHG_EN_PP is not connected to the charger.
        return 0;

      case board_t::board_M5StickS3:
      case board_t::board_M5PaperDIY:
      case board_t::board_M5StopWatch:
      case board_t::board_M5ChainCaptain:
      case board_t::board_M5PaperMono:
      case board_t::board_M5PaperColorMax:
        return Power_Class::cap_set_charge_enable;

      default:
        break;
      }
      break;
#elif defined (CONFIG_IDF_TARGET_ESP32C5)
    case Power_Class::pmic_t::pmic_m5pm1:
      if (board == board_t::board_M5ToughC5)
      {
        return Power_Class::cap_set_charge_enable | Power_Class::cap_set_charge_current;
      }
      break;
#endif

#endif

    default:
      break;
    }

    switch (board)
    {
#if defined (CONFIG_IDF_TARGET_ESP32P4)
    case board_t::board_M5Tab5:
    case board_t::board_M5Tab5X:
      return Power_Class::cap_set_charge_enable | Power_Class::cap_set_charge_current;
#endif
#if defined (CONFIG_IDF_TARGET_ESP32S3)
    case board_t::board_M5PowerHub:
    case board_t::board_M5Roller72:
      return Power_Class::cap_set_charge_enable;
#endif
    default:
      break;
    }
    return 0;
  }

  static std::uint8_t _power_output_caps(Power_Class::pmic_t pmic, board_t board)
  {
    (void)pmic; (void)board;   // some chip builds have no output path
#if defined (M5UNIFIED_PC_BUILD)
    return 0;   // the setters are stubs on the PC build
#else
    switch (board)
    {
#if defined (CONFIG_IDF_TARGET_ESP32P4)
    case board_t::board_M5CoreP4X:
      return Power_Class::cap_set_ext_output | Power_Class::cap_set_usb_output;

    case board_t::board_M5StamP4XHub:
      return Power_Class::cap_set_ext_output | Power_Class::cap_set_usb_output;

    case board_t::board_M5Tab5:
    case board_t::board_M5Tab5X:
      return Power_Class::cap_set_ext_output;

#elif defined (CONFIG_IDF_TARGET_ESP32C6)
    case board_t::board_ArduinoNessoN1:
      return Power_Class::cap_set_ext_output;

#elif defined (CONFIG_IDF_TARGET_ESP32C5)
    case board_t::board_M5ToughC5:
      return (pmic == Power_Class::pmic_t::pmic_m5pm1) ? Power_Class::cap_set_ext_output : 0;

#elif defined (CONFIG_IDF_TARGET_ESP32C61)
    case board_t::board_M5CoreMatrix:
      return Power_Class::cap_set_ext_output;

#elif defined (CONFIG_IDF_TARGET_ESP32S3)
    case board_t::board_M5StackCoreS3:
    case board_t::board_M5StackCoreS3SE:
    case board_t::board_M5StackChan:
      return Power_Class::cap_set_ext_output | Power_Class::cap_set_usb_output;

    case board_t::board_M5StopWatch:
      return ((pmic == Power_Class::pmic_t::pmic_m5pm1) ? Power_Class::cap_set_ext_output : 0) | Power_Class::cap_set_vibration;

    case board_t::board_M5StickS3:
    case board_t::board_M5PaperColor:
    case board_t::board_M5PaperColorMax:
      return (pmic == Power_Class::pmic_t::pmic_m5pm1) ? Power_Class::cap_set_ext_output : 0;

    case board_t::board_M5ChainCaptain:
    case board_t::board_M5StampS3Bat:
      return Power_Class::cap_set_ext_output;

    case board_t::board_M5Roller72:
      return Power_Class::cap_set_ext_output;

    case board_t::board_M5PowerHub:
      return Power_Class::cap_set_ext_output | Power_Class::cap_set_ext_port_bus;

#elif !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32)
    case board_t::board_M5StackCore2:
      // The motor rail is AXP192 LDO3 or AXP2101 DLDO1; other PMICs have no route.
      return Power_Class::cap_set_ext_output
           | ((pmic == Power_Class::pmic_t::pmic_axp192 || pmic == Power_Class::pmic_t::pmic_axp2101)
              ? Power_Class::cap_set_vibration : 0);

    case board_t::board_M5Paper:
    case board_t::board_M5Tough:
    case board_t::board_M5StickC:
    case board_t::board_M5StickCPlus:
    case board_t::board_M5Station:
      return Power_Class::cap_set_ext_output;
#endif

    default:
      return 0;
    }
#endif
  }

#if !defined (M5UNIFIED_PC_BUILD)
#if defined (CONFIG_IDF_TARGET_ESP32S3)
  static constexpr uint8_t ip2315_i2c_addr = 0x75; // M5PaperMono USB fast-charger
  static constexpr int M5PaperS3_CHG_STAT_PIN = GPIO_NUM_4;

  static inline bool roller72_out_latch(gpio_num_t pin)
  {
    if (pin < GPIO_NUM_32) { return (GPIO.out & (1u << pin)) != 0; }
    return (GPIO.out1.val & (1u << (pin - GPIO_NUM_32))) != 0;
  }

  // Only the Roller72 sleep path sets this marker. Do not release application
  // holds on other S3 boards or on wake from an application-managed sleep.
  static constexpr std::uint32_t roller72_sleep_tag = 0x52373200u;
  // RTC_NOINIT survives non-deep-sleep resets, but its power-on content is
  // undefined, so the value is only trusted together with its complement.
  RTC_NOINIT_ATTR static std::uint32_t roller72_sleep_state;
  RTC_NOINIT_ATTR static std::uint32_t roller72_sleep_state_inv;
  static constexpr gpio_num_t roller72_sleep_pins[] = {
    GPIO_NUM_33, GPIO_NUM_48, GPIO_NUM_11, // motor, optical switch, RS485
    GPIO_NUM_7, GPIO_NUM_21,              // active-low backlight, Grove
    GPIO_NUM_47, GPIO_NUM_17,             // VSYS_5V, charger
    GPIO_NUM_45,                          // LCD power last
  };

  static bool roller72_sleep_output(gpio_num_t pin, bool charge)
  {
    const bool high = pin == GPIO_NUM_7 || (charge && (pin == GPIO_NUM_47 || pin == GPIO_NUM_17));
    gpio_config_t cfg = {};
    cfg.pin_bit_mask = 1ULL << pin;
    cfg.mode = GPIO_MODE_OUTPUT;
    return gpio_set_level(pin, high) == ESP_OK && gpio_config(&cfg) == ESP_OK;
  }

  void Power_Class::_releaseRoller72SleepHolds(void)
  {
    if (roller72_sleep_state_inv != ~roller72_sleep_state) { return; }
    if ((roller72_sleep_state & ~1u) != roller72_sleep_tag) { return; }
    const bool charge = roller72_sleep_state & 1u;
    gpio_deep_sleep_hold_dis();
    for (auto pin : roller72_sleep_pins)
    {
      // Preload the same output state before unholding a reset pad.
      roller72_sleep_output(pin, charge);
      if (gpio_hold_dis(pin) != ESP_OK) { M5_LOGE("Roller72: cannot release GPIO%d", (int)pin); }
    }
    roller72_sleep_state = 0;
    roller72_sleep_state_inv = 0;
  }

  struct roller72_ina226_state_t
  {
    std::uint8_t addr;
    bool read_ok;
    std::uint16_t config;
    bool powered_down;
  };

  static bool roller72_i2c_read16(std::uint8_t addr, std::uint8_t reg, std::uint16_t* value)
  {
    std::uint8_t buf[2] = {};
    if (!M5.In_I2C.readRegister(addr, reg, buf, sizeof(buf), i2c_freq)) { return false; }
    *value = (std::uint16_t)((buf[0] << 8) | buf[1]);
    return true;
  }

  static bool roller72_i2c_write16(std::uint8_t addr, std::uint8_t reg, std::uint16_t value)
  {
    std::uint8_t buf[2] = { (std::uint8_t)(value >> 8), (std::uint8_t)(value & 0xFF) };
    return M5.In_I2C.writeRegister(addr, reg, buf, sizeof(buf), i2c_freq);
  }

  static bool roller72_i2c_read8(std::uint8_t addr, std::uint8_t reg, std::uint8_t* value)
  {
    return M5.In_I2C.readRegister(addr, reg, value, 1, i2c_freq);
  }

  static bool roller72_ina226_power_down(roller72_ina226_state_t* st)
  {
    st->read_ok = roller72_i2c_read16(st->addr, 0x00, &st->config);
    if (!st->read_ok) { return false; }
    const std::uint16_t powered_down = st->config & ~(std::uint16_t)0x0007u;
    if (!roller72_i2c_write16(st->addr, 0x00, powered_down)) { return false; }
    // The write reached the device, so a later cancel must restore it even
    // if the read-back below fails.
    st->powered_down = true;
    std::uint16_t verify = 0;
    return roller72_i2c_read16(st->addr, 0x00, &verify) && ((verify & 0x0007u) == 0);
  }

  static void roller72_ina226_restore(const roller72_ina226_state_t& st)
  {
    if (!st.powered_down) { return; }
    if (!roller72_i2c_write16(st.addr, 0x00, st.config))
    {
      M5_LOGE("Roller72 deepSleep: INA226 0x%02X state could not be restored.", st.addr);
    }
  }

  struct roller72_bmi270_state_t
  {
    bool present;
    std::uint8_t int_map;
    std::uint8_t int1_io;
    std::uint8_t pwr_ctrl;
    std::uint8_t pwr_conf;
  };

  static bool roller72_bmi270_power_down(roller72_bmi270_state_t* st)
  {
    // Only touch a present BMI270; a chip that does not answer is left alone.
    std::uint8_t chip_id = 0;
    if (!roller72_i2c_read8(0x68, 0x00, &chip_id) || chip_id != 0x24) { return true; }

    std::uint8_t int_map = 0, int1_io = 0, pwr_ctrl = 0, pwr_conf = 0;
    if (!roller72_i2c_read8(0x68, 0x58, &int_map)
     || !roller72_i2c_read8(0x68, 0x53, &int1_io)
     || !roller72_i2c_read8(0x68, 0x7D, &pwr_ctrl)
     || !roller72_i2c_read8(0x68, 0x7C, &pwr_conf)) { return false; }

    st->present = true;
    st->int_map = int_map;
    st->int1_io = int1_io;
    st->pwr_ctrl = pwr_ctrl;
    st->pwr_conf = pwr_conf;

    // Same shutdown sequence as the Roller72 reference: clear INT routing,
    // disable ACC/GYR, then enable advanced power save.
    if (!M5.In_I2C.writeRegister8(0x68, 0x58, 0x00, i2c_freq)
     || !M5.In_I2C.writeRegister8(0x68, 0x53, 0x00, i2c_freq)
     || !M5.In_I2C.writeRegister8(0x68, 0x7D, 0x00, i2c_freq)
     || !M5.In_I2C.writeRegister8(0x68, 0x7C, 0x01, i2c_freq)) { return false; }
    m5gfx::delay(2);

    std::uint8_t verify_ctrl = 0xFF, verify_conf = 0xFF;
    return roller72_i2c_read8(0x68, 0x7D, &verify_ctrl)
        && roller72_i2c_read8(0x68, 0x7C, &verify_conf)
        && verify_ctrl == 0x00 && verify_conf == 0x01;
  }

  static void roller72_bmi270_restore(const roller72_bmi270_state_t& st)
  {
    if (!st.present) { return; }
    // Leaving advanced power save (PWR_CONF) needs a short wait before the
    // following registers accept writes.
    const bool conf_ok = M5.In_I2C.writeRegister8(0x68, 0x7C, st.pwr_conf, i2c_freq);
    if (conf_ok) { m5gfx::delay(1); }
    const bool ok = conf_ok
                 && M5.In_I2C.writeRegister8(0x68, 0x7D, st.pwr_ctrl, i2c_freq)
                 && M5.In_I2C.writeRegister8(0x68, 0x53, st.int1_io, i2c_freq)
                 && M5.In_I2C.writeRegister8(0x68, 0x58, st.int_map, i2c_freq);
    if (!ok)
    {
      M5_LOGE("Roller72 deepSleep: BMI270 state could not be restored.");
    }
  }

  static bool roller72_wait_key_released(gpio_num_t pin, std::uint32_t timeout_ms)
  {
    std::uint32_t waited = 0;
    while (!m5gfx::gpio_in(pin))
    {
      if (waited >= timeout_ms) { return false; }
      m5gfx::delay(10);
      waited += 10;
    }
    return true;
  }

  static void init_papermono_ip2315_access(void)
  {
    auto& ioe1 = M5.getIOExpander(0);
    ioe1.setHighImpedance(M5IOE1_Class::gpio11, false);
    ioe1.setDirection(M5IOE1_Class::gpio11, true);
    ioe1.digitalWrite(M5IOE1_Class::gpio11, false);
  }

  static bool wait_papermono_ip2315_ready(void)
  {
    m5gfx::delay(2);
    for (int i = 0; i < 64; ++i)
    {
      if (M5.In_I2C.scanID(ip2315_i2c_addr, i2c_freq)) { return true; }
    }
    return false;
  }

  /// The IP2315 latches its mode when VIN is applied: I2C mode only if SCL and SDA
  /// are both High at that moment, otherwise LED mode until VIN is removed. On this
  /// board the lines are only pulled High while the gate (IOE1 GPIO11, the level
  /// shifter OE) is open, so plugging USB in with the gate closed (always the case
  /// while powered off) gives LED mode. In LED mode the charger drives LED1/LED2
  /// (= SCL/SDA) at about 500 Hz, and opening the gate disturbs the internal I2C bus:
  /// I2C traffic in that state stalls the board, and writes can land corrupted.
  /// So the bus is checked with plain GPIO reads right after opening, and in LED mode
  /// the gate is closed again without touching the charger. The result is kept until
  /// VIN is seen removed.
  static constexpr std::uint8_t papermono_ioe1_out_reg = 0x06;  // M5IOE1 GPIO_OUT_H (GPIO9..)
  static constexpr std::uint8_t papermono_gate_bit = 1 << 2;    // GPIO11
  /// LED mode is remembered until VIN is seen removed. A gate that could not be
  /// confirmed closed is remembered too, with the byte to restore, and closing is
  /// retried before anything else. Like the rest of this class, the sequence
  /// assumes no other task uses the internal I2C bus meanwhile.
  /// Limits: VIN removed and reapplied between two calls is not seen, so LED mode
  /// stays remembered (the charger stays untouched); only the two charge APIs retry
  /// an unconfirmed close, other users of the internal bus do not.
  static bool papermono_ip2315_led_mode = false;
  static bool papermono_gate_unclosed = false;
  static std::uint8_t papermono_gate_saved = 0;

  enum class papermono_gate_t : std::uint8_t { opened, led_mode, error };

  static constexpr std::uint32_t papermono_bus_mask = (1u << (GPIO_NUM_47 - 32)) | (1u << (GPIO_NUM_48 - 32));

  enum class papermono_bus_t : std::uint8_t { quiet, disturbed, unobserved };

  /// quiet when neither SCL (G48) nor SDA (G47) goes Low for 4.5 ms after the gate
  /// write. The ESP32's own outputs are disabled meanwhile so that only the bus is
  /// read. IOE1 applies the write to its pin about 1.1 ms later; in LED mode SDA is
  /// Low half of every 2 ms period. A watch with a gap between two reads longer
  /// than 200 us (preemption) proves nothing and is repeated; unobserved when every
  /// try had such a gap.
  static papermono_bus_t papermono_bus_watch(void)
  {
    for (int retry = 0; retry < 4; ++retry)
    {
      std::uint32_t en = REG_READ(GPIO_ENABLE1_REG) & papermono_bus_mask;
      REG_WRITE(GPIO_ENABLE1_W1TC_REG, en);
      bool low = false;
      std::uint32_t gap_max = 0;
      auto t0 = m5gfx::micros();
      auto prev = t0;
      for (;;)
      {
        auto now = m5gfx::micros();
        if (now - prev > gap_max) { gap_max = now - prev; }
        prev = now;
        if (now - t0 >= 4500) { break; }
        if ((REG_READ(GPIO_IN1_REG) & papermono_bus_mask) != papermono_bus_mask) { low = true; break; }
      }
      REG_WRITE(GPIO_ENABLE1_W1TS_REG, en);
      if (low) { return papermono_bus_t::disturbed; }
      if (gap_max <= 200) { return papermono_bus_t::quiet; }
    }
    return papermono_bus_t::unobserved;
  }

  /// Close the gate, writing back the output byte saved before opening, and confirm
  /// the whole byte by reading it back. When the bus is disturbed, each write is
  /// placed right after both lines return High (the gap between the charger's
  /// pulses), waiting at most 3 ms for each edge.
  static bool papermono_gate_close(std::uint8_t saved, bool disturbed)
  {
    auto& ioe1 = M5.getIOExpander(0);
    const std::uint8_t closed = saved & ~papermono_gate_bit;
    for (int i = 0; i < 20; ++i)
    {
      if (disturbed)
      {
        std::uint32_t en = REG_READ(GPIO_ENABLE1_REG) & papermono_bus_mask;
        REG_WRITE(GPIO_ENABLE1_W1TC_REG, en);
        auto t = m5gfx::micros();
        while (m5gfx::micros() - t < 3000 && (REG_READ(GPIO_IN1_REG) & papermono_bus_mask) == papermono_bus_mask) {}
        t = m5gfx::micros();
        while (m5gfx::micros() - t < 3000 && (REG_READ(GPIO_IN1_REG) & papermono_bus_mask) != papermono_bus_mask) {}
        REG_WRITE(GPIO_ENABLE1_W1TS_REG, en);
      }
      std::uint8_t rb;
      if (ioe1.writeRegister8(papermono_ioe1_out_reg, closed)
       && ioe1.readRegister(papermono_ioe1_out_reg, &rb, 1) && rb == closed)
      {
        papermono_gate_unclosed = false;
        return true;
      }
    }
    papermono_gate_unclosed = true;
    papermono_gate_saved = saved;
    return false;
  }

  /// Retry closing a gate left unconfirmed by an earlier call. Call this before any
  /// other access to the internal bus. false: still unconfirmed.
  static bool papermono_gate_recover(void)
  {
    return !papermono_gate_unclosed || papermono_gate_close(papermono_gate_saved, true);
  }

  /// Open the gate. Call papermono_gate_recover() first. vin_present: the caller's
  /// PM1 power-source reading.
  /// opened: the bus is quiet, the charger can be accessed, close afterwards with the
  /// saved byte; led_mode: the charger is in LED mode and the gate is closed;
  /// error: the bus could not be judged, or the gate state is not confirmed (a failed
  /// close is retried by the next papermono_gate_recover()).
  static papermono_gate_t papermono_gate_open(bool vin_present, std::uint8_t* saved)
  {
    if (!vin_present) { papermono_ip2315_led_mode = false; }
    if (papermono_ip2315_led_mode) { return papermono_gate_t::led_mode; }
    auto& ioe1 = M5.getIOExpander(0);
    if (!ioe1.readRegister(papermono_ioe1_out_reg, saved, 1)) { return papermono_gate_t::error; }
    /// a write reported as failed may still have been applied: close in any case.
    bool opened = ioe1.writeRegister8(papermono_ioe1_out_reg, *saved | papermono_gate_bit);
    auto bus = papermono_bus_watch();
    if (opened && bus == papermono_bus_t::quiet) { return papermono_gate_t::opened; }
    bool closed = papermono_gate_close(*saved, bus != papermono_bus_t::quiet);
    /// LED mode is remembered only on a clean judgement: the gate was opened, a line
    /// went Low, the gate is closed again, and the charger is powered.
    if (!closed || !opened || bus != papermono_bus_t::disturbed || !vin_present) { return papermono_gate_t::error; }
    papermono_ip2315_led_mode = true;
    return papermono_gate_t::led_mode;
  }

#elif defined (CONFIG_IDF_TARGET_ESP32C6)
  static constexpr int M5NanoC6_LED_PIN = GPIO_NUM_7;

#elif !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32)
  static constexpr int TimerCam_POWER_HOLD_PIN = GPIO_NUM_33;
  static constexpr int TimerCam_LED_PIN = GPIO_NUM_2;
  static constexpr int M5Paper_EXT5V_ENABLE_PIN = GPIO_NUM_5;
  static constexpr int StickCPlus2_LED_PIN = GPIO_NUM_19;
#endif
#endif

  bool Power_Class::begin(void)
  {
    /// On the boards that carry either an AXP192 or an AXP2101 the identity
    /// is settled by a positive chip ID from the probe, and a later call
    /// (M5.Power.begin() is public) then re-applies the register setup but
    /// keeps the identity, so the capability set never changes afterwards.
    /// If every probe failed, the board default (AXP192) is used but is not
    /// treated as settled: a later begin() probes again instead of freezing
    /// an identity that was never confirmed. Boards whose PMIC follows from
    /// the board id alone do not go through the probe.
    const bool identity_settled = _identity_state == identity_state_t::settled;
    const pmic_t settled_pmic = _pmic;
    (void)identity_settled; (void)settled_pmic;   // unused on chips without the AXP192/AXP2101 probe
    _pmic = pmic_t::pmic_unknown;

#if !defined (M5UNIFIED_PC_BUILD)
#if defined (CONFIG_IDF_TARGET_ESP32P4)
    /// setup power management ic
    switch (M5.getBoard())
    {
    default:
      break;

    case board_t::board_M5CoreP4X:
      {
        _pmic = pmic_t::pmic_m5pm1;
        M5pm1.begin();

        auto& ioe1 = M5.getIOExpander(0);
        // M5IOE1_G12 supplies the shared 3V3 rail for MBUS, TF card and sensors.
        // M5GFX normally turns it on during board setup and waits. If the output latch
        // and the pin level were not both high yet, wait here for the sensors on the
        // rail (LSM6DS3TR-C boot: 15 ms).
        const bool rail_was_on = ioe1.getWriteValue(M5IOE1_Class::gpio12)
                              && ioe1.digitalRead(M5IOE1_Class::gpio12);
        ioe1.setHighImpedance(M5IOE1_Class::gpio12, false);
        ioe1.setDirection(M5IOE1_Class::gpio12, true);
        ioe1.digitalWrite(M5IOE1_Class::gpio12, true);
        if (!rail_was_on)
        {
          m5gfx::delay(15);
        }

        // M5IOE1_G6 is the active-low charger status input.
        ioe1.setDirection(M5IOE1_Class::gpio6, false);
        ioe1.setPullMode(M5IOE1_Class::gpio6, IOExpander_Base::pull_up);
      }
      break;

    case board_t::board_M5StamP4XHub:
      {
        _pmic = pmic_t::pmic_m5pm1;
        M5pm1.begin();
        Ina226.setAddress(0x40);
        Ina226.begin();
        INA226_Class::config_t cfg;
        cfg.sampling_rate = INA226_Class::Sampling::Rate64;
        cfg.bus_conversion_time = INA226_Class::ConversionTime::US_2116;
        cfg.shunt_conversion_time = INA226_Class::ConversionTime::US_2116;
        cfg.mode = INA226_Class::Mode::ShuntAndBus;
        cfg.shunt_res = 0.005f;
        cfg.max_expected_current = 5.0f;
        Ina226.config(cfg);
      }
      break;

    case board_t::board_M5Tab5:
    case board_t::board_M5Tab5X:
      {
        static constexpr std::uint8_t reg_array_0x43[] =
        { ///     +--------- HP_DET : Headphone detect
          ///     |+-------- CAM_RST : Camera reset
          ///     ||+------- TP_RST : Touch reset
          ///     |||+------ LCD_RST : LCD reset
          ///     ||||+----- NC
          ///     |||||+---- EXT5V_EN : Ext5V enable
          ///     ||||||+--- SPK_EN : Speaker enable
          ///     |||||||+-- RF_PTH_L_INT_H_EXT : antenna  L=internal / H=external
          ///     ||||||||
          0x05, 0b01110000,   // OUT_SET
          0x03, 0b01100011,   // IO_DIR (LCD_RST input)
          0x07, 0b00001000,   // OUT_H_IM
          0x0D, 0b00010100,   // PULL_SEL (LCD_RST pull-up)
          0x0B, 0b00010100,   // PULL_EN (LCD_RST pull-up enabled)
        };
        static constexpr std::uint8_t reg_array_0x44[] =
        { ///     +--------- CHG_EN
          ///     |+-------- CHG_STAT
          ///     ||+------- nCHG_QC_EN
          ///     |||+------ PWROFF_PLUSE
          ///     ||||+----- USB5V_EN
          ///     |||||+---- NC
          ///     ||||||+--- NC
          ///     |||||||+-- WLAN_PWR_EN
          ///     ||||||||
          0x05, 0b10000001,   // OUT_SET
          0x03, 0b10110001,   // IO_DIR
          0x07, 0b00000110,   // OUT_H_IM
          0x0D, 0b00001000,   // PULL_SEL
          0x0B, 0b00001000,   // PULL_EN
        };
        M5.getIOExpander(0).writeRegister8Array(reg_array_0x43, sizeof(reg_array_0x43));
        M5.getIOExpander(1).writeRegister8Array(reg_array_0x44, sizeof(reg_array_0x44));
        if (M5.getBoard() == board_t::board_M5Tab5X)
        {
          auto& ioe = M5.getIOExpander(0); // PI4IOE 0x43, ADDR grounded, bottom Hat power
          ioe.setHighImpedance(3, false);
          ioe.setDirection(3, true);
          ioe.digitalWrite(3, true);
        }
        Ina226.begin();
        INA226_Class::config_t cfg;
        cfg.sampling_rate = INA226_Class::Sampling::Rate16;
        cfg.bus_conversion_time = INA226_Class::ConversionTime::US_1100;
        cfg.shunt_conversion_time = INA226_Class::ConversionTime::US_1100;
        cfg.mode = INA226_Class::Mode::ShuntAndBus;
        cfg.shunt_res = 0.005f;
        cfg.max_expected_current = 2.0f;
        Ina226.config(cfg);
      }
      break;
    }

#elif defined (CONFIG_IDF_TARGET_ESP32C6)

    // PI4IO E0
    //  P0 (UnitC6L + NessoN1:BTN1)
    //  P1 (UnitC6L:NC / NessoN1:BTN2)
    //  P2-P5 NC
    //  P5 LNA Enable
    //  P6 RF Switch
    //  P7 LoRa Reset
    // for LoraC6 internal IOEXP
    static constexpr const uint8_t reg_data_array_for_lorac6[] = {
      0x03, 0b11100000,   // PI4IO_REG_IO_DIR
      0x05, 0b10000000,   // PI4IO_REG_OUT_SET
      0x07, 0b00011100,   // PI4IO_REG_OUT_H_IM
      0x0D, 0b11000011,   // PI4IO_REG_PULL_SEL
      0x0B, 0b11000011,   // PI4IO_REG_PULL_EN
      0x09, 0b00000011,   // PI4IO_REG_IN_DEF_STA
      0x11, 0b11111100,   // PI4IO_REG_INT_MASK
    };

    switch (M5.getBoard())
    {
    default:
      break;

    case board_t::board_M5UnitC6L:
      M5.getIOExpander(0).writeRegister8Array(reg_data_array_for_lorac6, sizeof(reg_data_array_for_lorac6));
      break;

    case board_t::board_ArduinoNessoN1:
      M5.getIOExpander(0).writeRegister8Array(reg_data_array_for_lorac6, sizeof(reg_data_array_for_lorac6));
      _pmic = pmic_t::pmic_aw32001;
      Aw32001.begin();
      Aw32001.setBatteryCharge(true);
      Aw32001.setChargeCurrent(100);
      Aw32001.setChargeVoltage(4200);

      Bq27220.begin();
      break;
    }

#elif defined (CONFIG_IDF_TARGET_ESP32C61)

    /// setup power management ic
    switch (M5.getBoard())
    {
    default:
      break;

    case board_t::board_M5CoreMatrix:
      _pmic = pmic_t::pmic_m5pm1;
      _wakeupPin = GPIO_NUM_2;
      /// bring up the PM1 early so its status registers are readable below.
      M5pm1.begin();
      // Enable the PM1 5V boost output (MBUS 5V and 3.3V)
      M5pm1.setExtOutput(true);
      /// KEY1/2/3 are wired to PM1 GPIO0/1/2 (pressed = LOW)
      M5pm1.setGPIOFunction(M5PM1_Class::gpio0, M5PM1_Class::gpio);
      M5pm1.setGPIOFunction(M5PM1_Class::gpio1, M5PM1_Class::gpio);
      M5pm1.setGPIOFunction(M5PM1_Class::gpio2, M5PM1_Class::gpio);
      M5pm1.setGPIOMode(M5PM1_Class::gpio0, M5PM1_Class::input);
      M5pm1.setGPIOMode(M5PM1_Class::gpio1, M5PM1_Class::input);
      M5pm1.setGPIOMode(M5PM1_Class::gpio2, M5PM1_Class::input);
      /// PM1 GPIO4 is the BMI270 INT1 input (motion wakeup)
      M5pm1.setGPIOFunction(M5PM1_Class::gpio4, M5PM1_Class::gpio);
      M5pm1.setGPIOMode(M5PM1_Class::gpio4, M5PM1_Class::input);
      /// PM1 GPIO3 is the IRQ output wired to ESP32 G2. Without an IRQ pin
      /// configured the PM1 auto-clears its IRQ status (0x40-0x42) and the
      /// power button / wake events cannot be detected.
      /// Configure it as a push-pull high output before switching to the IRQ
      /// function, so the released line is actively driven high.
      M5pm1.setGPIOMode(M5PM1_Class::gpio3, M5PM1_Class::output);
      M5pm1.setGPIODrive(M5PM1_Class::gpio3, M5PM1_Class::push_pull);
      M5pm1.setGPIOPull(M5PM1_Class::gpio3, M5PM1_Class::pull_up);
      M5pm1.setGPIOOutput(M5PM1_Class::gpio3, true);
      M5pm1.setGPIOFunction(M5PM1_Class::gpio3, M5PM1_Class::irq);
#if SOC_RTCIO_INPUT_OUTPUT_SUPPORTED
      /// After an EXT1 wakeup the pin is still owned by the RTC IO mux and the
      /// digital GPIO input reads low forever (the release wait on the next
      /// sleep entry would never finish). Return it to the digital function.
      rtc_gpio_deinit((gpio_num_t)_wakeupPin);
#endif
      /// make the PM1 IRQ output readable as the wakeup pin
      m5gfx::pinMode(_wakeupPin, m5gfx::pin_mode_t::input_pullup);
      /// charge detect input (IOE1 G8 = AW32901 CHG_STAT, low = charging)
      M5.getIOExpander(0).setDirection(M5IOE1_Class::gpio8, false);
      /// settle battery presence early (the charger may still be idle).
      _batteryPresent();
      { /// TF card power (IOE1 G1) is off at reset; enable it so the SD card is usable
        auto& ioe1 = M5.getIOExpander(0);
        ioe1.setHighImpedance(M5IOE1_Class::gpio1, false);
        ioe1.setDirection(M5IOE1_Class::gpio1, true);
        ioe1.digitalWrite(M5IOE1_Class::gpio1, true);
      }
      break;
    }

#elif defined (CONFIG_IDF_TARGET_ESP32C5)

    /// setup power management ic
    switch (M5.getBoard())
    {
    default:
      break;

    case board_t::board_M5ToughC5:
      _pmic = pmic_t::pmic_m5pm1;
      _wakeupPin = GPIO_NUM_4;
      /// bring up the PM1 early so its status registers are readable below.
      M5pm1.begin();
      /// GPIO4 drives the buzzer through PM1 PWM channel 1. The PM1 keeps
      /// running across ESP resets and retains its PWM state, so put the
      /// channel off at boot, then normalize the pin before selecting its PWM
      /// function. Stopping the channel before sleep is left to the caller:
      /// the PM1 stays powered while the ESP sleeps, so the application may
      /// intend the PWM output to remain active, which makes it application
      /// policy rather than board initialization.
      /// Selecting the PWM function is what makes a retained duty audible
      /// again, so it is only done once the channel is known to be off. If that
      /// cannot be confirmed, the pin is left as a plain output driving low,
      /// which is silent whatever the retained PWM state is.
      bool pwm_off = false;
      for (int retry = 3; !(pwm_off = M5pm1.setPwmDuty12bit(M5PM1_Class::pwm_ch1, 0, pwm_polarity_t::normal, false)) && --retry; )
      {
        m5gfx::delay(10);
      }
      M5pm1.setGPIODrive(M5PM1_Class::gpio4, M5PM1_Class::push_pull);
      M5pm1.setGPIOPull(M5PM1_Class::gpio4, M5PM1_Class::pull_none);
      M5pm1.setGPIOOutput(M5PM1_Class::gpio4, false);
      M5pm1.setGPIOMode(M5PM1_Class::gpio4, M5PM1_Class::output);
      if (pwm_off)
      {
        M5pm1.setGPIOFunction(M5PM1_Class::gpio4, M5PM1_Class::special);
      }
      else
      {
        bool gpio_fallback = false;
        for (int retry = 3; !(gpio_fallback = M5pm1.setGPIOFunction(M5PM1_Class::gpio4, M5PM1_Class::gpio)) && --retry; )
        {
          m5gfx::delay(10);
        }
        if (gpio_fallback)
        {
          M5_LOGE("PM1 PWM ch1 could not be turned off. GPIO4 was switched to GPIO mode.");
        }
        else
        {
          M5_LOGE("PM1 PWM ch1 could not be turned off, and GPIO4 could not be switched to GPIO mode; silence cannot be guaranteed.");
        }
      }
      /// The PM1 is always powered and keeps its state across ESP resets, so initialize the IRQ
      /// settings instead of relying on whatever the previous firmware left
      M5pm1.clearWakeSource();
      M5pm1.clearIRQStatus();
      M5pm1.setGPIOIRQMaskBits(0x16);  // enable GPIO0(TP INT)/GPIO3(RTC nIRQ), disable other GPIO IRQ
      /// PM1 GPIO0 is the TP INT input.
      M5pm1.setGPIOFunction(M5PM1_Class::gpio0, M5PM1_Class::gpio);
      M5pm1.setGPIOMode(M5PM1_Class::gpio0, M5PM1_Class::input);
      /// settle battery presence early (the charger may still be idle).
      _batteryPresent();
      { /// normalize the charger lines on the IO expander (a previous firmware
        /// may have left them in another state):
        /// CHG_PROG (IOE1 G1) is a resistor-network charge-rate setting that
        /// must stay released, and CHG_STAT (IOE1 G3) is an input.
        auto& ioe1 = M5.getIOExpander(0);
        ioe1.setDirection(M5IOE1_Class::gpio1, false);
        ioe1.setHighImpedance(M5IOE1_Class::gpio1, true);
        if (!ioe1.setPullMode(M5IOE1_Class::gpio1, IOExpander_Base::pull_none))
        {
          M5_LOGE("M5IOE1 CHG_PROG pull state could not be released.");
        }
        ioe1.setDirection(M5IOE1_Class::gpio3, false);

        // Turn on SD card power
        ioe1.setHighImpedance(M5IOE1_Class::gpio6, false); 
        ioe1.setDirection(M5IOE1_Class::gpio6, true);
        ioe1.digitalWrite(M5IOE1_Class::gpio6, true);
      }
      M5pm1.setBatteryCharge(true);
      M5pm1.setDCDCOutput(true);
      M5pm1.setLDOOutput(true);
      M5pm1.setLedEnLevel(true);
      /// PM1 GPIO1 is the IRQ output wired to ESP32 G4. Without an IRQ pin configured, the PM1
      /// clears the IRQ status registers (0x40-0x42) by itself, and power button / RTC alarm IRQs
      /// cannot be detected. Configure it as a push-pull output driving High before switching to
      /// the IRQ function, so that releasing the IRQ actively drives the line High.
      M5pm1.setGPIOMode(M5PM1_Class::gpio1, M5PM1_Class::output);
      M5pm1.setGPIODrive(M5PM1_Class::gpio1, M5PM1_Class::push_pull);
      M5pm1.setGPIOPull(M5PM1_Class::gpio1, M5PM1_Class::pull_up);
      M5pm1.setGPIOOutput(M5PM1_Class::gpio1, true);
      M5pm1.setGPIOFunction(M5PM1_Class::gpio1, M5PM1_Class::irq);
      /// PM1 GPIO3 is the RX8130 nIRQ input (external pull-up, active Low). As an input it is part
      /// of the level-change scan of the IRQ pin, so an RTC alarm propagates to the IRQ output (=
      /// ESP32 G4 Low).
      M5pm1.setGPIOFunction(M5PM1_Class::gpio3, M5PM1_Class::gpio);
      M5pm1.setGPIOMode(M5PM1_Class::gpio3, M5PM1_Class::input);
      /// make the PM1 IRQ output readable as the wakeup pin.
      /// This line has no external pull-up and nothing drives it back High when the IRQ is
      /// released, so enable the internal pull-up.
      m5gfx::pinMode(_wakeupPin, m5gfx::pin_mode_t::input_pullup);
      break;
    }

#elif defined (CONFIG_IDF_TARGET_ESP32S3)

    /// setup power management ic
    switch (M5.getBoard())
    {
    default:
      break;

    case board_t::board_M5StackCoreS3:
    case board_t::board_M5StackCoreS3SE:
    case board_t::board_M5StackChan:
      _core_s3_aw9523_bit(0x03, 0b10000000, true);  // SY7088 BOOST_EN
      _pmic = Power_Class::pmic_t::pmic_axp2101;
      Axp2101.begin();
      Axp2101.bitOff(0x23, 0x1F);   // DCDC1-5 UVP power-off disable (see the Core2 v1.1 setup)
      static constexpr std::uint8_t reg_data_array[] =
      { 0x90, 0xBF  // LDOS ON/OFF control 0
      , 0x92, 18 -5 // ALDO1 set to 1.8v // for AW88298
      , 0x93, 33 -5 // ALDO2 set to 3.3v // for ES7210
      , 0x94, 33 -5 // ALDO3 set to 3.3v // for camera
      , 0x95, 33 -5 // ALDO4 set to 3.3v // for TF card slot
      , 0x27, 0x00 // PowerKey Hold=1sec / PowerOff=4sec
      , 0x69, 0x11 // CHGLED setting
      , 0x10, 0x30 // PMU common config
      , 0x30, 0x0F // ADC enabled (for voltage measurement)
      };
      Axp2101.writeRegister8Array(reg_data_array, sizeof(reg_data_array));
      // TS senses the 5V bus (no battery thermistor). Its power-on default comes from the
      // EFUSE and differs between chips; when it is left as the temperature input, the
      // charger treats the bus voltage as a cold battery and never charges.
      // The charge voltage (0x64) is not always at the datasheet default either: a unit read 0x00,
      // which is reserved (4.6V in an early datasheet revision). The cell is a 4.2V type.
      // Set it before the TS change below lets the charger start.
      if (!Axp2101.setChargeVoltage(4200)) { ESP_LOGW("Power", "AXP2101: failed to set the charge voltage."); }
      Axp2101.bitOn(0x50, 0x10);    // TS pin: external input, does not affect the charger
      // The touch INT is routed to the ESP32 as TOUCH_INT -> AW9523 P1_2 -> AW9523 INTN
      // -> I2C_INT -> GPIO21. The power key is wired to the AXP2101 PWRON only, and the
      // AXP2101 IRQ pin is shared with the RTC INT, so neither reaches the ESP32.
      // Therefore touch is the only usable wakeup source on this board.
      _wakeupPin = GPIO_NUM_21; // I2C_INT ( AW9523 INTN )
      break;

    case board_t::board_M5StickS3:
      _pmic = pmic_t::pmic_m5pm1;
      M5pm1.setGPIOFunction(M5PM1_Class::gpio0, M5PM1_Class::gpio);
      M5pm1.setGPIOMode(M5PM1_Class::gpio0, M5PM1_Class::input);
      break;

    case board_t::board_M5StopWatch:
      _pmic = pmic_t::pmic_m5pm1;
      {
        M5pm1.setGPIOFunction(M5PM1_Class::gpio2, M5PM1_Class::gpio);
        M5pm1.setGPIOMode(M5PM1_Class::gpio2, M5PM1_Class::input);

        // M5IOE1: PWM1 drives IO9 (G9 motor). REG_PWM_FREQ 0x25/0x26 Hz LE; REG_PWM1_DUTY 0x1B/0x1C (bit7 EN).
        constexpr uint16_t motor_pwm_hz = 2000;
        auto& ioe1 = static_cast<M5IOE1_Class&>(M5.getIOExpander(0));
        if (ioe1.setPwmDuty12bit(M5IOE1_Class::pwm_ch1, 0, pwm_polarity_t::normal, false))
        {
          ioe1.setPwmFrequency(motor_pwm_hz);
          // IO9 (G9 motor / PWM1): push-pull output, duty off until setVibration
          ioe1.setHighImpedance(M5IOE1_Class::gpio9, false);
          ioe1.setDirection(M5IOE1_Class::gpio9, true);
        }
        else
        {
          M5_LOGE("M5IOE1 PWM ch1 could not be turned off. Motor output was not enabled.");
        }
      }
      break;

    case board_t::board_M5StampS3Bat:
      _pmic = pmic_t::pmic_m5pm1;
      /// G3 = CHG_PROG of the charger: driven low = 650mA, left floating = 200mA
      /// (official documentation). Only those two levels are defined, and the
      /// PM1 keeps its state across an ESP reset, so the pin is released to an
      /// input first (before anything else can expose a held high latch),
      /// then the latch is normalized low while it is still an input.
      /// The pull is cleared before the pin becomes an input (a held pull-up
      /// would otherwise show on the pin). Every step is attempted even when
      /// an earlier one failed: each of them only moves the pin towards a
      /// defined state (no pull, input, low latch, push-pull, GPIO mux), so
      /// a transient write failure must not leave a held high latch driven
      /// just because the release before it did not go through.
      (void)M5pm1.setGPIOPull(M5PM1_Class::gpio3, M5PM1_Class::pull_none);
      (void)M5pm1.setGPIOMode(M5PM1_Class::gpio3, M5PM1_Class::input);
      (void)M5pm1.setGPIOOutput(M5PM1_Class::gpio3, false);
      (void)M5pm1.setGPIODrive(M5PM1_Class::gpio3, M5PM1_Class::push_pull);
      (void)M5pm1.setGPIOFunction(M5PM1_Class::gpio3, M5PM1_Class::gpio);
      M5pm1.setGPIOFunction(M5PM1_Class::gpio1, M5PM1_Class::gpio);
      M5pm1.setGPIOFunction(M5PM1_Class::gpio2, M5PM1_Class::gpio);
      M5pm1.setGPIOMode(M5PM1_Class::gpio1, M5PM1_Class::output);
      M5pm1.setGPIOMode(M5PM1_Class::gpio2, M5PM1_Class::input);
      M5pm1.setGPIODrive(M5PM1_Class::gpio1, M5PM1_Class::push_pull);
      break;

    case board_t::board_M5PaperS3:
      m5gfx::pinMode(M5PaperS3_CHG_STAT_PIN, m5gfx::pin_mode_t::input);
      _batAdcCh = ADC1_GPIO3_CHANNEL;
      _batAdcUnit = 1;
      _batAdcPin = 3;
      _pmic = pmic_t::pmic_adc;
      _adc_ratio = 2.0f;
      _wakeupPin = GPIO_NUM_48; // touch panel INT
      break;

    case board_t::board_M5PaperDIY:
      _pmic = pmic_t::pmic_m5pm1;
      M5pm1.setGPIOFunction(M5PM1_Class::gpio2, M5PM1_Class::gpio);
      M5pm1.setGPIOMode(M5PM1_Class::gpio2, M5PM1_Class::output);
      M5pm1.setGPIODrive(M5PM1_Class::gpio2, M5PM1_Class::push_pull);
      M5pm1.setGPIOOutput(M5PM1_Class::gpio2, true); // EPD_PWR
      M5pm1.setGPIOFunction(M5PM1_Class::gpio3, M5PM1_Class::gpio);
      M5pm1.setGPIOMode(M5PM1_Class::gpio3, M5PM1_Class::input);
      M5pm1.setGPIOPull(M5PM1_Class::gpio3, M5PM1_Class::pull_up); // CHG_STAT, active low
      break;
    
    case board_t::board_M5PaperColorMax:
      _pmic = pmic_t::pmic_m5pm1;
      _rtcIntPin = GPIO_NUM_4;
      for (auto pin : {M5PM1_Class::gpio0, M5PM1_Class::gpio1, M5PM1_Class::gpio3, M5PM1_Class::gpio4})
      {
        M5pm1.setGPIOFunction(pin, M5PM1_Class::gpio);
        M5pm1.setGPIOOutput(pin, pin == M5PM1_Class::gpio0 || pin == M5PM1_Class::gpio1);
        M5pm1.setGPIODrive(pin, M5PM1_Class::push_pull);
        M5pm1.setGPIOMode(pin, M5PM1_Class::output);
      }
      // RX8130 nIRQ and the inverted BMI270 INT1 share the falling PMG2 wake input.
      M5pm1.setGPIOMode(M5PM1_Class::gpio2, M5PM1_Class::input);
      M5pm1.setGPIOFunction(M5PM1_Class::gpio2, M5PM1_Class::gpio);
      // RTC and IMU wake the ESP32 directly on GPIO4 and GPIO8 during sleep.
      // Disable the shared PMG0/PMG2 wake channel to keep the board off after S1 shutdown.
      M5.In_I2C.bitOff(0x6e, 0x18, (1 << 0) | (1 << 2), i2c_freq);
      M5.In_I2C.bitOff(0x6e, 0x19, 1 << 2, i2c_freq);
      break;

    case board_t::board_M5PaperColor:
      _rtcIntPin = GPIO_NUM_7;
      _pmic = pmic_t::pmic_m5pm1;
      M5pm1.setLDOOutput(true); // RGB PWR EN
      M5pm1.setGPIOFunction(M5PM1_Class::gpio3, M5PM1_Class::gpio);
      M5pm1.setGPIOMode(M5PM1_Class::gpio3, M5PM1_Class::output);
      M5pm1.setGPIODrive(M5PM1_Class::gpio3, M5PM1_Class::push_pull);
      M5pm1.setGPIOOutput(M5PM1_Class::gpio3, true); // TF card power
      break;

    case board_t::board_M5ChainCaptain:
      _pmic = pmic_t::pmic_m5pm1;
      // M5PM1_G0 -- Grove Power
      M5pm1.setGPIOFunction(M5PM1_Class::gpio0, M5PM1_Class::gpio);
      M5pm1.setGPIOMode(M5PM1_Class::gpio0, M5PM1_Class::output);
      M5pm1.setGPIODrive(M5PM1_Class::gpio0, M5PM1_Class::push_pull);
      M5pm1.setGPIOOutput(M5PM1_Class::gpio0, false);
      // M5PM1_G3 -- Chain Power
      M5pm1.setGPIOFunction(M5PM1_Class::gpio3, M5PM1_Class::gpio);
      M5pm1.setGPIOMode(M5PM1_Class::gpio3, M5PM1_Class::output);
      M5pm1.setGPIODrive(M5PM1_Class::gpio3, M5PM1_Class::push_pull);
      M5pm1.setGPIOOutput(M5PM1_Class::gpio3, false);
      {
        auto& ioe1 = M5.getIOExpander(0);
        // M5IOE1_G3 -- Charge Status
        ioe1.setDirection(M5IOE1_Class::gpio3, false);
        ioe1.setPullMode(M5IOE1_Class::gpio3, IOExpander_Base::pull_none);
        // M5IOE1_G4 -- Boost Control
        ioe1.setHighImpedance(M5IOE1_Class::gpio4, false);
        ioe1.setDirection(M5IOE1_Class::gpio4, true);
        ioe1.digitalWrite(M5IOE1_Class::gpio4, false);
      }
      break;
    
    case board_t::board_M5PaperMono:
      _rtcIntPin = GPIO_NUM_1;
      _pmic = pmic_t::pmic_m5pm1;
      _wakeupPin = GPIO_NUM_1; // PY IQR

      /// bring up the PM1 early so getWakeSource() sees WAKE_SRC before it is cleared below.
      M5pm1.begin();
      M5pm1.clearWakeSource();
      M5pm1.clearIRQStatus();
      M5pm1.setGPIOIRQMaskBits(0x1E);  // enable GPIO0 interrupt, disable other GPIO IRQ

      M5pm1.setGPIOFunction(M5PM1_Class::gpio0, M5PM1_Class::gpio);
      M5pm1.setGPIOMode(M5PM1_Class::gpio0, M5PM1_Class::input);

      M5pm1.setGPIOMode(M5PM1_Class::gpio1, M5PM1_Class::output);
      M5pm1.setGPIODrive(M5PM1_Class::gpio1, M5PM1_Class::push_pull);
      M5pm1.setGPIOPull(M5PM1_Class::gpio1, M5PM1_Class::pull_up);
      M5pm1.setGPIOOutput(M5PM1_Class::gpio1, true);
      M5pm1.setGPIOFunction(M5PM1_Class::gpio1, M5PM1_Class::irq);
      {
        auto& ioe1 = M5.getIOExpander(0);
        ioe1.setHighImpedance(M5IOE1_Class::gpio14, false); // Turn on SD card power
        ioe1.setDirection(M5IOE1_Class::gpio14, true);
        ioe1.digitalWrite(M5IOE1_Class::gpio14, true);
      }

      // Keep IP2315 off the I2C bus until charge control/status is requested.
      init_papermono_ip2315_access();
      break;

    case board_t::board_M5Capsule:
      _batAdcCh = ADC1_GPIO6_CHANNEL;
      _batAdcUnit = 1;
      _batAdcPin = 6;
      _pmic = pmic_t::pmic_adc;
      _adc_ratio = 2.0f;
      break;

    case board_t::board_M5AirQ:
      _batAdcCh = ADC2_GPIO14_CHANNEL;
      _batAdcUnit = 2;
      _batAdcPin = 14;
      _pmic = pmic_t::pmic_adc;
      _adc_ratio = 2.0f;
      break;

    case board_t::board_M5DinMeter:
    case board_t::board_M5Cardputer:
    case board_t::board_M5CardputerADV:
      _batAdcCh = ADC1_GPIO10_CHANNEL;
      _batAdcUnit = 1;
      _batAdcPin = 10;
      _pmic = pmic_t::pmic_adc;
      _adc_ratio = 2.0f;
      break;

    case board_t::board_M5PowerHub:
      M5.In_I2C.writeRegister8(powerhub_i2c_addr, 0x05, 1, i2c_freq); // Enabel VAMeter
      break;
    
    case board_t::board_M5Roller72:
      {
        // NCHRG (G16) has no external pull-up on Roller72, so use the internal one.
        m5gfx::pinMode(GPIO_NUM_16, m5gfx::pin_mode_t::input_pullup);
        m5gfx::gpio_lo(GPIO_NUM_21);
        m5gfx::pinMode(GPIO_NUM_21, m5gfx::pin_mode_t::output);
        m5gfx::gpio_hi(GPIO_NUM_47);
        m5gfx::pinMode(GPIO_NUM_47, m5gfx::pin_mode_t::output);
        m5gfx::gpio_hi(GPIO_NUM_17);
        m5gfx::pinMode(GPIO_NUM_17, m5gfx::pin_mode_t::output);
        INA226_Class::config_t cfg;
        cfg.sampling_rate = INA226_Class::Sampling::Rate16;
        cfg.bus_conversion_time = INA226_Class::ConversionTime::US_1100;
        cfg.shunt_conversion_time = INA226_Class::ConversionTime::US_1100;
        cfg.mode = INA226_Class::Mode::ShuntAndBus;
        cfg.shunt_res = 0.01f;
        // 10 mOhm, 2.5 uV per shunt count: 250 uA/LSB over the full signed range.
        cfg.max_expected_current = 8.192f;
        Ina226.beginCompatible(cfg);
        {
          // The motor-side INA226 (0x41) is powered down for deep sleep and is
          // not reconfigured on boot; restore continuous mode if it is down.
          std::uint16_t motor_config = 0;
          if (roller72_i2c_read16(0x41, INA226_Class::INA226_CONFIG, &motor_config)
           && (motor_config & 0x0007u) == 0)
          {
            roller72_i2c_write16(0x41, INA226_Class::INA226_CONFIG,
              (std::uint16_t)((motor_config & ~(std::uint16_t)0x0007u) | 0x0007u));
          }
        }
#if SOC_RTCIO_INPUT_OUTPUT_SUPPORTED
        // After an EXT0 wakeup GPIO5 is still owned by the RTC IO mux; return
        // it to the digital function so BtnB reads correctly on the next sleep.
        rtc_gpio_deinit(GPIO_NUM_5);
#endif
        _wakeupPin = GPIO_NUM_5;
      }
      break;

    case board_t::board_M5StamPLC:
      _rtcIntPin = GPIO_NUM_14;
      Ina226.begin();
      INA226_Class::config_t cfg;
      cfg.sampling_rate = INA226_Class::Sampling::Rate16;
      cfg.bus_conversion_time = INA226_Class::ConversionTime::US_1100;
      cfg.shunt_conversion_time = INA226_Class::ConversionTime::US_1100;
      cfg.mode = INA226_Class::Mode::ShuntAndBus;
      cfg.shunt_res = 0.01f;
      cfg.max_expected_current = 2.0f;
      Ina226.config(cfg);
      break;
    }

#elif !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32)

    /// setup power management ic
    
    switch (M5.getBoard())
    {
    default:
      break;

    case board_t::board_M5TimerCam:
      m5gfx::pinMode(TimerCam_POWER_HOLD_PIN, m5gfx::pin_mode_t::output);
      m5gfx::gpio_hi(TimerCam_POWER_HOLD_PIN);
      m5gfx::pinMode(TimerCam_LED_PIN, m5gfx::pin_mode_t::output);
      m5gfx::gpio_lo(TimerCam_LED_PIN);  // system LED off
      _batAdcCh = ADC1_GPIO38_CHANNEL;
      _batAdcUnit = 1;
      _batAdcPin = 38;
      _pmic = pmic_t::pmic_adc;
      _adc_ratio = 1.513f;
      break;

    case board_t::board_M5StackCoreInk:
      _wakeupPin = GPIO_NUM_27; // power button;
      _rtcIntPin = GPIO_NUM_19;
      _batAdcCh = ADC1_GPIO35_CHANNEL;
      _batAdcUnit = 1;
      _batAdcPin = 35;
      _pmic = pmic_t::pmic_adc;
      _adc_ratio = 25.1f / 5.1f;
      break;

    case board_t::board_M5Paper:
      m5gfx::pinMode(M5Paper_EXT5V_ENABLE_PIN, m5gfx::pin_mode_t::output);
      _wakeupPin = GPIO_NUM_36; // touch panel INT;
      _batAdcCh = ADC1_GPIO35_CHANNEL;
      _batAdcUnit = 1;
      _batAdcPin = 35;
      _pmic = pmic_t::pmic_adc;
      _adc_ratio = 2.0f;
      break;

    case board_t::board_M5Tough:
    case board_t::board_M5StackCore2:
      _wakeupPin = GPIO_NUM_39; // touch panel INT;
      _pmic = Power_Class::pmic_t::pmic_axp192;
      break;

    case board_t::board_M5Station:
      m5gfx::pinMode(GPIO_NUM_12, m5gfx::pin_mode_t::output);
      _pmic = Power_Class::pmic_t::pmic_axp192;
      break;

    case board_t::board_M5StickC:
    case board_t::board_M5StickCPlus:
      _rtcIntPin = GPIO_NUM_35;
      _pmic = Power_Class::pmic_t::pmic_axp192;
      break;

    case board_t::board_M5StickCPlus2:
      _wakeupPin = GPIO_NUM_35; // power button;
      m5gfx::pinMode(StickCPlus2_LED_PIN, m5gfx::pin_mode_t::output);
      _batAdcCh = ADC1_GPIO38_CHANNEL;
      _batAdcUnit = 1;
      _batAdcPin = 38;
      _pmic = pmic_t::pmic_adc;
      _adc_ratio = 2.0f;
      break;

    case board_t::board_M5Stack:
      _pmic = pmic_t::pmic_ip5306;
      Ip5306.begin();
      {
        static constexpr std::uint8_t reg_data_array[] =
          ///       ++-------- reserved (00)
          ///       ||+------- boost enable
          ///       |||+------ charge enable
          ///       ||||+----- reserved (0)
          ///       |||||+---- Insert load auto power on function enable
          ///       ||||||+--- BOOST output normally open function  (※ DeepSleepやRTC Timer使用時は1にすること (負荷が軽いと電力供給を停止されてしまうため))
          ///       |||||||+-- Push button shutdown enable
          ///       ||||||||
          { 0x00, 0b00110001 // reg00h SYS_CTL0

          ///       +--------- Off boost control signal selection (1:Long press ; 0:Short press twice)
          ///       |+-------- Switch WLED flashlight control signal selection (1:Short press twice ; 0:Long press)
          ///       ||+------- Short press switch boost
          ///       |||++----- reserved(11)
          ///       |||||+---- Whether to turn on Boost after VIN is pulled out
          ///       ||||||+--- reserved(0)
          ///       |||||||+-- Batlow 3.0V Low Power Shutdown Enable
          ///       ||||||||
          , 0x01, 0b00011101 // reg01h SYS_CTL1

          ///       +++------- reserved(011)
          ///       |||+------ KEY Long press time setting (0:2s ; 1:3s)
          ///       ||||++---- Light load shutdown time setting (00:8s ; 01:32s ; 10:16s ; 11:64s)
          ///       ||||||++-- reserved(00)
          ///       ||||||||
          , 0x02, 0b01101100 // reg02h SYS_CTL2

          ///       ++++++---- reserved(0)
          ///       ||||||++-- Charge full stop setting  4.14/4.26/4.305/4.35
          ///       ||||||||
          , 0x20, 0b00000000 // reg20h

          ///       ++-------- Battery side stop charging current detection
          ///       ||+------- reserved(0)
          ///       |||+++---- Charging undervoltage loop setting (voltage at output VOUT during charging)
          ///       ||||||++-- reserved(01)
          ///       ||||||||
          , 0x21, 0b00001001 // reg21h Charger_CTL1 : 200mA ; 4.55V

          ///       ++++------ reserved(0000)
          ///       ||||++---- Battery voltage setting (00:4.2V ; 01:4.3V ; 10:4.35V ; 11:4.4V)
          ///       ||||||++-- Constant voltage charging voltage boost setting (00:nothing ; 01:14mV ; 10:28mV ; 11:42mV)
          ///       ||||||||
          , 0x22, 0b00000010 // reg22h Charger_CTL2 : setChargeVoltage 4.2V + boost 28mV

          ///       ++-------- reserved(10)
          ///       ||+------- Charging constant current loop selection. (1:CC at VIN side ; 0:CC at BAT side)
          ///       |||+++++-- reserved(01110)
          ///       ||||||||
          , 0x23, 0b10101110 // reg23h Charger_CTL3 : VIN CC

          ///       +++------- reserved(110)
          ///       |||+++++-- Charger (VIN side) current setting. (I:0.05+b0*0.1+b1*0.2+b2*0.4+b3*0.8+b4*1.6A)
          ///       ||||||||
          , 0x24, 0b11000001 // reg24h CHG_DIG_CTL0 : setChargeCurrent 150mA
          };
        Ip5306.writeRegister8Array(reg_data_array, sizeof(reg_data_array));
      }
      break;
    }

    if (identity_settled)
    {
      _pmic = settled_pmic;
    }
    else if (_pmic == Power_Class::pmic_t::pmic_axp192)
    { /// Both probes read the same ID register (0x03 = AXP192, 0x4A = AXP2101),
      /// so a positive answer from either one settles the identity. A single
      /// transient NACK must not leave the default in place while the other
      /// chip already identified itself, so the pair is retried a few times
      /// until one of them answers.
      for (int retry = 0; retry < 3; ++retry)
      {
        if (Axp192.begin()) { _identity_state = identity_state_t::settled; break; }
        if (Axp2101.begin()) { _pmic = Power_Class::pmic_t::pmic_axp2101; _identity_state = identity_state_t::settled; break; }
        m5gfx::delay(1);
      }
      /// Without a positive ID the board default stays provisional: the
      /// charge-state capability set is empty, getChargeState() reports
      /// io_error, and charge setters refuse the unconfirmed register map.
      /// A later explicit begin() probes again; a positive ID makes the
      /// charge-state capability set available.
      /// Control and output capabilities also stay empty while their setters
      /// refuse the unconfirmed register map, so callers do not see unusable paths.
      if (_identity_state != identity_state_t::settled)
      {
        _identity_state = identity_state_t::unconfirmed;
      }
    }

    if (_pmic == Power_Class::pmic_t::pmic_axp192)
    {
      static constexpr std::uint8_t reg_data_array[] =
        { 0x26, 0x6A    // reg26h DCDC1 3350mV (ESP32 VDD)

        ///       +--------- VBUS-IPSOUT channel selection control signal when VBUS is available (0:The N_VBUSEN pin determines whether to open this channel. / 1: The VBUS-IPSOUT path can be selected to be opened regardless of the status of N_VBUSEN)
        ///       |+-------- VBUS VHOLD pressure limit control (0:disable ; 1:enable)
        ///       ||+++----- VHOLD setting (x 100mV + 4.0V ;  000:4.0V ～ 111:4.7V)
        ///       |||||+---- reserved(0)
        ///       ||||||+--- VBUS current limit control enable signal
        ///       |||||||+-- VBUS current limit control opens time limit flow selection (0:500mA ; 1:100mA)
        ///       ||||||||
        , 0x30, 0b00000010 // reg30h VBUS-IPSOUT Pass-Through Management

        ///       ++++------ reserved
        ///       ||||+----- PWRON short press wake-up function enable setting in Sleep mode.
        ///       |||||+++-- VOFF Settings (x 100mV + 2.6V   000:2.6V ～ 111:3.3V)
        ///       ||||||||
        , 0x31, 0b00000100 // reg31h VOFF Shutdown voltage setting ( 3.0V )

        ///       +--------- Shutdown control under mode A Writing 1 to this bit will turn off the output of the AXP192
        ///       |+-------- Battery monitoring function setting (0:off ; 1:on)
        ///       ||++------ CHGLED pin function setting (00:High resistance ; 01:25% 1Hz blinking ; 10:25% 4Hz blinking ; 11:Output low level)
        ///       ||||+----- CHGLED pin control settings (0: Controlled by charging function ; 1: Controlled by register REG 32HBit[5:4])
        ///       |||||+---- reserved(1)
        ///       ||||||++-- AXP192 Shutdown delay time after N_OE changes from low to high Delay time (00: 0.5S ; 01: 1S ; 10: 2S ; 11: 3S)
        ///       ||||||||
        , 0x32, 0b01000010 // reg32h Enable bat detection

        ///       +--------- Charge function enable control bit, including internal and external channels
        ///       |++------- Charging target voltage setting ( 00:4.1V ; 01:4.15V ; 10:4.2V ; 11:4.36V)
        ///       |||+------ Charging end current setting (0:End charging when charging current is less than 10% setting ; 1: End charging when charging current is less than 15% setting)
        ///       ||||++++-- Internal path charging current setting
        ///       ||||||||
        , 0x33, 0b11000000 // reg33h Charge control 1 (Charge 4.2V, 100mA)

        , 0x35, 0xA2    // reg35h Enable RTC BAT charge
        , 0x36, 0x0C    // reg36h 128ms power on, 4s power off
        , 0x40, 0x00    // reg40h IRQ 1, all disable
        , 0x41, 0x00    // reg41h IRQ 2, all disable
        , 0x42, 0x03    // reg42h IRQ 3, power key irq enable
        , 0x43, 0x00    // reg43h IRQ 4, all disable
        , 0x44, 0x00    // reg44h IRQ 5, all disable
        , 0x82, 0xFF    // reg82h ADC all on
        , 0x83, 0x80    // reg83h ADC temp on
        , 0x84, 0x32    // reg84h ADC 25Hz
        , 0x90, 0x07    // reg90h GPIO0(LDOio0) floating
        , 0x91, 0xA0    // reg91h GPIO0(LDOio0) 2.8V
        , 0x98, 0x00    // PWM1 X
        , 0x99, 0xFF    // PWM1 Y1
        , 0x9A, 0xFF    // PWM1 Y1

// 2023/06/12 以下の指定は削除。
//      , 0x12, 0x07    // reg12h enable DCDC1,DCDC3,LDO2  /  disable LDO3,DCDC2,EXTEN
// 理由:Core2本体リセット操作後、起動時にEXTEN disableとなって外部機器への電源供給が一瞬途切れるため。
        };
      Axp192.writeRegister8Array(reg_data_array, sizeof(reg_data_array));


      switch (M5.getBoard())
      {
      case board_t::board_M5StickC:
      case board_t::board_M5StickCPlus:
        Axp192.writeRegister8(0x30, 0b10000000); // reg30h VBUS-IPSOUT Pass-Through Management
        Axp192.setDCDC3(0);
        Axp192.setLDO3(3000); // LCD power
        break;

      case board_t::board_M5StackCore2:
        Axp192.setLDO2(3300); // LCD + SD peripheral power supply
        Axp192.setLDO3(0);    // VIB_MOTOR STOP
        Axp192.setGPIO2(false);   // SPEAKER STOP
        Axp192.writeRegister8(0x9A, 255);  // PWM 255 (LED OFF)
        Axp192.writeRegister8(0x92, 0x02); // GPIO1 PWM
        Axp192.setChargeCurrent(390); // Core2 battery = 390mAh
        break;

      case board_t::board_M5Tough:
        Axp192.setLDO2(3300); // LCD + SD peripheral
        Axp192.setGPIO2(false);   // SPEAKER STOP
        Axp192.setDCDC3(0);
        break;

      case board_t::board_M5Station:
        {
          Axp192.setLDO2(3300);
          static constexpr std::uint8_t reg92h_96h[] =
          { 0x00 // GPIO1 NMOS OpenDrain
          , 0x00 // GPIO2 NMOS OpenDrain
          , 0x00 // GPIO0~2 low
          , 0x05 // GPIO3 NMOS OpenDrain, GPIO4 NMOS OpenDrain
          , 0x00 // GPIO3 low, GPIO4 low
          };
          Axp192.writeRegister(0x92, reg92h_96h, sizeof(reg92h_96h));
          Ina3221[0].begin();
          Ina3221[1].begin();
        }
        break;

      default:
        break;
      }
    }
    else if (_pmic == Power_Class::pmic_t::pmic_axp2101)
    {
      // for Core2 v1.1
      static constexpr std::uint8_t reg_data_array[] =
      { 0x27, 0x00 // PowerKey Hold=1sec / PowerOff=4sec
      , 0x10, 0x30 // PMU common config (internal off-discharge enable)
      , 0x12, 0x00 // BATFET disable
      , 0x68, 0x01 // Battery detection enabled.
      , 0x69, 0x13 // CHGLED setting
      , 0x99, 0x00 // DLDO1 set 0.5v (vibration motor)
      , 0x30, 0x0F // ADC enabled (for voltage measurement)
      // , 0x18, 0x0E
      };
      Axp2101.writeRegister8Array(reg_data_array, sizeof(reg_data_array));
      // A DCDC dip below 85% (inrush on a weak USB supply, or the 5V bus switch-over in
      // setExtOutput) makes the AXP2101 power itself off, and it stays off until the power
      // key; let the ESP32 brown out and restart instead. Over-voltage (bit 5) stays enabled.
      Axp2101.bitOff(0x23, 0x1F);   // DCDC1-5 UVP power-off disable
      // Charge voltage: the power-on value may be reserved; see the CoreS3 setup.
      if (!Axp2101.setChargeVoltage(4200)) { ESP_LOGW("Power", "AXP2101: failed to set the charge voltage."); }
      // No battery thermistor on TS (reads about 2.9V); see the CoreS3 setup.
      Axp2101.bitOn(0x50, 0x10);    // TS pin: external input, does not affect the charger

      // for Core2 v1.1 (AXP2101+INA3221)
      if (Ina3221[0].begin())
      {}
    }


#endif

#if defined (CONFIG_IDF_TARGET_ESP32S3) || defined (CONFIG_IDF_TARGET_ESP32C61) || defined (CONFIG_IDF_TARGET_ESP32C5)
    if (_pmic == pmic_t::pmic_m5pm1)
    {
      M5pm1.begin();
    }
#endif

#endif
    /// The PMIC identity is settled here (on the AXP192 / AXP2101 boards
    /// only once a probe has answered; see the top of this function).
    /// _initialized is raised by M5Unified::begin() once the whole
    /// initialization has completed, not here.
    return (_pmic != pmic_t::pmic_unknown);
  }

#if defined (CONFIG_IDF_TARGET_ESP32S3)

  static constexpr const uint8_t _core_s3_bus_en = 0b00000010; // BUS EN
  static constexpr const uint8_t _core_s3_usb_en = 0b00100000; // USB OTG EN

  // Serialize everyone who touches the AW9523 output ports (setExtOutput / setUsbOutput / speaker
  // control). Dropping BUS_OUT_EN includes a 200 ms wait, so interleaved read-modify-write
  // sequences must be ruled out.
  static SemaphoreHandle_t _core_s3_mutex(void)
  {
#if (configSUPPORT_STATIC_ALLOCATION == 1)
    static StaticSemaphore_t storage;
    static SemaphoreHandle_t mutex = xSemaphoreCreateMutexStatic(&storage);
#else
    static SemaphoreHandle_t mutex = xSemaphoreCreateMutex();
#endif
    return mutex;
  }
  struct _core_s3_lock_t
  {
    SemaphoreHandle_t mutex;
    bool locked;
    _core_s3_lock_t(void) : mutex { _core_s3_mutex() }, locked { mutex != nullptr && xSemaphoreTake(mutex, portMAX_DELAY) == pdTRUE } {}
    ~_core_s3_lock_t(void) { if (locked) { xSemaphoreGive(mutex); } }
  };

  // Before BUS_OUT_EN goes 0 -> 1, precharge BUS_OUT with short pulses of growing on-time.
  // Connecting the empty BUS_OUT at once on a weak USB supply pulls the AXP2101 DCDC under
  // its threshold through the inrush, and the PMIC powers the board off.
  // BUS_OUT has a constant discharge path, so short fixed pulses do not accumulate. Once it
  // passes about 1.7 V it is pulled up from VBUS even with BUS_OUT_EN = 0, and the final
  // enable is a small step. Each on-time is one register write (about 0.3 ms at 100 kHz)
  // plus i * 16 us; M5GFX's board detection runs the same sequence at 100 kHz.
  // After a failed on- or off-pulse write, OFF is rewritten and read back up to three times:
  // confirmed off aborts a failed on-pulse or continues the ramp after a failed off-pulse,
  // still on goes to the final enable, and an unknown state returns false.
  static bool _core_s3_bus_precharge(uint8_t port0_off)
  {
    static constexpr const uint8_t port0_reg = 0x02;
    enum class off_state_t { unknown, off, on };
    auto confirm_off = [&]() {
      uint8_t cur = 0;
      bool read_ok = false;
      for (int retry = 0; retry < 3; ++retry)
      {
        M5.In_I2C.writeRegister8(aw9523_i2c_addr, port0_reg, port0_off, i2c_freq);
        read_ok = M5.In_I2C.readRegister(aw9523_i2c_addr, port0_reg, &cur, 1, i2c_freq);
        if (read_ok && !(cur & _core_s3_bus_en)) { return off_state_t::off; }
      }
      return read_ok ? off_state_t::on : off_state_t::unknown;
    };
    for (int i = 0; i < 8; ++i)
    {
      if (!M5.In_I2C.writeRegister8(aw9523_i2c_addr, port0_reg, port0_off | _core_s3_bus_en, i2c_freq))
      {
        if (confirm_off() == off_state_t::on) { break; }
        return false;
      }
      m5gfx::delayMicroseconds(i * 16);
      if (!M5.In_I2C.writeRegister8(aw9523_i2c_addr, port0_reg, port0_off, i2c_freq))
      {
        const auto state = confirm_off();
        if (state == off_state_t::unknown) { return false; }
        if (state == off_state_t::on) { break; }
      }
      m5gfx::delayMicroseconds(1000);
    }
    return true;
  }

  // @return true = the requested state is on the device (every write acknowledged).
  static bool _core_s3_output_locked(uint8_t mask, bool enable)
  {
    static constexpr const uint8_t port0_reg = 0x02;
    static constexpr const uint8_t port1_reg = 0x03;
    static constexpr const uint8_t port1_bitmask_boost = 0b10000000; // BOOST_EN

    uint8_t orig[2];
    if (!M5.In_I2C.readRegister(aw9523_i2c_addr, port0_reg, orig, sizeof(orig), i2c_freq)) { return false; }

    uint8_t buf[2] = { (uint8_t)(orig[0] | mask), (uint8_t)(orig[1] | port1_bitmask_boost) };

    if (!enable)
    {
      buf[0] = orig[0] & ~mask;
      if (0 == (buf[0] & _core_s3_bus_en))
      {
        buf[1] &= ~port1_bitmask_boost;
      }
      if (orig[0] & mask & _core_s3_bus_en)
      {
        // When clearing BUS_OUT_EN (1 -> 0), drop BOOST_EN first and let BUS_OUT discharge before
        // switching. BUS_OUT_EN=0 turns on the BUS input-side switch, so switching while BUS_OUT is
        // still at 5 V lets USB VBUS keep flowing into BUS_OUT, and 5 V remains even with
        // BUS_OUT_EN=0 afterwards (the TS detection sticks and setExtOutput(true) keeps being
        // cancelled). Discharge takes about 80 ms with no load; wait 200 ms for margin. Even if
        // BOOST_EN already reads 0, when it became 0 is unknown, so never skip the wait.
        auto restore = [&](void)
        {
          // After an I2C failure the device state is uncertain, so re-read the latch and recover
          // from the actual state. If BUS_OUT_EN is still set, restore BOOST_EN to its initial
          // value; if it is clear, settle on BOOST_EN=0. If it cannot be read, write back the
          // initial values (enabling direction, so ordering is not an issue). The recovery write
          // may fail too, so repeat with a bound until the read-back matches.
          for (int retry = 0; ; ++retry)
          {
            uint8_t cur[2];
            if (M5.In_I2C.readRegister(aw9523_i2c_addr, port0_reg, cur, sizeof(cur), i2c_freq))
            {
              uint8_t want = (cur[0] & _core_s3_bus_en) ? ((cur[1] & ~port1_bitmask_boost) | (orig[1] & port1_bitmask_boost))
                                                        : (cur[1] & ~port1_bitmask_boost);
              if (want == cur[1] || retry >= 3) { return; }
              M5.In_I2C.writeRegister8(aw9523_i2c_addr, port1_reg, want, i2c_freq);
            }
            else
            {
              if (retry >= 3) { return; }
              M5.In_I2C.writeRegister(aw9523_i2c_addr, port0_reg, orig, sizeof(orig), i2c_freq);
            }
            m5gfx::delay(1);
          }
        };
        if (!M5.In_I2C.writeRegister8(aw9523_i2c_addr, port1_reg, orig[1] & ~port1_bitmask_boost, i2c_freq)) { restore(); return false; }
        m5gfx::delay(200);
        uint8_t cur[2];
        if (!M5.In_I2C.readRegister(aw9523_i2c_addr, port0_reg, cur, sizeof(cur), i2c_freq)) { restore(); return false; }
        if (cur[1] & port1_bitmask_boost) { return false; } // BOOST_EN was set again: discharge cannot be guaranteed, so leave the output enabled (request not met)
        cur[0] &= ~mask;
        if (!M5.In_I2C.writeRegister(aw9523_i2c_addr, port0_reg, cur, sizeof(cur), i2c_freq)) { restore(); return false; }
        return true;
      }
    }
    // A 2-byte write can fail halfway and apply only one byte, so write one byte at a time and stop
    // if the first fails. Enable in the order BOOST_EN -> output EN and disable in the order output
    // EN -> BOOST_EN, so a partial write never ends up as "output EN=1 with the boost stopped"
    // (output dead but reported as enabled).
    if (enable)
    {
      if (!M5.In_I2C.writeRegister8(aw9523_i2c_addr, port1_reg, buf[1], i2c_freq)) { return false; }
      if ((mask & _core_s3_bus_en) && !(orig[0] & _core_s3_bus_en))
      {
        if (!_core_s3_bus_precharge(orig[0])) { return false; }
        // A precharged BUS_OUT left with BUS_OUT_EN = 0 is pulled up from VBUS, and every later
        // enable is then cancelled by the TS check; read the final write back, bounded retries.
        for (int retry = 0; retry < 3; ++retry)
        {
          uint8_t cur;
          if (M5.In_I2C.writeRegister8(aw9523_i2c_addr, port0_reg, buf[0], i2c_freq)
           && M5.In_I2C.readRegister(aw9523_i2c_addr, port0_reg, &cur, 1, i2c_freq)
           && cur == buf[0]) { return true; }
        }
        return false;
      }
      return M5.In_I2C.writeRegister8(aw9523_i2c_addr, port0_reg, buf[0], i2c_freq);
    }
    if (!M5.In_I2C.writeRegister8(aw9523_i2c_addr, port0_reg, buf[0], i2c_freq)) { return false; }
    return M5.In_I2C.writeRegister8(aw9523_i2c_addr, port1_reg, buf[1], i2c_freq);
//      Axp2101.setReg0x20Bit0(enable);
  }

  static bool _core_s3_output(uint8_t mask, bool enable)
  {
    _core_s3_lock_t lock;
    return lock.locked && _core_s3_output_locked(mask, enable);
  }

  // With no battery, while external 5 V is present on BUS_OUT (seen on TS), enabling would cut our
  // own supply, so cancel. If BUS_OUT_EN is already 1, the 5 V on TS is our own output; skip the
  // check. If a read used for the decision fails, fail safe (do not enable while the state is
  // unknown).
  static bool _core_s3_ext_output_unsafe(AXP2101_Class& axp)
  {
    uint8_t r00;
    if (!axp.readRegister(0x00, &r00, 1)) { return true; }
    if ((r00 & 0x08) || !(r00 & 0x20)) { return false; } // battery present, or no VBUS
    uint8_t p0;
    if (!M5.In_I2C.readRegister(aw9523_i2c_addr, 0x02, &p0, 1, i2c_freq)) { return true; }
    if (p0 & _core_s3_bus_en) { return false; }
    uint8_t ts[2];
    if (!axp.readRegister(0x36, ts, 2)) { return true; }
    std::size_t raw = ((ts[0] & 0x3F) << 8) | ts[1];         // 14bit, 0.5mV/LSB
    // invalid ADC value: nothing measured, fail safe (the 0 V rounding in getTSVoltage is for
    // display only)
    if (raw >= (0x3FFF - 32)) { return true; }
    return raw > 4000;                                        // 2.0V
  }

  // @return true = reached the requested state. false = cancelled / could not take the lock / superseded by a
  //   later request / write failed. Only a cancel is reported through cancelled, because the caller warns about it.
  static bool _core_s3_set_ext_output(AXP2101_Class& axp, bool enable, bool* cancelled)
  {
    // Decide and switch inside the same critical section (an off from another task in between would
    // enable on a stale decision). The TS ADC value lags the real voltage by up to about 0.7 s.
    // Right after an off (ours or a concurrent task's) a stale 5 V may be read, so when judged
    // unsafe, release the lock, wait 20 ms, re-read and decide again (up to 1 s). An external
    // supply stays high and ends in a cancel. Other AW9523 operations are not blocked during the
    // wait. If a later request is handled while waiting, the older one is dropped (last request
    // wins).
    static uint32_t generation = 0;
    uint32_t my_generation = 0;
    uint32_t t0 = 0;
    *cancelled = false;
    for (bool first = true; ; first = false)
    {
      {
        _core_s3_lock_t lock;
        if (!lock.locked) { return false; }
        // the wait starts after the lock is taken (mutex wait excluded)
        if (first) { my_generation = ++generation; t0 = m5gfx::millis(); }
        else if (my_generation != generation) { return false; }
        if (!enable || !_core_s3_ext_output_unsafe(axp))
        {
          return _core_s3_output_locked(_core_s3_bus_en, enable);
        }
      }
      if ((m5gfx::millis() - t0) >= 1000) { *cancelled = true; return false; }
      m5gfx::delay(20);
    }
  }

  void Power_Class::_core_s3_aw9523_bit(uint8_t reg, uint8_t mask, bool on)
  {
    _core_s3_lock_t lock;
    if (!lock.locked) { return; }
    if (on) { M5.In_I2C.bitOn(aw9523_i2c_addr, reg, mask, i2c_freq); }
    else    { M5.In_I2C.bitOff(aw9523_i2c_addr, reg, mask, i2c_freq); }
  }

#endif

  // Accumulates the per-port results of a masked request: false until a port
  // was selected, then the AND of every selected port.
  struct _port_result_t
  {
    bool any = false;
    bool ok = true;
    void add(bool r) { any = true; ok &= r; }
    operator bool(void) const { return any && ok; }
  };

#if defined (CONFIG_IDF_TARGET_ESP32P4)
  // StampP4X Hub: Grove channel -> M5IOE1 pin index (0 = gpio1/PIN_1 .. 13 = gpio14/PIN_14).
  // 0xFF marks the two channels the PM1 drives instead (12 = CHG_EN_PP, 15 = GPIO2).
  // Net names, matching the silkscreen:
  //   ch0 IOEG6  ch1 IOEG7  ch2 IOEG14 ch3 IOEG1  ch4 IOEG5  ch5 IOEG10
  //   ch6 IOEG12 ch7 IOEG11 ch8 IOEG4  ch9 IOEG13 ch10 IOEG9 ch11 IOEG2
  //   ch12 PMP2  ch13 IOEG3 ch14 IOEG8 ch15 PMG2
  // i.e. index = IOEG number - 1, so ch0 is index 5 (M5IOE1_PIN_6 = IOEG6).
  static constexpr std::uint8_t stampp4xhub_grove_ioe_pin[16] =
  { 5, 6, 13, 0, 4, 9, 11, 10, 3, 12, 8, 1, 0xFF, 2, 7, 0xFF };
#endif

  bool Power_Class::setGroveOutput(std::uint8_t channel, bool enable)
  {
#if defined (CONFIG_IDF_TARGET_ESP32P4)
    if (M5.getBoard() != board_t::board_M5StamP4XHub || channel >= 16) { return false; }

    const std::uint8_t pin = stampp4xhub_grove_ioe_pin[channel];
    if (pin != 0xFF)
    {
      // The switch enables are active high and have no pull-down, so the
      // direction and the latch are set before leaving high impedance.
      auto& ioe1 = M5.getIOExpander(0);
      bool ok = ioe1.setHighImpedance(pin, false);
      ok = ioe1.setDirection(pin, true) && ok;
      return ioe1.digitalWrite(pin, enable) && ok;
    }

    if (channel == 12)
    { /// Grove12 shares the PM1 charge-enable pin (CHG_EN_PP).
      return M5pm1.setBatteryCharge(enable);
    }
    /// Grove15 is switched by PM1 GPIO2. The PM1 boots with every GPIO in
    /// open-drain mode (GPIO_DRV = 0x1F) and the MT9700 enable has no pull-up,
    /// so the pin must be push-pull or it can never drive the switch high.
    bool ok = M5pm1.setGPIOFunction(M5PM1_Class::gpio2, M5PM1_Class::gpio);
    ok = M5pm1.setGPIODrive(M5PM1_Class::gpio2, M5PM1_Class::push_pull) && ok;
    ok = M5pm1.setGPIOMode(M5PM1_Class::gpio2, M5PM1_Class::output) && ok;
    return M5pm1.setGPIOOutput(M5PM1_Class::gpio2, enable) && ok;
#else
    (void)channel; (void)enable;
    return false;
#endif
  }

  bool Power_Class::getGroveOutput(std::uint8_t channel)
  {
#if defined (CONFIG_IDF_TARGET_ESP32P4)
    if (M5.getBoard() != board_t::board_M5StamP4XHub || channel >= 16) { return false; }

    const std::uint8_t pin = stampp4xhub_grove_ioe_pin[channel];
    if (pin != 0xFF) { return M5.getIOExpander(0).getWriteValue(pin); }

    bool high = false;
    if (channel == 12) { return M5pm1.getBatteryCharge(&high) && high; }
    return M5pm1.getGPIOOutputLatch(M5PM1_Class::gpio2, &high) && high;
#else
    (void)channel;
    return false;
#endif
  }

  bool Power_Class::setExtOutput(bool enable, ext_port_mask_t port_mask)
  {
    // Contract: true only when every selected port reached the requested state.
    // Ports are attempted in turn without stopping at the first failure (best effort),
    // so false says "at least one did not take effect", not which one.
    // A mask that selects none of this model's ports is false (nothing was done).
    bool result = false;
#if defined (M5UNIFIED_PC_BUILD)
    (void)enable;
    (void)port_mask;
#else
    if (_identity_state == identity_state_t::unconfirmed) { return false; }   // see begin(): the PMIC never answered its ID probe
    if (!(_power_output_caps(_pmic, M5.getBoard()) & cap_set_ext_output)) { return false; }
    if (port_mask == ext_port_mask_t::ext_none) { return false; }   // nothing selected
    switch (M5.getBoard())
    {
#if defined (CONFIG_IDF_TARGET_ESP32P4)
    case board_t::board_M5CoreP4X:
      {
        auto& ioe1 = M5.getIOExpander(0);
        _port_result_t r;
        if (port_mask & ext_port_mask_t::ext_PA)
        {
          r.add(ioe1.setHighImpedance(M5IOE1_Class::gpio5, false));
          r.add(ioe1.setDirection(M5IOE1_Class::gpio5, true));
          r.add(ioe1.digitalWrite(M5IOE1_Class::gpio5, enable));
        }
        if (port_mask & ext_port_mask_t::ext_USB)
        {
          r.add(ioe1.setHighImpedance(M5IOE1_Class::gpio2, false));
          r.add(ioe1.setDirection(M5IOE1_Class::gpio2, true));
          r.add(ioe1.digitalWrite(M5IOE1_Class::gpio2, enable));
        }
        result = r;
      }
      break;

    case board_t::board_M5StamP4XHub:
      {
        _port_result_t r;
        /// Grove13 is the I2C port (the Port A of this board) and Grove14 the
        /// USB port. ext_MAIN, and the library's default mask, mean the whole
        /// 16-channel array, so a plain setExtOutput() still switches all of it.
        const bool all = (port_mask == (ext_port_mask_t)0xFF)
                      || (port_mask & ext_port_mask_t::ext_MAIN);
        if (all)
        {
          for (std::uint8_t channel = 0; channel < 16; ++channel)
          {
            r.add(setGroveOutput(channel, enable));
          }
        }
        else
        {
          if (port_mask & ext_port_mask_t::ext_PA) { r.add(setGroveOutput(13, enable)); }
          if (port_mask & ext_port_mask_t::ext_USB) { r.add(setGroveOutput(14, enable)); }
        }
        result = r;
      }
      break;

    case board_t::board_M5Tab5:
    case board_t::board_M5Tab5X:
      {
        _port_result_t r;
        if (port_mask & ext_port_mask_t::ext_PA)
        {
          auto& ioe = M5.getIOExpander(0);
          r.add(ioe.setPullMode(2, enable ? IOExpander_Base::pull_up : IOExpander_Base::pull_down));
          r.add(ioe.digitalWrite(2, enable));
        }
        if (M5.getBoard() == board_t::board_M5Tab5X
         && (port_mask & ext_port_mask_t::ext_EXT))
        {
          auto& ioe = M5.getIOExpander(0);
          r.add(ioe.setHighImpedance(3, false));
          r.add(ioe.setDirection(3, true));
          r.add(ioe.digitalWrite(3, enable));
        }
        if (port_mask & ext_port_mask_t::ext_USB)
        {
          auto& ioe = M5.getIOExpander(1);
          r.add(ioe.setPullMode(3, enable ? IOExpander_Base::pull_up : IOExpander_Base::pull_down));
          r.add(ioe.digitalWrite(3, enable));
        }
        result = r;
      }
      break;

#elif defined (CONFIG_IDF_TARGET_ESP32C6)
    case board_t::board_ArduinoNessoN1:
      result = M5.getIOExpander(1).digitalWrite(2, enable); // 2 = EXT_PWR_EN
      break;

#elif defined (CONFIG_IDF_TARGET_ESP32C5)
    case board_t::board_M5ToughC5:
      result = M5pm1.setExtOutput(enable);
      break;

#elif defined (CONFIG_IDF_TARGET_ESP32C61)
    case board_t::board_M5CoreMatrix:
      { /// IOE1 G5 gates the Grove port power (both the 3.3V rail and the 5V boost)
        auto& ioe1 = M5.getIOExpander(0);
        result = ioe1.setHighImpedance(M5IOE1_Class::gpio5, false);
        result &= ioe1.setDirection(M5IOE1_Class::gpio5, true);
        result &= ioe1.digitalWrite(M5IOE1_Class::gpio5, enable);
      }
      break;

#elif defined (CONFIG_IDF_TARGET_ESP32H2)

#elif defined (CONFIG_IDF_TARGET_ESP32S3)
    case board_t::board_M5StackCoreS3:
    case board_t::board_M5StackCoreS3SE:
    case board_t::board_M5StackChan:
      {
        bool cancelled;
        result = _core_s3_set_ext_output(Axp2101, enable, &cancelled);
        if (cancelled)
        {
          ESP_LOGW("Power","setExtPower(true) is canceled.");
        }
      }
      break;

    case board_t::board_M5StickS3:
    case board_t::board_M5StopWatch:
    case board_t::board_M5PaperColor:
      result = M5pm1.setExtOutput(enable);
      break;

    case board_t::board_M5ChainCaptain:
    {
      _port_result_t r;
      if (port_mask & ext_port_mask_t::ext_PA)
      {
        r.add(M5pm1.setGPIOOutput(M5PM1_Class::gpio0, enable));
      }
      if (port_mask & (ext_port_mask_t::ext_PB1 | ext_port_mask_t::ext_PB2))
      {
        r.add(M5pm1.setGPIOOutput(M5PM1_Class::gpio3, enable));
      }
      if (r.any)
      { /// the boost follows the latched port states, so it is only touched when a port was selected.
        /// If a latch cannot be read the boost is left as it is (false): switching it on a guess
        /// could cut a port that is still enabled.
        bool pa, pb;
        if (M5pm1.getGPIOOutputLatch(M5PM1_Class::gpio0, &pa) && M5pm1.getGPIOOutputLatch(M5PM1_Class::gpio3, &pb))
        {
          r.add(M5.getIOExpander(0).digitalWrite(M5IOE1_Class::gpio4, pa || pb));
        }
        else { r.add(false); }
      }
      result = r;
      break;
    }
    case board_t::board_M5PaperColorMax:
      result = M5pm1.setGPIOOutput(M5PM1_Class::gpio3, enable);
      break;

    case board_t::board_M5StampS3Bat:
      // Use G1 Control 5V output
      result = M5pm1.setGPIOOutput(M5PM1_Class::gpio1, enable);
      break;

    case board_t::board_M5Roller72:
      if (!(port_mask & ext_port_mask_t::ext_PA)) { break; }
      /// The Grove 5V switch (G21) is supplied from VSYS_5V (G47).
      if (enable)
      {
        m5gfx::gpio_hi(GPIO_NUM_47);
        m5gfx::gpio_hi(GPIO_NUM_21);
      }
      else
      {
        m5gfx::gpio_lo(GPIO_NUM_21);
      }
      result = true;
      break;

    case board_t::board_M5PowerHub:
      {
        _port_result_t r;
        if (port_mask & ext_port_mask_t::ext_USB)
        {
          r.add(M5.In_I2C.writeRegister8(powerhub_i2c_addr, 0x01, enable, i2c_freq));
        }
        if (port_mask & ext_port_mask_t::ext_PA)
        {
          r.add(M5.In_I2C.writeRegister8(powerhub_i2c_addr, 0x02, enable, i2c_freq));
        }
        if (port_mask & ext_port_mask_t::ext_PC1)
        {
          r.add(M5.In_I2C.writeRegister8(powerhub_i2c_addr, 0x03, enable, i2c_freq));
        }
        if (port_mask & ext_port_mask_t::ext_PWR485 || port_mask & ext_port_mask_t::ext_PWRCAN) {
          r.add(M5.In_I2C.writeRegister8(powerhub_i2c_addr, 0x04, enable, i2c_freq));
        }
        result = r;
      }
      break;
#elif !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32)
    case board_t::board_M5Paper:
      if (enable) { m5gfx::gpio_hi(M5Paper_EXT5V_ENABLE_PIN); }
      else        { m5gfx::gpio_lo(M5Paper_EXT5V_ENABLE_PIN); }
      result = true;
      break;

    case board_t::board_M5StackCore2:
    case board_t::board_M5Tough:
      {
        // The protection check reads the PMIC; a failed read is treated as
        // "cannot tell" and the enable request is refused without writing
        // (a folded-to-zero reading would pass the check on the unsafe side).
        bool cancel = false;
        bool ok = true;
        if (_pmic == pmic_axp2101) {
          if (enable) {
            // Without an INA3221 the current-direction check is omitted.
            // A detected device must remain readable.
            // The battery level is read only once a negative current is seen.
            if (Ina3221[0].isEnabled()) {
              int32_t sh0 = 0, sh1 = 0;
              if (!Ina3221[0].getShuntMilliVoltage(0, &sh0) || !Ina3221[0].getShuntMilliVoltage(1, &sh1)) {
                ESP_LOGW("Power", "setExtOutput(true): protection reading failed, refused.");
                break;
              }
              if (sh0 < 0 || sh1 < 0) {
                int8_t level = Axp2101.getBatteryLevel();
                if (level < 0) {
                  ESP_LOGW("Power", "setExtOutput(true): protection reading failed, refused.");
                  break;
                }
                cancel = (8 >= level);
              }
            }
          }
          if (!cancel) {
            if (enable) {
              result = Axp2101.setBLDO2(3300);
              break;
            }
            // Core2 v1.1: BLDO2 drives both the boost enable and the /EN of the
            // switch that ties USB VBUS to the 5V bus. While BLDO2 falls the switch
            // closes before the boost stops, and the boost output feeds back into
            // VBUS -> PMIC -> boost. With no battery this sags VSYS for about 1 ms; whether
            // the ESP32 browns out depends on the USB supply's headroom, and no input-limit,
            // load or BLDO2-timing change avoided it. On USB the bus stays powered from VBUS
            // afterwards. Reapply the DCDC under-voltage power-off disable before switching,
            // in case begin() could not write REG23, so the PMIC does not latch off; leave
            // BLDO2 untouched if that write fails.
            if (!Axp2101.bitOff(0x23, 0x1F)) { break; }
            result = Axp2101.setBLDO2(0);
            break;
          }
        } else {
          // If ACIN is false and VBUS current is detected and the battery is low, power supply from Core to the outside is inhibited.
          // This is because supplying power externally consumes battery power when there is no power supply from ACIN and power is supplied from VBUS.
          // ※ If receiving power from M-Bus, PortA, etc., there is no need to setExtPower to true.
          if (enable) {
            uint8_t r00, vbus[2]; int8_t level;
            if (!Axp192.readRegister(0x00, &r00, 1) || !Axp192.readRegister(0x5C, vbus, 2) || !Axp192.getBatteryLevel(&level)) {
              ESP_LOGW("Power", "setExtOutput(true): protection reading failed, refused.");
              break;
            }
            cancel = !(r00 & 0x80) && (((vbus[0] << 4) | vbus[1]) > 0) && (8 >= level);
          }
          // GPIO0 : enable=LDO / disable=float. On failure EXTEN below is still written (best effort).
          if (!cancel) { ok = Axp192.writeRegister8(0x90, enable ? 0x02 : 0x07); }
        }
        if (cancel)
        {
          ESP_LOGW("Power","setExtPower(true) is canceled.");
          break;
        }
        result = Axp192.setEXTEN(enable) && ok;
      }
      break;

    case board_t::board_M5StickC:
    case board_t::board_M5StickCPlus:
      result = Axp192.setEXTEN(enable);
      break;

    case board_t::board_M5Station:
      {
        _port_result_t r;
        for (int i = 0; i < 5; ++i)
        {
          if (port_mask & (1 << i)) { r.add(Axp192.setGPIO(i, enable)); }
        }
        if (port_mask & ext_port_mask_t::ext_USB)
        {
          if (enable) { m5gfx::gpio_hi(GPIO_NUM_12); } // GPIO12 = M5Station USB power control
          else        { m5gfx::gpio_lo(GPIO_NUM_12); }
          r.add(true);
        }
        if (port_mask & ext_port_mask_t::ext_MAIN)
        {
          r.add(Axp192.setEXTEN(enable));
        }
        result = r;
      }
      break;
#endif

    default:
      break;
    }
#endif
    return result;
  }

  bool Power_Class::getExtOutput(void)
  {
    switch (M5.getBoard())
    {
#if defined (M5UNIFIED_PC_BUILD)
#elif defined (CONFIG_IDF_TARGET_ESP32P4)
    case board_t::board_M5CoreP4X:
      return M5.getIOExpander(0).getWriteValue(M5IOE1_Class::gpio5);

    case board_t::board_M5Tab5:
      return M5.getIOExpander(0).getWriteValue(2);
    case board_t::board_M5Tab5X:
      return M5.getIOExpander(0).getWriteValue(3);

    case board_t::board_M5StamP4XHub:
      { /// true when any Grove channel is switched on.
        for (std::uint8_t channel = 0; channel < 16; ++channel)
        {
          if (getGroveOutput(channel)) { return true; }
        }
        return false;
      }

#elif defined (CONFIG_IDF_TARGET_ESP32C6)
    case board_t::board_ArduinoNessoN1:
      return M5.getIOExpander(1).getWriteValue(2); // E1-> 2 = EXT_PWR_EN

#elif defined (CONFIG_IDF_TARGET_ESP32H2)

#elif defined (CONFIG_IDF_TARGET_ESP32S3)
    case board_t::board_M5StackCoreS3:
    case board_t::board_M5StackCoreS3SE:
    case board_t::board_M5StackChan:
      {
        static constexpr const uint32_t port0_bitmask = 0b00000010; // BUS EN
        static constexpr const uint8_t port0_reg = 0x02;
        return M5.In_I2C.readRegister8(aw9523_i2c_addr, port0_reg, i2c_freq) & port0_bitmask;
      }
      break;

    case board_t::board_M5Roller72:
      return roller72_out_latch(GPIO_NUM_21);

    case board_t::board_M5PowerHub:
      uint8_t buf[4];
      if (M5.In_I2C.readRegister(powerhub_i2c_addr, 0x01, buf, sizeof(buf), i2c_freq))
      {
        return (*(uint32_t*)buf != 0);
      }
      return false;
      break;

    case board_t::board_M5StickS3:
    case board_t::board_M5StopWatch:
    case board_t::board_M5PaperColor:
      return M5pm1.getExtOutput();
      break;

    case board_t::board_M5ChainCaptain:
      return M5.getIOExpander(0).getWriteValue(M5IOE1_Class::gpio4)
          && (M5pm1.getGPIOOutputLatch(M5PM1_Class::gpio0)
           || M5pm1.getGPIOOutputLatch(M5PM1_Class::gpio3));
      break;

    case board_t::board_M5PaperColorMax:
      return M5pm1.getGPIOOutputLatch(M5PM1_Class::gpio3);

    case board_t::board_M5StampS3Bat:
      return M5pm1.getGPIOOutputLatch(M5PM1_Class::gpio1);
      break;
#elif defined (CONFIG_IDF_TARGET_ESP32C5)
    case board_t::board_M5ToughC5:
      return M5pm1.getExtOutput();
      break;

#elif defined (CONFIG_IDF_TARGET_ESP32C61)
    case board_t::board_M5CoreMatrix:
      return M5.getIOExpander(0).getWriteValue(M5IOE1_Class::gpio5);
      break;

#elif !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32)
    case board_t::board_M5Paper:
      return m5gfx::gpio_in(M5Paper_EXT5V_ENABLE_PIN);
      break;

    case board_t::board_M5StackCore2:
      if (_pmic == pmic_axp2101) {
        return Axp2101.getBLDO2Enabled();
      }
      NON_BREAK;

    case board_t::board_M5Tough:
    case board_t::board_M5StickC:
    case board_t::board_M5StickCPlus:
    case board_t::board_M5Station:
      return Axp192.getEXTEN();
      break;
#endif

    default:
      break;
    }
    return false;
  }

  bool Power_Class::setUsbOutput(bool enable)
  {
    (void)enable;
    if (_identity_state == identity_state_t::unconfirmed) { return false; }   // see begin(): the PMIC never answered its ID probe
    if (!(_power_output_caps(_pmic, M5.getBoard()) & cap_set_usb_output)) { return false; }
    switch (M5.getBoard())
    {
#if defined (CONFIG_IDF_TARGET_ESP32P4)
    case board_t::board_M5CoreP4X:
      return M5.getIOExpander(0).digitalWrite(M5IOE1_Class::gpio2, enable);

    case board_t::board_M5StamP4XHub:
      {
        // USB-A 5V is switched by PM1 GPIO1 (active-high). Push-pull is
        // required: the PM1 boots with open-drain outputs and the switch
        // enable has no pull-up.
        bool ok = M5pm1.setGPIOFunction(M5PM1_Class::gpio1, M5PM1_Class::gpio);
        ok = M5pm1.setGPIODrive(M5PM1_Class::gpio1, M5PM1_Class::push_pull) && ok;
        ok = M5pm1.setGPIOMode(M5PM1_Class::gpio1, M5PM1_Class::output) && ok;
        return M5pm1.setGPIOOutput(M5PM1_Class::gpio1, enable) && ok;
      }
#endif

#if defined (CONFIG_IDF_TARGET_ESP32S3)
    case board_t::board_M5StackCoreS3:
    case board_t::board_M5StackCoreS3SE:
    case board_t::board_M5StackChan:
      return _core_s3_output(_core_s3_usb_en, enable);

#endif
    default:
      return false;
    }
  }

  bool Power_Class::getUsbOutput(void)
  {
    switch (M5.getBoard())
    {
#if defined (CONFIG_IDF_TARGET_ESP32P4)
    case board_t::board_M5CoreP4X:
      return M5.getIOExpander(0).getWriteValue(M5IOE1_Class::gpio2);

    case board_t::board_M5StamP4XHub:
      {
        bool high = false;
        return M5pm1.getGPIOOutputLatch(M5PM1_Class::gpio1, &high) && high;
      }
#endif

#if defined (CONFIG_IDF_TARGET_ESP32S3)
    case board_t::board_M5StackCoreS3:
    case board_t::board_M5StackCoreS3SE:
    case board_t::board_M5StackChan:
      {
        static constexpr const uint8_t reg = 0x02;
        return M5.In_I2C.readRegister8(aw9523_i2c_addr, reg, i2c_freq) & _core_s3_usb_en;
      }
      break;
#endif

    default:
      break;
    }
    return false;
  }

  void Power_Class::setLed(uint8_t brightness)
  {
#if defined (M5UNIFIED_PC_BUILD)
    (void)brightness;
#elif defined (CONFIG_IDF_TARGET_ESP32C6)
    static std::unique_ptr<m5gfx::Light_PWM> led;

    switch (M5.getBoard())
    {
    case board_t::board_M5NanoC6:
      if (led.get() == nullptr)
      {
        led.reset(new m5gfx::Light_PWM());
        auto cfg = led->config();
        cfg.invert = false;
        cfg.pwm_channel = 7;
        cfg.pin_bl = M5NanoC6_LED_PIN;
        led->config(cfg);
        led->init(brightness);
      }
      led->setBrightness(brightness);
      break;
    case board_t::board_ArduinoNessoN1:
      {
        // Cannot set brightness; only off and on
        bool level = (brightness == 0) ? true : false;
        M5.getIOExpander(1).digitalWrite(7, level);  // E1-> 7 = LED
      }
      break;
    default:
      break;
    }

#elif defined (CONFIG_IDF_TARGET_ESP32S3)
    static std::unique_ptr<m5gfx::Light_PWM> led;

    switch (M5.getBoard())
    {
    case board_t::board_M5PaperColorMax:
      M5pm1.setLedEnLevel(brightness != 0);
      break;
    case board_t::board_M5PaperS3:
      if (led.get() == nullptr)
      {
        led.reset(new m5gfx::Light_PWM());
        auto cfg = led->config();
        cfg.invert = false;
        cfg.pwm_channel = 7;

        /// M5PaperS3 : LED = GPIO0
        switch (M5.getBoard()) {
        case board_t::board_M5PaperS3:
          cfg.pin_bl = GPIO_NUM_0;
          break;

        default:
          break;
        }
        led->config(cfg);
        led->init(brightness);
      }
      led->setBrightness(brightness);
      break;
    default: break;
    }

#elif !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32)
    static std::unique_ptr<m5gfx::Light_PWM> led;

    switch (M5.getBoard())
    {
    case board_t::board_M5StackCore2:
      switch (_pmic)
      {
      case pmic_t::pmic_axp192:
        Axp192.writeRegister8(0x9A, 255-brightness);
        break;

      case pmic_t::pmic_axp2101:
        {
          // Cannot set brightness; only off and on
          uint8_t val = (brightness == 0) ? 0x05 : 0x35;
          Axp2101.writeRegister8(0x69, val);
        }
        break;

      default:
        break;
      }
      break;

    case board_t::board_M5StackCoreInk:
    case board_t::board_M5StickC:
    case board_t::board_M5StickCPlus:
    case board_t::board_M5StickCPlus2:
    case board_t::board_M5TimerCam:
      {
        if (led.get() == nullptr)
        {
          led.reset(new m5gfx::Light_PWM());
          auto cfg = led->config();
          cfg.invert = false;
          cfg.pwm_channel = 7;

          /// M5StickC,CPlus /CoreInk : LED = GPIO10 / TimerCam:LED = GPIO2
          switch (M5.getBoard()) {
          case board_t::board_M5StickCPlus2:
            cfg.pin_bl = StickCPlus2_LED_PIN;
            cfg.pwm_channel = 6; // ch6を選択 (ch7はLCDのバックライトに使用しているため)
            cfg.freq = 256;      // ※バックライトと同じ周波数を指定する(ch6とch7はタイマ周期が共通のため)
            break;

          case board_t::board_M5TimerCam:
            cfg.pin_bl = TimerCam_LED_PIN;
            break;

          default:
            cfg.invert = true;
            cfg.pin_bl = GPIO_NUM_10;
            break;
          }
          led->config(cfg);
          led->init(brightness);
        }
        led->setBrightness(brightness);
      }
      break;

    default:
      break;
    }
#endif
  }

#if defined (CONFIG_IDF_TARGET_ESP32S3)
  bool Power_Class::_roller72DeepSleep(std::uint64_t timer_us, bool timer_keep, bool keys_wake)
  {
#if defined (M5UNIFIED_PC_BUILD)
    (void)timer_us;
    (void)timer_keep;
    (void)keys_wake;
    return false;
#else
    roller72_ina226_state_t ina_bat  = { 0x40, false, 0, false };
    roller72_ina226_state_t ina_motor = { 0x41, false, 0, false };
    roller72_bmi270_state_t bmi = {};
    bool ext0_armed = false;
    auto cancel = [&](const char* msg) -> bool {
      if (ext0_armed) { esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_EXT0); }
      roller72_bmi270_restore(bmi);
      roller72_ina226_restore(ina_motor);
      roller72_ina226_restore(ina_bat);
      M5_LOGE("Roller72 deepSleep: %s not sleeping.", msg);
      M5.Display.wakeup();
      return false;
    };

    const gpio_num_t wake_pin = (gpio_num_t)_wakeupPin;
    if (keys_wake)
    {
      if (_wakeupPin >= GPIO_NUM_MAX || !rtc_gpio_is_valid_gpio(wake_pin))
      {
        M5_LOGE("Roller72 deepSleep: GPIO%d cannot be used as a wakeup source. not sleeping.", (int)_wakeupPin);
        M5.Display.wakeup();
        return false;
      }
      // Avoid an immediate wake caused by the key that triggered the sleep.
      if (!roller72_wait_key_released(wake_pin, 1500))
      {
        M5_LOGE("Roller72 deepSleep: wakeup key GPIO%d is still pressed. not sleeping.", (int)wake_pin);
        M5.Display.wakeup();
        return false;
      }
    }

    // Put both INA226 monitors into power-down mode, then the BMI270 into its
    // lowest powered state. A failed power-down only costs some sleep current,
    // so it is logged and sleep proceeds; cancelling here could strand the
    // board awake over a transient I2C error.
    if (!roller72_ina226_power_down(&ina_bat))
    {
      M5_LOGW("Roller72 deepSleep: INA226 0x40 power-down failed. sleeping anyway.");
    }
    if (!roller72_ina226_power_down(&ina_motor))
    {
      M5_LOGW("Roller72 deepSleep: INA226 0x41 power-down failed. sleeping anyway.");
    }
    if (!roller72_bmi270_power_down(&bmi))
    {
      M5_LOGW("Roller72 deepSleep: BMI270 low-power preparation failed. sleeping anyway.");
    }

    // Finish all cancellable operations before disconnecting display or bus
    // pins. Rollback can still use the peripherals until this point.
    if (keys_wake)
    {
      if (!m5gfx::gpio_in(wake_pin) || esp_sleep_enable_ext0_wakeup(wake_pin, 0) != ESP_OK)
      {
        return cancel("BtnB is pressed or could not be armed.");
      }
      ext0_armed = true;
    }
    if (!timer_keep)
    {
      auto err = timer_us ? esp_sleep_enable_timer_wakeup(timer_us)
                          : esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_TIMER);
      if (err != ESP_OK && (timer_us || err != ESP_ERR_INVALID_STATE))
      {
        return cancel("ESP timer setup failed.");
      }
    }

    // The application must stop the motor control task before sleeping.
    // IDF isolates unheld digital pads even with global deep-sleep hold enabled.
    // Keep VSYS_5V and the charger held on only while charging is enabled
    // and actually in progress; otherwise cut them so the battery does not
    // feed the 5V rail for the whole sleep.
    const bool charge = roller72_out_latch(GPIO_NUM_17) && (getChargeState() == charge_state_t::charging);
    constexpr size_t count = sizeof(roller72_sleep_pins) / sizeof(roller72_sleep_pins[0]);
    m5gfx::gpio::pin_backup_t backup[count];
    for (size_t i = 0; i < count; ++i)
    {
      const auto pin = roller72_sleep_pins[i];
      backup[i].setPin(pin);
      backup[i].backup();
      if (roller72_sleep_output(pin, charge) && gpio_hold_en(pin) == ESP_OK) { continue; }

      // A partial hold must not strand the display or re-enable motor power.
      if (pin != GPIO_NUM_33) { backup[i].restore(); }
      while (i)
      {
        const auto held = roller72_sleep_pins[--i];
        if (held != GPIO_NUM_33) { backup[i].restore(); }
        gpio_hold_dis(held);
      }
      if (!timer_keep && timer_us) { _disableEspTimerWakeup(); }
      if (pin == GPIO_NUM_45)
      {
        m5gfx::delay(10);
        if (auto panel = M5.Display.getPanel()) { panel->init(true); }
      }
      return cancel("GPIO hold failed.");
    }
    // Avoid backfeeding the unpowered LCD and Grove unit. Leave native USB,
    // the wake pin and the internal I2C bus under their drivers' control.
    gpio_config_t released = {};
    released.pin_bit_mask = (1ULL << 38) | (1ULL << 39) | (1ULL << 40)
                          | (1ULL << 41) | (1ULL << 42);
    released.mode = GPIO_MODE_DISABLE;
    gpio_config(&released);
    released.pin_bit_mask = (1ULL << 14) | (1ULL << 15);
    released.mode = GPIO_MODE_INPUT;
    released.pull_down_en = GPIO_PULLDOWN_ENABLE;
    gpio_config(&released);
    roller72_sleep_state = roller72_sleep_tag | (charge ? 1u : 0u);
    roller72_sleep_state_inv = ~roller72_sleep_state;
    gpio_deep_sleep_hold_en();
    esp_deep_sleep_start();
    return true;
#endif
  }
#endif

  bool Power_Class::_powerOff(bool withTimer)
  {
#if defined(M5UNIFIED_PC_BUILD)
    (void)withTimer;
#else
#if defined (CONFIG_IDF_TARGET_ESP32S3)
    if (M5.getBoard() == board_t::board_M5Roller72)
    {
      // Roller72 has no PMIC or power-hold pin: powerOff() is a deep sleep woken
      // by the G5 key, keeping any TIMER wakeup the caller armed.
      return _roller72DeepSleep(0, true, true);
    }
#endif
#if defined (CONFIG_IDF_TARGET_ESP32C61)
    // Both powerOff() and timerSleep() reach this path on CoreMatrix.
    Buzzer_Class::SleepGuard buzzer_sleep(M5.Buzzer);
#endif
    bool use_deepsleep = true;
    bool gpio_wake_armed = false;  // GPIO wake armed by this call; released when the sleep is cancelled
    gpio_num_t rtc_pin = (gpio_num_t)_rtcIntPin;
    auto cancel_sleep = [&](const char* msg) -> bool {
      M5_LOGE("_powerOff: %s not sleeping.", msg);
      if (gpio_wake_armed)
      { // Only the pin armed here is released; the GPIO wake source itself may
        // carry other pins owned by the application.
        gpio_wakeup_disable(rtc_pin);
      }
      M5.Display.wakeup();
      return false;
    };
    if (withTimer && _rtcIntPin < GPIO_NUM_MAX)
    {
      gpio_num_t pin = rtc_pin;
#if SOC_PM_SUPPORT_EXT_WAKEUP
      if (ESP_OK != esp_sleep_enable_ext0_wakeup( pin, false))
#endif
      {
        esp_err_t gpio_err = gpio_wakeup_enable(pin, gpio_int_type_t::GPIO_INTR_LOW_LEVEL);
        esp_err_t wake_err = gpio_err == ESP_OK ? esp_sleep_enable_gpio_wakeup() : ESP_FAIL;
        if (gpio_err == ESP_OK && wake_err != ESP_OK)
        {
          gpio_wakeup_disable(pin);  // best effort rollback
        }
        if (gpio_err != ESP_OK || wake_err != ESP_OK)
        {
          return cancel_sleep("the RTC GPIO cannot be used as a wakeup source.");
        }
        gpio_wake_armed = true;
        use_deepsleep = false;
      }
    }
    else
    {
      switch (_pmic)
      {
#if !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32)
      case pmic_t::pmic_axp192:
        Axp192.powerOff();
        break;

      case pmic_t::pmic_ip5306:
        Ip5306.setPowerBoostKeepOn(withTimer);
        break;

      case pmic_t::pmic_axp2101:
        Axp2101.powerOff();
        break;

#elif defined (CONFIG_IDF_TARGET_ESP32S3)
      case pmic_t::pmic_axp2101:
        Axp2101.powerOff();
        break;

      case pmic_t::pmic_m5pm1:
        if (!withTimer) {
          M5pm1.powerOff();
        }
        break;

#elif defined (CONFIG_IDF_TARGET_ESP32P4)
      case pmic_t::pmic_m5pm1:
        if (!withTimer) {
          M5pm1.powerOff();
        }
        break;

#elif defined (CONFIG_IDF_TARGET_ESP32C61) || defined (CONFIG_IDF_TARGET_ESP32C5)
      case pmic_t::pmic_m5pm1:
      {
        bool arm_wakeup = withTimer;
        if (!withTimer) {
          int retry = 3;
          while (!M5pm1.powerOff() && --retry) { m5gfx::delay(10); }
          if (!retry)
          { /// Sleeping without a wake source while the power could not be cut would make a single
            /// press of the power button or an IRQ unable to wake up (a PM1 double click or a USB
            /// re-plug still power-cycles). Keep the IRQ pin armed so a single press can wake up
            M5_LOGE("_powerOff: M5PM1 powerOff failed.");
            arm_wakeup = true;
          }
        }
#if SOC_PM_SUPPORT_EXT1_WAKEUP
        if (arm_wakeup && _wakeupPin < GPIO_NUM_MAX)
        { /// Boards where the RTC nIRQ is not wired to the ESP32 but routed through the PM1 IRQ
          /// output (ToughC5 etc.). Confirm the IRQ output is released (back to High), then arm
          /// ANY_LOW and sleep so the Low transition wakes up from deep sleep.
          int retry = 40;
          while (!_releaseWakeupPin(_wakeupPin) && --retry) { m5gfx::delay(10); }
          if (!retry)
          {
            if (withTimer)
            { /// Sleeping with ANY_LOW armed on a line that never releases would reboot immediately
              /// in a loop, so do not sleep unless a wake path is secured
              M5_LOGE("_powerOff: cannot release the wakeup pin. not sleeping.");
              M5.Display.wakeup();
              return false;
            }
            /// In the fallback after a failed powerOff, sleep without arming (log only)
            M5_LOGE("_powerOff: cannot release the wakeup pin.");
          }
          else
          {
            if (ESP_OK != esp_sleep_enable_ext1_wakeup(1ULL << _wakeupPin, ESP_EXT1_WAKEUP_ANY_LOW))
            {
              if (withTimer)
              {
                M5_LOGE("_powerOff: GPIO%d cannot be used as a wakeup source. not sleeping.", (int)_wakeupPin);
                M5.Display.wakeup();
                return false;
              }
              M5_LOGW("_powerOff: GPIO%d cannot be used as a wakeup source.", (int)_wakeupPin);
            }
#if SOC_RTCIO_INPUT_OUTPUT_SUPPORTED
            if (rtc_gpio_is_valid_gpio((gpio_num_t)_wakeupPin))
            { /// The IRQ line has no external pull-up, so hold it High with the RTC-domain pull-up,
              /// which stays active during deep sleep
              rtc_gpio_pullup_en((gpio_num_t)_wakeupPin);
              rtc_gpio_pulldown_dis((gpio_num_t)_wakeupPin);
            }
#endif
          }
        }
#endif
        break;
      }
#endif

      case pmic_t::pmic_unknown:
      default:
#if SOC_PM_SUPPORT_EXT_WAKEUP
        if(_rtcIntPin == GPIO_NUM_MAX && _wakeupPin < GPIO_NUM_MAX)
        {
          if (ESP_OK != esp_sleep_enable_ext0_wakeup((gpio_num_t)_wakeupPin, false) && withTimer)
          {
            M5_LOGE("_powerOff: GPIO%d cannot be used as a wakeup source. not sleeping.", (int)_wakeupPin);
            M5.Display.wakeup();
            return false;
          }
        }
#endif
        break;
      }
    }

    uint8_t pwrHoldPin = M5.getPin(pin_name_t::power_hold);
    if (pwrHoldPin < GPIO_NUM_MAX)
    {
      // This is a process for models that can be turned off by GPIO control.
      // For PaperS3, the power cannot be turned off simply by setting the GPIO to LOW,
      // so a loop is performed to ensure that the power is turned off by repeatedly outputting a pulse.
      for (int i = 0; i < 5; ++i)
      {
        m5gfx::gpio_lo( pwrHoldPin );
        m5gfx::delay(50);
        m5gfx::gpio_hi( pwrHoldPin );
        m5gfx::delay(50);
      }
    }

    switch (M5.getBoard())
    {
    default: break;
#if defined (CONFIG_IDF_TARGET_ESP32P4)
    case board_t::board_M5Tab5:
    case board_t::board_M5Tab5X:
      for (int i = 0; i < 10; ++i)
      {
        M5.getIOExpander(1).digitalWrite(4, i & 1); // io1.gpio4 == PWROFF_PLUSE
        m5gfx::delay(50);
      }
      break;

    case board_t::board_M5UnitPoEP4:
    case board_t::board_M5UnitPoEP4X:
      for (int ledPin = 15; ledPin <= 17; ledPin++)
      {
        m5gfx::pinMode(ledPin, m5gfx::pin_mode_t::output);
        m5gfx::gpio_hi(ledPin);
        m5gfx::delay(50);
      }
      break;
#endif

#if defined (CONFIG_IDF_TARGET_ESP32C6)
    case board_t::board_ArduinoNessoN1:
      for (int i = 0; i < 10; ++i)
      {
        M5.getIOExpander(1).digitalWrite(0, i & 1); // io1.pin0 == PWROFF_PULSE
        m5gfx::delay(50);
      }
      break;
#endif

#if defined (CONFIG_IDF_TARGET_ESP32S3)
    case board_t::board_M5PowerHub:
      {
        // The STM32 applies the RTC alarm registers from its main loop (about
        // 13 ms per iteration), after the I2C write was acknowledged, and a
        // power-off request that overtakes that step leaves the device asleep
        // with no alarm armed (firmware 0xF3: 0 of 6 wake-ups with no gap, 6 of 6
        // with 500 ms). Give the firmware time to arm the alarm.
        static constexpr uint32_t powerhub_alarm_settle_ms = 500;
        // The power is cut a few loop iterations after the request. Wait for it
        // without touching the I2C bus; a device that is still running after this
        // is reported as not sleeping. The request itself cannot be withdrawn, so
        // a firmware that stalls longer than this and then powers off is a known
        // limitation of the "returned means still awake" contract.
        static constexpr uint32_t powerhub_poweroff_timeout_ms = 3000;
        if (withTimer) { m5gfx::delay(powerhub_alarm_settle_ms); }
        uint8_t saved[5];
        const bool saved_ok = M5.In_I2C.readRegister(powerhub_i2c_addr, 0x01, saved, sizeof(saved), i2c_freq);
        auto restore_powerhub = [&]() {
          // Restore outputs and measurement, or at least begin()'s measurement setting.
          const bool restored = saved_ok
              ? M5.In_I2C.writeRegister(powerhub_i2c_addr, 0x01, saved, sizeof(saved), i2c_freq)
              : M5.In_I2C.writeRegister8(powerhub_i2c_addr, 0x05, 1, i2c_freq);
          if (!restored) { M5_LOGE("_powerOff: PowerHub state could not be restored."); }
        };
        uint8_t buf[6]={};
        M5.In_I2C.writeRegister(powerhub_i2c_addr, 0x00, buf, sizeof(buf), i2c_freq);
        if (!M5.In_I2C.writeRegister8(powerhub_i2c_addr, 0xE0, 1, i2c_freq))
        {
          restore_powerhub();
          return cancel_sleep("PowerHub did not accept the power-off request.");
        }
        _poweroff_requested = true;
        for (uint32_t waited = 0; waited < powerhub_poweroff_timeout_ms; waited += 100) { m5gfx::delay(100); }
        // Outputs may briefly return before a delayed accepted power-off takes effect.
        restore_powerhub();
        return cancel_sleep("PowerHub did not power off.");
      }
#endif
    }

    if (use_deepsleep) { esp_deep_sleep_start(); }
    if (esp_light_sleep_start() != ESP_OK)
    {
      return cancel_sleep("light sleep could not be entered.");
    }
    esp_restart();
#endif
    return false;
  }

  bool Power_Class::_timerSleep(bool rtc_armed)
  {
#if !defined (M5UNIFIED_PC_BUILD)

    M5.Display.sleep();
    M5.Display.waitDisplay();

#if !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32)
    switch (M5.getBoard())
    {
    case board_t::board_M5StickC:
    case board_t::board_M5StickCPlus:
      if (rtc_armed && ESP_OK != esp_sleep_enable_ext0_wakeup(GPIO_NUM_35, 0))
      {
        M5_LOGE("_timerSleep: GPIO35 cannot be used as a wakeup source. not sleeping.");
        M5.Display.wakeup();
        return false;
      }
      esp_deep_sleep_start();
      return false;

    case board_t::board_M5StackCore2:
    case board_t::board_M5Tough:
      // esp_sleep_enable_ext0_wakeup(GPIO_NUM_39, 0); // タッチパネルINT;
      // Axp192.powerOff();
      break;

    default:
      break;
    }
#endif
#if !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32S3)
    switch (M5.getBoard())
    {
    case board_t::board_M5StamPLC:
      M5.getIOExpander(0).resetIrq();
      break;

    default:
      break;
    }
#endif
#endif
    return _powerOff(rtc_armed);
  }

  bool Power_Class::_releaseWakeupPin(std::uint_fast8_t wakeup_pin, bool* clear_comm_ok)
  {
    // clear_comm_ok reports whether at least one clear transaction succeeded within this call, so
    // the caller can tell "the source is still active (finger still touching, etc.)" from "the
    // device cannot be reached (no recovery expected)" when the pin does not release.
    bool comm_ok = false;
    for (int retry = 8; retry > 0; --retry)
    {
      if (m5gfx::gpio_in(wakeup_pin)) { if (clear_comm_ok) { *clear_comm_ok = true; } return true; }
      comm_ok |= M5._clearWakeupInterrupt();
      m5gfx::delay(5);
    }
    if (clear_comm_ok) { *clear_comm_ok = comm_ok; }
    return m5gfx::gpio_in(wakeup_pin);
  }

  void Power_Class::deepSleep(std::uint64_t micro_seconds, bool touch_wakeup)
  {
    if (micro_seconds == 0)
    { // A wakeup time of zero means "do not sleep".
      // ( This check comes before the display is put to sleep. )
      M5_LOGW("deepSleep: micro_seconds is 0. not sleeping. ( use Power.sleep_no_timer to sleep without a timer wakeup )");
      return;
    }
    M5.Display.sleep();
    M5.Display.waitDisplay();
#if defined (M5UNIFIED_PC_BUILD)
    (void)micro_seconds;
    (void)touch_wakeup;
#else
    ESP_LOGD("Power","deepSleep");
#if defined (CONFIG_IDF_TARGET_ESP32C3) || defined (CONFIG_IDF_TARGET_ESP32C6) // || defined (CONFIG_IDF_TARGET_ESP32P4)
    ESP_LOGW("Power","deepSleep: deep sleep is not supported on this target.");
#else
#if defined (CONFIG_IDF_TARGET_ESP32S3)
    if (M5.getBoard() == board_t::board_M5Roller72)
    {
      // Prepared peripherals/held pins; sleep_no_timer disables the timer, any
      // other value arms it. touch_wakeup selects the G5 key as the wake source.
      _roller72DeepSleep(micro_seconds == sleep_no_timer ? 0 : micro_seconds, false, touch_wakeup);
      return;
    }
#endif
#if defined (CONFIG_IDF_TARGET_ESP32C61)
    Buzzer_Class::SleepGuard buzzer_sleep(M5.Buzzer);
#endif

#if !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32)
    if (_pmic == pmic_t::pmic_ip5306)
    {
      Ip5306.setPowerBoostKeepOn(true);
    }
#endif

    uint_fast8_t wpin = _wakeupPin;
    if (touch_wakeup && (M5.getBoard() == board_t::board_M5PaperMono))
    {
      wpin = GPIO_NUM_4;
    }
    bool pin_wakeup_enabled = false;
    if (touch_wakeup && wpin < GPIO_NUM_MAX)
    {
#if M5UNIFIED_PM_SUPPORT_EXT0
      pin_wakeup_enabled = (ESP_OK == esp_sleep_enable_ext0_wakeup((gpio_num_t)wpin, false));
#elif M5UNIFIED_PM_SUPPORT_EXT1 && SOC_RTCIO_PIN_COUNT > 0
      if (rtc_gpio_is_valid_gpio((gpio_num_t)wpin))
      {
        const uint64_t ext_wakeup_pin_1_mask = 1ULL << wpin;
        // SOC_PM_SUPPORT_EXT1_WAKEUP ( the old name is SOC_PM_SUPPORT_EXT_WAKEUP ) and
        // esp_sleep_enable_ext1_wakeup_io() only exist in recent ESP-IDF. Without these
        // fallbacks the whole branch disappears on older ESP-IDF, and the wakeup pin is
        // then silently ignored on every target that has no EXT0. ( ESP32-S3 / P4 etc. )
 #if defined (ESP_IDF_VERSION_VAL) && ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 3, 0)
        pin_wakeup_enabled = (ESP_OK == esp_sleep_enable_ext1_wakeup_io(ext_wakeup_pin_1_mask, ESP_EXT1_WAKEUP_ANY_LOW));
 #else
        pin_wakeup_enabled = (ESP_OK == esp_sleep_enable_ext1_wakeup(ext_wakeup_pin_1_mask, ESP_EXT1_WAKEUP_ANY_LOW));
 #endif
 #if SOC_RTCIO_INPUT_OUTPUT_SUPPORTED
        if (pin_wakeup_enabled)
        {
#if defined (CONFIG_IDF_TARGET_ESP32C5) || defined (CONFIG_IDF_TARGET_ESP32C61)
          if (M5.getBoard() == board_t::board_M5ToughC5
           || M5.getBoard() == board_t::board_M5CoreMatrix)
          { // The PM1 IRQ output has no external pull-up; a pull-down would hold it Low and the
            // wakeup pin would never release. Hold it High with the internal pull-up and wake only
            // on IRQ assert (Low).
            rtc_gpio_pullup_en((gpio_num_t)wpin);
            rtc_gpio_pulldown_dis((gpio_num_t)wpin);
          }
          else
#endif
          { /// TODO: reconsider these pull settings.
            // Pulling the pin down biases it toward the ANY_LOW wakeup condition, so a pin
            // without an external pull-up would wake up immediately. On CoreS3 this works
            // only because I2C_INT has an external 10k pull-up, and it costs about 60uA
            // through that divider for as long as the device sleeps.
            // Check how the wakeup pin of M5Tab5 is wired before changing this.
            rtc_gpio_pullup_dis((gpio_num_t)wpin);
            rtc_gpio_pulldown_en((gpio_num_t)wpin);
          }
        }
 #endif
      }
#endif
      if (pin_wakeup_enabled)
      {
        bool clear_comm_ok = true;
        int comm_fail = 0;
        while (!_releaseWakeupPin(wpin, &clear_comm_ok))
        {
          if (!clear_comm_ok)
          { // The clear transaction itself is failing. Sleeping with ANY_LOW armed on a line that
            // never releases would reboot immediately in a loop, so return without sleeping when
            // failures persist. Transient failures (device busy etc.) are tolerated; a success in
            // between resets the count. (If only the source is still active, keep waiting for the
            // release.)
            if (++comm_fail >= 3)
            {
              M5_LOGE("deepSleep: cannot release the wakeup pin. not sleeping.");
              M5.Display.wakeup();
              return;
            }
          }
          else { comm_fail = 0; }
          // Issue #91, ( M5Paper wakes too soon from deep sleep when touch wakeup is enabled - with solution )
          M5.update();
          m5gfx::delay(10);
        }
      }
      else
      { // The wakeup pin is not an RTC IO. ( ex. M5PaperS3 touch INT = GPIO48 )
        // Such a pin can wake up from light sleep, but not from deep sleep.
        M5_LOGW("deepSleep: GPIO%d cannot be used as a deep sleep wakeup source.", (int)wpin);
      }
    }
    else if (touch_wakeup)
    { // The board has no wakeup pin, so touch_wakeup cannot be honored.
      M5_LOGW("deepSleep: this device has no wakeup pin.");
    }
    if (micro_seconds != sleep_no_timer)
    {
      esp_sleep_enable_timer_wakeup(micro_seconds);
    }
    else
    {
      esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_TIMER);
      if (!pin_wakeup_enabled)
      { // Neither a timer nor a wakeup pin was configured by this call.
        // Unless another wakeup source has been set up, the device will not wake up until it is reset.
        M5_LOGW("deepSleep: no timer or pin wakeup source is enabled.");
      }
    }
    if (pin_wakeup_enabled && !_releaseWakeupPin(wpin))
    { // Must be done immediately before sleeping. ( see lightSleep )
      M5_LOGW("deepSleep: wakeup pin GPIO%d is still asserted.", (int)wpin);
    }
#endif
    esp_deep_sleep_start();
#endif
  }

  void Power_Class::lightSleep(std::uint64_t micro_seconds, bool touch_wakeup)
  {
    if (micro_seconds == 0)
    { // A wakeup time of zero means "do not sleep".
      M5_LOGW("lightSleep: micro_seconds is 0. not sleeping. ( use Power.sleep_no_timer to sleep without a timer wakeup )");
      return;
    }
#if defined (M5UNIFIED_PC_BUILD)
    (void)micro_seconds;
    (void)touch_wakeup;
#else
    ESP_LOGD("Power","lightSleep");
#if defined (CONFIG_IDF_TARGET_ESP32C3) || defined (CONFIG_IDF_TARGET_ESP32C6) || defined (CONFIG_IDF_TARGET_ESP32H2) || defined (CONFIG_IDF_TARGET_ESP32P4)
    ESP_LOGW("Power","lightSleep: light sleep is not supported on this target.");
#else
#if defined (CONFIG_IDF_TARGET_ESP32C61)
    Buzzer_Class::SleepGuard buzzer_sleep(M5.Buzzer);
#endif

#if !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32)
    if (_pmic == pmic_t::pmic_ip5306)
    {
      Ip5306.setPowerBoostKeepOn(true);
    }
#endif

    uint_fast8_t wpin = _wakeupPin;
    if (touch_wakeup && (M5.getBoard() == board_t::board_M5PaperMono))
    {
      wpin = GPIO_NUM_4;
    }
    bool pin_wakeup_enabled = false;
    bool gpio_wakeup_used = false;
    if (touch_wakeup && wpin < GPIO_NUM_MAX)
    {
#if M5UNIFIED_PM_SUPPORT_EXT0 && SOC_RTCIO_PIN_COUNT > 0
      if (rtc_gpio_is_valid_gpio((gpio_num_t)wpin))
      {
        pin_wakeup_enabled = (ESP_OK == esp_sleep_enable_ext0_wakeup((gpio_num_t)wpin, false));
        esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_AUTO);
      }
#endif
      if (!pin_wakeup_enabled)
      { // A pin outside the RTC IO range ( ex. M5PaperS3 touch INT = GPIO48 ), or a target
        // without EXT0, can still wake from light sleep by gpio wakeup.
        gpio_wakeup_used = (ESP_OK == gpio_wakeup_enable((gpio_num_t)wpin, gpio_int_type_t::GPIO_INTR_LOW_LEVEL))
                        && (ESP_OK == esp_sleep_enable_gpio_wakeup());
        pin_wakeup_enabled = gpio_wakeup_used;
      }
      if (pin_wakeup_enabled)
      { // Wait until the wakeup pin is released, otherwise the sleep request is rejected.
        bool clear_comm_ok = true;
        int comm_fail = 0;
        while (!_releaseWakeupPin(wpin, &clear_comm_ok))
        {
          if (!clear_comm_ok)
          { // Do not wait for the release when clear transactions keep failing. Unlike deep sleep,
            // an immediate wakeup from light sleep just returns execution, so sleeping is fine
            if (++comm_fail >= 3)
            {
              M5_LOGE("lightSleep: cannot release the wakeup pin.");
              break;
            }
          }
          else { comm_fail = 0; }
          m5gfx::delay(10);
        }
      }
      else
      {
        M5_LOGW("lightSleep: wakeup by GPIO%d is not enabled.", (int)wpin);
      }
    }
    else if (touch_wakeup)
    { // The board has no wakeup pin, so touch_wakeup cannot be honored.
      M5_LOGW("lightSleep: this device has no wakeup pin.");
    }
    if (micro_seconds != sleep_no_timer){
      esp_sleep_enable_timer_wakeup(micro_seconds);
    }else{
      esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_TIMER);
      if (!pin_wakeup_enabled)
      { // Neither a timer nor a wakeup pin was configured by this call.
        M5_LOGW("lightSleep: no timer or pin wakeup source is enabled.");
      }
    }
    if (pin_wakeup_enabled && !_releaseWakeupPin(wpin))
    { // Must be done immediately before sleeping: an event that happens after the wait
      // loop leaves the interrupt asserted, so the sleep request would be rejected or
      // the wakeup source would be dead while sleeping.
      M5_LOGW("lightSleep: wakeup pin GPIO%d is still asserted.", (int)wpin);
    }
    esp_light_sleep_start();
#if M5UNIFIED_PM_SUPPORT_EXT0 && SOC_RTCIO_PIN_COUNT > 0
    if (pin_wakeup_enabled && !gpio_wakeup_used)
    { // EXT0 was armed by this call; drop it so a later deepSleep() does not
      // inherit this light sleep's wake source.
      esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_EXT0);
#if SOC_RTCIO_INPUT_OUTPUT_SUPPORTED
      // Return the pin from the RTC IO mux to the digital function, as with
      // the wakeup pins released in begin() after a deep-sleep wake.
      rtc_gpio_deinit((gpio_num_t)wpin);
#endif
    }
#endif
    if (gpio_wakeup_used)
    {
      gpio_wakeup_disable((gpio_num_t)wpin);
    }
#endif // CONFIG_IDF_TARGET_ESP32C3 / C6 / C5
#endif // M5UNIFIED_PC_BUILD
  }

  void Power_Class::powerOff(void)
  {
    M5.Display.sleep();
    M5.Display.waitDisplay();
    _powerOff(false);
  }

  // Wake sources survive a light sleep, so a timer left by an earlier sleep must be
  // dropped before an RTC-only sleep. "Not set" (ESP_ERR_INVALID_STATE) is fine.
  bool Power_Class::_disableEspTimerWakeup(void)
  {
#if defined (M5UNIFIED_PC_BUILD)
    return true;
#else
    esp_err_t err = esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_TIMER);
    return err == ESP_OK || err == ESP_ERR_INVALID_STATE;
#endif
  }

  bool Power_Class::timerSleep( int seconds )
  {
#if defined (CONFIG_IDF_TARGET_ESP32P4)
    if (M5.getBoard() == board_t::board_M5Tab5)
    {
      M5_LOGE("timerSleep(seconds) is not supported on Tab5, use timerSleep(time). not sleeping.");
      return false;
    }
#endif
    if (seconds <= 0 || (std::uint32_t)seconds > UINT32_MAX / 1000)
    {
      M5_LOGE("timerSleep: invalid duration. not sleeping.");
      return false;
    }
    bool rtc_enabled = M5.Rtc.isEnabled();
    if (rtc_enabled && !M5.Rtc.hasTimerIRQ())
    { // Refused before the existing IRQ is touched.
      M5_LOGE("timerSleep: periodic RTC timer IRQ is not available, use timerSleep(time). not sleeping.");
      return false;
    }
#if defined (M5UNIFIED_PC_BUILD)
    M5_LOGE("timerSleep: not available in the PC build. not sleeping.");
    return false;
#endif
    if (_poweroff_requested)
    {
      M5_LOGE("timerSleep: an earlier power-off request is still pending. not sleeping.");
      return false;
    }
    if (rtc_enabled)
    {
      bool irq_disabled = M5.Rtc.disableIRQ();
      bool irq_cleared = M5.Rtc.clearIRQ();
      if (!(irq_disabled && irq_cleared))
      {
        M5_LOGE("timerSleep: RTC IRQ could not be cleared. not sleeping.");
        return false;
      }
    }
    std::uint32_t applied_msec = (std::uint32_t)seconds * 1000;
    if (rtc_enabled && !M5.Rtc.setTimerIRQ((std::uint32_t)seconds * 1000, &applied_msec))
    {
      M5_LOGE("timerSleep: RTC alarm could not be set. not sleeping.");
      M5.Rtc.disableIRQ();  // best effort: the driver's own rollback may have failed too
      M5.Rtc.clearIRQ();
      return false;
    }
#if !defined (M5UNIFIED_PC_BUILD)
    // The ESP timer is set to the period the RTC actually applies (the RTC rounds to
    // its step) so that both wake sources agree on the deadline.
    if (esp_sleep_enable_timer_wakeup((std::uint64_t)applied_msec * 1000ULL) != ESP_OK)
    {
      if (!_disableEspTimerWakeup())
      {
        if (rtc_enabled)
        {
          bool irq_disabled = M5.Rtc.disableIRQ();
          bool irq_cleared = M5.Rtc.clearIRQ();
          if (!(irq_disabled && irq_cleared)) {
            M5_LOGE("timerSleep: RTC IRQ cleanup failed after ESP timer setup failed.");
          }
        }
        M5_LOGE("timerSleep: ESP timer wakeup setup and cleanup failed. not sleeping.");
        return false;
      }
      if (!rtc_enabled)
      {
        M5_LOGE("timerSleep: ESP timer wakeup could not be set. not sleeping.");
        return false;
      }
      M5_LOGW("timerSleep: ESP timer wakeup could not be set; using the RTC alarm only.");
    }
#endif
    if (_timerSleep(rtc_enabled)) { return true; }
    // A PowerHub power-off request cannot be cancelled and may still complete;
    // keep its RTC alarm armed instead of dismantling the wake path.
    if (_poweroff_requested) { return false; }
    if (rtc_enabled)
    {
      bool irq_disabled = M5.Rtc.disableIRQ();
      bool irq_cleared = M5.Rtc.clearIRQ();
      if (!(irq_disabled && irq_cleared)) {
        M5_LOGE("timerSleep: RTC IRQ cleanup failed after sleep was cancelled.");
      }
    }
    if (!_disableEspTimerWakeup()) {
      M5_LOGE("timerSleep: ESP timer cleanup failed after sleep was cancelled.");
    }
    return false;
  }

  bool Power_Class::timerSleep( const rtc_time_t& time)
  {
    if ((time.hours < 0 && time.minutes < 0) || !M5.Rtc.canSetAlarm(nullptr, &time))
    { // No alarm field at all would only clear the alarm; there would be nothing to wake on.
      // Checked (including the driver's own limits) before the existing IRQ is touched.
      M5_LOGE("timerSleep: invalid alarm time. not sleeping.");
      return false;
    }
#if defined (M5UNIFIED_PC_BUILD)
    M5_LOGE("timerSleep: not available in the PC build. not sleeping.");
    return false;
#endif
    if (_poweroff_requested)
    {
      M5_LOGE("timerSleep: an earlier power-off request is still pending. not sleeping.");
      return false;
    }
    if (M5.Rtc.isEnabled())
    {
      bool irq_disabled = M5.Rtc.disableIRQ();
      bool irq_cleared = M5.Rtc.clearIRQ();
      if (!(irq_disabled && irq_cleared))
      {
        M5_LOGE("timerSleep: RTC IRQ could not be cleared. not sleeping.");
        return false;
      }
    }
    if (!M5.Rtc.setAlarmIRQ(time))
    {
      M5_LOGE("timerSleep: RTC alarm could not be set. not sleeping.");
      M5.Rtc.disableIRQ();  // best effort: the driver's own rollback may have failed too
      M5.Rtc.clearIRQ();
      return false;
    }
    if (!_disableEspTimerWakeup())
    {
      M5_LOGE("timerSleep: a leftover ESP timer wakeup could not be disabled. not sleeping.");
      M5.Rtc.disableIRQ();
      M5.Rtc.clearIRQ();
      return false;
    }
    if (_timerSleep()) { return true; }
    // The accepted PowerHub request may still power off after the timeout.
    if (_poweroff_requested) { return false; }
    bool irq_disabled = M5.Rtc.disableIRQ();
    bool irq_cleared = M5.Rtc.clearIRQ();
    if (!(irq_disabled && irq_cleared)) {
      M5_LOGE("timerSleep: RTC IRQ cleanup failed after sleep was cancelled.");
    }
    return false;
  }

  bool Power_Class::timerSleep( const rtc_date_t& date, const rtc_time_t& time)
  {
    if ((time.hours < 0 && time.minutes < 0 && date.date < 0 && date.weekDay < 0)
     || !M5.Rtc.canSetAlarm(&date, &time))
    { // No alarm field at all would only clear the alarm; there would be nothing to wake on.
      // Checked (including the driver's own limits) before the existing IRQ is touched.
      M5_LOGE("timerSleep: invalid alarm time. not sleeping.");
      return false;
    }
#if defined (M5UNIFIED_PC_BUILD)
    M5_LOGE("timerSleep: not available in the PC build. not sleeping.");
    return false;
#endif
    if (_poweroff_requested)
    {
      M5_LOGE("timerSleep: an earlier power-off request is still pending. not sleeping.");
      return false;
    }
    if (M5.Rtc.isEnabled())
    {
      bool irq_disabled = M5.Rtc.disableIRQ();
      bool irq_cleared = M5.Rtc.clearIRQ();
      if (!(irq_disabled && irq_cleared))
      {
        M5_LOGE("timerSleep: RTC IRQ could not be cleared. not sleeping.");
        return false;
      }
    }
    if (!M5.Rtc.setAlarmIRQ(date, time))
    {
      M5_LOGE("timerSleep: RTC alarm could not be set. not sleeping.");
      M5.Rtc.disableIRQ();  // best effort: the driver's own rollback may have failed too
      M5.Rtc.clearIRQ();
      return false;
    }
    if (!_disableEspTimerWakeup())
    {
      M5_LOGE("timerSleep: a leftover ESP timer wakeup could not be disabled. not sleeping.");
      M5.Rtc.disableIRQ();
      M5.Rtc.clearIRQ();
      return false;
    }
    if (_timerSleep()) { return true; }
    // The accepted PowerHub request may still power off after the timeout.
    if (_poweroff_requested) { return false; }
    bool irq_disabled = M5.Rtc.disableIRQ();
    bool irq_cleared = M5.Rtc.clearIRQ();
    if (!(irq_disabled && irq_cleared)) {
      M5_LOGE("timerSleep: RTC IRQ cleanup failed after sleep was cancelled.");
    }
    return false;
  }

  std::int32_t Power_Class::_getBatteryAdcRaw(void)
  {
    std::int32_t mv = 0;
    return _readBatteryAdcRaw(&mv) ? mv : 0;
  }

  bool Power_Class::_readBatteryAdcRaw(std::int32_t* mv)
  {
    if (mv == nullptr) { return false; }
#if defined (M5UNIFIED_PC_BUILD)
    (void)mv;
    return false;
#elif !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32) || defined (CONFIG_IDF_TARGET_ESP32S3)

#if defined (ESP_IDF_VERSION_VAL)
 #if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0) || (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(4, 4, 7) && ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 0, 0))
  #define ADC_RAW_ATTEN ADC_ATTEN_DB_12
 #endif
#endif
#ifndef ADC_RAW_ATTEN
#define ADC_RAW_ATTEN ADC_ATTEN_DB_11
#endif

#if defined (M5UNIFIED_BATADC_USE_ARDUINO)

    // The default attenuation (11dB) and calibration are owned consistently
    // by the Arduino core; do not fight it with per-pin overrides here.
    *mv = analogReadMilliVolts(_batAdcPin);
    return true;

#elif __has_include (<esp_adc/adc_oneshot.h>)

    static adc_oneshot_unit_handle_t adc_handle;
    if (adc_handle == nullptr) {
      adc_oneshot_unit_init_cfg_t init_config;
      memset(&init_config, 0, sizeof(init_config));
      init_config.unit_id = _batAdcUnit == 1 ? ADC_UNIT_1 : ADC_UNIT_2;
      if (adc_oneshot_new_unit(&init_config, &adc_handle) != ESP_OK || adc_handle == nullptr) {
        adc_handle = nullptr;
        return false;
      }

      adc_oneshot_chan_cfg_t config;
      config.atten = ADC_RAW_ATTEN;
      config.bitwidth = ADC_BITWIDTH_12;
      if (adc_oneshot_config_channel(adc_handle, (adc_channel_t)_batAdcCh, &config) != ESP_OK) {
        adc_oneshot_del_unit(adc_handle);
        adc_handle = nullptr;
        return false;
      }
    }
    static adc_cali_handle_t adc_cali;
    if (adc_cali == nullptr) {
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
        adc_cali_curve_fitting_config_t cali_config;
        cali_config.unit_id = _batAdcUnit == 1 ? ADC_UNIT_1 : ADC_UNIT_2;
        cali_config.chan = (adc_channel_t)_batAdcCh;
        cali_config.atten = ADC_ATTEN_DB_12;
        cali_config.bitwidth = ADC_BITWIDTH_12;
        adc_cali_create_scheme_curve_fitting(&cali_config, &adc_cali);
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
        adc_cali_line_fitting_config_t cali_config;
        cali_config.unit_id = _batAdcUnit == 1 ? ADC_UNIT_1 : ADC_UNIT_2;
        cali_config.atten = ADC_ATTEN_DB_12;
        cali_config.bitwidth = ADC_BITWIDTH_12;
        adc_cali_create_scheme_line_fitting(&cali_config, &adc_cali);
#endif
    }
    int raw, volt;
    if (adc_oneshot_read(adc_handle, (adc_channel_t)_batAdcCh, &raw) != ESP_OK) {
      return false;
    }
    // Callers treat the return value as millivolts; without a calibration
    // scheme the raw count cannot be expressed in mV, so report failure
    // instead of a bogus value.
    if (adc_cali == nullptr) {
      return false;
    }
    if (adc_cali_raw_to_voltage(adc_cali, raw, &volt) != ESP_OK) {
      return false;
    }
    *mv = volt;
    return true;

#else
    static constexpr int BASE_VOLATAGE = 3600;

    static esp_adc_cal_characteristics_t* adc_chars = nullptr;
    if (adc_chars == nullptr)
    {
      if (_batAdcUnit == 2) {
        adc2_config_channel_atten((adc2_channel_t)_batAdcCh, ADC_RAW_ATTEN);
      } else {
        adc1_config_width(ADC_WIDTH_BIT_12);
        adc1_config_channel_atten((adc1_channel_t)_batAdcCh, ADC_RAW_ATTEN);
      }
      adc_chars = (esp_adc_cal_characteristics_t*)calloc(1, sizeof(esp_adc_cal_characteristics_t));
      if (adc_chars == nullptr) { return false; }
      esp_adc_cal_characterize((adc_unit_t)_batAdcUnit, ADC_RAW_ATTEN, ADC_WIDTH_BIT_12, BASE_VOLATAGE, adc_chars);
    }
    int raw;
    if (_batAdcUnit == 2) {
      if (adc2_get_raw((adc2_channel_t)_batAdcCh, adc_bits_width_t::ADC_WIDTH_BIT_12, &raw) != ESP_OK) { return false; }
    } else {
      raw = adc1_get_raw((adc1_channel_t)_batAdcCh);
      if (raw < 0) { return false; }
    }
    *mv = esp_adc_cal_raw_to_voltage(raw, adc_chars);
    return true;
#endif

#else
    (void)mv;
    return false;
#endif
  }

  int16_t Power_Class::getVBUSVoltage(void)
  {
    float f = NAN;
#if !defined (M5UNIFIED_PC_BUILD)
    switch (_pmic)
    {
#if defined (CONFIG_IDF_TARGET_ESP32C3)
#elif defined (CONFIG_IDF_TARGET_ESP32C6)
#elif defined (CONFIG_IDF_TARGET_ESP32C61)
    case pmic_t::pmic_m5pm1:
      return M5pm1.getVBUSVoltage();
#elif defined (CONFIG_IDF_TARGET_ESP32P4)
    case pmic_t::pmic_m5pm1:
      return M5pm1.getVBUSVoltage();
#else
#if !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32)

    case pmic_t::pmic_axp192:
      f = Axp192.getVBUSVoltage();
      break;

#endif

    case pmic_t::pmic_axp2101:
      f = Axp2101.getVBUSVoltage();
      break;

#if defined (CONFIG_IDF_TARGET_ESP32S3) || defined (CONFIG_IDF_TARGET_ESP32C5)
    case pmic_t::pmic_m5pm1:
      f = M5pm1.getVBUSVoltage() / 1000.0f;
      break;
#endif

#endif

    default:
      break;
    }

#endif
    if (std::isfinite(f))
    {
      return f * 1000;
    }
    return -1;
  }

#if defined (CONFIG_IDF_TARGET_ESP32C5) || defined (CONFIG_IDF_TARGET_ESP32C61)
  /// read the raw charger CHG_STAT line (low = charging).
  bool Power_Class::_readChargeStat(bool* level)
  {
    switch (M5.getBoard())
    {
#if defined (CONFIG_IDF_TARGET_ESP32C5)
    case board_t::board_M5ToughC5:
      return M5.getIOExpander(0).getInputLevel(M5IOE1_Class::gpio3, level);
#elif defined (CONFIG_IDF_TARGET_ESP32C61)
    case board_t::board_M5CoreMatrix:
      return M5.getIOExpander(0).getInputLevel(M5IOE1_Class::gpio8, level);
#endif
    default:
      return false;
    }
  }

  /// A batteryless charger can hold CHG_STAT low against a collapsed node,
  /// so a low CHG_STAT alone does not prove charge current (ToughC5 only;
  /// the CoreMatrix retry blips are filtered by the 100ms streak below).
  bool Power_Class::_vbatNodeDown(bool* io_ok)
  {
#if defined (CONFIG_IDF_TARGET_ESP32C5)
    bool powered;
    bool ok = M5pm1.getVbatNodePowered(&powered);
    if (io_ok) { *io_ok = ok; }
    return ok && !powered;
#else
    if (io_ok) { *io_ok = true; }
    return false;
#endif
  }

  /// CoreMatrix / ToughC5: with no battery attached, the PM1 VBAT ADC follows
  /// whatever the charger does to the empty node, so presence cannot be read
  /// directly. It is resolved without blocking:
  /// - charging disabled: a collapsed node decides "none" at once; a high
  ///   reading counts as a battery once the node has settled after charging
  ///   stopped (a reset also stops charging, so begin() reuses this path).
  /// - charging enabled: a sustained low CHG_STAT with the VBAT node held up
  ///   counts as present; a VBAT peak above any real battery, or a collapse
  ///   held across samples, counts as absent; steady samples point to a
  ///   battery. Flipping an existing verdict needs a longer streak than the
  ///   initial one, and instability alone never revokes "present".
  /// Until the first verdict, -1 (unknown) is reported and the battery APIs
  /// pass that on instead of guessing. (On the CoreMatrix a detach while
  /// charging can go unnoticed until charging is disabled.)
  /// Every piece of presence evidence (the CHG_STAT low streak, the VBAT
  /// sample baseline and its stable / unstable / low counters) only means
  /// something as an unbroken sequence of successful, charger-enabled
  /// observations. A failed read, a disabled charger, or a charge enable
  /// switch is a gap: the evidence is dropped so nothing observed on the far
  /// side of the gap can complete a streak or a sample count that began
  /// before it. The verdict itself is kept.
  void Power_Class::_bp_dropEvidence(void)
  {
    _bp_chg_low_ms = 0;
    _bp_last_ms = 0;
    _bp_stable = 0;
    _bp_unstable = 0;
    _bp_low = 0;
  }

  std::int8_t Power_Class::_batteryPresent(bool* io_ok)
  {
    /// io_ok reports whether every read of this evaluation succeeded. The
    /// verdict itself is cached across failed reads (a transient NACK must not
    /// flip the presence), so a caller that has to distinguish "read failed"
    /// from "last known verdict" looks at io_ok, not at the return value.
    /// A failed read ends the evaluation with the cached verdict and drops
    /// the transient evidence (see _bp_dropEvidence).
    if (io_ok) { *io_ok = true; }
    bool chg_enabled = true;
    if (!M5pm1.getBatteryCharge(&chg_enabled)) { if (io_ok) { *io_ok = false; } _bp_dropEvidence(); return _batt_present; }
    if (!chg_enabled)
    { /// a disabled charger breaks the continuity of the enabled-path
      /// evidence, and nothing observed here is kept as a baseline for it:
      /// the first sample after re-enabling starts the sampling afresh. The
      /// settle rule below has its own timer (_chg_off_ms).
      _bp_dropEvidence();
      /// with the charger idle there is no float voltage: a collapsed node
      /// proves "no battery" at once. A high reading is trusted as "present"
      /// only once the node has settled after charging stopped (the initial
      /// _chg_off_ms = 0 gives a boot the same settle window).
      std::uint16_t mv = 0;
      if (!M5pm1.getBatteryVoltage(&mv)) { if (io_ok) { *io_ok = false; } }
      else if (mv <= 2600) { _batt_present = 0; }
      else if ((m5gfx::millis() - _chg_off_ms) > 1500) { _batt_present = 1; }
      return _batt_present;
    }

    std::uint32_t now = m5gfx::millis();

    bool chg_stat;
    if (!_readChargeStat(&chg_stat)) { if (io_ok) { *io_ok = false; } _bp_dropEvidence(); return _batt_present; }
    {
      bool node_ok;
      bool node_down = _vbatNodeDown(&node_ok);
      if (!node_ok) { if (io_ok) { *io_ok = false; } _bp_dropEvidence(); return _batt_present; }
      if (!chg_stat && !node_down)
      { /// low = charging into a live node; require a >=100ms streak so a
        /// batteryless retry blip cannot pass as real charge current.
        if (_bp_chg_low_ms == 0) { _bp_chg_low_ms = now ? now : 1; }
        else if ((now - _bp_chg_low_ms) >= 100)
        {
          _batt_present = 1;
        }
        /// real charge current: skip the VBAT rules (a deeply discharged
        /// battery can sit below the collapse threshold while charging).
        return _batt_present;
      }
      /// otherwise fall through and let the VBAT rules decide.
      _bp_chg_low_ms = 0;
    }

    std::uint16_t mv = 0;
    if (!M5pm1.getBatteryVoltage(&mv)) { if (io_ok) { *io_ok = false; } _bp_dropEvidence(); return _batt_present; }

    if (mv > 4450)
    { /// only the batteryless sawtooth peaks above any real battery
      _batt_present = 0;
      _bp_stable = 0;
      _bp_unstable = 0;
      _bp_low = 0;
      return _batt_present;
    }

    if (_bp_last_ms == 0)
    {
      _bp_last_ms = now ? now : 1;
      _bp_last_mv = mv;
      return _batt_present;
    }
    if ((now - _bp_last_ms) < 1250) { return _batt_present; }

    /// the register has refreshed since the previous sample
    std::int32_t diff = (std::int32_t)mv - (std::int32_t)_bp_last_mv;
    if (diff < 0) { diff = -diff; }
    _bp_last_ms = now ? now : 1;
    _bp_last_mv = mv;

    if (mv < 2600) { ++_bp_low; } else { _bp_low = 0; }
    if (diff > 300) { ++_bp_unstable; _bp_stable = 0; }
    else            { ++_bp_stable; _bp_unstable = 0; }

    if (_batt_present < 0)
    {
      if (_bp_low >= 2 || _bp_unstable >= 2) { _batt_present = 0; }
      else if (_bp_stable >= 2 && mv >= 2600) { _batt_present = 1; }
    }
    else if (_batt_present == 0)
    { /// a battery attached later holds the node steady in the plausible
      /// range; the sawtooth cannot hold still this long. (also catches an
      /// attached full battery, which never asserts CHG_STAT.)
      if (_bp_stable >= 4 && mv >= 2600) { _batt_present = 1; }
    }
    else
    { /// present is revoked only by a collapsed node held across samples
      if (_bp_low >= 2) { _batt_present = 0; }
    }
    return _batt_present;
  }

  /// ToughC5 / CoreMatrix: CHG_STAT behind the battery presence gate.
  /// With no battery the charger retries periodically and CHG_STAT blips low,
  /// so the presence has to be decided before the line is believed.
  charge_state_t Power_Class::_chargeStateFromChgStat(void)
  {
    /// Procedure order: the presence gate first (its own reads decide io_error
    /// and undetermined, and "no battery" settles not_charging without the
    /// line), then CHG_STAT only when a battery is there.
    bool io_ok;
    std::int8_t present = _batteryPresent(&io_ok);
    if (!io_ok) { return charge_state_t::io_error; }
    if (present < 0) { return charge_state_t::undetermined; }
    if (present == 0) { return charge_state_t::not_charging; }
    bool level;
    if (!_readChargeStat(&level)) { return charge_state_t::io_error; }
    return level ? charge_state_t::not_charging : charge_state_t::charging;
  }
#endif

  int16_t Power_Class::getBatteryVoltage(void)
  {
#if !defined (M5UNIFIED_PC_BUILD)
    switch (_pmic)
    {

#if defined (CONFIG_IDF_TARGET_ESP32C3)
#elif defined (CONFIG_IDF_TARGET_ESP32C6)
    case pmic_t::pmic_aw32001:
      return Bq27220.getVoltage_mV();
#elif defined (CONFIG_IDF_TARGET_ESP32C61)
    case pmic_t::pmic_m5pm1:
      { /// 0 = no battery / -1 = not yet determined (see _batteryPresent)
        std::int8_t bp = _batteryPresent();
        if (bp <= 0) { return bp; }
      }
      return M5pm1.getBatteryVoltage();
#elif defined (CONFIG_IDF_TARGET_ESP32P4)
    case pmic_t::pmic_m5pm1:
      /// The Hub has no battery.
      if (M5.getBoard() == board_t::board_M5StamP4XHub) { return 0; }
      return M5pm1.getBatteryVoltage();
#else
#if !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32)
    case pmic_t::pmic_ip5306:
      break;

    case pmic_t::pmic_axp192:
      return Axp192.getBatteryVoltage() * 1000;

#endif

    case pmic_t::pmic_axp2101:
      return Axp2101.getBatteryVoltage() * 1000;

#if defined (CONFIG_IDF_TARGET_ESP32S3) || defined (CONFIG_IDF_TARGET_ESP32C5)
    case pmic_t::pmic_m5pm1:
#if defined (CONFIG_IDF_TARGET_ESP32C5)
      { /// 0 = no battery / -1 = not yet determined (see _batteryPresent)
        std::int8_t bp = _batteryPresent();
        if (bp <= 0) { return bp; }
      }
#endif
      return M5pm1.getBatteryVoltage();
#endif

#endif

    case pmic_t::pmic_adc:
      return _getBatteryAdcRaw() * _adc_ratio;

    default:
      switch (M5.getBoard()) {
#if defined (CONFIG_IDF_TARGET_ESP32P4)
      case board_t::board_M5Tab5:
      case board_t::board_M5Tab5X:
        return Ina226.getBusVoltage() * 1000;
#endif

#if defined (CONFIG_IDF_TARGET_ESP32S3)
      case board_t::board_M5Roller72:
        // VBUS is wired directly to the battery side (IN+), so the bus
        // voltage alone is the battery voltage.
        return (int16_t)(Ina226.getBusVoltage() * 1000.0f);

      case board_t::board_M5PowerHub:
        uint8_t buf[2];
        if (M5.In_I2C.readRegister(powerhub_i2c_addr, 0x30, buf, sizeof(buf), i2c_freq)) return (buf[1] << 8) | buf[0];
        return 0;
#endif
      default:
        return 0;
      }
    }
#endif
    return 0;
  }

  std::int32_t Power_Class::getBatteryLevel(void)
  {
#if defined (M5UNIFIED_PC_BUILD)
    return 100;
#else
    float mv = 0.0f;
    switch (_pmic)
    {

#if defined (CONFIG_IDF_TARGET_ESP32C3)
#elif defined (CONFIG_IDF_TARGET_ESP32C6)
    case pmic_t::pmic_aw32001:
      mv = Bq27220.getVoltage_F() * 1000;
      if (std::isnan(mv)) {
        return -1; // Error
      }
      break;
#elif defined (CONFIG_IDF_TARGET_ESP32C61)
    case pmic_t::pmic_m5pm1:
      {
        // Get battery voltage in mV
        int16_t bat_mv = getBatteryVoltage();
        if (bat_mv <= 0) {
          return -1; // Error reading voltage
        }
        mv = bat_mv;
      }
      break;
#elif defined (CONFIG_IDF_TARGET_ESP32P4)
    case pmic_t::pmic_m5pm1:
      { /// The Hub has no battery.
        if (M5.getBoard() == board_t::board_M5StamP4XHub) { return -2; }
        int16_t bat_mv = getBatteryVoltage();
        if (bat_mv <= 0) {
          return -1;
        }
        mv = bat_mv;
      }
      break;
#else
#if !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32)
    case pmic_t::pmic_ip5306:
      return Ip5306.getBatteryLevel();

    case pmic_t::pmic_axp192:
      {
        float bat_v = 0.0f;
        if (!Axp192.readBatteryVoltage(&bat_v)) { return -1; }
        mv = bat_v * 1000.0f;
      }
      break;

#endif

    case pmic_t::pmic_axp2101:
      return Axp2101.getBatteryLevel();
      break;

#if defined (CONFIG_IDF_TARGET_ESP32S3) || defined (CONFIG_IDF_TARGET_ESP32C5)
    case pmic_t::pmic_m5pm1:
      {
        // Get battery voltage in mV
        int16_t bat_mv = getBatteryVoltage();
        if (bat_mv <= 0) {
          return -1; // Error reading voltage
        }
        mv = bat_mv;
      }
      break;
#endif

#endif

    case pmic_t::pmic_adc:
      {
        std::int32_t raw_mv = 0;
        if (!_readBatteryAdcRaw(&raw_mv)) { return -1; }
        mv = raw_mv * _adc_ratio;
      }
      break;

    default:
      switch (M5.getBoard()) {
#if defined (CONFIG_IDF_TARGET_ESP32P4)
      case board_t::board_M5Tab5:
      case board_t::board_M5Tab5X:
        {
          float bus_v = 0.0f;
          if (!Ina226.readBusVoltage(&bus_v)) { return -1; }
          // 2S Li-Po ( * 1000 / 2 == * 500)
          mv = bus_v * 500.0f;
        }
        break;
#endif

#if defined (CONFIG_IDF_TARGET_ESP32S3)
      case board_t::board_M5Roller72:
        {
          int16_t bat_mv = getBatteryVoltage();
          if (bat_mv <= 0) { return -1; }
          mv = bat_mv / 2;
        }
        break;

      case board_t::board_M5PowerHub:
        {
          std::uint8_t buf[2];
          if (!M5.In_I2C.readRegister(powerhub_i2c_addr, 0x30, buf, sizeof(buf), i2c_freq)) { return -1; }
          const std::int16_t bat_mv = static_cast<std::int16_t>(static_cast<std::uint16_t>((buf[1] << 8) | buf[0]));
          mv = bat_mv / 2;
        }
        break;
#endif
      default:
        return -2;
      }
    }

    // Piecewise-linear voltage-to-level estimate for a 1S 4.2 V Li-Po cell
    // (2S boards are divided by 2 above). Endpoints are 3300 mV (0%) and
    // 4100 mV (100%); the lower knee reflects the steep voltage drop below
    // 3.6 V, while the upper segment stays linear to avoid amplifying
    // load-induced voltage swings across the flat mid-range plateau.
    // Entries must be in strictly ascending order of mv.
    static constexpr struct { std::uint16_t mv; std::uint8_t pct; } table[] = {
      { 3300,   0 },
      { 3500,  10 },
      { 3600,  20 },
      { 4100, 100 },
    };
    static constexpr std::size_t table_last = (sizeof(table) / sizeof(table[0])) - 1;

    if (!(mv > static_cast<float>(table[0].mv))) { return table[0].pct; }
    if (mv >= static_cast<float>(table[table_last].mv)) { return table[table_last].pct; }

    const std::int32_t mv_int = static_cast<std::int32_t>(mv);
    for (std::size_t i = 0; i < table_last; ++i)
    {
      if (mv_int < static_cast<std::int32_t>(table[i + 1].mv))
      {
        const std::int32_t dm = mv_int - static_cast<std::int32_t>(table[i].mv);
        const std::int32_t span_mv = static_cast<std::int32_t>(table[i + 1].mv) - static_cast<std::int32_t>(table[i].mv);
        const std::int32_t span_pct = static_cast<std::int32_t>(table[i + 1].pct) - static_cast<std::int32_t>(table[i].pct);
        return static_cast<std::int32_t>(table[i].pct) + (dm * span_pct) / span_mv;
      }
    }
    return table[table_last].pct;
#endif
  }

  bool Power_Class::setBatteryCharge(bool enable)
  {
    (void)enable;   // some chip builds have no control path at all
    if (_identity_state == identity_state_t::unconfirmed) { return false; }   // see begin(): the PMIC never answered its ID probe
    if (!(_charge_control_caps(_pmic, M5.getBoard()) & cap_set_charge_enable)) { return false; }
    switch (_pmic)
    {
#if defined (CONFIG_IDF_TARGET_ESP32C3)
#elif defined (CONFIG_IDF_TARGET_ESP32C6)
    case pmic_t::pmic_aw32001:
      return Aw32001.setBatteryCharge(enable);
#elif defined (CONFIG_IDF_TARGET_ESP32C61)
    case pmic_t::pmic_m5pm1:
      /// the presence check must not read VBAT before the node collapses,
      /// and a charge enable switch is a gap in its evidence.
      if (!enable) { _chg_off_ms = m5gfx::millis(); }
      _bp_dropEvidence();
      return M5pm1.setBatteryCharge(enable);
#elif defined (CONFIG_IDF_TARGET_ESP32P4)
    case pmic_t::pmic_m5pm1:
      return M5pm1.setBatteryCharge(enable);
#else
#if !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32)
    case pmic_t::pmic_ip5306:
      return Ip5306.setBatteryCharge(enable);

    case pmic_t::pmic_axp192:
      return Axp192.setBatteryCharge(enable);

#endif

    case pmic_t::pmic_axp2101:
      return Axp2101.setBatteryCharge(enable);

#if defined (CONFIG_IDF_TARGET_ESP32S3) || defined (CONFIG_IDF_TARGET_ESP32C5)
    case pmic_t::pmic_m5pm1:
      {
#if defined (CONFIG_IDF_TARGET_ESP32S3)
        // M5PaperMono: charging is controlled by the IP2315 charger, not PM1.
        if (M5.getBoard() == board_t::board_M5PaperMono) {
          /// every write of the sequence counts: a gate left in the wrong
          /// state after a failed close is not a success. A charger in LED mode
          /// cannot be controlled until VIN is reapplied.
          if (!papermono_gate_recover()) { return false; }
          M5PM1_Class::pwr_src_t sources;
          if (!M5pm1.getPowerSource(&sources)) { return false; }
          std::uint8_t saved;
          if (papermono_gate_open((sources & (M5PM1_Class::vin | M5PM1_Class::vinout)) != 0, &saved)
              != papermono_gate_t::opened) { return false; }
          bool res = wait_papermono_ip2315_ready()
                  && (enable ? M5.In_I2C.bitOn (ip2315_i2c_addr, 0x01, 1 << 0, i2c_freq)
                             : M5.In_I2C.bitOff(ip2315_i2c_addr, 0x01, 1 << 0, i2c_freq));
          return papermono_gate_close(saved, false) && res;
        }
#endif
#if defined (CONFIG_IDF_TARGET_ESP32C5)
        /// the presence check must not read VBAT before the node collapses,
        /// and a charge enable switch is a gap in its evidence.
        if (!enable) { _chg_off_ms = m5gfx::millis(); }
        _bp_dropEvidence();
#endif
        return M5pm1.setBatteryCharge(enable);
      }
#endif

#endif

    default:
      switch (M5.getBoard()) {
#if defined (CONFIG_IDF_TARGET_ESP32P4)
      case board_t::board_M5Tab5:
      case board_t::board_M5Tab5X:
        /// CHG_EN (IOE1 G7) is owned by this function alone; setChargeCurrent
        /// only selects the QC step.
        return M5.getIOExpander(1).digitalWrite(7, enable);
#endif

#if defined (CONFIG_IDF_TARGET_ESP32S3)
      case board_t::board_M5Roller72:
        /// The charger is supplied from VSYS_5V (G47).
        if (enable)
        {
          m5gfx::gpio_hi(GPIO_NUM_47);
          m5gfx::gpio_hi(GPIO_NUM_17);
        }
        else
        {
          m5gfx::gpio_lo(GPIO_NUM_17);
        }
        return true;

      case board_t::board_M5PowerHub:
        return M5.In_I2C.writeRegister8(powerhub_i2c_addr, 0x06, enable, i2c_freq);
#endif
      default:
        break;
      }
      break;
    }
    return false;
  }

  bool Power_Class::setChargeCurrent(std::uint16_t max_mA, std::uint16_t* applied_mA)
  { (void)max_mA; (void)applied_mA;   // some chip builds have no control path at all
    if (_identity_state == identity_state_t::unconfirmed) { return false; }   // see begin(): the PMIC never answered its ID probe
    if (max_mA == 0)
    { /// 0 is not a step (where a current path exists it selects the lowest
      /// one). Warn once: code written for the old Tab5 / Tab5X behaviour
      /// used 0 to stop charging. The flag only limits the log output.
      static bool warned = false;
      if (!warned)
      {
        warned = true;
        M5_LOGW("setChargeCurrent(0): 0 is not a charge current step. Use setBatteryCharge(false) to stop charging.");
      }
    }
    // Keep the zero-current warning above even on models without a current path.
    if (!(_charge_control_caps(_pmic, M5.getBoard()) & cap_set_charge_current)) { return false; }
    /// The step contract: the highest step not above max_mA, clamped up to the
    /// lowest step when the request is under all of them. 0 is not a step
    /// (setBatteryCharge(false) stops charging), and applied_mA is only written
    /// when the write actually went through.
    switch (_pmic)
    {
#if defined (CONFIG_IDF_TARGET_ESP32C3)
#elif defined (CONFIG_IDF_TARGET_ESP32C6)
    case pmic_t::pmic_aw32001:
      return Aw32001.setChargeCurrent(max_mA, applied_mA);
#elif defined (CONFIG_IDF_TARGET_ESP32C61)
    case pmic_t::pmic_m5pm1:
      { /// IOE1 G3 selects between two steps: driven low = 650mA, released to
        /// an input = 180mA.
        auto& ioe1 = M5.getIOExpander(0);
        const bool select_650mA = (max_mA >= 650);
        bool res = ioe1.setPullMode(M5IOE1_Class::gpio3, IOExpander_Base::pull_none);
        if (select_650mA)
        {
          res = ioe1.digitalWrite(M5IOE1_Class::gpio3, false) && res;
          res = ioe1.setHighImpedance(M5IOE1_Class::gpio3, false) && res;
          res = ioe1.setDirection(M5IOE1_Class::gpio3, true) && res;
        }
        else
        {
          res = ioe1.setDirection(M5IOE1_Class::gpio3, false) && res;
        }
        if (!res) { return false; }
        if (applied_mA) { *applied_mA = select_650mA ? 650 : 180; }
        return true;
      }
#elif defined (CONFIG_IDF_TARGET_ESP32P4)
#else
#if !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32)
    case pmic_t::pmic_ip5306:
      return Ip5306.setChargeCurrent(max_mA, applied_mA);

    case pmic_t::pmic_axp192:
      return Axp192.setChargeCurrent(max_mA, applied_mA);

#endif

    case pmic_t::pmic_axp2101:
      return Axp2101.setChargeCurrent(max_mA, applied_mA);

#if defined (CONFIG_IDF_TARGET_ESP32S3)
    case pmic_t::pmic_m5pm1:
      { /// PM1 G3 = CHG_PROG: driven low selects 650mA, left floating (input,
        /// no pull) selects 200mA. The pin is never driven high.
        const bool select_650mA = (max_mA >= 650);
        /// The whole pin setup is part of the transaction, including the mux
        /// (mode and latch only take effect while the pin is muxed to GPIO).
        /// The pin is released to an input with no pull first, the low latch
        /// and driver type are set, the mux is switched while the pin is
        /// still an input, and only then (650mA) does it become an output.
        /// Every releasing step is attempted even after an earlier failure
        /// (each one only moves the pin towards a defined state, so a held
        /// high latch is not left driven by a failed release), while the
        /// output switch runs only when every step before it went through.
        /// applied_mA is only reported when the whole transaction succeeded.
        bool res = true;
        res = M5pm1.setGPIOPull(M5PM1_Class::gpio3, M5PM1_Class::pull_none) && res;
        res = M5pm1.setGPIOMode(M5PM1_Class::gpio3, M5PM1_Class::input) && res;
        res = M5pm1.setGPIOOutput(M5PM1_Class::gpio3, false) && res;
        res = M5pm1.setGPIODrive(M5PM1_Class::gpio3, M5PM1_Class::push_pull) && res;
        res = M5pm1.setGPIOFunction(M5PM1_Class::gpio3, M5PM1_Class::gpio) && res;
        if (select_650mA)
        {
          res = res && M5pm1.setGPIOMode(M5PM1_Class::gpio3, M5PM1_Class::output);
        }
        if (!res) { return false; }
        if (applied_mA) { *applied_mA = select_650mA ? 650 : 200; }
        return true;
      }
#elif defined (CONFIG_IDF_TARGET_ESP32C5)
    case pmic_t::pmic_m5pm1:
      {
        // ToughC5 CHG_PROG is IOE1 G1: low selects 650 mA, high selects 180 mA.
        // Set the latch before enabling push-pull output to avoid a transient
        // selection of the opposite current during the mode transition.
        auto& ioe1 = M5.getIOExpander(0);
        const bool select_180mA = max_mA < 650;
        bool res = ioe1.setPullMode(M5IOE1_Class::gpio1, IOExpander_Base::pull_none);
        res = ioe1.digitalWrite(M5IOE1_Class::gpio1, select_180mA) && res;
        res = ioe1.setHighImpedance(M5IOE1_Class::gpio1, false) && res;
        res = ioe1.setDirection(M5IOE1_Class::gpio1, true) && res;
        if (!res) { return false; }
        if (applied_mA) { *applied_mA = select_180mA ? 180 : 650; }
        return true;
      }
#endif

#endif

    default:
      break;
    }

    switch (M5.getBoard()) {
#if defined (CONFIG_IDF_TARGET_ESP32P4)
    case board_t::board_M5Tab5:
    case board_t::board_M5Tab5X:
      { /// Two steps, selected by QC (IOE1 G5, active low): 500mA / 1000mA.
        /// CHG_EN (G7) is not touched here - it belongs to setBatteryCharge().
        const bool select_1000mA = (max_mA >= 1000);
        if (!M5.getIOExpander(1).digitalWrite(5, !select_1000mA)) { return false; }
        if (applied_mA) { *applied_mA = select_1000mA ? 1000 : 500; }
        return true;
      }
#endif
    default:
      break;
    }
    return false;
  }

  bool Power_Class::_readBatteryCurrent(std::int32_t* mA)
  { /// The boards whose charge state is decided by the battery current read it
    /// through here, so that a failed read stays distinguishable from 0mA.
    /// The public getBatteryCurrent() keeps folding a failure into 0.
    if (mA == nullptr) { return false; }
    switch (M5.getBoard())
    {
#if defined (CONFIG_IDF_TARGET_ESP32P4)
    case board_t::board_M5Tab5:
    case board_t::board_M5Tab5X:
      { // The shunt is wired so that charge current reads negative; invert to
        // match the documented convention (+ = charge / - = discharge).
        float ampere;
        if (!Ina226.readShuntCurrent(&ampere)) { return false; }
        *mA = (std::int32_t)(-1000.0f * ampere);
        return true;
      }
#endif

#if defined (CONFIG_IDF_TARGET_ESP32S3)
    case board_t::board_M5Roller72:
      {
        float ampere;
        if (!Ina226.readShuntCurrent(&ampere)) { return false; }
        // The Roller72 shunt reads positive during discharge.
        *mA = (std::int32_t)(-1000.0f * ampere);
        return true;
      }

    case board_t::board_M5PowerHub:
      {
        uint8_t buf[2];
        if (!M5.In_I2C.readRegister(powerhub_i2c_addr, 0x32, buf, sizeof(buf), i2c_freq)) { return false; }
        *mA = -(std::int16_t)((buf[1] << 8) | buf[0]);
        return true;
      }
#endif
    default:
      break;
    }
    return false;
  }

  int32_t Power_Class::getBatteryCurrent(void)
  {
    switch (_pmic)
    {
#if defined (CONFIG_IDF_TARGET_ESP32C3)
#elif defined (CONFIG_IDF_TARGET_ESP32C6)
#elif defined (CONFIG_IDF_TARGET_ESP32C61)
#elif defined (CONFIG_IDF_TARGET_ESP32P4)
#else

#if !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32)
    case pmic_t::pmic_axp192:
      {
        int32_t res = Axp192.getBatteryChargeCurrent();
        int32_t dsc = Axp192.getBatteryDischargeCurrent();
        if (res < dsc) res = -dsc;
        return res;
      }
#endif

    case pmic_t::pmic_axp2101:

#if defined (CONFIG_IDF_TARGET_ESP32S3)
      // for CoreS3
      return 0;

#else

      // for Core2 v1.1
      return 1000.0f * Ina3221[0].getCurrent(0); // 0=CH1. CH1=BAT Current.

#endif

#endif

    default:
      switch (M5.getBoard()) {
#if defined (CONFIG_IDF_TARGET_ESP32P4)
      case board_t::board_M5Tab5:
      case board_t::board_M5Tab5X:
#endif
#if defined (CONFIG_IDF_TARGET_ESP32S3)
      case board_t::board_M5PowerHub:
      case board_t::board_M5Roller72:
#endif
#if defined (CONFIG_IDF_TARGET_ESP32P4) || defined (CONFIG_IDF_TARGET_ESP32S3)
        { /// a failed read is reported as 0mA here; getChargeState() uses the
          /// checked path instead.
          std::int32_t mA = 0;
          _readBatteryCurrent(&mA);
          return mA;
        }
#endif
      default:
        return 0;
      }
    }
  }

  bool Power_Class::setChargeVoltage(std::uint16_t max_mV, std::uint16_t* applied_mV)
  {
    (void)max_mV; (void)applied_mV;   // some chip builds have no control path at all
    if (_identity_state == identity_state_t::unconfirmed) { return false; }   // see begin(): the PMIC never answered its ID probe
    if (!(_charge_control_caps(_pmic, M5.getBoard()) & cap_set_charge_voltage)) { return false; }
    switch (_pmic)
    {
#if defined (CONFIG_IDF_TARGET_ESP32C3)
#elif defined (CONFIG_IDF_TARGET_ESP32C6)
#elif defined (CONFIG_IDF_TARGET_ESP32C61)
#elif defined (CONFIG_IDF_TARGET_ESP32P4)
#else
#if !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32)

    case pmic_t::pmic_ip5306:
      return Ip5306.setChargeVoltage(max_mV, applied_mV);

    case pmic_t::pmic_axp192:
      return Axp192.setChargeVoltage(max_mV, applied_mV);

#endif

    case pmic_t::pmic_axp2101:
      return Axp2101.setChargeVoltage(max_mV, applied_mV);

#endif

    default:
      break;
    }
    return false;
  }

  charge_state_set_t Power_Class::getChargeStateCaps(void)
  {
    if (!_initialized || _identity_state == identity_state_t::unconfirmed) { return charge_state_set_t(); }
    return _charge_state_caps(_pmic, M5.getBoard());
  }

  bool Power_Class::canReport(charge_state_t state)
  {
    return getChargeStateCaps().contains(state);
  }

  std::uint8_t Power_Class::getChargeControlCaps(void)
  {
    if (!_initialized || _identity_state == identity_state_t::unconfirmed) { return 0; }
    return _charge_control_caps(_pmic, M5.getBoard());
  }

  charge_state_t Power_Class::_getChargeState(void)
  {
    if (!_initialized) { return charge_state_t::not_initialized; }
    if (_identity_state == identity_state_t::unconfirmed) { return charge_state_t::io_error; }   // see begin(): the PMIC never answered its ID probe

    switch (_pmic)
    {
#if defined (CONFIG_IDF_TARGET_ESP32C3)
#elif defined (CONFIG_IDF_TARGET_ESP32C6)

    case pmic_t::pmic_aw32001:
      {
        auto status = Aw32001.getChargeStatus();
        if (status == AW32001_Class::CS_UNKNOWN) { return charge_state_t::io_error; }
        if (status == AW32001_Class::CS_PRE_CHARGE
         || status == AW32001_Class::CS_CHARGE)      { return charge_state_t::charging; }
        if (status == AW32001_Class::CS_CHARGE_DONE) { return charge_state_t::full; }
        bool enabled;
        if (!Aw32001.getBatteryCharge(&enabled)) { return charge_state_t::io_error; }
        return enabled ? charge_state_t::not_charging : charge_state_t::disabled;
      }

#elif defined (CONFIG_IDF_TARGET_ESP32C61)
    case pmic_t::pmic_m5pm1:
      /// CoreMatrix: the AW32901 CHG_STAT is wired to IOE1 G8 (low = charging)
      if (M5.getBoard() == board_t::board_M5CoreMatrix)
      {
        return _chargeStateFromChgStat();
      }
      break;
#elif defined (CONFIG_IDF_TARGET_ESP32P4)
    case pmic_t::pmic_m5pm1:
      { /// CoreP4X: the charger status is wired to IOE1 G6 (low = charging).
        /// There is no battery presence signal to gate it with.
        /// The Hub has no status input: its IOE1 G6 is the Grove0 switch.
        if (M5.getBoard() != board_t::board_M5CoreP4X) { break; }
        bool level;
        if (!M5.getIOExpander(0).getInputLevel(M5IOE1_Class::gpio6, &level))
        { /// do not report a failed read as "charging"
          return charge_state_t::io_error;
        }
        return level ? charge_state_t::not_charging : charge_state_t::charging;
      }
#else
#if !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32)

    case pmic_t::pmic_ip5306:
      { /// The enable setting (SYS_CTL0 bit4) and its effective value
        /// (REG_READ0 bit3) are different registers: the setting survives an
        /// unplugged supply, the effective one drops with it. Reading both is
        /// what separates "the user disabled it" from "there is no supply".
        /// Limit: the IP5306 has no battery presence signal at all, so a board
        /// running with no cell installed still reports charging.
        bool flag;
        if (!Ip5306.getBatteryCharge(&flag)) { return charge_state_t::io_error; }
        if (!flag) { return charge_state_t::disabled; }
        if (!Ip5306.readChargeActive(&flag)) { return charge_state_t::io_error; }
        if (!flag) { return charge_state_t::not_charging; }
        if (!Ip5306.readChargeFull(&flag)) { return charge_state_t::io_error; }
        return flag ? charge_state_t::full : charge_state_t::charging;
      }

    case pmic_t::pmic_axp192:
      { /// REG00H bit2 is the battery current direction and REG33H bit7 the
        /// charger enable. Completion has no bit of its own here, so full is
        /// never reported. The enable register is only read once the first
        /// step has not decided: a charge in progress does not depend on it.
        bool charging, enabled;
        if (!Axp192.readChargeActive(&charging)) { return charge_state_t::io_error; }
        if (charging) { return charge_state_t::charging; }
        if (!Axp192.getBatteryCharge(&enabled)) { return charge_state_t::io_error; }
        return enabled ? charge_state_t::not_charging : charge_state_t::disabled;
      }

#endif

    case pmic_t::pmic_axp2101:
      { /// One REG01H read carries both the charger state machine (bit[2:0])
        /// and the battery current direction (bit[6:5]).
        /// Order matters: the charger is asked first, and only once it says it
        /// is not charging does the current direction narrow the answer down.
        std::uint8_t status;
        if (!Axp2101.readPmuStatus2(&status)) { return charge_state_t::io_error; }
        std::uint8_t machine = status & 0x07;
        /// 0b000-0b011 = trickle / pre / constant current / constant voltage
        if (machine <= 0x03) { return charge_state_t::charging; }
        /// 0b100 = charge done. (disabling the charger clears it, so this does
        /// not shadow the disabled branch below)
        if (machine == 0x04) { return charge_state_t::full; }
        bool enabled;
        if (!Axp2101.getBatteryCharge(&enabled)) { return charge_state_t::io_error; }
        if (!enabled) { return charge_state_t::disabled; }
        switch (status & 0x60)
        {
        case 0x40: return charge_state_t::discharging;
        case 0x00: return charge_state_t::idle;
        default:   break;
        }
        return charge_state_t::not_charging;
      }

#endif

    default:
      break;
    }

    switch (M5.getBoard()) {
#if defined (CONFIG_IDF_TARGET_ESP32S3)
      case board_t::board_M5PaperMono:
      {
        if (!papermono_gate_recover()) { return charge_state_t::io_error; }
        // No external power -> not charging. PWR_SRC is a bitmap, and the battery bit may coexist with VIN.
        M5PM1_Class::pwr_src_t sources;
        if (!M5pm1.getPowerSource(&sources)) { return charge_state_t::io_error; }
        // VIN removed: the charger mode is decided again on the next plug-in.
        if (!(sources & (M5PM1_Class::vin | M5PM1_Class::vinout)))
        {
          papermono_ip2315_led_mode = false;
          return charge_state_t::not_charging;
        }
        // External power present. The IP2315 charger reports
        // its state in REG_CHG_STAT(0xC7): bit7 = charging in progress (measured:
        // 0x82 charging / 0x45 charge-complete / 0x00 charge-disabled).
        // The other bits carry meaning too, but their definition is unconfirmed,
        // so only bit7 is used and full / disabled are not reported.
        /// a charger that does not answer through the gate is an unfinished
        /// procedure, not missing evidence: io_error, not undetermined. The
        /// gate writes themselves are part of the procedure, so a failed open
        /// or close is io_error as well. A charger in LED mode has no readable
        /// state until VIN is reapplied: undetermined.
        std::uint8_t saved;
        switch (papermono_gate_open(true, &saved))
        {
        case papermono_gate_t::led_mode: return charge_state_t::undetermined;
        case papermono_gate_t::error:    return charge_state_t::io_error;
        default: break;
        }
        charge_state_t res = charge_state_t::io_error;
        uint8_t chg_stat;
        if (wait_papermono_ip2315_ready()
         && M5.In_I2C.readRegister(ip2315_i2c_addr, 0xC7, &chg_stat, 1, i2c_freq))
        {
          res = (chg_stat & (1 << 7)) ? charge_state_t::charging : charge_state_t::not_charging;
        }
        if (!papermono_gate_close(saved, false)) { res = charge_state_t::io_error; }
        return res;
      }

      case board_t::board_M5PaperColorMax:
        return m5gfx::gpio_in(GPIO_NUM_18) ? charge_state_t::not_charging : charge_state_t::charging;

      case board_t::board_M5PaperColor:
      { /// The charger status is wired to neither the PM1 nor the MCU, so only
        /// the negative side can be answered: with no external power there can
        /// be no charging. Anything else stays undetermined.
        M5PM1_Class::pwr_src_t sources;
        if (!M5pm1.getPowerSource(&sources)) { return charge_state_t::io_error; }
        if (!(sources & (M5PM1_Class::vin | M5PM1_Class::vinout))) { return charge_state_t::not_charging; }
        return charge_state_t::undetermined;
      }

      case board_t::board_M5StickS3:     // PM1 G0
      case board_t::board_M5PaperDIY:    // PM1 G3
      case board_t::board_M5StopWatch:   // PM1 G2
      case board_t::board_M5StampS3Bat:  // PM1 G2
      { /// CHG_STAT on a PM1 GPIO, low = charging.
        auto pin = (M5.getBoard() == board_t::board_M5StickS3)  ? M5PM1_Class::gpio0
                 : (M5.getBoard() == board_t::board_M5PaperDIY) ? M5PM1_Class::gpio3
                 : M5PM1_Class::gpio2;
        std::uint8_t bits;
        /// getGPIOInput() folds a failed read into "high"; read the whole
        /// register instead so that a failure is not reported as not_charging.
        if (!M5pm1.getGPIOInputBits(&bits)) { return charge_state_t::io_error; }
        return (bits & (1 << (std::uint8_t)pin)) ? charge_state_t::not_charging : charge_state_t::charging;
      }

      case board_t::board_M5ChainCaptain:
      { /// CHG_STAT is on IOE1 G3, low = charging.
        bool level;
        if (!M5.getIOExpander(0).getInputLevel(M5IOE1_Class::gpio3, &level))
        {
          return charge_state_t::io_error;
        }
        return level ? charge_state_t::not_charging : charge_state_t::charging;
      }

      case board_t::board_M5PaperS3:
        /// CHG_STAT is wired to an MCU pin, so there is no failing read here:
        /// this is the only model that never answers io_error.
        return (m5gfx::gpio_in(M5PaperS3_CHG_STAT_PIN) == false)
             ? charge_state_t::charging : charge_state_t::not_charging;

      case board_t::board_M5Roller72:
        /// NCHRG is wired to G16 (low = charging); G17 is the charger enable.
        if (!roller72_out_latch(GPIO_NUM_17)) { return charge_state_t::not_charging; }
        return (m5gfx::gpio_in(GPIO_NUM_16) == false)
             ? charge_state_t::charging : charge_state_t::not_charging;

      case board_t::board_M5PowerHub:
      { /// battery current over a threshold. The accuracy of this reading is
        /// not trusted, so the sign is not used to tell discharging from idle.
        std::int32_t mA;
        if (!_readBatteryCurrent(&mA)) { return charge_state_t::io_error; }
        return (mA > 10) ? charge_state_t::charging : charge_state_t::not_charging;
      }
#endif
#if defined (CONFIG_IDF_TARGET_ESP32P4)
      case board_t::board_M5Tab5:
      case board_t::board_M5Tab5X:
      { /// The INA226 battery current decides the state.
        /// IOE1 G6 is deliberately not used: it is the IP2326 BAT_STAT, which
        /// only marks the trickle / constant-current stage and reads high both
        /// while charging and while charging is disabled.
        /// not_charging is never reported here - a stopped charge is observed
        /// as idle.
        std::int32_t mA;
        if (!_readBatteryCurrent(&mA)) { return charge_state_t::io_error; }
        static constexpr std::int32_t threshold_mA = 10;
        if (mA >  threshold_mA) { return charge_state_t::charging; }
        if (mA < -threshold_mA) { return charge_state_t::discharging; }
        return charge_state_t::idle;
      }
#endif
#if defined (CONFIG_IDF_TARGET_ESP32C5)
      case board_t::board_M5ToughC5:
        // The LGS4056 CHG_STAT is wired to IOE1 G3, low=charging / high=not charging.
        // Near full charge it alternates with the charger's top-off cycle (~10-20s).
        return _chargeStateFromChgStat();
#endif
      default:
        break;
    }
    return charge_state_t::unsupported;
  }

  charge_state_t Power_Class::getChargeState(void)
  {
    charge_state_t res = _getChargeState();
#if defined (M5UNIFIED_PC_BUILD) || defined (M5UNIFIED_CHECK_CHARGE_STATE_CAPS) \
 || (defined (CORE_DEBUG_LEVEL) && CORE_DEBUG_LEVEL >= 4) \
 || (defined (CONFIG_LOG_DEFAULT_LEVEL) && CONFIG_LOG_DEFAULT_LEVEL >= 4)
    /// The procedure and the capability table are written separately, so the
    /// two are cross checked where a failing check can actually be seen: a
    /// state that is not advertised would silently break every caller that
    /// asked getChargeStateCaps() what to expect.
    const bool valid = !charge_states_known.contains(res)
        || _charge_state_caps(_pmic, M5.getBoard()).contains(res);
#if defined (M5UNIFIED_PC_BUILD)
    assert(valid);
#else
    // Diagnostics must not change the returned state or stop a running device.
    if (!valid)
    {
      ESP_LOGE("Power", "Charge state %u is absent from caps (pmic=%u board=%u)",
          static_cast<unsigned>(res), static_cast<unsigned>(_pmic), static_cast<unsigned>(M5.getBoard()));
    }
#endif
#endif
    return res;
  }

  bool Power_Class::isCharging(void)
  {
    return charge_states_any_charging.contains(getChargeState());
  }

  battery_presence_t Power_Class::getBatteryPresence(void)
  {
    if (!_initialized) { return battery_presence_t::not_initialized; }
    if (_identity_state == identity_state_t::unconfirmed) { return battery_presence_t::io_error; }   // see begin(): the PMIC never answered its ID probe

    switch (_pmic)
    {
#if defined (CONFIG_IDF_TARGET_ESP32C3)
#elif defined (CONFIG_IDF_TARGET_ESP32C6)
#elif defined (CONFIG_IDF_TARGET_ESP32C61)
    case pmic_t::pmic_m5pm1:
      if (M5.getBoard() == board_t::board_M5CoreMatrix)
      { /// there is no presence signal: it is inferred, and stays undetermined
        /// until the first verdict. (see _batteryPresent) The verdict is
        /// cached across failed reads, so the bus is probed first: a dead bus
        /// is io_error, not the last verdict.
        bool io_ok;
        std::int8_t bp = _batteryPresent(&io_ok);
        if (!io_ok) { return battery_presence_t::io_error; }
        return (bp < 0)  ? battery_presence_t::undetermined
             : (bp == 0) ? battery_presence_t::absent
                         : battery_presence_t::present;
      }
      break;
#elif defined (CONFIG_IDF_TARGET_ESP32P4)
    case pmic_t::pmic_m5pm1:
      if (M5.getBoard() == board_t::board_M5StamP4XHub) { return battery_presence_t::absent; }
      break;
#else

    case pmic_t::pmic_axp2101:
      { /// REG00H bit3 follows an attach / detach.
        std::uint8_t status;
        if (!Axp2101.readPmuStatus1(&status)) { return battery_presence_t::io_error; }
        return (status & 0x08) ? battery_presence_t::present : battery_presence_t::absent;
      }

#if defined (CONFIG_IDF_TARGET_ESP32C5)
    case pmic_t::pmic_m5pm1:
      if (M5.getBoard() == board_t::board_M5ToughC5)
      { /// see the CoreMatrix note above.
        bool io_ok;
        std::int8_t bp = _batteryPresent(&io_ok);
        if (!io_ok) { return battery_presence_t::io_error; }
        return (bp < 0)  ? battery_presence_t::undetermined
             : (bp == 0) ? battery_presence_t::absent
                         : battery_presence_t::present;
      }
      break;
#endif

#endif

    default:
      break;
    }
    return battery_presence_t::unsupported;
  }

  float Power_Class::_readExtValue(ext_port_mask_t port_mask, bool is_voltage)
  {
#if defined(M5UNIFIED_PC_BUILD)
      (void)port_mask;
      (void)is_voltage;
#else
    switch (M5.getBoard()) {
    #if defined(CONFIG_IDF_TARGET_ESP32S3)
      case board_t::board_M5PowerHub: {
        struct PortReg {
          ext_port_mask_t mask;
          uint8_t reg;
        };
        static const PortReg port_regs[] = {
          {ext_port_mask_t::ext_PA, 0x40},
          {ext_port_mask_t::ext_PC1, 0x44},
          {ext_port_mask_t::ext_USB, 0x3C},
          {ext_port_mask_t::ext_PWR485, 0x38},
          {ext_port_mask_t::ext_PWRCAN, 0x34},
        };

        uint8_t buf[2];
        for (const auto& pr : port_regs) {
          if (port_mask & pr.mask) {
            if (M5.In_I2C.readRegister(powerhub_i2c_addr, pr.reg + (is_voltage ? 0 : 2), buf, sizeof(buf), i2c_freq)) {
              return (int16_t)((buf[1] << 8) | buf[0]);
            }
              return 0;
          }
        }
        return 0;
      }

      case board_t::board_M5StampS3Bat:
      case board_t::board_M5StopWatch:
      case board_t::board_M5StickS3: {
        return M5pm1.get5VoutVoltage();
      } break;

      case board_t::board_M5ChainCaptain: {
        if (!is_voltage) { return 0; }
        static constexpr float diode_offset_mv = 530.0f;
        static constexpr float valid_voltage_threshold_mv = 2000.0f;
        if (port_mask & ext_port_mask_t::ext_PA) {
          float mv = M5pm1.getVBUSVoltage();
          return mv >= valid_voltage_threshold_mv ? mv + diode_offset_mv : mv;
        }
        if (port_mask & (ext_port_mask_t::ext_PB1 | ext_port_mask_t::ext_PB2)) {
          float mv = M5pm1.get5VoutVoltage();
          return mv >= valid_voltage_threshold_mv ? mv + diode_offset_mv : mv;
        }
        return 0;
      }

      case board_t::board_M5StamPLC:
        if (port_mask & (ext_port_mask_t::ext_PWR485 | ext_port_mask_t::ext_PWRCAN)) {
          if (is_voltage)
            return Ina226.getBusVoltage() * 1000;
          else
            return Ina226.getShuntCurrent() * 1000;
        }
        return 0;
    #endif
      default:
        return 0;
      }
#endif
    return 0;
  }

  float Power_Class::getExtVoltage(ext_port_mask_t port_mask)
  {
    return _readExtValue(port_mask, true);
  }

  float Power_Class::getExtCurrent(ext_port_mask_t port_mask)
  {
    return _readExtValue(port_mask, false);
  }

  uint8_t Power_Class::getKeyState(void)
  {
    switch (_pmic)
    {
#if defined (CONFIG_IDF_TARGET_ESP32S3)
    case pmic_t::pmic_axp2101:
      return Axp2101.getPekPress();

    case pmic_t::pmic_m5pm1:
      return M5pm1.getPekPress();

#elif defined (CONFIG_IDF_TARGET_ESP32C61) || defined (CONFIG_IDF_TARGET_ESP32C5)
    case pmic_t::pmic_m5pm1:
      return M5pm1.getPekPress();

#elif defined (CONFIG_IDF_TARGET_ESP32P4)
    case pmic_t::pmic_m5pm1:
      return M5pm1.getPekPress();

#elif !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32)
    case pmic_t::pmic_axp192:
      return Axp192.getPekPress();

    case pmic_t::pmic_axp2101:
      return Axp2101.getPekPress();
#endif

    default:
      return 0;
    }
  }

  bool Power_Class::setExtPortBusConfig(const ext_port_bus_t& config)
  {
    (void)config;
    if (_identity_state == identity_state_t::unconfirmed) { return false; }   // see begin(): the PMIC never answered its ID probe
    if (!(_power_output_caps(_pmic, M5.getBoard()) & cap_set_ext_port_bus)) { return false; }
    switch (M5.getBoard()) {
    #if defined(CONFIG_IDF_TARGET_ESP32S3)
      case board_t::board_M5PowerHub: {
        uint8_t buf[5];
        buf[0] = config.voltage & 0xFF;
        buf[1] = config.voltage >> 8;
        buf[2] = config.currentLimit & 0xFF;
        buf[3] = config.enable;
        buf[4] = config.direction;
        return M5.In_I2C.writeRegister(powerhub_i2c_addr, 0x20, buf, sizeof(buf), i2c_freq);
      }
    #endif
      default:
        return false;
    }
  }


  bool Power_Class::setVibration(uint8_t level)
  {
    if (_identity_state == identity_state_t::unconfirmed) { return false; }   // see begin(): the PMIC never answered its ID probe
    if (!(_power_output_caps(_pmic, M5.getBoard()) & cap_set_vibration)) { return false; }
#if !defined (M5UNIFIED_PC_BUILD) && defined (CONFIG_IDF_TARGET_ESP32S3)
    {
      // M5IOE1 PWM1 (0x1B/0x1C) -> pin IO9 / G9 motor; duty 12-bit in [11:0], EN=bit7 of high byte.
      auto& ioe1 = static_cast<M5IOE1_Class&>(M5.getIOExpander(0));
      if (level == 0) {
        return ioe1.setPwmDuty12bit(M5IOE1_Class::pwm_ch1, 0, pwm_polarity_t::normal, false);
      }
      // PWM needs IO9 in output mode (M5IOE1 pin index 8 -> GPIO_MODE_H bit0).
      if (!ioe1.setHighImpedance(M5IOE1_Class::gpio9, false)) { return false; }
      if (!ioe1.setDirection(M5IOE1_Class::gpio9, true)) { return false; }
      uint16_t duty12 = static_cast<uint16_t>((static_cast<uint32_t>(level) * 0x0FFFu) / 255u);
      return ioe1.setPwmDuty12bit(M5IOE1_Class::pwm_ch1, duty12);
    }
#endif
#if !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32)
    {
      // A non-zero level is clamped up to the lowest voltage the rail can
      // produce, so that every non-zero request drives the motor rather than
      // silently mapping to "rail off" (AXP192 LDO3 starts at 1800 mV,
      // AXP2101 DLDO1 at 500 mV).
      uint32_t mv = level ? 480 + level * 12 : 0;
      switch (_pmic)
      {
        case pmic_t::pmic_axp192:
          if (mv && mv < 1800) { mv = 1800; }
          return Axp192.setLDO3(mv);

        case pmic_t::pmic_axp2101:
          if (mv && mv < 500) { mv = 500; }
          return Axp2101.setDLDO1(mv);

        default:
          break;
      }
    }
#endif
    (void)level;
    return false;
  }

  std::uint8_t Power_Class::getPowerOutputCaps(void)
  {
    if (!_initialized || _identity_state == identity_state_t::unconfirmed) { return 0; }
    return _power_output_caps(_pmic, M5.getBoard());
  }

}
