// Copyright (c) M5Stack. All rights reserved.
// Licensed under the MIT license. See LICENSE file in the project root for full license information.

#ifndef __M5_Power_Class_H__
#define __M5_Power_Class_H__

#include "m5unified_common.h"

#include "I2C_Class.hpp"
#include "power/AXP192_Class.hpp"
#include "power/AXP2101_Class.hpp"
#include "power/IP5306_Class.hpp"
#include "power/INA3221_Class.hpp"
#include "power/INA226_Class.hpp"
#include "power/AW32001_Class.hpp"
#include "power/BQ27220_Class.hpp"
#include "power/M5PM1_Class.hpp"
#include "RTC_Class.hpp"

#if __has_include (<sdkconfig.h>)
#include <sdkconfig.h>
#endif

#if __has_include (<esp_adc/adc_oneshot.h>) // ESP-IDF v5 or later
#include <esp_adc/adc_oneshot.h>
 #if __has_include(<esp_adc/adc_cali.h>)
  #include <esp_adc/adc_cali.h>
 #endif
#elif __has_include (<driver/adc.h>)
#include <driver/adc.h>
#include <esp_adc_cal.h>
#endif

namespace m5
{
  class M5Unified;

  enum ext_port_mask_t
  { ext_none = 0
  // For individual control of external ports of M5Station and M5PowerHub.
  , ext_PA     = 1 << 0
  , ext_PB1    = 1 << 1
  , ext_PB2    = 1 << 2
  , ext_PC1    = 1 << 3
  , ext_PC2    = 1 << 4
  , ext_USB    = 1 << 5 // M5Station external USB.   ※ Not for CoreS3 main USB.
  , ext_PWR485 = 1 << 6 // M5PowerHub external RS485.
  , ext_PWRCAN = 1 << 7 // M5PowerHub external CAN.
  , ext_EXT    = 1 << 8 // M5Tab5X bottom Hat power.
  , ext_MAIN   = 1 << 15
  };

  struct ext_port_bus_t
  {
    // output voltage of the external port(3000~20000mV, step 20mV).
    uint16_t voltage;

    // output current limit(0~232mA).
    uint8_t currentLimit;

    // output enable/disable.
    bool enable = 0;

    // output direction. true=output / false=input
    bool direction = 0;
  };

  /// Battery charge state.
  /// The sign carries the meaning: negative = the state could not be obtained,
  /// 0 = this model can never obtain it, positive = a state was obtained.
  /// @note The numeric values are fixed. They are burned into the caller's
  /// translation unit as immediates, so new values may only be appended and a
  /// removed value stays retired forever.
  enum class charge_state_t : std::int8_t
  { not_initialized = -3  ///< M5.begin() has not completed yet.
  , io_error        = -2  ///< the read procedure failed. (I2C NACK, charger gate timeout, ...)
  , undetermined    = -1  ///< the read succeeded, but the available signals do not decide a single state.
  , unsupported     =  0  ///< this model can never assert any positive state.
  , charging        =  1  ///< charging.
  , not_charging    =  2  ///< not charging. (nothing more can be said)
  , full            =  3  ///< the charger reports the charge as complete.
  , disabled        =  4  ///< charging is disabled.
  , discharging     =  5  ///< not charging, and the battery is being drained.
  , idle            =  6  ///< not charging, and nothing flows in or out of the battery.
  };
  /// The highest defined state. Bump it when a state is appended, so that the
  /// set type keeps rejecting values above it.
  constexpr charge_state_t charge_state_max = charge_state_t::idle;

  class charge_state_set_t;
  constexpr charge_state_set_t operator|(charge_state_t a, charge_state_t b);
  constexpr charge_state_set_t operator|(charge_state_set_t s, charge_state_t v);

  /// A set of charge states.
  /// @note Negative values and 0 are members of no set and match no set, on the
  /// construction side as well as on the query side. Out of range values are
  /// ignored the same way. Carrying that guarantee in the type is the reason
  /// this class exists: written by hand as "(int)state & mask", io_error would
  /// match almost every mask and a failed read would be reported as
  /// "not charging".
  class charge_state_set_t
  {
  public:
    typedef std::uint32_t storage_type;

    constexpr charge_state_set_t(void) : _bits { 0 } {}

    /// @return true if the state is a member of this set. A non positive state is never a member.
    constexpr bool contains(charge_state_t state) const { return (_bits & _bit_of(state)) != 0; }

    /// @return true if at least one state is a member of both sets.
    constexpr bool intersects(charge_state_set_t other) const { return (_bits & other._bits) != 0; }

    /// @return true if this set holds no state at all.
    constexpr bool empty(void) const { return _bits == 0; }

  private:
    constexpr explicit charge_state_set_t(storage_type bits) : _bits { bits } {}

    /// Range checked bit position. Only the defined positive states map to a
    /// bit: negative values, 0 and anything above charge_state_max map to no
    /// bit at all, so they can neither be added to a set nor match one. The
    /// check comes before the shift (a negative or too wide shift is
    /// undefined behaviour).
    static constexpr storage_type _bit_of(charge_state_t state)
    {
      return ((std::int8_t)state > 0 && (std::int8_t)state <= (std::int8_t)charge_state_max)
           ? (storage_type)1 << (std::int8_t)state
           : (storage_type)0;
    }

    storage_type _bits;

    friend constexpr charge_state_set_t operator|(charge_state_t a, charge_state_t b);
    friend constexpr charge_state_set_t operator|(charge_state_set_t s, charge_state_t v);
  };

  constexpr charge_state_set_t operator|(charge_state_t a, charge_state_t b)
  { return charge_state_set_t(charge_state_set_t::_bit_of(a) | charge_state_set_t::_bit_of(b)); }

  constexpr charge_state_set_t operator|(charge_state_set_t s, charge_state_t v)
  { return charge_state_set_t(s._bits | charge_state_set_t::_bit_of(v)); }

  /// The highest state must stay inside the storage of the set type.
  static_assert((int)charge_state_max < (int)(sizeof(charge_state_set_t::storage_type) * 8)
              , "charge_state_t no longer fits in charge_state_set_t::storage_type");

  /// Every positive state. Use it to ask whether a state was obtained at all.
  constexpr charge_state_set_t charge_states_known
    = charge_state_t::charging    | charge_state_t::not_charging
    | charge_state_t::full        | charge_state_t::disabled
    | charge_state_t::discharging | charge_state_t::idle;

  /// The states that mean "charging". (a future trickle state would be added here)
  constexpr charge_state_set_t charge_states_any_charging
    = charge_state_set_t() | charge_state_t::charging;

  /// The states that mean "not charging".
  /// full belongs here: it only claims that the charger reports completion, not
  /// that nothing is being drawn from the battery.
  constexpr charge_state_set_t charge_states_any_not_charging
    = charge_state_t::not_charging | charge_state_t::full     | charge_state_t::disabled
    | charge_state_t::discharging  | charge_state_t::idle;

  /// Whether a battery is attached.
  /// The sign rule is the same as charge_state_t.
  enum class battery_presence_t : std::int8_t
  { not_initialized = -3  ///< M5.begin() has not completed yet.
  , io_error        = -2  ///< the read procedure failed.
  , undetermined    = -1  ///< the read succeeded, but the presence is not decided yet.
  , unsupported     =  0  ///< this model can never tell.
  , absent          =  1  ///< no battery is attached.
  , present         =  2  ///< a battery is attached.
  };

  class Power_Class
  {
  friend M5Unified;
  public:

    enum pmic_t
    { pmic_unknown
    , pmic_adc
    , pmic_axp192
    , pmic_ip5306
    , pmic_axp2101
    , pmic_aw32001
    , pmic_m5pm1
    };

    /// @deprecated No function returns this any more; it will be removed in a
    /// future release. Use charge_state_t. (no attribute is attached on purpose)
    enum is_charging_t
    { is_discharging = 0
    , is_charging
    , charge_unknown
    };

    /// The charge control paths a model provides. (see getChargeControlCaps)
    /// @note This mask is deliberately separate from the state set, so that a
    /// state value never gets tied to a bit position.
    enum charge_control_capability_t : std::uint8_t
    { cap_set_charge_enable  = 1u << 0
    , cap_set_charge_current = 1u << 1
    , cap_set_charge_voltage = 1u << 2
    };

    /// The power output paths a model provides. (see getPowerOutputCaps)
    /// @note This mask is deliberately separate from ext_port_mask_t, so that a
    /// port bit never gets tied to a capability bit.
    enum power_output_capability_t : std::uint8_t
    { cap_set_ext_output      = 1u << 0
    , cap_set_usb_output      = 1u << 1
    , cap_set_ext_port_bus    = 1u << 2
    , cap_set_vibration       = 1u << 3
    };

    bool begin(void);

    /// Set power output of the external ports.
    /// @param enable true=output / false=input
    /// @param port_mask for M5Station / M5PowerHub / Tab5 family / CoreP4X / ChainCaptain / M5StamP4XHub. ext_port (bitmask).
    /// @return true if the requested state was reached on every selected port.
    /// @note A successful return means the writes were accepted; state is not read back
    ///       (except when disabling the CoreS3 family output).
    /// @note false means a model without the path (see getPowerOutputCaps()),
    ///       an I2C failure, or a protection check that cancelled the request
    ///       (Core2 / Tough on a low battery, the CoreS3 family without a battery).
    ///       Core2 / Tough with AXP2101: when the INA3221 did not respond at begin(),
    ///       the current-direction part of that check is skipped.
    ///       On the CoreS3 family it is also false when the request could not take the
    ///       AW9523 lock or was superseded by a later request while it waited.
    ///       Every selected port is still attempted; false says at least one
    ///       did not take effect, not which one.
    /// @note port_mask is honoured only on models with individually switched ports
    ///       (M5Station, PowerHub, Tab5 family, CoreP4X, ChainCaptain, M5StamP4XHub);
    ///       there a mask that selects none of the model's ports returns false without
    ///       touching anything. Models with a single output ignore the mask, except that
    ///       ext_none returns false on every model.
    /// @note On M5StamP4XHub the mask selects Grove channels: ext_PA is channel 13
    ///       (the I2C port), ext_USB is channel 14 (the USB port) and ext_MAIN is all
    ///       16. The default mask counts as ext_MAIN, so a plain setExtOutput(enable)
    ///       still switches the whole array. The USB-A socket rail is separate; see
    ///       setUsbOutput().
    /// @note On the CoreS3 family (CoreS3 / CoreS3 SE / StackChan), disabling an enabled output blocks for
    ///       about 200 ms (the boost converter is stopped first and the bus is left to discharge before the
    ///       switch-over), and enabling without a battery may block for up to 1 s while the protection check
    ///       waits for the TS reading to settle. Enabling also precharges the bus with short pulses first
    ///       (about 10 ms), so that the empty bus does not pull the PMIC under its DCDC under-voltage
    ///       threshold on a weak USB supply. The switch-over is serialized with setUsbOutput and the
    ///       internal speaker enable, so those may wait for it as well.
    /// @note Core2 v1.1 (AXP2101; a Tough with the AXP2101 takes the same path): while USB
    ///       powers the board, disabling the output does not remove 5 V from the bus; it only
    ///       moves the bus from the boost converter to USB VBUS, so disabling it on USB alone
    ///       gains little. With no battery the switch-over pulls VSYS down for about a
    ///       millisecond, and on a USB supply without enough headroom (e.g. a hub with other
    ///       loads) the ESP32 browns out and resets. The PMIC stays on and the board reboots
    ///       with the output enabled again, so a sketch that unconditionally disables it at
    ///       startup can reboot in a loop on such a supply; disable it only when a battery is
    ///       present. With a battery, or with 5 V supplied on the bus, the transition itself
    ///       does not disturb the board. The PMIC's DCDC under-voltage power-off is disabled
    ///       in begin(); disabling the output re-applies that disable first, so such a dip
    ///       resets the ESP32 instead of latching the PMIC off. If that write fails, disabling
    ///       returns false without touching the output.
    bool setExtOutput(bool enable, ext_port_mask_t port_mask = (ext_port_mask_t)0xFF);

    /// deprecated : Change to "setExtOutput"
    [[deprecated("Change to setExtOutput")]]
    void setExtPower(bool enable, ext_port_mask_t port_mask = (ext_port_mask_t)0xFF) { setExtOutput(enable, port_mask); }

    /// Get power output of the external ports.
    /// @return true=output enabled / false=output disabled
    bool getExtOutput(void);

    /// Set the 5V output of one StampP4X Hub Grove channel.
    /// @param channel Grove channel number 0..15, as printed on the case.
    /// @param enable true=5V on / false=5V off.
    /// @return true if the requested state was reached; false on another board,
    ///         for a channel outside 0..15, or on an I2C failure.
    /// @note Channels 0..11, 13 and 14 are switched by M5IOE1 (active-high EN).
    ///       Channel 12 shares the PM1 charge-enable pin (CHG_EN_PP) and channel
    ///       15 is switched by PM1 GPIO2.
    /// @note setExtOutput() maps its mask onto channels: the default mask and
    ///       ext_MAIN switch all 16 together, ext_PA switches channel 13 (the
    ///       I2C port) only, and ext_USB switches channel 14 (the USB port) only.
    bool setGroveOutput(std::uint8_t channel, bool enable);

    /// Get the requested 5V state of one StampP4X Hub Grove channel.
    /// @return true if the channel is switched on; false otherwise, on another
    ///         board, or for a channel outside 0..15.
    /// @note Reads the output latch, not the measured rail voltage.
    bool getGroveOutput(std::uint8_t channel);

    /// Set power output of the main USB port.
    /// @param enable true=output / false=input
    /// @return true if the requested state was reached.
    /// @note false means a model without the path (see getPowerOutputCaps()), an I2C failure,
    ///       or, on the CoreS3 family, failure to acquire the AW9523 lock.
    /// @attention for M5Stack CoreS3 main USB port.
    /// @attention ※ Not for M5Station/M5Tab external USB.
    bool setUsbOutput(bool enable);

    /// Get power output of the main USB port.
    /// @return true=output enabled / false=output disabled
    /// @attention for M5Stack CoreS3 main USB port.
    /// @attention ※ Not for M5Station/M5Tab external USB.
    bool getUsbOutput(void);

    /// Turn on/off the power LED.
    /// @param brightness 0=OFF: 1~255=ON (Set brightness if possible.)
    void setLed(uint8_t brightness = 255);

    /// all power off.
    /// @note Roller72 enters deep sleep. BtnB (GPIO5) wakes the board.
    ///       Stop the motor task before calling powerOff(), timerSleep() or
    ///       deepSleep(). These shut down the motor, optical switch, RS485,
    ///       LCD and Grove supplies. M5.begin() enables charging by default
    ///       on the next boot.
    /// @note On Roller72, if charging is enabled and in progress when
    ///       powerOff() or deepSleep() is called, VSYS_5V (GPIO47) and the
    ///       charger (GPIO17) are held high so charging continues during
    ///       sleep; otherwise both are held low to cut battery drain into
    ///       the VSYS_5V rail (plugging USB in while sleeping will not start
    ///       charging until the board wakes).
    /// @note Caution: if USB is unplugged while sleeping after entering
    ///       sleep in the charging state, the MCU cannot detect it, so the
    ///       battery keeps slowly draining into the VSYS_5V rail. For
    ///       storage, unplug USB (or call setBatteryCharge(false)) before
    ///       powerOff().
    /// @note PowerHub: the STM32 front-end powers the board off asynchronously. If the
    ///       device is still running about 3 s after the request the call returns, but
    ///       may power off later because the request cannot be cancelled.
    void powerOff(void);

    /// sleep and timer boot. The boot condition can be specified by the argument.
    /// @note Refused if PowerHub accepted an earlier power-off request during this boot.
    /// @param seconds Number of seconds to boot.
    /// @return If this function returns, sleep was not entered and the result is false. Reasons include
    ///         invalid arguments, existing RTC IRQ cleanup failure, RTC setup failure, ESP timer wakeup
    ///         registration failure without an RTC, wake source registration failure, and PC builds.
    ///         Does not return once sleep is entered. Without an RTC the ESP32 timer wakeup is used, except on Tab5.
    /// @note This function owns the ESP timer wake source: it is set for this sleep and disabled
    ///       again when the sleep is cancelled, a previous setting is not restored.
    /// @note PowerHub has no periodic RTC timer; use a date/time overload on those boards.
    /// @note When the ESP timer wakeup cannot be registered the RTC timer is used alone; that
    ///       wakes only boards where the RTC IRQ is wired to a wake route (not an external RTC unit).
    /// @note On Tab5, returns false without sleeping; use timerSleep(time).
    bool timerSleep(int seconds);

    /// sleep and timer boot. The boot condition can be specified by the argument.
    /// @note Refused if PowerHub accepted an earlier power-off request during this boot.
    /// @param time Time to boot. (only minutes and hours can be specified. Ignore seconds)
    /// @return If this function returns, sleep was not entered and the result is false. Reasons include
    ///         invalid arguments, existing RTC IRQ cleanup failure, RTC setup failure,
    ///         wake source registration failure, and PC builds.
    ///         Does not return once sleep is entered.
    /// @note The RTC alarm wakes only boards where its IRQ is wired to a wake route;
    ///       an alarm from an external RTC unit does not wake the board.
    /// @note An ESP timer wake-up left by an earlier sleep is disabled and not restored.
    /// @note PowerHub: the STM32 front-end arms the alarm and powers off asynchronously; the call
    ///       spends about 0.75 s before the power-off request (alarm programming is paced at
    ///       50 ms per register write, then 0.5 s settle) and up to 3 s waiting for the power to drop.
    ///       It may power off later because the request cannot be cancelled; the alarm remains armed.
    /// @attention CoreInk and M5Paper can't alarm boot because it can't be turned off while connected to USB.
    /// @attention CoreInk と M5Paper は USB接続中はRTCタイマー起動が出来ない。;
    bool timerSleep(const rtc_time_t& time);

    /// sleep and timer boot. The boot condition can be specified by the argument.
    /// @note Refused if PowerHub accepted an earlier power-off request during this boot.
    /// @param date Date to boot. (only date and weekDay can be specified. Ignore year and month)
    /// @param time Time to boot. (only minutes and hours can be specified. Ignore seconds)
    /// @return If this function returns, sleep was not entered and the result is false. Reasons include
    ///         invalid arguments, existing RTC IRQ cleanup failure, RTC setup failure,
    ///         wake source registration failure, and PC builds.
    ///         Does not return once sleep is entered.
    /// @note The RTC alarm wakes only boards where its IRQ is wired to a wake route;
    ///       an alarm from an external RTC unit does not wake the board.
    /// @note An ESP timer wake-up left by an earlier sleep is disabled and not restored.
    /// @note PowerHub: the call spends about 0.75 s before the asynchronous power-off request
    ///       (paced alarm writes, then 0.5 s settle) and up to 3 s waiting for the power to drop.
    ///       It may power off later because the request cannot be cancelled; the alarm remains armed.
    /// @attention CoreInk and M5Paper can't alarm boot because it can't be turned off while connected to USB.
    /// @attention CoreInk と M5Paper は USB接続中はRTCタイマー起動が出来ない。;
    bool timerSleep(const rtc_date_t& date, const rtc_time_t& time);

    /// Value for micro_seconds of deepSleep / lightSleep, meaning "sleep without a timer wakeup".
    /// The device sleeps until a wakeup pin or another wakeup source is triggered.
    static constexpr std::uint64_t sleep_no_timer = ~0ull;

    /// ESP32 deepsleep
    /// @param micro_seconds Number of micro seconds to wakeup. 0 = do not sleep. sleep_no_timer = no timer wakeup.
    /// @param touch_wakeup Enable wakeup by the wakeup pin of the device, if it has one.
    /// @attention Waking up from deep sleep restarts the program from the beginning.
    /// @note On Roller72, touch_wakeup selects BtnB. See powerOff() for rail behavior.
    void deepSleep(std::uint64_t micro_seconds = sleep_no_timer, bool touch_wakeup = true);

    /// ESP32 lightsleep
    /// @param micro_seconds Number of micro seconds to wakeup. 0 = do not sleep. sleep_no_timer = no timer wakeup.
    /// @param touch_wakeup Enable wakeup by the wakeup pin of the device, if it has one.
    /// @note If EXT0 was used for the wakeup pin, it is disabled on return so
    ///       a later sleep does not inherit it.
    void lightSleep(std::uint64_t micro_seconds = sleep_no_timer, bool touch_wakeup = true);

    /// Get the estimated remaining battery level.
    /// @return 0-100 [%], -1 on read error or absent/undetermined battery (on paths that report it),
    ///         or -2 when the board has no battery by design or battery level is unsupported.
    /// @note On PC builds (M5UNIFIED_PC_BUILD), this returns 100 unconditionally.
    ///       AXP2101 returns the PMIC fuel-gauge register (0-100, or -1 on I2C failure or
    ///       out-of-range value) and IP5306 returns 25% steps.
    ///       All other battery-equipped boards estimate the level from the instantaneous cell
    ///       terminal voltage (2S packs are divided by 2) using a piecewise-linear 1S 4.2 V Li-Po
    ///       curve (3300 mV = 0%, 3500 mV = 10%, 3600 mV = 20%, 4100 mV = 100%) without charge or
    ///       load compensation. Readings tend to be higher while charging and lower under heavy load,
    ///       and 100% does not guarantee charge completion (check
    ///       getChargeState() == charge_state_t::full on models where
    ///       canReport(charge_state_t::full) is true).
    ///       I2C and ESP-IDF ADC read failures return -1, while the Arduino ADC path
    ///       (analogReadMilliVolts) cannot distinguish a read failure from 0 mV. An absent
    ///       battery that reads as 0 mV may still return 0 instead of -1 on paths without
    ///       battery-presence detection (such as ADC, AXP192, INA226 Tab5/Tab5X, PowerHub,
    ///       or AW32001/BQ27220); do not use getBatteryLevel() to detect battery presence.
    std::int32_t getBatteryLevel(void);

    /// set battery charge enable.
    /// @param enable true=enable / false=disable
    /// @return true if the path exists and every required write and cleanup step succeeded.
    /// @note false means the request could not be confirmed: the path is missing,
    /// a communication failed, or a step after the write failed. The setting may
    /// or may not have been applied.
    bool setBatteryCharge(bool enable);

    /// set battery charge current
    /// @param max_mA milli ampere.
    /// @param applied_mA optional. receives the step that was applied.
    /// @return true if the path exists and every required configuration step succeeded.
    /// @note false means the request could not be confirmed. The path may be missing
    /// or a communication may have failed; the setting may or may not have been applied.
    /// @note The highest step not exceeding max_mA is selected; a request below
    /// the lowest step is clamped up to it instead of being rejected. 0 is not a
    /// step: use setBatteryCharge(false) to stop charging.
    /// @note applied_mA is left untouched when false is returned.
    /// @note CoreMatrix selects 180 mA below 650 mA, otherwise 650 mA.
    /// @note ToughC5 selects 180 mA below 650 mA, otherwise 650 mA.
    /// @note 0 is not a step: where a current path exists it selects the
    /// lowest one, and a warning is logged once. Use setBatteryCharge(false)
    /// to stop charging.
    /// @note Tab5 / Tab5X select 500 mA below 1000 mA, otherwise 1000 mA.
    /// @note StampS3Bat selects 200 mA below 650 mA, otherwise 650 mA.
    /// @attention Returns false on models without a current control path; see
    /// getChargeControlCaps(). The M5Stack with a non-I2C IP5306 also returns false.
    bool setChargeCurrent(std::uint16_t max_mA, std::uint16_t* applied_mA = nullptr);

    /// set battery charge voltage
    /// @param max_mV milli volt.
    /// @param applied_mV optional. receives the step that was applied.
    /// @return true if the path exists and the write succeeded.
    /// @note false means the request could not be confirmed. The path may be missing
    /// or a communication may have failed; the setting may or may not have been applied.
    /// @note The step selection rule is the same as setChargeCurrent.
    /// @note applied_mV is left untouched when false is returned.
    /// @note IP5306 steps and applied_mV are nominal values. The chip charges
    ///       at that value plus 28 mV for 4.2 V, or plus 14 mV for other steps.
    /// @attention Returns false on models without a voltage control path; see
    /// getChargeControlCaps(). The M5Stack with a non-I2C IP5306 also returns false.
    bool setChargeVoltage(std::uint16_t max_mV, std::uint16_t* applied_mV = nullptr);

    /// Get which charge control paths this model provides.
    /// @return bitmask of charge_control_capability_t. 0 = no control path,
    /// which is also what is returned before M5.begin() has completed.
    /// Paths refused because PMIC identification failed are not advertised.
    /// @note Only the set side is declared here; there is no readback getter
    /// yet, so no readback capability is advertised.
    std::uint8_t getChargeControlCaps(void);

    /// Get the battery charge state.
    /// @return a single charge_state_t value. Never a set.
    /// @note The idiom is a set test on both sides:
    /// @code
    ///   auto s = M5.Power.getChargeState();
    ///   if      (charge_states_any_charging.contains(s))     { /* charging */ }
    ///   else if (charge_states_any_not_charging.contains(s)) { /* not charging (how detailed depends on the model) */ }
    ///   else                                                 { /* could not be obtained */ }
    /// @endcode
    /// Comparing against a single value ( s == charge_state_t::not_charging )
    /// is model dependent and breaks silently when a model learns to report a
    /// more detailed state, so both branches use a set.
    /// @attention The last branch merges four different reasons:
    /// not_initialized (called too early) / io_error (not readable right now) /
    /// undetermined (not enough evidence) / unsupported (model can never tell).
    /// Look at the value itself to tell them apart.
    charge_state_t getChargeState(void);

    /// Get the set of states this model can report.
    /// @return The reportable states, or an empty set before M5.begin() completes,
    ///         on unsupported models, or while the PMIC identity is unconfirmed.
    /// @note For these three cases getChargeState() returns not_initialized / unsupported / io_error, respectively.
    /// @note Once the PMIC is identified, a communication failure is reported
    /// as io_error and never shrinks the set. If all AXP192 / AXP2101 chip-ID
    /// probes failed during M5.begin(), an explicit M5.Power.begin() with a
    /// positive ID makes the reportable set available.
    charge_state_set_t getChargeStateCaps(void);

    /// @return true if the reportable state set contains the state.
    bool canReport(charge_state_t state);

    /// Get whether the battery is currently charging or not.
    /// @return true only while charging. Everything else - full, disabled,
    /// unknown, and a failed read - returns false.
    /// @note This is charge_states_any_charging.contains(getChargeState()).
    /// @attention Always false on models that cannot report charging; see
    /// canReport(charge_state_t::charging). The M5Stack with a non-I2C IP5306
    /// also returns false (io_error).
    bool isCharging(void);

    /// Get whether a battery is attached.
    /// @note The existing sentinels of getBatteryVoltage() (0 / -1) are kept
    /// unchanged for compatibility; this is the typed way to ask.
    battery_presence_t getBatteryPresence(void);

    /// Get VBUS voltage
    /// @return VBUS voltage [mV] / -1=not supported model
    /// @attention Only for models with AXP192, AXP2101, or M5PM1 VBUS monitoring
    int16_t getVBUSVoltage(void);

    /// Get battery voltage
    /// @return battery voltage [mV]
    /// @attention Models with battery detection ( ex. CoreMatrix , ToughC5 )
    /// return 0 when no battery is attached and -1 while the presence has
    /// not been determined yet (shortly after boot).
    int16_t getBatteryVoltage(void);

    /// get battery current
    /// @return battery current [mA] ( +=charge / -=discharge )
    /// @attention This reading comes from the hardware of the board: an AXP192, or a
    /// dedicated current sense IC ( ex. Core2 v1.1 , M5Tab5 , M5PowerHub ).
    /// Boards without either of them return 0.
    int32_t getBatteryCurrent(void);

    /// Get Ext Port voltage
    /// @return Ext voltage [mV]
    float getExtVoltage(ext_port_mask_t port_mask);

    /// get Ext Port current
    /// @return Ext current [mA] ( +=charge / -=discharge )
    float getExtCurrent(ext_port_mask_t port_mask);

    /// Get Power Key Press condition.
    /// @return 0=none / 1=long pressed / 2=short clicked / 3=both
    /// @attention Only for models with AXP192, AXP2101, or M5PM1.
    /// @attention M5PM1 reports only 0 or 2.
    /// @attention Once this function is called, the value is reset to 0, and the next time it is pressed on, the value changes.
    uint8_t getKeyState(void);

    /// Set the configuration of the external port bus.
    /// @param config Configuration of the external port bus.
    /// @return true if the configuration was written.
    /// @note false means a model without the path (see getPowerOutputCaps()) or an I2C failure.
    /// @attention for M5PowerHub.
    bool setExtPortBusConfig(const ext_port_bus_t& config);

    /// Operate the vibration motor
    /// @param level Vibration strength of the motor. (0=stop)
    /// @return true if the requested level was applied.
    /// @note false means a model without a motor (see getPowerOutputCaps()) or an I2C failure.
    /// @note A nonzero level is clamped to the rail minimum: 1800 mV on AXP192
    ///       LDO3 and 500 mV on AXP2101 DLDO1.
    bool setVibration(uint8_t level);

    /// Get which power output paths this model provides.
    /// @return bitmask of power_output_capability_t. 0 = no output path, or M5.begin() has not completed yet.
    /// Paths refused because PMIC identification failed are not advertised.
    /// @note A set bit says the path exists, not that a call on it will succeed:
    ///       the setters still return false on an I2C failure or a cancelled request.
    std::uint8_t getPowerOutputCaps(void);

    pmic_t getType(void) const { return _pmic; }

#if defined (CONFIG_IDF_TARGET_ESP32S3)

    AXP2101_Class Axp2101;
    M5PM1_Class M5pm1;
    INA226_Class Ina226 = { 0x40 };

#elif defined (CONFIG_IDF_TARGET_ESP32C3)
#elif defined (CONFIG_IDF_TARGET_ESP32C6)

    AW32001_Class Aw32001;
    BQ27220_Class Bq27220;

#elif defined (CONFIG_IDF_TARGET_ESP32C61)
    M5PM1_Class M5pm1;

#elif defined (CONFIG_IDF_TARGET_ESP32P4)
    M5PM1_Class M5pm1;
    INA226_Class Ina226 = { 0x41 };

#else

    AXP2101_Class Axp2101;
    AXP192_Class Axp192;
    IP5306_Class Ip5306;
    // secondery INA3221 for M5Station.
    INA3221_Class Ina3221[2] = { { 0x40 }, { 0x41 } };

#if defined (CONFIG_IDF_TARGET_ESP32C5)
    M5PM1_Class M5pm1;
#endif

#endif

  private:
    /// CoreS3 family: AW9523 bit operations in the same critical section as setExtOutput /
    /// setUsbOutput (for speaker control)
    static void _core_s3_aw9523_bit(uint8_t reg, uint8_t mask, bool on);
    /// Battery current with I2C error reporting, for the boards whose charge
    /// state is decided by the current. @return false = not readable / no path.
    bool _readBatteryCurrent(std::int32_t* mA);
    /// The state procedure itself. getChargeState() wraps it with the check
    /// that the answer is one of the advertised capabilities.
    charge_state_t _getChargeState(void);
    std::int32_t _getBatteryAdcRaw(void);
    /// Battery ADC reading with error reporting.
    /// @return false if mv is null, ADC is unavailable on the build target, or ESP-IDF
    ///         ADC read fails (mv is left untouched). On the Arduino ADC path
    ///         (M5UNIFIED_BATADC_USE_ARDUINO), analogReadMilliVolts() cannot distinguish
    ///         a read failure from 0 mV, so this returns true whenever mv is non-null.
    bool _readBatteryAdcRaw(std::int32_t* mv);
    bool _disableEspTimerWakeup(void);
    /// withTimer: wake by an RTC IRQ is expected (an RTC timer/alarm was armed).
    bool _powerOff(bool withTimer);
    /// rtc_armed: false = no RTC wake-up was armed (ESP timer only), so the RTC IRQ pin is not registered.
    bool _timerSleep(bool rtc_armed = true);

#if defined (CONFIG_IDF_TARGET_ESP32S3)
#if !defined (M5UNIFIED_PC_BUILD)
    static void _releaseRoller72SleepHolds(void);
#endif
    /// Roller72 deep sleep entry: prepare peripherals and held power enables, arm the wake sources
    /// (GPIO5 key and/or ESP timer) and enter deep sleep. A failed INA226/BMI270 power-down over
    /// I2C only logs a warning and sleep proceeds; false is returned without sleeping only when a
    /// wake source or GPIO hold fails or the entry is cancelled. timer_keep leaves the TIMER wake
    /// source as configured; otherwise timer_us == 0 disables it, and any other value arms it.
    bool _roller72DeepSleep(std::uint64_t timer_us, bool timer_keep, bool keys_wake);
#endif

#if defined (CONFIG_IDF_TARGET_ESP32C5) || defined (CONFIG_IDF_TARGET_ESP32C61)
    /// Check whether a battery is actually attached (non-blocking).
    /// @param io_ok optional. receives false if any read of this evaluation failed.
    /// @return 1=present / 0=absent / -1=not yet determined (cached across failed reads)
    std::int8_t _batteryPresent(bool* io_ok = nullptr);
    /// Drop the transient presence evidence (streak, sample baseline, counters); the verdict is kept.
    void _bp_dropEvidence(void);
    /// Read the raw charger CHG_STAT line. @return false=not readable
    bool _readChargeStat(bool* level);
    /// Whether the VBAT node is confirmed collapsed (false when unreadable).
    /// @param io_ok optional. receives false when the node state could not be read.
    bool _vbatNodeDown(bool* io_ok = nullptr);
    /// CHG_STAT behind the battery presence gate. (ToughC5 / CoreMatrix)
    charge_state_t _chargeStateFromChgStat(void);
    /// Battery presence. -1 = not yet determined.
    std::int8_t _batt_present = -1;
    /// Tick when charging last stopped (0 = at reset, which clears PWR_CFG).
    std::uint32_t _chg_off_ms = 0;
    /// Presence sampling state: last VBAT sample, CHG_STAT low since,
    /// and evidence counters. 0 in the tick fields = no sample yet.
    std::uint16_t _bp_last_mv = 0;
    std::uint32_t _bp_last_ms = 0;
    std::uint32_t _bp_chg_low_ms = 0;
    std::uint8_t _bp_stable = 0;
    std::uint8_t _bp_unstable = 0;
    std::uint8_t _bp_low = 0;
#endif

    /// Release the wakeup pin so that it can be asserted again while sleeping.
    /// @return true if the pin is released ( high ).
    bool _releaseWakeupPin(std::uint_fast8_t wakeup_pin, bool* clear_comm_ok = nullptr);
    float _readExtValue(ext_port_mask_t port_mask, bool is_voltage);

    float _adc_ratio = 0;
    /// true once M5Unified::begin() has completed (set there, not in
    /// Power_Class::begin()). _pmic alone cannot tell a pmic_unknown model
    /// from a not yet initialized one.
    bool _initialized = false;
    enum class identity_state_t : std::uint8_t
    { not_probed   ///< no chip-ID probe has run; some models determine the PMIC by board ID
    , settled      ///< a probe answered with a positive chip ID (AXP192 / AXP2101 boards)
    , unconfirmed  ///< every chip-ID probe failed: the board default is provisional (see begin())
    };
    identity_state_t _identity_state = identity_state_t::not_probed;
    std::uint8_t _wakeupPin = 255;
    std::uint8_t _rtcIntPin = 255;
    bool _poweroff_requested = false;  ///< latched for this boot once PowerHub accepts a power-off request
    pmic_t _pmic = pmic_t::pmic_unknown;
#if !defined (M5UNIFIED_PC_BUILD)
    uint8_t _batAdcCh;
    uint8_t _batAdcUnit;
    uint8_t _batAdcPin = 255;
#endif
  };
}

#endif
