// Copyright (c) M5Stack. All rights reserved.
// Licensed under the MIT license. See LICENSE file in the project root for full license information.

#ifndef __M5UNIFIED_HPP__
#define __M5UNIFIED_HPP__

#include "utility/m5unified_common.h"

#if __has_include(<sdkconfig.h>)
#include <sdkconfig.h>
#endif

// If you want to use a set of functions to handle SD/SPIFFS/HTTP,
//  please include <SD.h>,<SPIFFS.h>,<HTTPClient.h> before <M5GFX.h>
// #include <SD.h>
// #include <SPIFFS.h>
// #include <HTTPClient.h>

#include <M5GFX.h>

namespace m5
{
  using board_t = m5gfx::board_t;
  using touch_point_t = m5gfx::touch_point_t;

  enum pin_name_t
  {
    in_i2c_scl,
    in_i2c_sda,
    port_a_pin1,   port_a_scl = port_a_pin1,  ex_i2c_scl = port_a_pin1,
    port_a_pin2,   port_a_sda = port_a_pin2,  ex_i2c_sda = port_a_pin2,
    port_b_pin1,   port_b_in  = port_b_pin1,
    port_b_pin2,   port_b_out = port_b_pin2,
    port_c_pin1,   port_c_rxd = port_c_pin1,
    port_c_pin2,   port_c_txd = port_c_pin2,
    port_d_pin1,   port_d_rxd = port_d_pin1,  port_b2_pin1 = port_d_pin1, // b2,c2 for M5Station
    port_d_pin2,   port_d_txd = port_d_pin2,  port_b2_pin2 = port_d_pin2,
    port_e_pin1,   port_e_rxd = port_e_pin1,  port_c2_pin1 = port_e_pin1,
    port_e_pin2,   port_e_txd = port_e_pin2,  port_c2_pin2 = port_e_pin2,
    sd_mmc_clk,    sd_spi_sclk = sd_mmc_clk,
    sd_mmc_cmd,    sd_spi_copi = sd_mmc_cmd,  sd_spi_mosi = sd_mmc_cmd,
    sd_mmc_d0,     sd_spi_cipo = sd_mmc_d0,  sd_spi_miso = sd_mmc_d0,
    sd_mmc_d1,
    sd_mmc_d2,
    sd_mmc_d3,     sd_spi_cs   = sd_mmc_d3,  sd_spi_ss   = sd_mmc_d3,
    rgb_led,
    power_hold,
    mbus_pin1, mbus_pin2, mbus_pin3, mbus_pin4, mbus_pin5,
    mbus_pin6, mbus_pin7, mbus_pin8, mbus_pin9, mbus_pin10,
    mbus_pin11, mbus_pin12, mbus_pin13, mbus_pin14, mbus_pin15,
    mbus_pin16, mbus_pin17, mbus_pin18, mbus_pin19, mbus_pin20,
    mbus_pin21, mbus_pin22, mbus_pin23, mbus_pin24, mbus_pin25,
    mbus_pin26, mbus_pin27, mbus_pin28, mbus_pin29, mbus_pin30,
    pin_name_max,
  };
};

#include "gitTagVersion.h"
#include "utility/RTC_Class.hpp"
#include "utility/Button_Class.hpp"
#include "utility/Power_Class.hpp"
#include "utility/Speaker_Class.hpp"
#include "utility/Buzzer_Class.hpp"
#include "utility/Mic_Class.hpp"
#include "utility/Touch_Class.hpp"
#include "utility/Log_Class.hpp"
#include "utility/LED_Class.hpp"
#include "utility/IMU_Class.hpp"
#include "utility/IOExpander_Base.hpp"

#include <memory>
#include <vector>

namespace m5
{
  using touch_detail_t = Touch_Class::touch_detail_t;

  // RTC8563_Class has been discontinued and replaced with RTC_Class.
  // This is a temporary measure for derived libraries. (e.g.M5DinMeter)
  // deprecated but kept for backward compatibility.
  using RTC8563_Class = RTC_Class;

  class M5Unified
  {
    // The IO expanders must outlive Buzzer's PWM shutdown.
    std::unique_ptr<IOExpander_Base> _io_expander[2];

  public:
    // Suppress deprecated-member initialization in the implicit constructor;
    // sketch accesses outside this definition still receive warnings.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
    struct config_t
    {
#if defined ( ARDUINO )

      /// use "Serial" begin. (0=disabled / Usually 115200 is used.)
      /// When this value is not 0, Serial.begin is executed.
      uint32_t serial_baudrate = 0;

#endif

      union
      {
        struct
        {
          uint8_t module_display : 1;
          uint8_t module_rca : 1;
          uint8_t hat_spk : 1;
          uint8_t atomic_spk : 1;
          uint8_t hat_spk2 : 1;
          uint8_t atomic_echo : 1;
          uint8_t reserve : 2;
        } external_speaker;
        uint8_t external_speaker_value = 0x00;
      };

      union
      {
        struct
        {
          uint16_t module_display : 1;
          uint16_t atom_display : 1;
          uint16_t unit_oled : 1;
          uint16_t unit_mini_oled : 1;
          uint16_t unit_lcd : 1;
          uint16_t unit_glass : 1;
          uint16_t unit_glass2 : 1;
          uint16_t unit_rca : 1;
          uint16_t module_rca : 1;
          uint16_t unit_poep4_display_out : 1;
          uint16_t reserve : 6;
        } external_display;
        uint16_t external_display_value = 0xFFFF;
      };

      /// Clear the screen when startup.
      bool clear_display = true;

      /// 5V output to external port.
      bool output_power  = true;

      /// use PMIC(AXP192) pek for M5.BtnPWR.
      bool pmic_button   = true;

      /// use internal IMU.
      bool internal_imu  = true;

      /// use internal RTC.
      bool internal_rtc  = true;

      /// use the microphone.
      bool internal_mic  = true;

      /// use the speaker.
      bool internal_spk  = true;

      /// use Unit Accel & Gyro.
      bool external_imu  = false;

      /// use Unit RTC.
      bool external_rtc  = false;

      /// Turn off the IRQ bit of the RTC at startup.
      /// When false, a PCF8563 timer set by M5.Rtc.setTimerIRQ() or M5.Power.timerSleep(seconds)
      /// before the reboot keeps running (clearIRQ() alone does not stop it);
      /// stop it with M5.Rtc.setTimerIRQ(0) or M5.Rtc.disableIRQ().
      bool disable_rtc_irq = true;

      /// system LED brightness (0=off / 255=max) (※ not RGBcolorLED)
      uint8_t led_brightness = 0;

      /// Explicit override when detection cannot confirm a board; unknown uses
      /// the detector's candidate, then the build and chip defaults.
      board_t fallback_board = board_t::board_unknown;

      union
      {
        uint8_t external_spk = 0;
        [[deprecated("Change to external_speaker")]]
        struct
        {
          uint8_t enabled : 1;
          uint8_t omit_atomic_spk : 1;
          uint8_t omit_spk_hat : 1;
          uint8_t reserve : 5;
        } external_spk_detail;
      };

#if defined ( __M5GFX_M5ATOMDISPLAY__ )
      M5AtomDisplay::config_t atom_display;
#endif
#if defined ( __M5GFX_M5MODULEDISPLAY__ )
      M5ModuleDisplay::config_t module_display;
#endif
#if defined ( __M5GFX_M5MODULERCA__ )
      M5ModuleRCA::config_t module_rca;
#endif
#if defined ( __M5GFX_M5UNITGLASS__ )
      M5UnitGLASS::config_t unit_glass;
#endif
#if defined ( __M5GFX_M5UNITGLASS2__ )
      M5UnitGLASS2::config_t unit_glass2;
#endif
#if defined ( __M5GFX_M5UNITOLED__ )
      M5UnitOLED::config_t unit_oled;
#endif
#if defined ( __M5GFX_M5UNITMINIOLED__ )
      M5UnitMiniOLED::config_t unit_mini_oled;
#endif
#if defined ( __M5GFX_M5UNITLCD__ )
      M5UnitLCD::config_t unit_lcd;
#endif
#if defined ( __M5GFX_M5UNITPOEP4DISPLAYOUT__ )
      M5UnitPoEP4DisplayOut::config_t unit_poep4_display_out;
      M5UnitPoEP4DisplayOut::config_t unit_poep4_hdmi __attribute__((deprecated("Use unit_poep4_display_out")));
#endif
#if defined ( __M5GFX_M5UNITRCA__ )
      M5UnitRCA::config_t unit_rca;
#endif
    };
#pragma GCC diagnostic pop

    M5GFX Display;  // setPrimaryされたディスプレイのインスタンス
    M5GFX &Lcd = Display;

    IMU_Class Imu;
    Log_Class Log;
    Power_Class Power;
    RTC_Class Rtc;
    Touch_Class Touch;
    Speaker_Class Speaker;
    Buzzer_Class Buzzer;
    Mic_Class Mic;
    LED_Class Led;

/*
  /// List of available buttons:
  M5Stack BASIC/GRAY/GO/FIRE:  BtnA,BtnB,BtnC
  M5Stack Core2:               BtnA,BtnB,BtnC,BtnPWR
  M5Stick C/CPlus:             BtnA,BtnB,     BtnPWR
  M5Stick CoreInk:             BtnA,BtnB,BtnC,BtnPWR,BtnEXT
  M5Paper:                     BtnA,BtnB,BtnC
  M5Station:                   BtnA,BtnB,BtnC,BtnPWR
  M5Tough:                                    BtnPWR
  M5ATOM:                      BtnA
*/
    Button_Class &BtnA = _buttons[0];
    Button_Class &BtnB = _buttons[1];
    Button_Class &BtnC = _buttons[2];
    Button_Class &BtnEXT = _buttons[3];  // CoreInk top button
    Button_Class &BtnPWR = _buttons[4];  // CoreInk power button / AXP192 power button

    /// for internal I2C device
    I2C_Class& In_I2C = m5::In_I2C;

    /// for external I2C device (Port.A)
    I2C_Class& Ex_I2C = m5::Ex_I2C;


    static int8_t getPin(pin_name_t name) { return _get_pin_table[name]; }
    static bool hasSD(void) { return getPin(pin_name_t::sd_mmc_clk) >= 0; }
    static bool hasSDMMC(void) { return getPin(pin_name_t::sd_mmc_d1) >= 0; }

    Button_Class& getButton(size_t index) { return _buttons[index]; }

    Button_Class& Buttons(size_t index) { return getButton(index); }

    M5GFX& getDisplay(size_t index);

    M5GFX& Displays(size_t index) { return getDisplay(index); }

    std::size_t getDisplayCount(void) const { return this->_displays.size(); }

    std::size_t addDisplay(M5GFX& dsp);

    // Get the display index of the type matching the argument.
    // Returns -1 if not found.
    int32_t getDisplayIndex(m5gfx::board_t board);

    int32_t getDisplayIndex(std::initializer_list<m5gfx::board_t> board_list);

    // Designates the display of the specified index as PrimaryDisplay.
    bool setPrimaryDisplay(std::size_t index);

    // Find a display that matches the specified display type and designate it as PrimaryDisplay.
    // Multiple display types can be specified in the initializer list.
    bool setPrimaryDisplayType(std::initializer_list<m5gfx::board_t> board_list);

    // Find a display that matches the specified display type and designate it as PrimaryDisplay.
    bool setPrimaryDisplayType(m5gfx::board_t board) { return setPrimaryDisplayType( { board } ); };

    /// Set the display to show logs.
    void setLogDisplayIndex(size_t index);

    void setLogDisplayType(std::initializer_list<m5gfx::board_t> board_list);

    void setLogDisplayType(m5gfx::board_t board) { setLogDisplayType( { board } ); };

    /// milli seconds at the time the update was called
    std::uint32_t getUpdateMsec(void) const { return _updateMsec; }

    static inline config_t config(void)
    {
      return config_t();
    }

    static inline void delay(uint32_t msec)
    {
#if defined (ESP_PLATFORM)
      vTaskDelay( msec / portTICK_PERIOD_MS );
#else
      SDL_Delay(msec);
#endif
    }

    static inline uint32_t millis(void)
    {
      return m5gfx::millis();
    }

    static inline uint32_t micros(void)
    {
      return m5gfx::micros();
    }

    /// get the board type of the runtime environment.
    /// @return board type
    board_t getBoard(void) const { return _board; }

    /// To call this function in a loop function.
    virtual void update(void);

    /// Perform initialization process at startup.
    void begin(void)
    {
      config_t cfg;
      begin(cfg);
    }

    /// Perform initialization process at startup.
    /// ※ This method must not be "virtual"
    /// (the definition of config_t may differ between compilations, which could result in memory corruption).
    void begin(config_t cfg)
    {
      // Allow begin execution only once.
      if (_board != m5gfx::board_t::board_unknown) { return; }

#if defined ( CONFIG_IDF_TARGET_ESP32S3 )
#if !defined (M5UNIFIED_PC_BUILD)
      // Roller72 holds LCD_EN low in deep sleep. Release it before Display.init()
      // probes the panel, while the board type is still unknown.
      Power._releaseRoller72SleepHolds();
#endif
      // Power Hold pin for Capsule/Dial/DinMeter/AirQ.
      // Asserted before the board is known (those boards would power off otherwise).
      // Boards where GPIO46 is exposed to the application (camera VSYNC on CoreS3, camera data on
      // AtomS3R Cam, header pin on StampS3 / AtomS3R Ext) and StampS3Mini get the pad restored
      // once the board is known, and boards using it as the microphone data input or the speaker
      // amplifier enable get it released as an input, see below.
      // Skipped when the application already ran Display.init(): GPIO46 may then carry the display
      // bus (StopWatch QSPI io2), which this output would overwrite. The hold is applied below,
      // once the pin map is known, only on boards that use GPIO46 as their power hold.
#if defined (BOARD_ID) && ((BOARD_ID + 0) > 0)
      // A fixed board can use GPIO46 for its display rather than power hold.
      const bool gpio46_hold = Display.getBoard() == board_t::board_unknown
                           && _get_power_hold_pin(static_cast<board_t>(BOARD_ID)) == GPIO_NUM_46;
#else
      const bool gpio46_hold = (Display.getBoard() == m5gfx::board_t::board_unknown);
#endif
      m5gfx::gpio::pin_backup_t gpio46_backup(GPIO_NUM_46);
      if (gpio46_hold)
      {
        m5gfx::gpio_hi(GPIO_NUM_46);
        m5gfx::pinMode(GPIO_NUM_46, m5gfx::pin_mode_t::output);
      }
#endif

      m5gfx::detect_config_t detect_config;
      detect_config.fallback_board = cfg.fallback_board;
      // A positive BOARD_ID fixes the device to its board_t value in M5Unified.
#if defined (BOARD_ID) && ((BOARD_ID + 0) > 0)
      detect_config.fixed_board = static_cast<board_t>(BOARD_ID);
#endif
      Display.setDetectConfig(detect_config);
      auto brightness = Display.getBrightness();
      Display.setBrightness(0);
      bool res = false;
      if (cfg.clear_display) {
        res = Display.init();
      } else {
        res = Display.init_without_reset(false);
      }
      const auto fixed_board = Display.getFixedBoard();
      auto board = fixed_board != board_t::board_unknown ? fixed_board : Display.getBoard();
      bool board_detected = (board != board_t::board_unknown);
      if (fixed_board != board_t::board_unknown)
      {
        // Accepted firmware identity survives display startup failure.
        if (cfg.fallback_board != board_t::board_unknown && cfg.fallback_board != fixed_board)
        {
          Log(ESP_LOG_WARN, "fallback board:%u ignored for fixed board:%u",
              static_cast<unsigned>(cfg.fallback_board), static_cast<unsigned>(fixed_board));
        }
      }
      else if (!board_detected)
      {
        board = cfg.fallback_board;
        if (board == board_t::board_unknown) { board = Display.getCandidateBoard(); }
        if (board == board_t::board_unknown) { board = _default_fallback_board(); }
      }
      _board = board;
#if defined (CONFIG_IDF_TARGET_ESP32S3)
      if (board == board_t::board_M5DualKey)
      {
        // Keep DualKey switch pins released regardless of how it was selected.
        m5gfx::pinMode(GPIO_NUM_7, m5gfx::pin_mode_t::input);
        m5gfx::pinMode(GPIO_NUM_8, m5gfx::pin_mode_t::input);
      }
#endif
      _setup_pinmap(board);
#if defined ( CONFIG_IDF_TARGET_ESP32S3 )
      if (!gpio46_hold && getPin(pin_name_t::power_hold) == GPIO_NUM_46)
      {
        m5gfx::gpio_hi(GPIO_NUM_46);
        m5gfx::pinMode(GPIO_NUM_46, m5gfx::pin_mode_t::output);
      }
      // Restore GPIO46 on boards exposing it to the application, including
      // candidates and package defaults, and release it on boards using it as the
      // microphone input or the speaker amplifier enable. Power hold and display bus pins
      // configured by Display.init() retain their state.
      switch (gpio46_hold ? board : board_t::board_unknown)
      {
      case board_t::board_M5StackCoreS3:
      case board_t::board_M5StackCoreS3SE:
      case board_t::board_M5StackChan:
      case board_t::board_M5AtomS3RCam:
      case board_t::board_M5AtomS3RExt:
      case board_t::board_M5StampS3:
      case board_t::board_M5StampS3Bat:
      case board_t::board_M5StampS3Mini:
      case board_t::board_M5Roller72:
        gpio46_backup.restore();
        break;
      // GPIO46 is the microphone data input (ES8311 ASDOUT on Cardputer ADV, PDM microphone
      // data on Cardputer / PaperMono). Release it as an input rather than restoring the saved
      // state, which may still be the output left by a previous run after a software reset.
      // The pull-down matches the reset default of GPIO46.
      // On PaperColor GPIO46 is the speaker amplifier enable (active high, pulled down on the
      // board); releasing it keeps the amplifier off until the speaker is started.
      case board_t::board_M5Cardputer:
      case board_t::board_M5CardputerADV:
      case board_t::board_M5PaperMono:
      case board_t::board_M5PaperColor:
        m5gfx::pinMode(GPIO_NUM_46, m5gfx::pin_mode_t::input_pulldown);
        break;
      default:
        break;
      }
#endif
      _setup_i2c(board);
      _setup_led(board);
      if (res && getDisplayCount() == 0) {
        addDisplay(Display);
      }

#if defined ( __M5GFX_M5ATOMDISPLAY__ )
      if (cfg.external_display.atom_display) {
#if defined (CONFIG_IDF_TARGET_ESP32S3)
        if (_board == board_t::board_M5AtomS3 || _board == board_t::board_M5AtomS3Lite || _board == board_t::board_M5AtomS3R || _board == board_t::board_M5AtomS3RCam || _board == board_t::board_M5AtomS3RExt || _board == board_t::board_M5AtomVoiceS3R)
#elif !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32)
        if (_board == board_t::board_M5AtomLite || _board == board_t::board_M5AtomMatrix || _board == board_t::board_M5AtomVoice || _board == board_t::board_M5AtomPsram)
#else
        if (false)
#endif
        {
          M5AtomDisplay dsp(cfg.atom_display);
          if (dsp.init_without_reset()) {
            addDisplay(dsp);
          }
        }
      }
#endif

      _begin(cfg);


      // Unit PoEP4 / PoEP4X have no built-in LCD; attach their LT8912B Display Out as a board display.
#if defined ( __M5GFX_M5UNITPOEP4DISPLAYOUT__ )
      if (cfg.external_display.unit_poep4_display_out
       && (_board == board_t::board_M5UnitPoEP4 || _board == board_t::board_M5UnitPoEP4X)
       && getDisplayCount() == 0)
      {
        auto& display_out_cfg = _select_poep4_display_out_config(cfg);
        // The bridge sits on the internal bus: unless the sketch chose a bus itself, share
        // In_I2C's port and pins (lgfx::i2c underneath both). A partly filled config is
        // completed from In_I2C too, with a warning, so nothing is mixed silently.
        {
          auto& h = display_out_cfg;
          const bool none = (h.i2c_port < 0 && h.pin_sda < 0 && h.pin_scl < 0);
          const bool all  = (h.i2c_port >= 0 && h.pin_sda >= 0 && h.pin_scl >= 0);
#if defined (ESP_LOGW)
          if (!none && !all) {
            ESP_LOGW("M5Unified", "unit_poep4_display_out: i2c_port/pin_sda/pin_scl partly set (%d/%d/%d); the rest is taken from In_I2C", h.i2c_port, h.pin_sda, h.pin_scl);
          }
#else
          (void)none; (void)all;
#endif
          if (h.i2c_port < 0) { h.i2c_port = In_I2C.getPort(); }
          if (h.pin_sda < 0) { h.pin_sda = In_I2C.getSDA(); }
          if (h.pin_scl < 0) { h.pin_scl = In_I2C.getSCL(); }
        }
        M5UnitPoEP4DisplayOut dsp(display_out_cfg);
        if (cfg.clear_display ? dsp.init() : dsp.init_without_reset(false)) {
          addDisplay(dsp);
        }
      }
#endif

      // Module Display / Unit OLED / Unit LCD is determined after _begin (because it must be after external power supply)
#if defined ( __M5GFX_M5MODULEDISPLAY__ )
      if (cfg.external_display.module_display) {
#if defined (CONFIG_IDF_TARGET_ESP32P4)
        if (_board == board_t::board_M5Tab5 || _board == board_t::board_M5Tab5X
         || _board == board_t::board_M5CoreP4X)
#elif defined (CONFIG_IDF_TARGET_ESP32S3)
        if (_board == board_t::board_M5StackCoreS3 || _board == board_t::board_M5StackCoreS3SE
         || _board == board_t::board_M5StackChan)
#elif !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32)
        if (_board == board_t::board_M5Stack || _board == board_t::board_M5StackCore2 || _board == board_t::board_M5Tough)
#elif defined (CONFIG_IDF_TARGET_ESP32C61)
        if (_board == board_t::board_M5CoreMatrix)
#else
        if (false)
#endif
        {
          auto module_cfg = cfg.module_display;
          if (module_cfg.board == board_t::board_unknown) { module_cfg.board = _board; }
          M5ModuleDisplay dsp(module_cfg);
          if (cfg.clear_display ? dsp.init() : dsp.init_without_reset(false)) {
            addDisplay(dsp);
          }
        }
      }
#endif

      // Audio selection is performed after the Module Display has been determined.
      _begin_audio(cfg);

      update();

      bool port_a_used = _begin_rtc_imu(cfg);
      (void)port_a_used;

#if defined (ESP_PLATFORM)
      const uint_fast8_t ex_i2c_sda = Ex_I2C.getSDA();
      const uint_fast8_t ex_i2c_scl = Ex_I2C.getSCL();
      const int_fast8_t ex_i2c_port = Ex_I2C.getPort();
      const bool ex_i2c_enabled = Ex_I2C.isEnabled();
      (void)ex_i2c_sda; (void)ex_i2c_scl; (void)ex_i2c_port; // used only with the M5Unit* display headers
#else
      const bool ex_i2c_enabled = true;
#endif
      (void)ex_i2c_enabled;

      if (cfg.external_display_value)
      {
#if defined ( __M5GFX_M5UNITOLED__ )
        if (cfg.external_display.unit_oled)
        {
#if defined (ESP_PLATFORM)
          if (ex_i2c_enabled)
          {
            if (cfg.unit_oled.pin_sda >= GPIO_NUM_MAX) { cfg.unit_oled.pin_sda = ex_i2c_sda; }
            if (cfg.unit_oled.pin_scl >= GPIO_NUM_MAX) { cfg.unit_oled.pin_scl = ex_i2c_scl; }
            if (cfg.unit_oled.i2c_port < 0) { cfg.unit_oled.i2c_port = ex_i2c_port; }
          }
          if (cfg.unit_oled.pin_sda < GPIO_NUM_MAX
           && cfg.unit_oled.pin_scl < GPIO_NUM_MAX
           && cfg.unit_oled.i2c_port >= 0)
#endif
          {
            M5UnitOLED dsp(cfg.unit_oled);
            if (cfg.clear_display ? dsp.init() : dsp.init_without_reset(false)) {
              addDisplay(dsp);
              port_a_used = true;
            }
          }
        }
#endif

#if defined ( __M5GFX_M5UNITMINIOLED__ )
        if (cfg.external_display.unit_mini_oled)
        {
#if defined (ESP_PLATFORM)
          if (ex_i2c_enabled)
          {
            if (cfg.unit_mini_oled.pin_sda >= GPIO_NUM_MAX) { cfg.unit_mini_oled.pin_sda = ex_i2c_sda; }
            if (cfg.unit_mini_oled.pin_scl >= GPIO_NUM_MAX) { cfg.unit_mini_oled.pin_scl = ex_i2c_scl; }
            if (cfg.unit_mini_oled.i2c_port < 0) { cfg.unit_mini_oled.i2c_port = ex_i2c_port; }
          }
          if (cfg.unit_mini_oled.pin_sda < GPIO_NUM_MAX
           && cfg.unit_mini_oled.pin_scl < GPIO_NUM_MAX
           && cfg.unit_mini_oled.i2c_port >= 0)
#endif
          {
            M5UnitMiniOLED dsp(cfg.unit_mini_oled);
            if (cfg.clear_display ? dsp.init() : dsp.init_without_reset(false)) {
              addDisplay(dsp);
              port_a_used = true;
            }
          }
        }
#endif

#if defined ( __M5GFX_M5UNITGLASS__ )
        if (cfg.external_display.unit_glass)
        {
#if defined (ESP_PLATFORM)
          if (ex_i2c_enabled)
          {
            if (cfg.unit_glass.pin_sda >= GPIO_NUM_MAX) { cfg.unit_glass.pin_sda = ex_i2c_sda; }
            if (cfg.unit_glass.pin_scl >= GPIO_NUM_MAX) { cfg.unit_glass.pin_scl = ex_i2c_scl; }
            if (cfg.unit_glass.i2c_port < 0) { cfg.unit_glass.i2c_port = ex_i2c_port; }
          }
          if (cfg.unit_glass.pin_sda < GPIO_NUM_MAX
           && cfg.unit_glass.pin_scl < GPIO_NUM_MAX
           && cfg.unit_glass.i2c_port >= 0)
#endif
          {
            M5UnitGLASS dsp(cfg.unit_glass);
            if (cfg.clear_display ? dsp.init() : dsp.init_without_reset(false)) {
              addDisplay(dsp);
              port_a_used = true;
            }
          }
        }
#endif

#if defined ( __M5GFX_M5UNITGLASS2__ )
        if (cfg.external_display.unit_glass2)
        {
#if defined (ESP_PLATFORM)
          if (ex_i2c_enabled)
          {
            if (cfg.unit_glass2.pin_sda >= GPIO_NUM_MAX) { cfg.unit_glass2.pin_sda = ex_i2c_sda; }
            if (cfg.unit_glass2.pin_scl >= GPIO_NUM_MAX) { cfg.unit_glass2.pin_scl = ex_i2c_scl; }
            if (cfg.unit_glass2.i2c_port < 0) { cfg.unit_glass2.i2c_port = ex_i2c_port; }
          }
          if (cfg.unit_glass2.pin_sda < GPIO_NUM_MAX
           && cfg.unit_glass2.pin_scl < GPIO_NUM_MAX
           && cfg.unit_glass2.i2c_port >= 0)
#endif
          {
            M5UnitGLASS2 dsp(cfg.unit_glass2);
            if (cfg.clear_display ? dsp.init() : dsp.init_without_reset(false)) {
              addDisplay(dsp);
              port_a_used = true;
            }
          }
        }
#endif

#if defined ( __M5GFX_M5UNITLCD__ )
        if (cfg.external_display.unit_lcd)
        {
#if defined (ESP_PLATFORM)
          if (ex_i2c_enabled)
          {
            if (cfg.unit_lcd.pin_sda >= GPIO_NUM_MAX) { cfg.unit_lcd.pin_sda = ex_i2c_sda; }
            if (cfg.unit_lcd.pin_scl >= GPIO_NUM_MAX) { cfg.unit_lcd.pin_scl = ex_i2c_scl; }
            if (cfg.unit_lcd.i2c_port < 0) { cfg.unit_lcd.i2c_port = ex_i2c_port; }
          }
          if (cfg.unit_lcd.pin_sda < GPIO_NUM_MAX
           && cfg.unit_lcd.pin_scl < GPIO_NUM_MAX
           && cfg.unit_lcd.i2c_port >= 0)
#endif
          {
            M5UnitLCD dsp(cfg.unit_lcd);
            int retry = 8;
            do {
              m5gfx::delay(32);
              if (cfg.clear_display ? dsp.init() : dsp.init_without_reset(false)) {
                addDisplay(dsp);
                port_a_used = true;
                break;
              }
            } while (--retry);
          }
        }
#endif

// RCA is not available on ESP32S3
#if !defined (CONFIG_IDF_TARGET) || defined (CONFIG_IDF_TARGET_ESP32)
#if defined ( __M5GFX_M5MODULERCA__ ) || defined ( __M5GFX_M5UNITRCA__ )
        {
          bool unit_rca = cfg.external_display.unit_rca;
          (void)unit_rca;
#if defined ( __M5GFX_M5MODULERCA__ )
          if (cfg.external_display.module_rca)
          {
            if (board == board_t::board_M5Stack
            || board == board_t::board_M5StackCore2
            || board == board_t::board_M5Tough
            ) {
              // When ModuleRCA is used, UnitRCA is not used.
              unit_rca = false;
              M5ModuleRCA dsp(cfg.module_rca);
              if (cfg.clear_display ? dsp.init() : dsp.init_without_reset(false)) {
                addDisplay(dsp);
              }
            }
          }
#endif
#if defined ( __M5GFX_M5UNITRCA__ )
          if (unit_rca)
          {
            if ( board == board_t::board_M5Stack
              || board == board_t::board_M5StackCore2
              || board == board_t::board_M5Paper
              || board == board_t::board_M5Tough
              || board == board_t::board_M5Station
              || (!port_a_used && ( // ATOM does not allow video output via UnitRCA when PortA is used.
                   board == board_t::board_M5AtomLite
                || board == board_t::board_M5AtomMatrix
                || board == board_t::board_M5AtomVoice
                || board == board_t::board_M5AtomPsram
                || board == board_t::board_M5AtomU
              )))
            {
              M5UnitRCA dsp(cfg.unit_rca);
              if (cfg.clear_display ? dsp.init() : dsp.init_without_reset(false)) {
                addDisplay(dsp);
              }
            }
          }
#endif
        }
#endif
#endif
      }

      if (Display.getBoard() != board_t::board_unknown)
      {
        Display.setBrightness(brightness);
      }
      /// The charge state API reports not_initialized until here: the PMIC
      /// identity is settled in Power.begin(), but the contract is tied to the
      /// completion of M5.begin() itself.
      Power._initialized = true;
    }

    void setTouchButtonHeightByRatio(uint8_t ratio);
    void setTouchButtonHeight(uint16_t pixel) { _touch_button_height = pixel; }
    uint16_t getTouchButtonHeight(void) const { return _touch_button_height; }

    IOExpander_Base& getIOExpander(size_t idx) { return *_io_expander[idx & 1]; };

  private:

#if defined ( __M5GFX_M5UNITPOEP4DISPLAYOUT__ )
    static bool _poep4_display_out_config_changed(const M5UnitPoEP4DisplayOut::config_t& cfg)
    {
      const M5UnitPoEP4DisplayOut::config_t defaults{};
      return cfg.width != defaults.width
          || cfg.height != defaults.height
          || cfg.refresh_rate != defaults.refresh_rate
          || cfg.fb_num != defaults.fb_num
          || cfg.dsi_bus_id != defaults.dsi_bus_id
          || cfg.dsi_lane_num != defaults.dsi_lane_num
          || cfg.dsi_lane_mbps != defaults.dsi_lane_mbps
          || cfg.dsi_ldo_chan_id != defaults.dsi_ldo_chan_id
          || cfg.dsi_ldo_voltage_mv != defaults.dsi_ldo_voltage_mv
          || cfg.i2c_freq != defaults.i2c_freq
          || cfg.output_depth != defaults.output_depth
          || cfg.i2c_port != defaults.i2c_port
          || cfg.pin_sda != defaults.pin_sda
          || cfg.pin_scl != defaults.pin_scl
          || cfg.i2c_master_bus != defaults.i2c_master_bus;
    }

    static M5UnitPoEP4DisplayOut::config_t& _select_poep4_display_out_config(config_t& cfg)
    {
      // Separate live objects avoid inactive-union-member access. Changed legacy
      // settings take precedence, including when both spellings were configured.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
      if (_poep4_display_out_config_changed(cfg.unit_poep4_hdmi))
      {
#if defined (ESP_LOGW)
        ESP_LOGW("M5Unified", "Deprecated unit_poep4_hdmi settings override unit_poep4_display_out");
#endif
        return cfg.unit_poep4_hdmi;
      }
#pragma GCC diagnostic pop
      return cfg.unit_poep4_display_out;
    }
#endif
    /// Power_Class needs to release the interrupt path of the wakeup pin before sleeping,
    /// which requires knowledge of how the board is wired. That knowledge lives here.
    friend class Power_Class;

    /// Release every interrupt source that drives the wakeup pin of this board.
    /// A touch panel keeps its INT asserted until the touch data is read, and an
    /// interrupt expander only reports changes, so both have to be consumed.
    /// Otherwise the wakeup pin stays asserted and no further event can wake the device.
    /// @attention For internal use. Called from Power_Class immediately before sleeping.
    /// @return false when clearing required communication with a device and it failed.
    bool _clearWakeupInterrupt(void);

    static constexpr std::size_t BTNPWR_MIN_UPDATE_MSEC = 4;

    Button_Class _buttons[5];

     // Instances of all registered displays
    std::vector<M5GFX> _displays;

    std::uint32_t _updateMsec = 0;
    std::uint16_t _touch_button_height = 0;
    std::uint8_t _touch_button_rawstate = 0;
    m5gfx::board_t _board = m5gfx::board_t::board_unknown;

    std::uint8_t _primary_display_index = -1;
    bool _use_pmic_button = false;

    void _begin(const config_t& cfg);
    void _begin_audio(config_t& cfg);
    bool _begin_rtc_imu(const config_t& cfg);

    static board_t _default_fallback_board(void);
    void _setup_i2c(board_t);
    void _setup_led(board_t);
    static void _setup_pinmap(board_t);
    static int8_t _get_power_hold_pin(board_t);
    static bool _speaker_enabled_cb_core2(void* args, bool enabled);
    static bool _speaker_enabled_cb_cores3(void* args, bool enabled);
    static bool _speaker_enabled_cb_sticks3(void* args, bool enabled);
    static bool _speaker_enabled_cb_papercolor(void* args, bool enabled);
    static bool _speaker_enabled_cb_papercolormax(void* args, bool enabled);
    static bool _speaker_enabled_cb_stopwatch(void* args, bool enabled);
    static bool _speaker_enabled_cb_chain_captain(void* args, bool enabled);
    static bool _speaker_enabled_cb_tab5(void* args, bool enabled);
    static bool _speaker_enabled_cb_corep4x(void* args, bool enabled);
    static bool _speaker_enabled_cb_cardputer_adv(void* args, bool enabled);
    static bool _speaker_enabled_cb_atom_echos3r(void* args, bool enabled);
    static bool _speaker_enabled_cb_atomic_echo(void* args, bool enabled);
    static bool _speaker_enabled_cb_hat_spk(void* args, bool enabled);
    static bool _microphone_enabled_cb_cores3(void* args, bool enabled);
    static bool _microphone_enabled_cb_stickc(void* args, bool enabled);
    static bool _microphone_enabled_cb_sticks3(void* args, bool enabled);
    static bool _microphone_enabled_cb_papercolor(void* args, bool enabled);
    static bool _microphone_enabled_cb_papercolormax(void* args, bool enabled);
    static bool _microphone_enabled_cb_papermono(void* args, bool enabled);
    static bool _microphone_enabled_cb_stopwatch(void* args, bool enabled);
    static bool _microphone_enabled_cb_chain_captain(void* args, bool enabled);
    static bool _microphone_enabled_cb_tab5(void* args, bool enabled);
    static bool _microphone_enabled_cb_corep4x(void* args, bool enabled);
    static bool _microphone_enabled_cb_cardputer_adv(void* args, bool enabled);
    static bool _microphone_enabled_cb_atomic_echo(void* args, bool enabled);
    static bool _microphone_enabled_cb_atom_echos3r(void* args, bool enabled);

    static int8_t _get_pin_table[pin_name_max];
  };
}

extern m5::M5Unified M5;

#endif
