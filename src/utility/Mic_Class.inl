// Copyright (c) M5Stack. All rights reserved.
// Licensed under the MIT license. See LICENSE file in the project root for full license information.
#ifndef M5UNIFIED_IMPLEMENTATION
#error "Mic_Class.inl is part of M5Unified.cpp and is not meant to be included on its own"
#endif

#include "Mic_Class.hpp"

#include "../M5Unified.hpp"

#if __has_include (<esp_idf_version.h>)
 #include <esp_idf_version.h>
 #if ESP_IDF_VERSION_MAJOR >= 4
  #define NON_BREAK ;[[fallthrough]];
 #endif
#endif

#if __has_include (<soc/pcr_struct.h>)
#include <soc/pcr_struct.h>
#endif

#ifndef NON_BREAK
#define NON_BREAK ;
#endif

#if __has_include(<sdkconfig.h>)
#include <sdkconfig.h>
#include <esp_log.h>
#include <math.h>

#include "m5unified_i2s.h"

#if defined (M5UNIFIED_I2S_ADC_DAC)
#if __has_include (<hal/adc_ll.h>)
 #pragma GCC diagnostic push
 #pragma GCC diagnostic ignored "-Wconversion"
 #pragma GCC diagnostic ignored "-Wmissing-field-initializers"

 #include <hal/adc_ll.h>
 #include <driver/rtc_io.h>

 #pragma GCC diagnostic pop
#endif
#endif

#endif

#if defined (SDL_h_)
#include <math.h>
#endif

#define __STDC_FORMAT_MACROS
#include <inttypes.h>
#include <atomic>

namespace m5
{
#if defined ( ESP_PLATFORM )
#if defined (ESP_IDF_VERSION_VAL)
 #if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(4, 0, 0)
  #define COMM_FORMAT_I2S (I2S_COMM_FORMAT_STAND_I2S)
  #define COMM_FORMAT_MSB (I2S_COMM_FORMAT_STAND_MSB)
 #endif
 #if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(4, 3, 3)
  #define SAMPLE_RATE_TYPE uint32_t
 #endif
 #if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
  #define MIC_CLASS_ADC_WIDTH_BITS ADC_WIDTH_BIT_12
  #define MIC_CLASS_ADC_ATTEN_DB ADC_ATTEN_DB_12
 #endif
#endif

#ifndef COMM_FORMAT_I2S
 #define COMM_FORMAT_I2S (I2S_COMM_FORMAT_I2S)
 #define COMM_FORMAT_MSB (I2S_COMM_FORMAT_I2S_MSB)
#endif

#ifndef SAMPLE_RATE_TYPE
 #define SAMPLE_RATE_TYPE int
#endif

#ifndef MIC_CLASS_ADC_WIDTH_BITS
 #define MIC_CLASS_ADC_WIDTH_BITS ADC_WIDTH_12Bit
 #define MIC_CLASS_ADC_ATTEN_DB ADC_ATTEN_11db
#endif


#endif // ESP_PLATFORM clock definitions

#if defined (ESP_PLATFORM) || defined (SDL_h_)
  uint32_t Mic_Class::_calc_rec_rate(void) const
  {
    // The capture task averages over_sampling samples per output but clamps
    // it to 1..8; the port clock has to be built from the same value.
    uint32_t os = _cfg.over_sampling;
    if (os < 1) { os = 1; } else if (os > 8) { os = 8; }
    return _cfg.sample_rate * os;
  }
#endif

#if defined (ESP_PLATFORM)

#if __has_include(<driver/i2s_std.h>)

  static i2s_chan_handle_t _mic_i2s_handle[M5UNIFIED_I2S_PORT_COUNT] = { nullptr, };

  static esp_err_t _mic_i2s_start(i2s_port_t port) {
    if (_mic_i2s_handle[port] == nullptr) { return ESP_FAIL; }
    return i2s_channel_enable(_mic_i2s_handle[port]);
  }
  static esp_err_t _mic_i2s_stop(i2s_port_t port)
  {
    if (_mic_i2s_handle[port] == nullptr) { return ESP_OK; }
    return i2s_channel_disable(_mic_i2s_handle[port]);
  }
  static esp_err_t _mic_i2s_read(i2s_port_t port, void* buf, size_t len, size_t* result, uint32_t timeout_ms) {
    if (_mic_i2s_handle[port] == nullptr) { return ESP_FAIL; }
    /// i2s_channel_read takes the timeout in milliseconds (unlike the tick count of the legacy
    /// i2s_read)
    return i2s_channel_read(_mic_i2s_handle[port], buf, len, result, timeout_ms);
  }
  static esp_err_t _mic_i2s_driver_uninstall(i2s_port_t port)
  {
    if (_mic_i2s_handle[port] != nullptr) {
      auto res = i2s_del_channel(_mic_i2s_handle[port]);
      /// Keep the handle when the deletion fails. (e.g. the channel is still running)
      if (res == ESP_OK) { _mic_i2s_handle[port] = nullptr; }
      return res;
    }
    return ESP_OK;
  }
#if defined (M5UNIFIED_I2S_ADC_DAC)
  struct adc_digi_pattern_table_t {
      union {
          struct {
              uint8_t atten:     2;   /*!< ADC sampling voltage attenuation configuration. Modification of attenuation affects the range of measurements.
                                          0: measurement range 0 - 800mV,
                                          1: measurement range 0 - 1100mV,
                                          2: measurement range 0 - 1350mV,
                                          3: measurement range 0 - 2600mV. */
              uint8_t bit_width: 2;   /*!< ADC resolution.
  -                                         0: 9 bit;
  -                                         1: 10 bit;
  -                                         2: 11 bit;
  -                                         3: 12 bit. */
              int8_t channel:   4;   /*!< ADC channel index. */
          };
          uint8_t val;                /*!<Raw data value */
      };
  };

  static esp_err_t _mic_i2s_set_adc(i2s_port_t port, gpio_num_t pin_data_in) {
    if (port == I2S_NUM_0)
    { /// レジスタを操作してADCモードの設定を有効にする ;
      if (((size_t)pin_data_in) > 39) { return ESP_FAIL; }
      static constexpr const uint8_t adc_table[] =
      {
        ADC2_GPIO0_CHANNEL , // GPIO  0
        255            ,
        ADC2_GPIO2_CHANNEL , // GPIO  2
        255            ,
        ADC2_GPIO4_CHANNEL , // GPIO  4
        255, 255, 255, 255, 255, 255, 255,
        ADC2_GPIO12_CHANNEL , // GPIO 12
        ADC2_GPIO13_CHANNEL , // GPIO 13
        ADC2_GPIO14_CHANNEL , // GPIO 14
        ADC2_GPIO15_CHANNEL , // GPIO 15
        255, 255, 255, 255, 255, 255, 255, 255, 255,
        ADC2_GPIO25_CHANNEL , // GPIO 25
        ADC2_GPIO26_CHANNEL , // GPIO 26
        ADC2_GPIO27_CHANNEL , // GPIO 27
        255, 255, 255, 255,
        ADC1_GPIO32_CHANNEL , // GPIO 32
        ADC1_GPIO33_CHANNEL , // GPIO 33
        ADC1_GPIO34_CHANNEL , // GPIO 34
        ADC1_GPIO35_CHANNEL , // GPIO 35
        ADC1_GPIO36_CHANNEL , // GPIO 36
        ADC1_GPIO37_CHANNEL , // GPIO 37
        ADC1_GPIO38_CHANNEL , // GPIO 38
        ADC1_GPIO39_CHANNEL , // GPIO 39
      };
      int adc_ch = adc_table[pin_data_in];
      if (adc_ch == 255) { return ESP_FAIL; }

      adc_unit_t unit = pin_data_in >= 32 ? ADC_UNIT_1 : ADC_UNIT_2;

      adc_oneshot_ll_set_output_bits(unit, ADC_BITWIDTH_12);

      {
        rtc_gpio_init(pin_data_in);
        rtc_gpio_set_direction(pin_data_in, RTC_GPIO_MODE_DISABLED);
        rtc_gpio_pullup_dis(pin_data_in);
        rtc_gpio_pulldown_dis(pin_data_in);

        adc_ll_digi_set_fsm_time(8/*ADC_HAL_FSM_RSTB_WAIT_DEFAULT*/, 
                                16/*ADC_HAL_FSM_START_WAIT_DEFAULT*/,
                                100/*ADC_HAL_FSM_STANDBY_WAIT_DEFAULT*/);
        adc_ll_set_sample_cycle(2/*ADC_HAL_SAMPLE_CYCLE_DEFAULT*/);
        adc_ll_pwdet_set_cct(4/*ADC_HAL_PWDET_CCT_DEFAULT*/);
        adc_ll_digi_set_clk_div(16/*ADC_HAL_DIGI_SAR_CLK_DIV_DEFAULT*/);
        adc_ll_digi_output_invert(unit, ADC_LL_DIGI_DATA_INVERT_DEFAULT(unit));
        adc_ll_digi_set_convert_mode((unit == ADC_UNIT_1) ? ADC_LL_DIGI_CONV_ONLY_ADC1 : ADC_LL_DIGI_CONV_ONLY_ADC2);
        adc_ll_set_controller(unit, ADC_LL_CTRL_DIG);
        adc_ll_digi_clear_pattern_table(unit);
        adc_ll_digi_set_pattern_table_len(unit, 1);
        adc_digi_pattern_table_t pattern;
        pattern.atten = ADC_ATTEN_DB_12;
        pattern.bit_width = 3;
        pattern.channel = adc_ch;
        {
          uint8_t index = 0;
          uint8_t offset = 0;
          auto saradc_tab = (adc_ch == ADC_UNIT_1)
                          ? SYSCON.saradc_sar1_patt_tab
                          : SYSCON.saradc_sar2_patt_tab;
          uint32_t tab = saradc_tab[index];           // Read old register value
          tab &= (~(0xFF000000 >> offset));           // clear old data
          tab |= ((uint32_t)pattern.val << 24) >> offset; // Fill in the new data
          saradc_tab[index] = tab;   // Write back
        }
        SYSCON.saradc_ctrl.data_sar_sel = 0; // ADC_DIGI_FORMAT_12BIT;
        adc_ll_digi_convert_limit_enable(ADC_LL_DEFAULT_CONV_LIMIT_EN);
        adc_ll_digi_set_convert_limit_num(ADC_LL_DEFAULT_CONV_LIMIT_NUM);
        adc_ll_digi_set_data_source(1); //ADC_I2S_DATA_SRC_ADC;
      }
      I2S0.conf2.lcd_en = true;
      I2S0.conf.rx_right_first = 0;
      I2S0.conf.rx_msb_shift = 0;
      I2S0.conf.rx_mono = 0;
      I2S0.conf.rx_short_sync = 0;
      I2S0.fifo_conf.rx_fifo_mod = true;
      I2S0.conf_chan.rx_chan_mod = true;

      return ESP_OK;
    }
    return ESP_FAIL;
  }
#endif
#else
  static esp_err_t _mic_i2s_start(i2s_port_t port)
  {
    return i2s_start(port);
  }
  static esp_err_t _mic_i2s_stop(i2s_port_t port)
  {
    return i2s_stop(port);
  }
  static esp_err_t _mic_i2s_read(i2s_port_t port, void* buf, size_t len, size_t* result, uint32_t timeout_ms)
  {
    return i2s_read(port, buf, len, result, pdMS_TO_TICKS(timeout_ms));
  }
  static esp_err_t _mic_i2s_driver_uninstall(i2s_port_t port)
  {
    return i2s_driver_uninstall(port);
  }
#if defined (M5UNIFIED_I2S_ADC_DAC)
  static esp_err_t _mic_i2s_set_adc(i2s_port_t port, gpio_num_t pin_data_in) {
    if (port == I2S_NUM_0)
    { /// レジスタを操作してADCモードの設定を有効にする ;
      if (((size_t)pin_data_in) > 39) { return ESP_FAIL; }
      static constexpr const uint8_t adc_table[] =
      {
        ADC2_CHANNEL_1 , // GPIO  0
        255            ,
        ADC2_CHANNEL_2 , // GPIO  2
        255            ,
        ADC2_CHANNEL_0 , // GPIO  4
        255, 255, 255, 255, 255, 255, 255,
        ADC2_CHANNEL_5 , // GPIO 12
        ADC2_CHANNEL_4 , // GPIO 13
        ADC2_CHANNEL_6 , // GPIO 14
        ADC2_CHANNEL_3 , // GPIO 15
        255, 255, 255, 255, 255, 255, 255, 255, 255,
        ADC2_CHANNEL_8 , // GPIO 25
        ADC2_CHANNEL_9 , // GPIO 26
        ADC2_CHANNEL_7 , // GPIO 27
        255, 255, 255, 255,
        ADC1_CHANNEL_4 , // GPIO 32
        ADC1_CHANNEL_5 , // GPIO 33
        ADC1_CHANNEL_6 , // GPIO 34
        ADC1_CHANNEL_7 , // GPIO 35
        ADC1_CHANNEL_0 , // GPIO 36
        ADC1_CHANNEL_1 , // GPIO 37
        ADC1_CHANNEL_2 , // GPIO 38
        ADC1_CHANNEL_3 , // GPIO 39
      };
      int adc_ch = adc_table[pin_data_in];
      if (adc_ch == 255) { return ESP_FAIL; }

      adc_unit_t unit = pin_data_in >= 32 ? ADC_UNIT_1 : ADC_UNIT_2;
      adc_set_data_width(unit, MIC_CLASS_ADC_WIDTH_BITS);
      esp_err_t err = i2s_set_adc_mode(unit, (adc1_channel_t)adc_ch);
      if (unit == ADC_UNIT_1)
      {
        adc1_config_channel_atten((adc1_channel_t)adc_ch, MIC_CLASS_ADC_ATTEN_DB);
      }
      else
      {
        adc2_config_channel_atten((adc2_channel_t)adc_ch, MIC_CLASS_ADC_ATTEN_DB);
      }
      I2S0.conf2.lcd_en = true;
      I2S0.conf.rx_right_first = 0;
      I2S0.conf.rx_msb_shift = 0;
      I2S0.conf.rx_mono = 0;
      I2S0.conf.rx_short_sync = 0;
      I2S0.fifo_conf.rx_fifo_mod = true;
      I2S0.conf_chan.rx_chan_mod = true;
      return err;
    }
    return ESP_FAIL;
  }
#endif

#endif

  esp_err_t Mic_Class::_setup_i2s(void)
  {
    if (_cfg.pin_data_in  < 0) { return ESP_FAIL; }
#if defined (M5UNIFIED_I2S_ADC_DAC)
    // ADC is only available on I2S port 0.
    if (_cfg.use_adc && _cfg.i2s_port != I2S_NUM_0) { return ESP_FAIL; }
#endif
#if __has_include(<driver/i2s_std.h>)

    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(_cfg.i2s_port, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = _cfg.dma_buf_count;
    chan_cfg.dma_frame_num = _cfg.dma_buf_len;
    esp_err_t err = _mic_i2s_driver_uninstall(_cfg.i2s_port);
    if (err != ESP_OK) { return err; }
    err = i2s_new_channel(&chan_cfg, nullptr, &_mic_i2s_handle[_cfg.i2s_port]);
    if (err != ESP_OK) { return err; }

#if SOC_I2S_SUPPORTS_PDM_RX
if (_cfg.pin_bck < 0 || _cfg.pin_ws < 0) {
    i2s_pdm_rx_config_t i2s_config;
    memset(&i2s_config, 0, sizeof(i2s_pdm_rx_config_t));
    i2s_config.clk_cfg.clk_src = i2s_clock_src_t::I2S_CLK_SRC_DEFAULT;
#if defined ( M5UNIFIED_I2S_PLL_D2_HZ )
    i2s_config.clk_cfg.sample_rate_hz = 48000; // dummy setting
    i2s_config.clk_cfg.mclk_multiple = i2s_mclk_multiple_t::I2S_MCLK_MULTIPLE_128; // dummy setting
#else
    // No verified raw clock recipe on this chip: the driver keeps the clock, so the real
    // port rate (over_sampling included, as the capture task expects) goes in here.
    // DSR 16 matches what the raw path selects.
    i2s_config.clk_cfg.sample_rate_hz = _calc_rec_rate();
    i2s_config.clk_cfg.mclk_multiple = i2s_mclk_multiple_t::I2S_MCLK_MULTIPLE_256;
    i2s_config.clk_cfg.dn_sample_mode = i2s_pdm_dsr_t::I2S_PDM_DSR_16S;
#endif
    i2s_config.slot_cfg.data_bit_width = i2s_data_bit_width_t::I2S_DATA_BIT_WIDTH_16BIT;
    i2s_config.slot_cfg.slot_bit_width = i2s_slot_bit_width_t::I2S_SLOT_BIT_WIDTH_16BIT;
    i2s_config.slot_cfg.slot_mode = (_cfg.stereo) ? i2s_slot_mode_t::I2S_SLOT_MODE_STEREO :  i2s_slot_mode_t::I2S_SLOT_MODE_MONO;
    i2s_config.slot_cfg.slot_mask = (_cfg.stereo) ? i2s_pdm_slot_mask_t::I2S_PDM_SLOT_BOTH : (_cfg.left_channel ? i2s_pdm_slot_mask_t::I2S_PDM_SLOT_LEFT : i2s_pdm_slot_mask_t::I2S_PDM_SLOT_RIGHT);
    i2s_config.gpio_cfg.clk = (gpio_num_t)_cfg.pin_ws; 
    i2s_config.gpio_cfg.din = (gpio_num_t)_cfg.pin_data_in;
    err = i2s_channel_init_pdm_rx_mode(_mic_i2s_handle[_cfg.i2s_port], &i2s_config);
} else
#endif
{
    i2s_std_config_t i2s_config;
    memset(&i2s_config, 0, sizeof(i2s_std_config_t));
    i2s_config.clk_cfg.clk_src = i2s_clock_src_t::I2S_CLK_SRC_DEFAULT;
#if M5UNIFIED_I2S_DRIVER_MANAGED_CLK
    { // Let the driver set the final clock (mic_task does not override the raw divider). The
      // default clock source (on ESP32-P4: XTAL 40 MHz when the minimum supported revision is < 3,
      // PLL_F160M for rev >= 3) is also left to the driver.
      int os = _cfg.over_sampling;
      if (os < 1) { os = 1; } else if (os > 8) { os = 8; }
      i2s_config.clk_cfg.sample_rate_hz = _cfg.sample_rate * os;
      i2s_config.clk_cfg.mclk_multiple = i2s_mclk_multiple_t::I2S_MCLK_MULTIPLE_256;
#if defined (I2S_LL_DEFAULT_CLK_FREQ)
      // The driver requires source clock >= 2x MCLK, so with a 40 MHz source 256fs tops out near
      // 78 kHz. Above that, fall back to 128fs so the channel can still be initialized.
      if ((uint64_t)i2s_config.clk_cfg.sample_rate_hz * 512 > I2S_LL_DEFAULT_CLK_FREQ) {
        i2s_config.clk_cfg.mclk_multiple = i2s_mclk_multiple_t::I2S_MCLK_MULTIPLE_128;
      }
#endif
    }
#else
    i2s_config.clk_cfg.sample_rate_hz = 48000; // dummy setting
    i2s_config.clk_cfg.mclk_multiple = i2s_mclk_multiple_t::I2S_MCLK_MULTIPLE_128; // dummy setting
#endif
    i2s_config.slot_cfg.data_bit_width = i2s_data_bit_width_t::I2S_DATA_BIT_WIDTH_16BIT;
    i2s_config.slot_cfg.slot_bit_width = i2s_slot_bit_width_t::I2S_SLOT_BIT_WIDTH_16BIT;
    i2s_config.slot_cfg.slot_mode = (_cfg.stereo) ? i2s_slot_mode_t::I2S_SLOT_MODE_STEREO :  i2s_slot_mode_t::I2S_SLOT_MODE_MONO;
    i2s_config.slot_cfg.slot_mask = (_cfg.stereo) ? i2s_std_slot_mask_t::I2S_STD_SLOT_BOTH : (_cfg.left_channel ? i2s_std_slot_mask_t::I2S_STD_SLOT_LEFT : i2s_std_slot_mask_t::I2S_STD_SLOT_RIGHT);
    i2s_config.slot_cfg.ws_width = 16;
    i2s_config.slot_cfg.bit_shift = true;
#if SOC_I2S_HW_VERSION_1    // For esp32/esp32-s2
    i2s_config.slot_cfg.msb_right = false;
#else
    i2s_config.slot_cfg.left_align = true;
    i2s_config.slot_cfg.big_endian = false;
    i2s_config.slot_cfg.bit_order_lsb = false;
#endif
    i2s_config.gpio_cfg.bclk = (gpio_num_t)_cfg.pin_bck;
    i2s_config.gpio_cfg.ws   = (gpio_num_t)_cfg.pin_ws;
    i2s_config.gpio_cfg.dout = (gpio_num_t)I2S_PIN_NO_CHANGE;
    i2s_config.gpio_cfg.mclk = (gpio_num_t)_cfg.pin_mck;
    i2s_config.gpio_cfg.din  = (gpio_num_t)_cfg.pin_data_in;
    err = i2s_channel_init_std_mode(_mic_i2s_handle[_cfg.i2s_port], &i2s_config);
}
    if (err != ESP_OK)
    {
      _mic_i2s_driver_uninstall(_cfg.i2s_port);
      return err;
    }

#if defined (M5UNIFIED_I2S_ADC_DAC)
    if (_cfg.use_adc)
    {
      err = _mic_i2s_set_adc(_cfg.i2s_port, (gpio_num_t)_cfg.pin_data_in);
      if (err != ESP_OK) { _mic_i2s_driver_uninstall(_cfg.i2s_port); }
    }
#endif

    return err;

#else
    i2s_config_t i2s_config;
    memset(&i2s_config, 0, sizeof(i2s_config_t));
    i2s_config.mode                 = (i2s_mode_t)( I2S_MODE_MASTER | I2S_MODE_RX );
	  i2s_config.sample_rate          = 48000; // dummy setting.
    i2s_config.bits_per_sample      = I2S_BITS_PER_SAMPLE_16BIT;
    i2s_config.channel_format       = _cfg.stereo ? I2S_CHANNEL_FMT_RIGHT_LEFT : _cfg.left_channel ? I2S_CHANNEL_FMT_ONLY_LEFT : I2S_CHANNEL_FMT_ONLY_RIGHT;
    i2s_config.communication_format = (i2s_comm_format_t)( COMM_FORMAT_I2S );
    i2s_config.dma_buf_count        = _cfg.dma_buf_count;
    i2s_config.dma_buf_len          = _cfg.dma_buf_len;

    i2s_pin_config_t pin_config;
    memset(&pin_config, ~0u, sizeof(i2s_pin_config_t)); /// all pin set to I2S_PIN_NO_CHANGE
#if defined (ESP_IDF_VERSION_VAL)
 #if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(4, 4, 1)
    pin_config.mck_io_num     = _cfg.pin_mck;
 #endif
#endif
    pin_config.bck_io_num     = _cfg.pin_bck;
    pin_config.ws_io_num      = _cfg.pin_ws;
    pin_config.data_in_num    = _cfg.pin_data_in;

    if (_cfg.pin_bck < 0 || _cfg.pin_ws < 0) {
      i2s_config.mode                 = (i2s_mode_t)( I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_PDM );
      i2s_config.communication_format = i2s_comm_format_t::I2S_COMM_FORMAT_STAND_PCM_SHORT;
    }
    esp_err_t err;
    if (ESP_OK != (err = i2s_driver_install(_cfg.i2s_port, &i2s_config, 0, nullptr)))
    {
      _mic_i2s_driver_uninstall(_cfg.i2s_port);
      err = i2s_driver_install(_cfg.i2s_port, &i2s_config, 0, nullptr);
    }
    if (err != ESP_OK) { return err; }

#if defined (M5UNIFIED_I2S_ADC_DAC)
    if (_cfg.use_adc)
    {
      err = _mic_i2s_set_adc(_cfg.i2s_port, (gpio_num_t)_cfg.pin_data_in);
    }
    else
#endif
    {
      err = i2s_set_pin(_cfg.i2s_port, &pin_config);
    }

    if (err != ESP_OK) { _mic_i2s_driver_uninstall(_cfg.i2s_port); }

    return err;
#endif
  }

  // クロックディバイダー計算用関数 (実装は Speaker_Class.cpp内)
  void calcClockDiv(uint32_t* div_a, uint32_t* div_b, uint32_t* div_n, uint32_t baseClock, uint32_t targetFreq);

#endif // ESP_PLATFORM hardware backend

#if defined (SDL_h_)
  esp_err_t Mic_Class::_setup_i2s(void)
  {
    // SDL rounds samples up to a power of two in Uint16; values above
    // 32768 would round to 65536 and overflow to zero.
    if (!detail::init_sdl_audio()
     || _cfg.dma_buf_len == 0 || _cfg.dma_buf_len > 32768) { return ESP_FAIL; }
    SDL_AudioSpec want{}, have{};
    want.freq = _rec_sample_rate;
    want.format = AUDIO_S16SYS;
    want.channels = _cfg.stereo ? 2 : 1;
    want.samples = _cfg.dma_buf_len;
    // Capture owns its returned device ID; device 1 belongs to the legacy
    // SDL_OpenAudio playback path used by Speaker_Class.
    _capture_device = SDL_OpenAudioDevice(nullptr, 1, &want, &have, 0);
    return _capture_device ? ESP_OK : ESP_FAIL;
  }
#endif

#if defined (ESP_PLATFORM) || defined (SDL_h_)
  void Mic_Class::mic_task(void* args)
  {
    auto self = (Mic_Class*)args;
    int oversampling = self->_cfg.over_sampling;
    if (     oversampling < 1) { oversampling = 1; }
    else if (oversampling > 8) { oversampling = 8; }

#if defined (SDL_h_)
    self->_task_thread_id.store(SDL_ThreadID(), std::memory_order_release);
    SDL_PauseAudioDevice(self->_capture_device, 0);
    self->_i2s_active.store(true, std::memory_order_release);
    // Adapt just the raw input: the processing and buffer queue below are
    // shared with I2S, including oversampling, gain, filtering and stereo.
    auto _mic_i2s_read = [self](i2s_port_t, void* data, size_t length, size_t* result, uint32_t timeout_ms)
    {
      *result = 0;
      const uint32_t start = SDL_GetTicks();
      do
      {
        // The common capture loop consumes pairs of int16_t values.
        uint32_t available = SDL_GetQueuedAudioSize(self->_capture_device) & ~uint32_t(3);
        if (available)
        {
          size_t count = available < length ? available : length;
          *result = SDL_DequeueAudio(self->_capture_device, data, count);
          return ESP_OK;
        }
        SDL_Delay(1);
      } while (self->_task_running.load(std::memory_order_acquire)
            && uint32_t(SDL_GetTicks() - start) < timeout_ms);
      return ESP_FAIL;
    };
    auto _mic_i2s_stop = [self](i2s_port_t)
    {
      SDL_PauseAudioDevice(self->_capture_device, 1);
    };
#else
    bool use_pdm = (self->_cfg.pin_bck < 0 && !self->_cfg.use_adc);

#if defined ( M5UNIFIED_I2S_PLL_D2_HZ )
    static constexpr uint32_t PLL_D2_CLK = M5UNIFIED_I2S_PLL_D2_HZ;

    uint32_t bits = (self->_cfg.use_adc) ? 1 : 16; /// 1サンプリング当たりの出力ビット数;
    uint32_t div_a, div_b, div_n;

    // CoreS3 のマイクはmclkの倍率(div_m)の値を8以上に設定しないと精度が落ちる。
    uint32_t div_m = 8;

    // PDM録音時、DSR(データサンプリングレート) 64に設定する
    if (use_pdm) { bits = 64; div_m = 2; }
    // _rec_sample_rate is the rate the port was built for, fixed under
    // _begin_lock before this task was created. _cfg.sample_rate must not be
    // read here: a queued record() with a new rate may overwrite it while
    // this request is still being captured.
    calcClockDiv(&div_a, &div_b, &div_n, PLL_D2_CLK / (bits * div_m), self->_rec_sample_rate);
#endif

    // false when the raw clock latch below times out: the channel must not
    // report itself active with an unlatched clock configuration.
    bool raw_clk_ok = true;

    auto dev = &I2S0;
#if M5UNIFIED_I2S_PORT_COUNT >= 2
    if (self->_cfg.i2s_port == (i2s_port_t)I2S_NUM_1) { dev = &I2S1; }
#if M5UNIFIED_I2S_PORT_COUNT >= 3
    else if (self->_cfg.i2s_port == (i2s_port_t)I2S_NUM_2) { dev = &I2S2; }
#if M5UNIFIED_I2S_PORT_COUNT >= 4
    else if (self->_cfg.i2s_port == (i2s_port_t)I2S_NUM_3) { dev = &I2S3; }
#endif
#endif
#endif

#if !defined ( M5UNIFIED_I2S_PLL_D2_HZ )
    // No verified raw recipe for this chip: the driver keeps the mode and clock it configured.
    (void)dev; (void)use_pdm;
#elif defined (M5UNIFIED_I2S_HW_V2)

    dev->rx_conf.rx_pdm_en = use_pdm;
    dev->rx_conf.rx_tdm_en = !use_pdm;
#if defined ( I2S_RX_PDM2PCM_CONF_REG )
    dev->rx_pdm2pcm_conf.rx_pdm2pcm_en = use_pdm;
    dev->rx_pdm2pcm_conf.rx_pdm_sinc_dsr_16_en = 1;
#elif defined (I2S_RX_PDM2PCM_EN)
    dev->rx_conf.rx_pdm2pcm_en = use_pdm;
    dev->rx_conf.rx_pdm_sinc_dsr_16_en = 1;
#endif
#if M5UNIFIED_I2S_DRIVER_MANAGED_CLK
    // The std path already has its final driver-managed clock from _setup_i2s, so do not override
    // the raw divider (the PDM path still does).
    const bool skip_raw_clk = !use_pdm;
#else
    const bool skip_raw_clk = false;
#endif
    if (!skip_raw_clk) {

#if defined (M5UNIFIED_I2S_USE_LL)
    i2s_ll_rx_set_bck_div_num(dev, div_m); // (the register location differs per chip; the HAL absorbs it)
#else // ESP-IDF v4 HW v2 targets (ESP32-S3/C3): the HAL header is not C++-clean, write directly
    dev->rx_conf1.rx_bck_div_num = div_m - 1;
#endif

    bool yn1 = (div_b > (div_a >> 1));
    if (yn1) {
      div_b = div_a - div_b;
    }
    int div_y = 1;
    int div_x = 0;
    if (div_b)
    {
      div_x = div_a / div_b - 1;
      div_y = div_a % div_b;

      if (div_y == 0)
      { // div_yが0になる場合、分数成分が無視される不具合があり、
        // 指定よりクロックが速くなってしまう。
        // 回避策として、誤差が少なくなる設定値を導入する。
        // これにより、誤差をクロック周期512回に1回程度のズレに抑える。;
        div_y = 1;
        div_b = 511;
      }
    }

#if defined (M5UNIFIED_I2S_USE_LL)
    i2s_ll_rx_set_raw_clk_div(dev, div_n, div_x, div_y, div_b, yn1);
#endif

#if __has_include (<soc/pcr_struct.h>) // for C6
    PCR.i2s_rx_clkm_div_conf.i2s_rx_clkm_div_x = div_x;
    PCR.i2s_rx_clkm_div_conf.i2s_rx_clkm_div_y = div_y;
    PCR.i2s_rx_clkm_div_conf.i2s_rx_clkm_div_z = div_b;
    PCR.i2s_rx_clkm_div_conf.i2s_rx_clkm_div_yn1 = yn1;
    PCR.i2s_rx_clkm_conf.i2s_rx_clkm_div_num = div_n;
    PCR.i2s_rx_clkm_conf.i2s_rx_clkm_sel = 1;   // PLL_240M_CLK(C6) / PLL_F120M_CLK(C61)
    PCR.i2s_rx_clkm_conf.i2s_rx_clkm_en = 1;
#if defined (CONFIG_IDF_TARGET_ESP32C6)
    PCR.pll_div_clk_en.pll_240m_clk_en = 1;
#elif defined (CONFIG_IDF_TARGET_ESP32C61)
    PCR.pll_div_clk_en.pll_120m_clk_en = 1;
#endif
#elif defined ( I2S_RX_CLKM_DIV_X )
    dev->rx_clkm_div_conf.rx_clkm_div_x = div_x;
    dev->rx_clkm_div_conf.rx_clkm_div_y = div_y;
    dev->rx_clkm_div_conf.rx_clkm_div_z = div_b;
    dev->rx_clkm_div_conf.rx_clkm_div_yn1 = yn1;
    dev->rx_clkm_conf.rx_clkm_div_num = div_n;
    dev->rx_clkm_conf.rx_clk_sel = 1;   // PLL_240M_CLK
    dev->tx_clkm_conf.clk_en = 1;       // I2S module common clock gate (physically located in the TX register)
    dev->rx_clkm_conf.rx_clk_active = 1;
#endif

    } // !skip_raw_clk

    // Latch the whole clock/format configuration at once. This is the same
    // sequence as the HAL's i2s_ll_rx_update (the function itself does not exist
    // before ESP-IDF v5.5): the hardware self-clears the bit once the update has
    // been synchronized into the I2S clock domain, normally within a few cycles.
    // The wait is bounded anyway: this runs before _i2s_active is published, and
    // a wedged peripheral must not leave the task unstoppable - begin() would
    // then hang in the teardown join instead of failing.
    dev->rx_conf.rx_update = 1;
    for (int retry = 1000000; dev->rx_conf.rx_update && retry; --retry) {}
    raw_clk_ok = (dev->rx_conf.rx_update == 0);

#else

#if !defined (CONFIG_IDF_TARGET_ESP32S2) // ESP32-S2 has no PDM support
    if (use_pdm)
    {
      dev->pdm_conf.rx_sinc_dsr_16_en = 1; // 0=DSR64 / 1=DSR128
      dev->pdm_conf.pdm2pcm_conv_en = 1;
      dev->pdm_conf.rx_pdm_en = 1;
    }
#endif

    dev->sample_rate_conf.rx_bck_div_num = div_m;
    dev->clkm_conf.clkm_div_a = div_a;
    dev->clkm_conf.clkm_div_b = div_b;
    dev->clkm_conf.clkm_div_num = div_n;
#if defined (CONFIG_IDF_TARGET_ESP32S2)
    dev->clkm_conf.clk_sel = 2; // PLL_160M ( 1=APLL )
#else
    dev->clkm_conf.clka_en = 0; // APLL disable : PLL_160M
#endif

    // If RX is not reset here, BCK polarity may be inverted.
    dev->conf.rx_reset = 1;
    dev->conf.rx_fifo_reset = 1;
    dev->conf.rx_reset = 0;
    dev->conf.rx_fifo_reset = 0;

#endif

    if (raw_clk_ok && ESP_OK == _mic_i2s_start(self->_cfg.i2s_port))
    {
      self->_i2s_active.store(true, std::memory_order_release);
    }

#endif

    int32_t gain = self->_cfg.magnification;
    const float f_gain = (float)gain / (oversampling << 1);
    size_t src_idx = ~0u;
    size_t src_len = 0;
    int32_t sum_value[2] = { 0, 0 };
    int32_t prev_value[2] = { 0, 0 };
    const bool in_stereo = self->_cfg.stereo;
    // A mono capture step yields two time steps. When a buffer fills after
    // the first one, the second is kept here for the next pending request so
    // back-to-back recordings stay continuous whatever their length.
    int32_t carry_value = 0;
    bool carry_valid = false;
    int32_t os_remain = oversampling;
    const size_t dma_buf_len = self->_cfg.dma_buf_len;
    /// dma_buf_len is the number of frames per DMA descriptor (dma_frame_num in _setup_i2s). Reads
    /// are done in chunks aligned to descriptor boundaries (one descriptor for stereo 16-bit, two
    /// for mono/PDM). Reading in smaller units makes the IDF i2s_channel_read discard the unread
    /// rest of a descriptor when the queue is congested, and the missing samples turn into phase
    /// errors (audible noise).
    const size_t read_bytes = dma_buf_len * 2 * sizeof(int16_t);
    int16_t* src_buf = (int16_t*)alloca(read_bytes);
    memset(src_buf, 0, read_bytes);

    _mic_i2s_read(self->_cfg.i2s_port, src_buf, read_bytes, &src_len, 10);
    _mic_i2s_read(self->_cfg.i2s_port, src_buf, read_bytes, &src_len, 10);

    while (self->_task_running)
    {
      // Requests carry a sequence number stamped by the serialized writers:
      // when both slots are pending, consume the older one. Slot identity
      // cannot express the order - a freed slot can be refilled while the
      // other one still holds an earlier request.
      recording_info_t* current_rec = &(self->_rec_info[0]);
      size_t dst_remain = current_rec->length.load(std::memory_order_acquire);
      size_t len1 = self->_rec_info[1].length.load(std::memory_order_acquire);
      if (len1 && dst_remain == 0)
      { // The two loads are not one snapshot: a publish pair can land
        // between them. Re-read slot 0 now that slot 1 is known pending -
        // the serialized writers make a still-empty slot 0 proof that
        // nothing older than slot 1's request exists.
        dst_remain = current_rec->length.load(std::memory_order_acquire);
      }
      // Unsigned half-range compare (no signed-conversion dependence): valid
      // while pending stamps stay within 2^31 of each other, which two slots
      // and a single consumer guarantee.
      if (len1 && (dst_remain == 0
                || ((self->_rec_info[1].seq - current_rec->seq) & 0x80000000u)))
      {
        current_rec = &(self->_rec_info[1]);
        dst_remain = len1;
      }
      if (dst_remain == 0)
      {
#if defined (SDL_h_)
        // No pending request: discard stale input just as the I2S idle
        // path discards its local input when it waits for a notification.
        SDL_ClearQueuedAudio(self->_capture_device);
        SDL_Delay(1);
#else
        ulTaskNotifyTake( pdTRUE, portMAX_DELAY );
#endif
        src_idx = ~0u;
        src_len = 0;
        sum_value[0] = 0;
        sum_value[1] = 0;
        carry_valid = false; // buffered input is dropped here as well; the carry is only for back-to-back requests
        os_remain = oversampling;
        continue;
      }

      // Write one element in the request's sample format.
      auto write_one = [&](int32_t value)
      {
        if (current_rec->is_16bit)
        {
          if (     value < INT16_MIN+16) { value = INT16_MIN+16; }
          else if (value > INT16_MAX-16) { value = INT16_MAX-16; }
          auto dst = (int16_t*)(current_rec->data);
          *dst++ = value;
          current_rec->data = dst;
        }
        else
        {
          value = ((value + 128) >> 8) + 128;
          if (     value < 0) { value = 0; }
          else if (value > 255) { value = 255; }
          auto dst = (uint8_t*)(current_rec->data);
          *dst++ = value;
          current_rec->data = dst;
        }
        --dst_remain;
      };
      // Write one time step (left, right). A mono request takes left only
      // (the caller has already averaged a stereo capture); a stereo request
      // whose last element is reached after left drops right, so an odd
      // stereo length ends with a lone left sample.
      auto write_step = [&](int32_t left, int32_t right)
      {
        write_one(left);
        if (current_rec->is_stereo && dst_remain) { write_one(right); }
      };
      auto release_current = [&](void)
      {
        // data has been walked forward while filling: step back over the
        // whole buffer to hand the caller the pointer they gave record().
        const size_t total = current_rec->length.load(std::memory_order_relaxed);
        void* released = (uint8_t*)current_rec->data - total * (current_rec->is_16bit ? 2 : 1);
        current_rec->length.store(0, std::memory_order_release);
#if !defined (SDL_h_)
        xSemaphoreGive(self->_task_semaphore);
#endif
        if (self->_cb_buffer_release)
        {
          self->_cb_buffer_release(self->_cb_buffer_release_args, released, total);
        }
      };

      if (carry_valid)
      {
        carry_valid = false;
        write_step(carry_value, carry_value);
        if (dst_remain == 0) { release_current(); continue; }
      }
      for (;;)
      {
        if (src_idx >= src_len)
        {
          /// Retry until valid data arrives. Falling through to the do-while below with an empty
          /// buffer would consume one extra frame at the head of the previous buffer (do runs once
          /// before the check), shifting the time axis by one input frame and causing audible phase
          /// noise.
          for (;;)
          {
            src_len = 0;
            if (!self->_task_running) { break; }
            if (ESP_OK == _mic_i2s_read(self->_cfg.i2s_port, src_buf, read_bytes, &src_len, 100)
             && src_len != 0 && 0 == (src_len & 3))
            { break; }
            // An immediately-failing read must not become a tight loop: a
            // high-priority capture task would then starve the very task
            // trying to publish the stop request.
#if defined (SDL_h_)
            SDL_Delay(1);
#else
            vTaskDelay(1);
#endif
          }
          /// only when the task is asked to stop (leave the consumer loop)
          if (src_len == 0) { break; }
          src_len >>= 1;
          src_idx = 0;
        }

        do
        {
          sum_value[0] += src_buf[src_idx  ];
          sum_value[1] += src_buf[src_idx+1];
          src_idx += 2;
        } while (--os_remain && (src_idx < src_len));

        if (os_remain) { continue; }
        os_remain = oversampling;

// Swap the half-word pair order observed on the classic ESP32 RX FIFO
// (the RX counterpart of the HW v1/v2 TX packing difference). ESP32-S2 is
// also HW v1 and might need the same swap, but no S2 device with a mic
// exists to verify, so only the verified classic ESP32 is handled here.
#if defined (CONFIG_IDF_TARGET_ESP32)
        auto sv0 = sum_value[1];
        auto sv1 = sum_value[0];
#else
        auto sv0 = sum_value[0];
        auto sv1 = sum_value[1];
#endif
        if (self->_cfg.use_adc) {
          sv0 -= 2048 * oversampling;
          sv1 -= 2048 * oversampling;
        }

        auto value_tmp = (sv0 + sv1) << 3;
        int32_t offset = self->_offset;
        // Automatic zero level adjustment
        offset -= (value_tmp + offset + 16) >> 5;
        self->_offset = offset;
        offset = (offset + 8) >> 4;
        sum_value[0] = sv0 + offset;
        sum_value[1] = sv1 + offset;

        int32_t noise_filter = self->_cfg.noise_filter_level;
        if (noise_filter)
        {
          for (int i = 0; i < 2; ++i)
          {
            int32_t v = (sum_value[i] * (256 - noise_filter) + prev_value[i] * noise_filter + 128) >> 8;
            prev_value[i] = v;
            sum_value[i] = v * f_gain;
          }
        }
        else
        {
          for (int i = 0; i < 2; ++i)
          {
            sum_value[i] *= f_gain;
          }
        }

        if (in_stereo)
        { // one time step (L, R); a mono request takes the average
          if (current_rec->is_stereo) { write_step(sum_value[0], sum_value[1]); }
          else { write_one((sum_value[0] + sum_value[1] + 1) >> 1); }
        }
        else
        { // two time steps; a stereo request duplicates each into L and R
          write_step(sum_value[0], sum_value[0]);
          if (dst_remain) { write_step(sum_value[1], sum_value[1]); }
          else { carry_value = sum_value[1]; carry_valid = true; }
        }
        sum_value[0] = 0;
        sum_value[1] = 0;
        if (dst_remain == 0)
        {
          release_current();
          break;
        }
      }
    }
    _mic_i2s_stop(self->_cfg.i2s_port);
    self->_i2s_active.store(false, std::memory_order_release);

    // Deleting itself here would race _end_locked()'s notify against the
    // TCB teardown. Acknowledge that the cleanup is done, then park and
    // let _end_locked() delete the task: the handle stays valid for as
    // long as anyone can use it.
#if !defined (SDL_h_)
    self->_task_exited.store(true, std::memory_order_release);
    vTaskSuspend(nullptr);
#endif
  }

  bool Mic_Class::begin(void)
  {
    // The public path joins the same _rec_lock -> _begin_lock order as
    // record() and end(): a lifecycle change (sample-rate teardown) must not
    // interleave with a record() that is publishing a request.
    for (;;)
    {
      bool zero = false;
      while (!_rec_lock.compare_exchange_strong(zero, true))
      {
        zero = false;
#if defined (SDL_h_)
        SDL_Delay(1);
#else
        vTaskDelay(1);
#endif
      }
      int result = _begin_raw(0);
      _rec_lock.store(false);
      if (result >= 0) { return result; }
#if defined (SDL_h_)
      SDL_Delay(1);
#else
      vTaskDelay(1);
#endif
    }
  }

  /// One begin attempt under _begin_lock: 1 = running, 0 = failed,
  /// -1 = a rate change is waiting for pending recordings to drain
  /// (the caller must release its locks, wait, and retry).
  int Mic_Class::_begin_raw(uint32_t sample_rate)
  {
    // record() calls begin() lazily from whichever task gets there first,
    // and both the setup and the sample-rate change tear the port down: two
    // of these racing rip the live channel out from under the running task.
    // One caller goes through at a time; the others wait for its outcome.
    // The already-running check also lives under the lock (vs. end()).
    bool zero = false;
    while (!_begin_lock.compare_exchange_strong(zero, true))
    {
      zero = false;
#if defined (SDL_h_)
      SDL_Delay(1);
#else
      vTaskDelay(1);
#endif
    }
    // The requested rate is validated before it is committed, and both
    // happen under the lock so they cannot interleave with another caller's
    // rate application or the rebuild decision below. 0 keeps the current
    // rate. A rejected rate must not poison the live config.
    {
      uint32_t rate = sample_rate ? sample_rate : _cfg.sample_rate;
      uint32_t os = _cfg.over_sampling;
      if (os < 1) { os = 1; } else if (os > 8) { os = 8; }
      if (rate == 0 || rate > (0x7FFFFFFFu / os))
      { // A zero rate cannot build a port clock. The effective rate
        // (rate x over_sampling) is kept below 2^31 so the divider search
        // never wraps internally; unreachable-but-representable rates are
        // then handled by its too-high branch instead of dividing by zero.
        // Rejected here so the default-rate overloads cannot smuggle a bad
        // value in via setSampleRate().
        _begin_lock.store(false);
        return 0;
      }
      if (rate != _cfg.sample_rate
#if defined (SDL_h_)
       && _task_thread_id.load(std::memory_order_acquire) != 0 && SDL_ThreadID() == _task_thread_id.load(std::memory_order_acquire))
#else
       && xTaskGetCurrentTaskHandle() == _task_handle.load(std::memory_order_acquire))
#endif
      { // the capture task (release callback) cannot rebuild itself: refuse
        // before the rate is committed, so the live rate stays usable.
        _begin_lock.store(false);
        return 0;
      }
      _cfg.sample_rate = rate;
    }
    if (_begun.load(std::memory_order_acquire) && _rec_sample_rate == _calc_rec_rate())
    {
      _begin_lock.store(false);
      return 1;
    }

    bool res = true;
    if (_task_running)
    {
      auto rate = _calc_rec_rate();
      if (_rec_sample_rate != rate)
      {
        if (isRecording())
        { // Rebuilding at a new rate has to wait for the queue to drain, but
          // never while holding the locks: end() could not get in meanwhile.
          // The caller waits outside and retries.
          _begin_lock.store(false);
          return -1;
        }
#if defined (SDL_h_)
        if (_task_thread_id.load(std::memory_order_acquire) != 0 && SDL_ThreadID() == _task_thread_id.load(std::memory_order_acquire))
#else
        if (xTaskGetCurrentTaskHandle() == _task_handle.load(std::memory_order_acquire))
#endif
        { // the capture task (release callback) cannot rebuild itself.
          _begin_lock.store(false);
          return 0;
        }
        _end_locked();
        _rec_sample_rate = rate;
      }
    }
    if (!_task_running)
    {
      // Record the rate the port is being built for; without this the next
      // begin() at the very same rate tears the port down and rebuilds it.
      _rec_sample_rate = _calc_rec_rate();
      res = _begin_locked();
    }
    _begin_lock.store(false);

    return res ? 1 : 0;
  }

  bool Mic_Class::_begin_locked(void)
  {
#if defined (SDL_h_)
    bool res = !_cb_set_enabled || _cb_set_enabled(_cb_set_enabled_args, true);
    if (res) { res = (ESP_OK == _setup_i2s()); }
    if (!res)
    {
      if (_cb_set_enabled) { _cb_set_enabled(_cb_set_enabled_args, false); }
      return false;
    }
    _i2s_active.store(false, std::memory_order_release);
    _task_running.store(true, std::memory_order_release);
    _task_handle = SDL_CreateThread([](void* args) -> int { mic_task(args); return 0; }, "mic_task", this);
    if (!_task_handle)
    {
      _end_locked();
      return false;
    }
    const uint32_t start = SDL_GetTicks();
    while (!_i2s_active.load(std::memory_order_acquire)
        && uint32_t(SDL_GetTicks() - start) < 1000) { SDL_Delay(1); }
    if (!_i2s_active.load(std::memory_order_acquire)
     || (_cb_post_start && !_cb_post_start(_cb_post_start_args)))
    {
      _end_locked();
      return false;
    }
    _begun.store(true, std::memory_order_release);
    return true;
#else
    if (_task_semaphore == nullptr) { _task_semaphore = xSemaphoreCreateBinary(); }
    // The task and the record() retry loop hand this to FreeRTOS without
    // null checks; running without it is not an option.
    if (_task_semaphore == nullptr) { return false; }

    bool res = true;
    if (_cb_set_enabled) { res = _cb_set_enabled(_cb_set_enabled_args, true); }

    if (res) { res = (ESP_OK == _setup_i2s()); }
    if (!res)
    { // no task to tear down yet, but whatever the enable callback powered
      // up still has to come back down. No driver uninstall here: this
      // attempt installed nothing (_setup_i2s cleans up its own failures),
      // and on the legacy driver the port could belong to someone else.
      if (_cb_set_enabled) { _cb_set_enabled(_cb_set_enabled_args, false); }
      return false;
    }
    if (res)
    {
      size_t stack_size = 2048 + (_cfg.dma_buf_len * sizeof(uint32_t));
      _task_exited.store(false, std::memory_order_release);
      _i2s_active.store(false, std::memory_order_release); // defensive: never start against a stale ready flag
      _task_running = true;
      TaskHandle_t handle = nullptr;
#if portNUM_PROCESSORS > 1
      if (_cfg.task_pinned_core < portNUM_PROCESSORS)
      {
        res = (pdPASS == xTaskCreatePinnedToCore(mic_task, "mic_task", stack_size, this, _cfg.task_priority, &handle, _cfg.task_pinned_core));
      }
      else
#endif
      {
        res = (pdPASS == xTaskCreate(mic_task, "mic_task", stack_size, this, _cfg.task_priority, &handle));
      }
      // The task cannot exit before end() clears _task_running, and end()
      // cannot run while this holds _begin_lock, so storing the handle
      // after creation cannot lose the task's own nullptr store.
      _task_handle.store(handle, std::memory_order_release);
      // _end_locked() takes the driver and the callback back down; it still
      // sees the class as running, which is what lets it do that.
      if (!res) { _end_locked(); }
      else
      { // Success means the port runs: wait for the task to enable the
        // channel, and fail the begin when that never happens. Without
        // this, an _mic_i2s_start() failure would leave record() returning
        // true for requests the task can never complete.
        const uint32_t start_tick = xTaskGetTickCount();
        while (!_i2s_active.load(std::memory_order_acquire)
            && (uint32_t)(xTaskGetTickCount() - start_tick) < pdMS_TO_TICKS(1000)) { vTaskDelay(1); }
        if (!_i2s_active.load(std::memory_order_acquire)
         || (_cb_post_start && !_cb_post_start(_cb_post_start_args)))
        {
          _end_locked();
          res = false;
        }
        if (res) { _begun.store(true, std::memory_order_release); }
      }
    }

    return res;
#endif
  }

  void Mic_Class::end(void)
  {
    // _rec_lock first, then _begin_lock - the same order _rec_raw() uses.
    // The former keeps a record() caller from publishing a request into a
    // port this end() is tearing down; the latter keeps end() from tearing
    // the port down while a begin() is still bringing it up.
    bool zero = false;
    while (!_rec_lock.compare_exchange_strong(zero, true))
    {
      zero = false;
#if defined (SDL_h_)
      SDL_Delay(1);
#else
      vTaskDelay(1);
#endif
    }
    zero = false;
    while (!_begin_lock.compare_exchange_strong(zero, true))
    {
      zero = false;
#if defined (SDL_h_)
      SDL_Delay(1);
#else
      vTaskDelay(1);
#endif
    }
    _end_locked();
    _begin_lock.store(false);
    _rec_lock.store(false);
  }

  void Mic_Class::_end_locked(void)
  {
    _begun.store(false, std::memory_order_release);
    if (!_task_running) { return; }
    _task_running = false;
#if defined (SDL_h_)
    if (_task_handle)
    {
      SDL_WaitThread(_task_handle, nullptr);
      _task_handle = nullptr;
    }
    _task_thread_id.store(0, std::memory_order_release);
#else
    TaskHandle_t handle = _task_handle.load(std::memory_order_acquire);
    if (handle)
    {
      // The task acks _task_exited after its I2S cleanup and then parks
      // itself; it never self-deletes, so the handle stays valid
      // throughout. The ack - not a scheduler state - is the completion
      // proof: ESP-IDF 4.0-4.2 report an indefinite notification wait as
      // eSuspended, so a state-only check could delete the task before
      // its cleanup ran. Keep nudging it: a single notify can be consumed
      // before it re-checks the stop flag.
      while (!_task_exited.load(std::memory_order_acquire))
      {
        xTaskNotifyGive(handle);
        vTaskDelay(1);
      }
      // Past the ack the task no longer blocks; wait for the actual park
      // so it is not deleted while still running on the other core.
      while (eTaskGetState(handle) != eSuspended) { vTaskDelay(1); }
      vTaskDelete(handle);
      _task_handle.store(nullptr, std::memory_order_release);
    }

#endif
    // an unfinished request would otherwise keep isRecording() reporting a recording.
    _rec_info[0].clear();
    _rec_info[1].clear();

    if (_cb_set_enabled) { _cb_set_enabled(_cb_set_enabled_args, false); }
#if defined (SDL_h_)
    if (_capture_device)
    {
      SDL_CloseAudioDevice(_capture_device);
      _capture_device = 0;
    }
#else
    _mic_i2s_driver_uninstall(_cfg.i2s_port);
#endif
  }

  void Mic_Class::recording_info_t::clear(void)
  {
    data = nullptr;
    index = 0;
    is_stereo = false;
    is_16bit = false;
    length.store(0, std::memory_order_release);
  }

  bool Mic_Class::_rec_raw(void* recdata, size_t array_len, bool flg_16bit, uint32_t sample_rate, bool flg_stereo)
  {
    // Serializes concurrent record() callers (two writers could otherwise
    // claim the same slot and mix their buffer metadata) and record()
    // against end() and begin() (a request could otherwise be published
    // into a port that a lifecycle change was tearing down).
    // The lock covers one begin plus one claim attempt: the wait for a free
    // slot happens outside it, so end() does not have to wait for the queue
    // to drain or for the capture side to make progress. The retry has no
    // fairness order - competing callers that keep requesting conflicting
    // sample rates can hold each other off indefinitely.
    // From the release callback (the capture task itself) a full queue is
    // reported at once (a free slot only comes from this task), but the lock
    // is waited for: the publisher notifies while still holding it, so the
    // callback often arrives before the unlock. A delay, not a spin, so a
    // one-core holder can run - and a bounded one, since the plain atomic
    // has no priority inheritance and a middle-priority task can keep the
    // holder off the CPU forever. A stop (end() / rate rebuild) holds the
    // lock while waiting for this task, and clears _task_running first.
    // Nothing to record into is a caller error, not a request.
    if (recdata == nullptr || array_len == 0) { return false; }
#if defined (SDL_h_)
    const bool in_task = (_task_thread_id.load(std::memory_order_acquire) != 0 && SDL_ThreadID() == _task_thread_id.load(std::memory_order_acquire));
#else
    const bool in_task = (xTaskGetCurrentTaskHandle() == _task_handle.load(std::memory_order_acquire));
#endif
    if (in_task && _rec_info[0].length.load(std::memory_order_acquire) != 0
                && _rec_info[1].length.load(std::memory_order_acquire) != 0)
    { // both slots taken; only this task frees one, so waiting is pointless.
      return false;
    }
    for (;;)
    {
      bool zero = false;
      uint32_t in_task_ticks = 0;
      while (!_rec_lock.compare_exchange_strong(zero, true))
      {
        if (in_task && (!_task_running.load(std::memory_order_acquire) || ++in_task_ticks > in_task_lock_wait_ticks)) { return false; }
        zero = false;
#if defined (SDL_h_)
        SDL_Delay(1);
#else
        vTaskDelay(1);
#endif
      }
      if (in_task && !_task_running.load(std::memory_order_acquire))
      { // a stop got the lock first and is now waiting for this task.
        _rec_lock.store(false);
        return false;
      }
      int result = _rec_try_locked(recdata, array_len, flg_16bit, sample_rate, flg_stereo);
      _rec_lock.store(false);
      if (result >= 0) { return result; }
      if (in_task) { return false; }
#if defined (SDL_h_)
      SDL_Delay(1);
#else
      xSemaphoreTake(_task_semaphore, 1);
#endif
    }
  }

  /// One publish attempt under _rec_lock: 1 = published, 0 = begin failed,
  /// -1 = try again (slot busy or a rate change is still draining);
  /// the caller waits outside the lock and retries.
  int Mic_Class::_rec_try_locked(void* recdata, size_t array_len, bool flg_16bit, uint32_t sample_rate, bool flg_stereo)
  {
    int res = _begin_raw(sample_rate);
    if (res <= 0) { return res; }
    // Any free slot will do: the consume order comes from the sequence
    // number stamped below, not from which slot a request lands in. A full
    // queue just means "come back later".
    size_t idx = 0;
    if (_rec_info[0].length.load(std::memory_order_acquire) != 0)
    {
      if (_rec_info[1].length.load(std::memory_order_acquire) != 0) { return -1; }
      idx = 1;
    }

    // Assigning the whole struct would let the length reach the task ahead of
    // the fields describing the data, and the task acts on a slot the moment
    // the length is there. Fill those in first and publish with the length.
    auto& slot = _rec_info[idx];
    slot.seq = _wr_seq++;
    slot.data = recdata;
    slot.index = 0;
    slot.is_stereo = flg_stereo;
    slot.is_16bit = flg_16bit;
    slot.length.store(array_len, std::memory_order_release);

    // Sent under _rec_lock on purpose: end() takes the same lock before it
    // deletes the task, so the handle cannot go stale between the load and
    // the notify.
#if !defined (SDL_h_)
    if (this->_task_handle)
    {
      xTaskNotifyGive(this->_task_handle);
    }
#endif
    return 1;
  }
#endif
}
