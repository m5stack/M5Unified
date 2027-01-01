// Copyright (c) M5Stack. All rights reserved.
// Licensed under the MIT license. See LICENSE file in the project root for full license information.
#ifndef M5UNIFIED_IMPLEMENTATION
#error "Speaker_Class.inl is part of M5Unified.cpp and is not meant to be included on its own"
#endif

#include "Speaker_Class.hpp"

#include "../M5Unified.hpp"

#if !defined (SDL_h_)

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

#include <sdkconfig.h>
#include <esp_log.h>

#include "m5unified_i2s.h"

#if __has_include (<hal/dac_ll.h>)
#include <hal/dac_types.h>
#include <hal/dac_ll.h>
#include <driver/rtc_io.h>
// ESP-IDF 6.1.1 renamed the DAC LL functions (dac_ll_pad_*) and added this header with them.
#if __has_include (<hal/dac_types_private.h>)
 #define M5UNIFIED_DAC_LL_PAD_API
#endif
#endif

#endif

#include <math.h>

namespace m5
{
#if defined (ESP_IDF_VERSION_VAL)
 #if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(4, 0, 0)
  #define COMM_FORMAT_I2S (I2S_COMM_FORMAT_STAND_I2S)
  #define COMM_FORMAT_MSB (I2S_COMM_FORMAT_STAND_MSB)
 #endif
 #if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(4, 3, 3)
  #define SAMPLE_RATE_TYPE uint32_t
 #endif
 #if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
  #define I2S_DRIVER_VERSION 2
 #endif
#endif
#ifndef I2S_DRIVER_VERSION
#define I2S_DRIVER_VERSION 1
#endif

#ifndef COMM_FORMAT_I2S
#define COMM_FORMAT_I2S (I2S_COMM_FORMAT_I2S)
#define COMM_FORMAT_MSB (I2S_COMM_FORMAT_I2S_MSB)
#endif

#ifndef SAMPLE_RATE_TYPE
#define SAMPLE_RATE_TYPE int
#endif

  const uint8_t Speaker_Class::_default_tone_wav[16] = { 177, 219, 246, 255, 246, 219, 177, 128, 79, 37, 10, 1, 10, 37, 79, 128 }; // sin wave data

#if defined (SDL_h_)
  esp_err_t Speaker_Class::_setup_i2s(void)
  {
    // Initialize on the caller before the playback thread starts, through
    // the same serialized entry point used by microphone capture.
    return detail::init_sdl_audio() ? ESP_OK : ESP_FAIL;
  }
#else

#if __has_include(<driver/i2s_std.h>)

  static i2s_chan_handle_t _spk_i2s_handle[M5UNIFIED_I2S_PORT_COUNT] = { nullptr, };

  static esp_err_t _spk_i2s_start(i2s_port_t port) {
    if (_spk_i2s_handle[port] == nullptr) { return ESP_FAIL; }
    return i2s_channel_enable(_spk_i2s_handle[port]);
  }
  static esp_err_t _spk_i2s_stop(i2s_port_t port)
  {
    if (_spk_i2s_handle[port] == nullptr) { return ESP_OK; }
    return i2s_channel_disable(_spk_i2s_handle[port]);
  }
  static esp_err_t _spk_i2s_write(i2s_port_t port, void* buf, size_t len, size_t* result, TickType_t tick) {
    return i2s_channel_write(_spk_i2s_handle[port], buf, len, result, tick);
  }
  static esp_err_t _spk_i2s_driver_uninstall(i2s_port_t port)
  {
    if (_spk_i2s_handle[port] != nullptr) {
      auto res = i2s_del_channel(_spk_i2s_handle[port]);
      /// Keep the handle when the deletion fails. (e.g. the channel is still running)
      if (res == ESP_OK) { _spk_i2s_handle[port] = nullptr; }
      return res;
    }
    return ESP_OK;
  }
#if defined (M5UNIFIED_I2S_ADC_DAC)
  static esp_err_t _spk_i2s_set_dac(i2s_port_t port, bool left_en, bool right_en) {
    if (port == I2S_NUM_0)
    { /// DACモードの設定を有効にする(I2S0のみ。I2S1はDAC,ADC非対応) ;
      bool dac_en = left_en || right_en;
      bool flg[2] = { right_en, left_en };
      static constexpr const gpio_num_t gpio_table[2] = { GPIO_NUM_25, GPIO_NUM_26 }; // for ESP32 (not ESP32S2, s2=gpio17,gpio18)
      static constexpr const dac_channel_t ch_table[] = { DAC_CHAN_0, DAC_CHAN_1 };
      for (int i = 0; i < 2; ++i)
      {
        bool en = flg[i];
        auto channel = ch_table[i];
        if (en)
        {
          auto gpio_num = gpio_table[i];
          rtc_gpio_init(gpio_num);
          rtc_gpio_set_direction(gpio_num, RTC_GPIO_MODE_DISABLED);
          rtc_gpio_pullup_dis(gpio_num);
          rtc_gpio_pulldown_dis(gpio_num);
 #if defined ( M5UNIFIED_DAC_LL_PAD_API )
          dac_ll_pad_power_on(channel);
        } else {
          dac_ll_pad_power_down(channel);
        }
      }
      if (dac_en == true) {
        dac_ll_sync_by_adc(false);
      }
      // dac_ll_digi_enable_dma() was split into the data source (shared by both channels) and the
      // DMA clock inversion. DIRECT also turns off the cosine generator of channel 0, which is not used here.
      dac_ll_pad_set_data_source(DAC_CHAN_0, dac_en ? DAC_DATA_SOURCE_DMA : DAC_DATA_SOURCE_DIRECT);
      dac_ll_dma_clk_inv(dac_en);
 #else
          dac_ll_power_on(channel);
        } else {
          dac_ll_power_down(channel);
        }
      }
      if (dac_en == true) {
        dac_ll_rtc_sync_by_adc(false);
      }
      dac_ll_digi_enable_dma(dac_en);
 #endif

      I2S0.conf2.lcd_en = true;
      I2S0.conf.tx_right_first = false;
      I2S0.conf.tx_msb_shift = 0;
      I2S0.conf.tx_short_sync = 0;
      return ESP_OK;
    }
    return ESP_FAIL;
  }
#endif

#else
  static esp_err_t _spk_i2s_start(i2s_port_t port)
  {
    return i2s_start(port);
  }
  static esp_err_t _spk_i2s_stop(i2s_port_t port)
  {
    return i2s_stop(port);
  }
  static esp_err_t _spk_i2s_write(i2s_port_t port, void* buf, size_t len, size_t* result, TickType_t tick)
  {
    return i2s_write(port, buf, len, result, tick);
  }
  static esp_err_t _spk_i2s_driver_uninstall(i2s_port_t port)
  {
    return i2s_driver_uninstall(port);
  }
#if defined (M5UNIFIED_I2S_ADC_DAC)
  static esp_err_t _spk_i2s_set_dac(i2s_port_t port, bool left_en, bool right_en) {
    if (port == I2S_NUM_0)
    { /// レジスタを操作してDACモードの設定を有効にする(I2S0のみ。I2S1はDAC,ADC非対応) ;
      i2s_dac_mode_t dac_mode = i2s_dac_mode_t::I2S_DAC_CHANNEL_DISABLE;
      if (left_en) {
        dac_mode = right_en ? I2S_DAC_CHANNEL_BOTH_EN : i2s_dac_mode_t::I2S_DAC_CHANNEL_LEFT_EN;
      }
      else if (right_en) {
        dac_mode = i2s_dac_mode_t::I2S_DAC_CHANNEL_RIGHT_EN;
      }
      i2s_set_dac_mode(dac_mode);
      I2S0.conf2.lcd_en = true;
      I2S0.conf.tx_right_first = false;
      I2S0.conf.tx_msb_shift = 0;
      I2S0.conf.tx_short_sync = 0;
      return ESP_OK;
    }
    return ESP_FAIL;
  }
#endif
#endif

  esp_err_t Speaker_Class::_setup_i2s(void)
  {
    if (_cfg.pin_data_out < 0) { return ESP_FAIL; }

#if defined (M5UNIFIED_I2S_ADC_DAC)
    /// DACが使用できるのはI2Sポート0のみ。;
    if (_cfg.use_dac && _cfg.i2s_port != I2S_NUM_0) { return ESP_FAIL; }
#endif
#if __has_include(<driver/i2s_std.h>)

    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(_cfg.i2s_port, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = _cfg.dma_buf_count;
    chan_cfg.dma_frame_num = _cfg.dma_buf_len;
    chan_cfg.auto_clear = true;
    esp_err_t err = _spk_i2s_driver_uninstall(_cfg.i2s_port);
    if (err != ESP_OK) { return err; }
    err = i2s_new_channel(&chan_cfg, &_spk_i2s_handle[_cfg.i2s_port], nullptr);
    if (err != ESP_OK) { return err; }

    i2s_std_config_t i2s_config;
    memset(&i2s_config, 0, sizeof(i2s_std_config_t));
    // On every chip whose raw divider path runs (M5UNIFIED_I2S_PLL_D2_HZ), I2S_CLK_SRC_DEFAULT
    // is the PLL_160M source that path expects, so no chip list is needed here. (The ESP32-P4
    // default is chosen at run time, which is why its clock stays driver managed.)
    i2s_config.clk_cfg.clk_src = i2s_clock_src_t::I2S_CLK_SRC_DEFAULT;
#if M5UNIFIED_I2S_DRIVER_MANAGED_CLK
    // Let the driver set the final clock (spk_task does not override the raw divider). Passing the
    // real rate here makes the clock transition during begin happen once, which keeps the external
    // codec (ES8388) locked. The default clock source (on ESP32-P4: XTAL 40 MHz when the minimum
    // supported revision is < 3, PLL_F160M for rev >= 3) is also left to the driver.
    i2s_config.clk_cfg.sample_rate_hz = _cfg.sample_rate;
    i2s_config.clk_cfg.mclk_multiple = i2s_mclk_multiple_t::I2S_MCLK_MULTIPLE_256;
#if defined (I2S_LL_DEFAULT_CLK_FREQ)
    // The driver requires source clock >= 2x MCLK, so with a 40 MHz source 256fs tops out near
    // 78 kHz. Above that, fall back to 128fs so the channel can still be initialized.
    if ((uint64_t)_cfg.sample_rate * 512 > I2S_LL_DEFAULT_CLK_FREQ) {
      i2s_config.clk_cfg.mclk_multiple = i2s_mclk_multiple_t::I2S_MCLK_MULTIPLE_128;
    }
#endif
#else
    i2s_config.clk_cfg.sample_rate_hz = 48000; // dummy setting
    i2s_config.clk_cfg.mclk_multiple = i2s_mclk_multiple_t::I2S_MCLK_MULTIPLE_128; // dummy setting
#endif
    i2s_config.slot_cfg.data_bit_width = i2s_data_bit_width_t::I2S_DATA_BIT_WIDTH_16BIT;
    i2s_config.slot_cfg.slot_bit_width = i2s_slot_bit_width_t::I2S_SLOT_BIT_WIDTH_16BIT;
    i2s_config.slot_cfg.slot_mode = (_cfg.stereo || _cfg.buzzer) ? i2s_slot_mode_t::I2S_SLOT_MODE_STEREO :  i2s_slot_mode_t::I2S_SLOT_MODE_MONO;
    i2s_config.slot_cfg.slot_mask = i2s_std_slot_mask_t::I2S_STD_SLOT_BOTH;
    i2s_config.slot_cfg.ws_width = 16;
    i2s_config.slot_cfg.ws_pol = false;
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
    i2s_config.gpio_cfg.dout = (gpio_num_t)_cfg.pin_data_out;
    i2s_config.gpio_cfg.mclk = (gpio_num_t)_cfg.pin_mck;
    i2s_config.gpio_cfg.din  = (gpio_num_t)I2S_PIN_NO_CHANGE;
    err = i2s_channel_init_std_mode(_spk_i2s_handle[_cfg.i2s_port], &i2s_config);
    if (err != ESP_OK)
    {
      _spk_i2s_driver_uninstall(_cfg.i2s_port);
      return err;
    }

#if defined (M5UNIFIED_I2S_ADC_DAC)
    if (_cfg.use_dac)
    {
      bool left_en = _cfg.stereo || (_cfg.pin_data_out == GPIO_NUM_26);
      bool right_en = _cfg.stereo || (_cfg.pin_data_out == GPIO_NUM_25);
      err = _spk_i2s_set_dac(_cfg.i2s_port, left_en, right_en);
      if (err != ESP_OK) { _spk_i2s_driver_uninstall(_cfg.i2s_port); }
    }
#endif

    return err;
#else

    i2s_config_t i2s_config;
    memset(&i2s_config, 0, sizeof(i2s_config_t));
    i2s_config.mode                 = (i2s_mode_t)( I2S_MODE_MASTER | I2S_MODE_TX );
    i2s_config.sample_rate          = 48000; // dummy setting
    i2s_config.bits_per_sample      = I2S_BITS_PER_SAMPLE_16BIT;
    i2s_config.channel_format       = _cfg.stereo || _cfg.buzzer
                                    ? I2S_CHANNEL_FMT_RIGHT_LEFT
                                    : I2S_CHANNEL_FMT_ONLY_RIGHT;
    i2s_config.communication_format = (i2s_comm_format_t)( COMM_FORMAT_I2S );
    i2s_config.tx_desc_auto_clear   = true;
#if I2S_DRIVER_VERSION > 1
    i2s_config.dma_desc_num         = _cfg.dma_buf_count;
    i2s_config.dma_frame_num        = _cfg.dma_buf_len;
#else
    i2s_config.dma_buf_count        = _cfg.dma_buf_count;
    i2s_config.dma_buf_len          = _cfg.dma_buf_len;
#endif
    i2s_pin_config_t pin_config;
    memset(&pin_config, ~0u, sizeof(i2s_pin_config_t)); /// all pin set to I2S_PIN_NO_CHANGE
#if defined (ESP_IDF_VERSION_VAL)
 #if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(4, 4, 1)
    pin_config.mck_io_num     = _cfg.pin_mck;
 #endif
#endif
    pin_config.bck_io_num     = _cfg.pin_bck;
    pin_config.ws_io_num      = _cfg.pin_ws;
    pin_config.data_out_num   = _cfg.pin_data_out;

    esp_err_t err;
    if (ESP_OK != (err = i2s_driver_install(_cfg.i2s_port, &i2s_config, 0, nullptr)))
    {
      _spk_i2s_driver_uninstall(_cfg.i2s_port);
      err = i2s_driver_install(_cfg.i2s_port, &i2s_config, 0, nullptr);
    }
    if (err != ESP_OK) { return err; }

#if defined (M5UNIFIED_I2S_ADC_DAC)
    if (_cfg.use_dac)
    {
      bool right_en = _cfg.stereo || (_cfg.pin_data_out == GPIO_NUM_25);
      bool left_en = _cfg.stereo || (_cfg.pin_data_out == GPIO_NUM_26);
      err = _spk_i2s_set_dac(_cfg.i2s_port, left_en, right_en);
    }
    else
#endif
    {
      err = i2s_set_pin(_cfg.i2s_port, &pin_config);
    }

    if (err != ESP_OK) { _spk_i2s_driver_uninstall(_cfg.i2s_port); }

    return err;
#endif
  }
#endif

  void calcClockDiv(uint32_t* div_a, uint32_t* div_b, uint32_t* div_n, uint32_t baseClock, uint32_t targetFreq)
  {
    if (baseClock <= targetFreq << 1)
    { /// Nは最小2のため、基準クロックが目標クロックの2倍より小さい場合は値を確定する;
      *div_n = 2;
      *div_a = 1;
      *div_b = 0;
      return;
    }
    uint32_t save_n = 255;
    uint32_t save_a = 63;
    uint32_t save_b = 62;
    if (targetFreq)
    {
      float fdiv = (float)baseClock / targetFreq;
      uint32_t n = (uint32_t)fdiv;
      if (n < 256)
      {
        fdiv -= n;

        float check_base = baseClock;
// 探索時の誤差を少なくするため、値を大きくしておく;
        while ((int32_t)targetFreq >= 0) { targetFreq <<= 1; check_base *= 2; }
        float check_target = targetFreq;

        uint32_t save_diff = UINT32_MAX;
        if (n < 255)
        { /// 初期値の設定はNがひとつ上のものを設定しておく;
          save_a = 1;
          save_b = 0;
          save_n = n + 1;
          save_diff = abs((int)(check_target - check_base / (float)save_n));
        }

        for (uint32_t a = 1; a < 64; ++a)
        {
          uint32_t b = roundf(a * fdiv);
          if (a <= b) { continue; }
          uint32_t diff = abs((int)(check_target - ((check_base * a) / (n * a + b))));
          if (save_diff <= diff) { continue; }
          save_diff = diff;
          save_a = a;
          save_b = b;
          save_n = n;
          if (!diff) { break; }
        }
      }
    }
    *div_n = save_n;
    *div_a = save_a;
    *div_b = save_b;
  }

/// レート変換係数 (実際に設定されるレートが浮動小数になる場合があるため、入力と出力の両方のサンプリングレートに係数を掛け、誤差を減らす);
  #define SAMPLERATE_MUL 256

  void Speaker_Class::spk_task(void* args)
  {
    auto self = (Speaker_Class*)args;
    const bool out_stereo = self->_cfg.stereo;
    const size_t dma_buf_len = self->_cfg.dma_buf_len & ~1;

#if defined (SDL_h_)

    SDL_AudioSpec fmt;
    fmt.freq = self->_cfg.sample_rate;
    fmt.format = AUDIO_S16LSB;
    fmt.channels = self->_cfg.stereo ? 2 : 1;
    fmt.samples = dma_buf_len;
    fmt.callback = nullptr;
    auto res = SDL_OpenAudio(&fmt, nullptr);
    if (res == 0)
    {
      SDL_PauseAudio(0);
    }
    const int32_t spk_sample_rate_x256 = self->_cfg.sample_rate * SAMPLERATE_MUL;

#else
    const i2s_port_t i2s_port = self->_cfg.i2s_port;

#if M5UNIFIED_I2S_DRIVER_MANAGED_CLK
    // The clock was already set to its final driver-managed value in _setup_i2s (real rate, 256fs;
    // 128fs only for high rates with a 40 MHz source). The driver's fractional divider (a/b <= 511)
    // is accurate enough, so the nominal rate is used for conversion.
    const int32_t spk_sample_rate_x256 = self->_cfg.sample_rate * SAMPLERATE_MUL;
#else
    static constexpr uint32_t PLL_D2_CLK = M5UNIFIED_I2S_PLL_D2_HZ;
    uint32_t bits = (self->_cfg.use_dac) ? 1 : 16; /// 1サンプリング当たりの出力ビット数;
    uint32_t div_a, div_b, div_n;
    uint32_t div_m = 32 / bits; /// MCLKを使用しない場合、サンプリングレート誤差が少なくなるようにdiv_mを調整する;
    // MCLKを使用するデバイスに対応する場合には、div_mを使用してBCKとMCKの比率を調整する;
    if ((uint_fast16_t)self->_cfg.pin_mck < GPIO_NUM_MAX) {
      div_m = 8;
    }

    { /// At low sample rates the divider exceeds the limit of n (255); raise the BCK divider
      /// (div_m) to stay in range. Otherwise n saturates and the real rate drifts a lot (e.g.
      /// 14649 Hz for a 12000 Hz request on ESP32-S3), and the resampler produces interpolation
      /// distortion.
      const uint64_t limit = 255ULL * bits * self->_cfg.sample_rate;
      if (limit) {
        uint32_t min_m = (uint32_t)((PLL_D2_CLK + limit - 1) / limit);
        if (div_m < min_m) {
          /// 63 is the common safe limit for both raw register paths: HW v1 stores the raw value in
          /// a 6-bit field (max 63), HW v2 stores divisor-1 (64 alone would fit).
          div_m = (min_m < 63) ? min_m : 63;
        }
      }
    }

    calcClockDiv(&div_a, &div_b, &div_n, PLL_D2_CLK, div_m * bits * self->_cfg.sample_rate);

    /// 実際に設定されたサンプリングレートの算出を行う;
    const int32_t spk_sample_rate_x256 = (float)PLL_D2_CLK * SAMPLERATE_MUL / ((float)(div_b * div_m * bits) / (float)div_a + (div_n * div_m * bits));
//  ESP_EARLY_LOGW("Speaker_Class", "sample rate:%d Hz = %d MHz/(%d+(%d/%d))/%d/%d = %d Hz", self->_cfg.sample_rate, PLL_D2_CLK / 1000000, div_n, div_b, div_a, div_m, bits, spk_sample_rate_x256 / SAMPLERATE_MUL);

    auto dev = &I2S0;
#if M5UNIFIED_I2S_PORT_COUNT >= 2
    if (i2s_port == (i2s_port_t)I2S_NUM_1) { dev = &I2S1; }
#if M5UNIFIED_I2S_PORT_COUNT >= 3
    else if (i2s_port == (i2s_port_t)I2S_NUM_2) { dev = &I2S2; }
#if M5UNIFIED_I2S_PORT_COUNT >= 4
    else if (i2s_port == (i2s_port_t)I2S_NUM_3) { dev = &I2S3; }
#endif
#endif
#endif

#if defined (M5UNIFIED_I2S_HW_V2)
    // モノラル設定時、同じデータを左右両方に送信する設定
    if (!self->_cfg.stereo && !self->_cfg.use_dac && !self->_cfg.buzzer)
    {
      dev->tx_conf.tx_mono = 1;
      dev->tx_conf.tx_chan_equal = 1;
    }

#if defined (M5UNIFIED_I2S_USE_LL)
    i2s_ll_tx_set_bck_div_num(dev, div_m); // (the register location differs per chip; the HAL absorbs it)
#else // ESP-IDF v4 HW v2 targets (ESP32-S3/C3): the HAL header is not C++-clean, write directly
    dev->tx_conf1.tx_bck_div_num = div_m - 1;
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
    i2s_ll_tx_set_raw_clk_div(dev, div_n, div_x, div_y, div_b, yn1);
#endif

#if __has_include (<soc/pcr_struct.h>) // for C6
    PCR.i2s_tx_clkm_div_conf.i2s_tx_clkm_div_x = div_x;
    PCR.i2s_tx_clkm_div_conf.i2s_tx_clkm_div_y = div_y;
    PCR.i2s_tx_clkm_div_conf.i2s_tx_clkm_div_z = div_b;
    PCR.i2s_tx_clkm_div_conf.i2s_tx_clkm_div_yn1 = yn1;
    PCR.i2s_tx_clkm_conf.i2s_tx_clkm_div_num = div_n;
    PCR.i2s_tx_clkm_conf.i2s_tx_clkm_sel = 1;   // PLL_240M_CLK(C6) / PLL_F120M_CLK(C61)
    PCR.i2s_tx_clkm_conf.i2s_tx_clkm_en = 1;
#if defined (CONFIG_IDF_TARGET_ESP32C6)
    PCR.pll_div_clk_en.pll_240m_clk_en = 1;
#elif defined (CONFIG_IDF_TARGET_ESP32C61)
    PCR.pll_div_clk_en.pll_120m_clk_en = 1;
#endif
#elif defined ( I2S_TX_CLKM_DIV_X )
    dev->tx_clkm_div_conf.tx_clkm_div_x = div_x;
    dev->tx_clkm_div_conf.tx_clkm_div_y = div_y;
    dev->tx_clkm_div_conf.tx_clkm_div_z = div_b;
    dev->tx_clkm_div_conf.tx_clkm_div_yn1 = yn1;
    dev->tx_clkm_conf.tx_clkm_div_num = div_n;
    dev->tx_clkm_conf.tx_clk_sel = 1;   // PLL_240M_CLK
    dev->tx_clkm_conf.clk_en = 1;       // I2S module common clock gate (physically located in the TX register)
    dev->tx_clkm_conf.tx_clk_active = 1;
#endif

    // Latch the whole clock/format configuration at once. This is the same
    // sequence as the HAL's i2s_ll_tx_update (the function itself does not exist
    // before ESP-IDF v5.5): the hardware self-clears the bit once the update has
    // been synchronized into the I2S clock domain. The wait is deliberately
    // unbounded to match the HAL implementation; the module clocks are already
    // enabled by the driver at this point, so the bit always clears.
    dev->tx_conf.tx_update = 1;
    while (dev->tx_conf.tx_update) {} // wait for the hardware to clear the update bit

#else

    dev->sample_rate_conf.tx_bck_div_num = div_m;
    dev->clkm_conf.clkm_div_a = div_a;
    dev->clkm_conf.clkm_div_b = div_b;
    dev->clkm_conf.clkm_div_num = div_n;
#if defined (CONFIG_IDF_TARGET_ESP32S2)
    dev->clkm_conf.clk_sel = 2; // PLL_160M ( 1=APLL )
#else
    dev->clkm_conf.clka_en = 0; // APLL disable : PLL_160M
#endif

    // If TX is not reset here, BCK polarity may be inverted.
    dev->conf.tx_reset = 1;
    dev->conf.tx_fifo_reset = 1;
    dev->conf.tx_reset = 0;
    dev->conf.tx_fifo_reset = 0;

#endif
#endif // !M5UNIFIED_I2S_DRIVER_MANAGED_CLK (raw クロック設定ブロック全体)
    // i2s_zero_dma_buffer(i2s_port);

    enum spk_i2s_state
    {
      spk_i2s_stop,
      spk_i2s_mute,
      spk_i2s_run,
    };
    spk_i2s_state flg_i2s_started = spk_i2s_stop;
#endif
    // ステレオ出力の場合は倍率を2倍する
    const float magnification = (float)(self->_cfg.magnification << out_stereo) / spk_sample_rate_x256 / (1 << 28);

    int32_t dac_offset = std::min(INT16_MAX-255, self->_cfg.dac_zero_level << 8);

    uint8_t buf_cnt = 0;
    bool flg_nodata = false;

    union
    {
      int16_t surplus16 = 0;
      uint8_t surplus[2];
    };

    int32_t* sound_buf32 = (int32_t*)alloca(dma_buf_len * sizeof(int32_t));

#if !defined (SDL_h_)
    // Fill one write of sound_buf32 with a DAC level: the hold level (dac_offset), or a smoothstep ramp
    // (x^2 (3 - 2x): flat at both ends like a half-cosine, in integer math) between dac_offset and 0.
    // The fraction below one DAC step is carried per sample like the playback path does; without the
    // carry a small bias is written as whole steps, an audible staircase of clicks on the 8-bit DAC.
    enum dac_fill_t { dac_hold, dac_fall, dac_rise };
    uint8_t* const carry = surplus;  // a lambda cannot capture a member of the anonymous union
    auto fill_dac = [&](size_t words, dac_fill_t mode)
    {
      const uint32_t steps = out_stereo ? dma_buf_len : dma_buf_len << 1;
      auto level = [&](size_t t) -> int32_t
      {
        if (mode == dac_hold) { return dac_offset; }
        uint32_t x = (uint32_t)((t << 15) / steps);           // 0 .. <1 in Q15
        uint32_t y = ((x * x >> 15) * (98304 - 2 * x)) >> 15; // x^2 (3 - 2x) in Q15
        if (mode == dac_fall) { y = 32768 - y; }
        return (int32_t)(((uint32_t)dac_offset * y) >> 15);
      };
      for (size_t idx = 0; idx < words; ++idx)
      { // mono packs two time steps per word; stereo packs L/R of the same step
        size_t t = out_stereo ? idx : idx << 1;
        int32_t v1 = level(t) + carry[0];
        carry[0] = v1;
        int32_t v2 = level(out_stereo ? t : t + 1) + carry[out_stereo];
        carry[out_stereo] = v2;
        sound_buf32[idx] = v1 << 16 | v2;
      }
    };
#endif


    while (self->_task_running.load(std::memory_order_acquire))
    {
      if (flg_nodata)
      {
#if defined (SDL_h_)
        SDL_Delay(1);
        if (0 == (self->_play_channel_bits.load())) { continue; }
#else
        if (buf_cnt)
        { // (no data... wait for new data)
          --buf_cnt;
          if (self->_cfg.buzzer)
          {
            uint32_t wait_msec = 1 + (self->_cfg.dma_buf_len / (spk_sample_rate_x256 >> 17));
            flg_nodata = (0 == ulTaskNotifyTake( pdFALSE, wait_msec ));
          }
          else
          { // Keep the DMA fed at the hold level instead of sleeping. A timed wait can let the
            // DMA reach the auto-cleared buffers, which output 0 (on the DAC, a drop to the zero
            // level and a jump back to the bias). The blocking write paces this loop.
            size_t words = dma_buf_len >> 1;
            if (self->_cfg.use_dac)
            {
              fill_dac(words, dac_hold);
            }
            else
            {
              memset(sound_buf32, 0, words * sizeof(int32_t));
            }
            size_t write_bytes;
            _spk_i2s_write(i2s_port, sound_buf32, words * sizeof(int32_t), &write_bytes, portMAX_DELAY);
            flg_nodata = (0 == ulTaskNotifyTake( pdFALSE, 0 ));
          }
        }

        if (flg_nodata && 0 == buf_cnt)
        {
          if (self->_cfg.use_dac && dac_offset)
          { // Gradual transition of DAC output to 0;
            flg_i2s_started = spk_i2s_mute;
            fill_dac(dma_buf_len, dac_fall);
            size_t write_bytes;
            _spk_i2s_write(i2s_port, sound_buf32, dma_buf_len * sizeof(int32_t), &write_bytes, portMAX_DELAY);
            if (self->_cfg.dac_zero_level == 0)
            {
              dac_offset = 0;
            }
          }

          // バッファ全てゼロになるまで出力を繰返す;
          memset(sound_buf32, 0, dma_buf_len * sizeof(uint32_t));
          // DAC使用時は長めに設定する
          size_t retry = (self->_cfg.dma_buf_count << self->_cfg.use_dac) + 1;
          if (self->_cfg.use_dac && dma_buf_len)
          { // Keep I2S running at the zero level for about a second before stopping it. Stopping and
            // restarting I2S steps the DAC output (a pop at both ends of a sound), so short pauses
            // between sounds (melodies, key clicks) stay free of it.
            size_t per_sec = (spk_sample_rate_x256 / SAMPLERATE_MUL) / (out_stereo ? dma_buf_len : dma_buf_len << 1);
            if (retry < per_sec) { retry = per_sec; }
          }
          while (!ulTaskNotifyTake( pdTRUE, 0 ) && --retry)
          {
            size_t write_bytes;
            _spk_i2s_write(i2s_port, sound_buf32, dma_buf_len * sizeof(int32_t), &write_bytes, portMAX_DELAY);
          }

          if (!retry)
          {
#if defined (M5UNIFIED_I2S_ADC_DAC)
            if (self->_cfg.use_dac)
            {
              flg_i2s_started = spk_i2s_stop;
              _spk_i2s_stop(i2s_port);
              _spk_i2s_set_dac(i2s_port, false, false); //i2s_dac_mode_t::I2S_DAC_CHANNEL_DISABLE);
            }
#endif
            // 新しいデータが届くまで待機;
            ulTaskNotifyTake( pdTRUE, portMAX_DELAY );
          }
        }
#endif
      }

#if !defined (SDL_h_)
      ulTaskNotifyTake( pdTRUE, 0 );
#endif


    flg_nodata = true;

#if defined (SDL_h_)
      uint32_t border = std::max<int>(2048, self->_cfg.sample_rate >> 3);
      while (SDL_GetQueuedAudioSize(1) > border) { SDL_Delay(1); }
#else
      if (flg_i2s_started != spk_i2s_run)
      {
        if (flg_i2s_started == spk_i2s_stop)
        {
#if defined (M5UNIFIED_I2S_ADC_DAC)
          if (self->_cfg.use_dac)
          {
            bool left_en = out_stereo || (self->_cfg.pin_data_out == GPIO_NUM_26);
            bool right_en = out_stereo || (self->_cfg.pin_data_out == GPIO_NUM_25);
            _spk_i2s_set_dac(i2s_port, left_en, right_en);
          }
#endif
          _spk_i2s_start(i2s_port);
        }

        // not when end() woke the task from the zero level: raising the bias just before the pin
        // is pulled low would add a pop
        if (self->_cfg.use_dac && self->_cfg.dac_zero_level != 0 && self->_task_running.load(std::memory_order_acquire))
        {
          fill_dac(dma_buf_len, dac_rise);
          size_t write_bytes;
          _spk_i2s_write(i2s_port, sound_buf32, dma_buf_len * sizeof(int32_t), &write_bytes, portMAX_DELAY);
        }
        flg_i2s_started = spk_i2s_run;
      }
#endif
      memset(sound_buf32, 0, dma_buf_len * sizeof(int32_t));

      float volume = magnification * (self->_master_volume * self->_master_volume);

      size_t data_length = 0;

      for (size_t ch = 0; ch < sound_channel_count; ++ch)
      {
        if (0 == (self->_play_channel_bits.load() & (1u << ch))) { continue; }

        auto ch_info = &(self->_ch_info[ch]);
        int ch_diff = ch_info->diff;
        size_t ch_index = ch_info->index;

        wav_info_t* current_wav = &(ch_info->current);
        bool flip = ch_info->flip.load(std::memory_order_relaxed);
        uint8_t next_state = ch_info->wavinfo[flip].state.load(std::memory_order_acquire);

        size_t idx = 0;
        bool flush_partial = false;

        if (current_wav->repeat == 0
         || ((next_state & (wav_phase_mask | wav_state_stop_current)) == (wav_phase_published | wav_state_stop_current)))
        {
label_next_wav:
          next_state = ch_info->wavinfo[flip].state.load(std::memory_order_acquire);
          if ((next_state & wav_phase_mask) == wav_phase_published
           && ch_info->wavinfo[flip].state.compare_exchange_strong(next_state
              , (uint8_t)((next_state & ~wav_phase_mask) | wav_phase_playing)
              , std::memory_order_acquire, std::memory_order_relaxed))
          { // the claim above is what makes the payload of the slot readable.
            wav_info_t& incoming = ch_info->wavinfo[flip].info;
            bool clear_idx = ((next_state & wav_state_stop_marker)
                          || !incoming.no_clear_index
                          || (incoming.data != current_wav->data));
            // the request being replaced (finished or cut) is released below,
            // once its slot is back with the writers; null once idle (see the
            // idle path) so a request is never released twice.
            const void* released = current_wav->data;
            *current_wav = incoming;
            if (next_state & wav_state_stop_marker)
            { // a pure stop: nothing to play. The slot itself is retired
              // further below, once flip has moved off of it - freeing it
              // here would let a writer claim it while flip still points at
              // it, and the later retirement would wipe that claim out.
              flush_partial = false;
              current_wav->clear();
            }
            // the finished (or cut) request goes back to the writers before
            // flip moves, so a claim through the fresh flip cannot miss it;
            // the wakeup comes last so a woken writer finds flip already moved.
            ch_info->wavinfo[!flip].state.store(wav_phase_empty, std::memory_order_release);
            ch_info->flip.store(!flip, std::memory_order_relaxed);
            flip = !flip;
#if !defined (SDL_h_)
            xSemaphoreGive(self->_task_semaphore);
#endif
            if (ch < sound_channel_max && released && self->_cb_buffer_release)
            {
              self->_cb_buffer_release(self->_cb_buffer_release_args, released, ch);
            }

            if (clear_idx)
            {
              ch_index = 0;
            }
          }
          else if (current_wav->repeat != 0)
          { // a writer snatched the request away first: the current sound
            // stays until whatever they are publishing arrives.
            goto label_play;
          }
          if (current_wav->repeat == 0)
          {
            ch_info->wavinfo[!flip].state.store(wav_phase_empty, std::memory_order_release);
#if !defined (SDL_h_)
            xSemaphoreGive(self->_task_semaphore);
#endif
            self->_play_channel_bits.fetch_and(~(1u << ch));
            if (current_wav->data)
            { // finished with nothing queued behind it: release it here and
              // forget it, so the next adoption does not release it again.
              // (index is reset below anyway, so no_clear_index is unaffected.)
              if (ch < sound_channel_max && self->_cb_buffer_release)
              {
                self->_cb_buffer_release(self->_cb_buffer_release_args, current_wav->data, ch);
              }
              current_wav->data = nullptr;
            }
            next_state = ch_info->wavinfo[flip].state.load(std::memory_order_acquire);
            if ((next_state & wav_phase_mask) != wav_phase_published)
            { // nothing to do; a writer caught mid-publish raises the bit itself.
              ch_info->diff = 0;
              ch_info->index = 0;
              if (flush_partial)
              { // Keep I2S words aligned and avoid a trailing half-word on HW v1.
                const size_t flush_length = (idx + 1) & ~size_t{1};
                if (data_length < flush_length) { data_length = flush_length; }
              }
              continue;
            }
            self->_play_channel_bits.fetch_or(1u << ch);
            goto label_next_wav;
          }
        }
label_play:
        auto data = (const uint8_t*)current_wav->data;
        const bool in_stereo = current_wav->is_stereo;
        const int32_t in_rate = current_wav->sample_rate_x256;
        int32_t tmp = ch_info->volume;
        tmp *= tmp;
        // 8bitのデータの場合は倍率を256倍する
        if (!current_wav->is_16bit) { tmp <<= 8; }
        const float ch_v = volume * tmp;

        auto liner_base = ch_info->liner_buf[0];
        auto liner_prev = ch_info->liner_buf[1];

        if (ch_diff < 0) { goto label_continue_sample; }

        if (ch_index >= current_wav->length)
        {
label_wav_end:
          ch_index -= current_wav->length;
          auto repeat = current_wav->repeat;
          if (repeat != ~0u)
          {
            current_wav->repeat = --repeat;
            if (repeat == 0)
            {
              flush_partial = true;
              goto label_next_wav;
            }
          }
        }

        do
        {
          do
          {
            if (ch_index >= current_wav->length)
            {
              goto label_wav_end;
            }

            int32_t l, r;
            if (current_wav->is_16bit)
            {
              auto wav = (const int16_t*)data;
              l = wav[ch_index];
              r = wav[ch_index += in_stereo];
              ch_index++;
              if (!current_wav->is_signed)
              {
                l = (l & 0xFFFF) + INT16_MIN;
                r = (r & 0xFFFF) + INT16_MIN;
              }
            }
            else
            {
              l = data[ch_index];
              r = data[ch_index += in_stereo];
              ch_index++;
              if (current_wav->is_signed)
              {
                l = (int8_t)l;
                r = (int8_t)r;
              }
              else
              {
                l += INT8_MIN;
                r += INT8_MIN;
              }
            }

            liner_prev[0] = liner_base[0];
            if (out_stereo)
            {
              liner_prev[1] = liner_base[1];
              liner_base[1] = r * ch_v;
            }
            else
            {
              l += r;
            }
            liner_base[0] = l * ch_v;

            ch_diff -= spk_sample_rate_x256;
          } while (ch_diff >= 0);

label_continue_sample:

/// liner_prevからliner_baseへの２サンプル間の線形補間;
          float base_l = liner_base[0];
          float step_l = base_l - liner_prev[0];
          base_l *= spk_sample_rate_x256;
          base_l += step_l * ch_diff;
          step_l *= in_rate;
          int32_t b_l = base_l;
          int32_t s_l = step_l;
          if (out_stereo)
          {
            float base_r = liner_base[1];
            float step_r = base_r - liner_prev[1];
            base_r *= spk_sample_rate_x256;
            base_r += step_r * ch_diff;
            step_r *= in_rate;
            int32_t b_r = base_r;
            int32_t s_r = step_r;
            do
            {
              sound_buf32[  idx] += b_l;
              sound_buf32[++idx] += b_r;
              b_l += s_l;
              b_r += s_r;
              ch_diff += in_rate;
            } while (++idx < dma_buf_len && ch_diff < 0);
          }
          else
          {
            do
            {
              sound_buf32[idx] += b_l;
              b_l += s_l;
              ch_diff += in_rate;
            } while (++idx < dma_buf_len && ch_diff < 0);
          }
          if (data_length < idx) { data_length = idx; }
        } while (idx < dma_buf_len);
        ch_info->diff = ch_diff;
        ch_info->index = ch_index;
      }

      flg_nodata = (data_length == 0);

      if (!flg_nodata)
      {
        if (++buf_cnt >= self->_cfg.dma_buf_count)
        {
          buf_cnt = self->_cfg.dma_buf_count;
        }

        if (self->_cfg.use_dac)
        {
  /// DAC出力は cfg.dac_zero_levelが0に設定されている場合、振幅のオフセットを動的に変更する。;
  /// DAC出力が低いほどノイズ音が減るため、なるべくDAC出力を下げてノイズを低減することを目的とする。;
          const bool zero_bias = (self->_cfg.dac_zero_level == 0);
          bool biasing = zero_bias;
          size_t idx = 0;
          do
          {
            int32_t v1 = sound_buf32[  idx] >> 8;
            int32_t v2 = sound_buf32[++idx] >> 8;
            int32_t vabs = std::max(abs(v1), abs(v2));
            if (dac_offset <= vabs)
            {
              if (zero_bias)
              {
                dac_offset = (INT16_MAX-255 < vabs) ? INT16_MAX-255 : vabs;
                biasing = false;
              }
              v1 += dac_offset;
              v2 += dac_offset;
              if (v1 < 0) { v1 = 0; }
              else if (v1 > UINT16_MAX) { v1 = UINT16_MAX; }
              if (v2 < 0) { v2 = 0; }
              else if (v2 > UINT16_MAX) { v2 = UINT16_MAX; }
            }
            else
            {
              v1 += dac_offset + surplus[0];
              surplus[0] = v1;
              v2 += dac_offset + surplus[out_stereo];
              surplus[out_stereo] = v2;
            }
            sound_buf32[idx >> 1] = v1 << 16 | v2;
          } while (++idx < data_length);
          if (biasing) { dac_offset -= (dac_offset * data_length) >> 15; }
        }
        else if (self->_cfg.buzzer)
        {
  /// ブザー出力は 1bit ΔΣ方式。 I2Sデータ出力をブザーの駆動信号として利用する;
  /// 出力はモノラル限定だが、I2Sへはステレオ扱いで出力する。;
  /// (I2Sをモノラル設定にした場合は同じデータが２チャンネル分送信されてしまうため、敢えてステレオ扱いとしている);
          int32_t tmp = (uint16_t)surplus16;
          size_t idx = 0;
          do
          {
            int32_t v = sound_buf32[idx] >> 8;
            v = INT16_MIN - v;
            uint32_t bitdata = 0;
            uint32_t bit = 0x80000000;
            do
            {
              if ((tmp += v) < 0)
              {
                tmp += 0x10000;
                bitdata |= bit;
              }
            } while (bit >>= 1);
            sound_buf32[idx] = bitdata;
          } while (++idx < data_length);
          surplus16 = flg_nodata ? 0x8000 : tmp;
        }
        else
        {
          size_t idx = 0;
          do
          {
            int32_t v1 = sound_buf32[idx] >> 8;
            if (v1 < INT16_MIN) { v1 = INT16_MIN; }
            else if (v1 > INT16_MAX) { v1 = INT16_MAX; }

            int32_t v2 = sound_buf32[++idx] >> 8;
            if (v2 < INT16_MIN) { v2 = INT16_MIN; }
            else if (v2 > INT16_MAX) { v2 = INT16_MAX; }

#if defined (M5UNIFIED_I2S_HW_V2)
            // I2S HW v2 (e.g. ESP32-S3) transmits the lower half-word of each 32-bit
            // word first (memory order), so the earlier sample v1 goes to the lower
            // half. Using the HW v1 layout here would swap every pair of samples on
            // the wire, producing audible fs/2 image noise. (For mono output this
            // corrupts the sample order; for stereo it swaps the L/R channels.)
            sound_buf32[idx >> 1] = (int32_t)(((uint32_t)(uint16_t)v2 << 16) | (uint16_t)v1);
#else
            // I2S HW v1 (ESP32/ESP32-S2) transmits the upper half-word first.
            sound_buf32[idx >> 1] = (int32_t)(((uint32_t)(uint16_t)v1 << 16) | (uint16_t)v2);
#endif
          } while (++idx < data_length);
        }

#if defined (SDL_h_)
        SDL_QueueAudio(1, sound_buf32, data_length * sizeof(int16_t));
#else
        size_t write_bytes;
        size_t data_bytes = data_length * sizeof(int16_t) << self->_cfg.buzzer;
        _spk_i2s_write(i2s_port, sound_buf32, data_bytes, &write_bytes, 0);
        if (write_bytes < data_bytes) {
          auto sb8 = (uint8_t*)sound_buf32;
          _spk_i2s_write(i2s_port, &sb8[write_bytes], data_bytes - write_bytes, &write_bytes, portMAX_DELAY);
          buf_cnt = self->_cfg.dma_buf_count;
        }
#endif
      }
    }
#if defined ( SDL_h_ )
    SDL_CloseAudioDevice(1);
    SDL_CloseAudio();
#else
    _spk_i2s_stop(i2s_port);
#if defined (M5UNIFIED_I2S_ADC_DAC)
    if (self->_cfg.use_dac)
    {
      _spk_i2s_set_dac(i2s_port, false, false);
      m5gfx::gpio_lo(self->_cfg.pin_data_out);
      m5gfx::pinMode(self->_cfg.pin_data_out, m5gfx::pin_mode_t::output);
    }
#endif
    self->_task_handle.store(nullptr, std::memory_order_release);
    vTaskDelete(nullptr);
#endif
  }

  bool Speaker_Class::begin(void)
  {
    if (_begun.load(std::memory_order_acquire)) { return true; }

    _lock_req();
    bool res = _begin_raw();
    _req_lock.store(false);
    return res;
  }

  bool Speaker_Class::_begin_raw(void)
  {
    if (_begun.load(std::memory_order_acquire)) { return true; }

    // Playback calls begin() lazily from whichever task gets there first,
    // and _setup_i2s starts by uninstalling the port: two of these racing
    // rip the live channel out from under the playback task. One caller
    // goes through at a time; the others wait and find the work done.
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
    if (_begun.load(std::memory_order_acquire)) { _begin_lock.store(false); return true; }

#if !defined (SDL_h_)
    if (_task_semaphore == nullptr) { _task_semaphore = xSemaphoreCreateBinary(); }
#endif

    bool res = true;
    if (_cb_set_enabled) { res = _cb_set_enabled(_cb_set_enabled_args, true); }

    if (res) { res = (ESP_OK == _setup_i2s()); }
    if (!res)
    { // No task to tear down yet, but whatever the enable callback powered
      // up (e.g. the amplifier) still has to come back down.
      if (_cb_set_enabled) { _cb_set_enabled(_cb_set_enabled_args, false); }
    }
    else
    {
      _task_running.store(true, std::memory_order_release);
#if defined (SDL_h_)
      auto handle = SDL_CreateThread(reinterpret_cast<SDL_ThreadFunction>(spk_task), "spk_task", this);
      _task_thread_id.store(handle ? SDL_GetThreadID(handle) : 0, std::memory_order_release);
      _task_handle.store(handle, std::memory_order_release);
      res = (handle != nullptr);
#else
      // 1280 overflowed when built without optimization (-O0)
      size_t stack_size = 1536 + (_cfg.dma_buf_len * sizeof(uint32_t));

#if portNUM_PROCESSORS > 1
      if (_cfg.task_pinned_core < portNUM_PROCESSORS)
      {
        TaskHandle_t handle = nullptr;
        res = (pdPASS == xTaskCreatePinnedToCore(spk_task, "spk_task", stack_size, this, _cfg.task_priority, &handle, _cfg.task_pinned_core));
        _task_handle.store(handle, std::memory_order_release);
      }
      else
#endif
      {
        TaskHandle_t handle = nullptr;
        res = (pdPASS == xTaskCreate(spk_task, "spk_task", stack_size, this, _cfg.task_priority, &handle));
        _task_handle.store(handle, std::memory_order_release);
      }
#endif
      // the teardown takes the driver and the callback back down; it still
      // sees the class as running, which is what lets it do that.
      if (!res) { _end_locked(); }
      else { _begun.store(true, std::memory_order_release); }
    }
    _begin_lock.store(false);

    return res;
  }

  void Speaker_Class::end(void)
  {
    // _req_lock keeps a publish/notify from another task (and a lazy begin)
    // out of the teardown; _begin_lock then orders it with begin().
    _lock_req();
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
    _end_locked();
    _begin_lock.store(false);
    _req_lock.store(false);
  }

  void Speaker_Class::_end_locked(void)
  {
    _begun.store(false, std::memory_order_release);
    if (_cb_set_enabled) { _cb_set_enabled(_cb_set_enabled_args, false); }
    if (_task_running.load(std::memory_order_acquire))
    {
      // No stop() here: it would publish markers and notify a task that may
      // already be tearing its handle down. The slots are reset below once
      // the task is gone, which is all the stop would have achieved.
      _task_running.store(false, std::memory_order_release);
      auto handle = _task_handle.load(std::memory_order_acquire);
      if (handle)
      {
#if defined (SDL_h_)
        SDL_WaitThread(handle, nullptr);
        _task_handle.store(nullptr, std::memory_order_release);
        _task_thread_id.store(0, std::memory_order_release);
#else
        xTaskNotifyGive(handle);
        do { vTaskDelay(1); } while (_task_handle.load(std::memory_order_acquire));
#endif
      }
    }
    _play_channel_bits.store(0);
    for (size_t ch = 0; ch < sound_channel_count; ++ch)
    {
      auto chinfo = &_ch_info[ch];
      chinfo->wavinfo[0].info.clear();
      chinfo->wavinfo[0].state.store(wav_phase_empty);
      chinfo->wavinfo[1].info.clear();
      chinfo->wavinfo[1].state.store(wav_phase_empty);
      chinfo->current.clear();
    }
#if !defined (SDL_h_)
    _spk_i2s_driver_uninstall(_cfg.i2s_port);
#endif
  }

  void Speaker_Class::stop(void)
  {
    wav_info_t tmp;
    tmp.stop_current = 1;
    const auto bits = _play_channel_bits.load() & public_channel_mask;
    for (size_t ch = 0; ch < sound_channel_max; ++ch)
    {
      if (bits & (1u << ch)) { _set_next_wav(ch, tmp); }
    }
  }

  void Speaker_Class::stop(uint8_t ch)
  {
    if ((size_t)ch >= sound_channel_max)
    {
      stop();
    }
    else
    {
      _stop_channel(ch);
    }
  }

  void Speaker_Class::_stop_channel(size_t ch)
  {
    if (ch == buzzer_channel || (_play_channel_bits.load() & (1u << ch)))
    {
      wav_info_t tmp;
      tmp.stop_current = 1;
      _set_next_wav(ch, tmp);
    }
  }

  void Speaker_Class::wav_info_t::clear(void)
  {
    length = 0;
    data = nullptr;
    sample_rate_x256 = 0;
    flg = 0;
    repeat = 0;
  }

  bool Speaker_Class::_set_next_wav(size_t ch, const wav_info_t& wav)
  {
    if (_in_task()) { return _set_next_wav_locked(ch, wav) > 0; }
    for (;;)
    {
      _lock_req();
      int result = (_begun.load(std::memory_order_acquire)
                 && _task_handle.load(std::memory_order_acquire))
                 ? _set_next_wav_locked(ch, wav) : 0;
      _req_lock.store(false);
      if (result >= 0) { return result; }
#if defined (SDL_h_)
      SDL_Delay(1);
#else
      xSemaphoreTake(_task_semaphore, 1);
#endif
    }
  }

  /// One claim attempt: 1 = published, 0 = skipped (endless request ahead or
  /// idle buzzer stop), -1 = no free slot right now. The caller waits outside
  /// the lock on -1. A lost claim is retried here because the slot made progress.
  int Speaker_Class::_set_next_wav_locked(size_t ch, const wav_info_t& wav)
  {
    auto chinfo = &_ch_info[ch];
    const uint16_t chmask = 1u << ch;
    // The mixer can clear the bit while a replacement is queued. Check both
    // slots before deciding whether a stop needs to wake the mixer.
    if (ch == buzzer_channel && wav.repeat == 0 && !(_play_channel_bits.load() & chmask)
     && (chinfo->wavinfo[0].state.load(std::memory_order_acquire) & wav_phase_mask) == wav_phase_empty
     && (chinfo->wavinfo[1].state.load(std::memory_order_acquire) & wav_phase_mask) == wav_phase_empty)
    {
      return 0;
    }
    const uint8_t claimed = wav_phase_writing | ((wav.repeat == 0) ? wav_state_stop_marker : 0);
    for (;;)
    {
      bool f = chinfo->flip.load(std::memory_order_relaxed);
      auto slot = &(chinfo->wavinfo[f]);
      uint8_t st = slot->state.load(std::memory_order_relaxed);
      uint8_t phase = st & wav_phase_mask;
      // a preempting request may take a queued one's place; anything else
      // needs the slot back from the task first.
      if (phase == wav_phase_empty || (wav.stop_current && phase == wav_phase_published))
      {
        if (slot->state.compare_exchange_strong(st, claimed
            , std::memory_order_acquire, std::memory_order_relaxed))
        {
          // holding the claim pins flip: the task cannot adopt a slot in
          // writing. So if flip already points elsewhere, this was the stale
          // slot - put it back exactly as found and take the fresh target.
          if (chinfo->flip.load(std::memory_order_relaxed) != f)
          {
            slot->state.store(st, std::memory_order_release);
            continue;
          }
          slot->info = wav;
          slot->state.store(wav_phase_published
                          | (wav.stop_current      ? wav_state_stop_current : 0)
                          | (wav.repeat == ~0u     ? wav_state_infinite     : 0)
                          | (wav.repeat == 0       ? wav_state_stop_marker  : 0)
                          , std::memory_order_release);
          _play_channel_bits.fetch_or(chmask);
#if !defined (SDL_h_)
          xTaskNotifyGive(_task_handle.load(std::memory_order_acquire));
#endif
          return 1;
        }
        continue;
      }
      if (!wav.stop_current
       && ((chinfo->wavinfo[!f].state.load(std::memory_order_relaxed)
            & (wav_phase_mask | wav_state_infinite)) == (wav_phase_playing | wav_state_infinite)))
      { // never a turn behind an endless request.
        return 0;
      }
      return -1;
    }
  }

  void Speaker_Class::_lock_req(void)
  {
    bool zero = false;
    while (!_req_lock.compare_exchange_strong(zero, true))
    {
      zero = false;
#if defined (SDL_h_)
      SDL_Delay(1);
#else
      vTaskDelay(1);
#endif
    }
  }

  // true while running on the playback task itself (i.e. inside the release
  // callback), where nothing may be waited for and no lifecycle started.
  bool Speaker_Class::_in_task(void) const
  {
#if defined (SDL_h_)
    auto id = _task_thread_id.load(std::memory_order_acquire);
    return id && SDL_ThreadID() == id;
#else
    auto handle = _task_handle.load(std::memory_order_acquire);
    return handle && xTaskGetCurrentTaskHandle() == handle;
#endif
  }

  bool Speaker_Class::_play_raw(const void* data, size_t array_len, bool flg_16bit, bool flg_signed, float sample_rate, bool flg_stereo, uint32_t repeat_count, int channel, bool stop_current_sound, bool no_clear_index)
  {
    // Out-of-range public requests still select a free public channel.
    const size_t ch = static_cast<size_t>(channel);
    return _queue_raw(data, array_len, flg_16bit, flg_signed, sample_rate, flg_stereo, repeat_count,
                      ch < sound_channel_max ? ch : sound_channel_count, stop_current_sound, no_clear_index);
  }

  bool Speaker_Class::_play_buzzer(const uint8_t* data, size_t length, float sample_rate, uint32_t repeat)
  {
    return _queue_raw(data, length, false, false, sample_rate, false, repeat, buzzer_channel, true, false);
  }

  bool Speaker_Class::_queue_raw(const void* data, size_t array_len, bool flg_16bit, bool flg_signed, float sample_rate, bool flg_stereo, uint32_t repeat_count, size_t channel, bool stop_current_sound, bool no_clear_index)
  {
    // A call from the release callback may be racing end(). It must neither
    // start the task nor wait for it to free a slot.
    const bool in_task = _in_task();
    if (in_task && !_begun.load(std::memory_order_acquire)) { return false; }

    wav_info_t info;
    info.data = data;
    info.length = array_len;
    info.repeat = repeat_count ? repeat_count : ~0u;
    info.sample_rate_x256 = sample_rate * SAMPLERATE_MUL;
    info.is_stereo = flg_stereo;
    info.is_16bit = flg_16bit;
    info.is_signed = flg_signed;
    info.stop_current = stop_current_sound;
    info.no_clear_index = no_clear_index;
    for (;;)
    {
      if (!in_task) { _lock_req(); }
      // Use the configured rate so the Buzzer limit does not depend on startup.
      const bool rate_ok = channel != buzzer_channel
                        || sample_rate * 2.0 < static_cast<double>(_cfg.sample_rate) * array_len;
      const bool ready = rate_ok && (in_task ? _begun.load(std::memory_order_acquire) : _begin_raw());
      int result = 0;
      if (ready && _task_handle.load(std::memory_order_acquire))
      {
        if (array_len != 0 && data != nullptr)
        {
          size_t ch = channel;
          if (ch == sound_channel_count)
          {
            size_t bits = _play_channel_bits.load();
            for (ch = sound_channel_max - 1; ch < sound_channel_max; --ch)
            {
              if (0 == ((bits >> ch) & 1)) { break; }
            }
          }
          if (ch < sound_channel_count) { result = _set_next_wav_locked(ch, info); }
        }
      }
      if (!in_task) { _req_lock.store(false); }
      if (result >= 0) { return result; }
      if (in_task) { return false; }
#if defined (SDL_h_)
      SDL_Delay(1);
#else
      xSemaphoreTake(_task_semaphore, 1);
#endif
    }
  }

  bool Speaker_Class::playWav(const uint8_t* wav_data, size_t data_len, uint32_t repeat, int channel, bool stop_current_sound)
  {
    struct __attribute__((packed)) wav_header_t
    {
      char RIFF[4];
      uint32_t chunk_size;
      char WAVEfmt[8];
      uint32_t fmt_chunk_size;
      uint16_t audiofmt;
      uint16_t channel;
      uint32_t sample_rate;
      uint32_t byte_per_sec;
      uint16_t block_size;
      uint16_t bit_per_sample;
    };
    struct __attribute__((packed)) sub_chunk_t
    {
      char identifier[4];
      uint32_t chunk_size;
      uint8_t data[1];
    };

    auto wav = (wav_header_t*)wav_data;
    /*
    ESP_LOGD("wav", "RIFF           : %.4s" , wav->RIFF          );
    ESP_LOGD("wav", "chunk_size     : %d"   , wav->chunk_size    );
    ESP_LOGD("wav", "WAVEfmt        : %.8s" , wav->WAVEfmt       );
    ESP_LOGD("wav", "fmt_chunk_size : %d"   , wav->fmt_chunk_size);
    ESP_LOGD("wav", "audiofmt       : %d"   , wav->audiofmt      );
    ESP_LOGD("wav", "channel        : %d"   , wav->channel       );
    ESP_LOGD("wav", "sample_rate    : %d"   , wav->sample_rate   );
    ESP_LOGD("wav", "byte_per_sec   : %d"   , wav->byte_per_sec  );
    ESP_LOGD("wav", "block_size     : %d"   , wav->block_size    );
    ESP_LOGD("wav", "bit_per_sample : %d"   , wav->bit_per_sample);
    */
    if ( !wav_data
      || memcmp(wav->RIFF,    "RIFF",     4)
      || memcmp(wav->WAVEfmt, "WAVEfmt ", 8)
      || wav->audiofmt != 1
      || wav->bit_per_sample < 8
      || wav->bit_per_sample > 16
      || wav->channel == 0
      || wav->channel > 2
      )
    {
      return false;
    }

    sub_chunk_t* sub = (sub_chunk_t*)(wav_data + offsetof(wav_header_t, audiofmt) + wav->fmt_chunk_size);
    /*
    ESP_LOGD("wav", "sub id         : %.4s" , sub->identifier);
    ESP_LOGD("wav", "sub chunk_size : %d"   , sub->chunk_size);
    */
    while(memcmp(sub->identifier, "data", 4) && (uint8_t*)sub < wav_data + wav->chunk_size + 8)
    {
      sub = (sub_chunk_t*)((uint8_t*)sub + offsetof(sub_chunk_t, data) + sub->chunk_size);
      /*
      ESP_LOGD("wav", "sub id         : %.4s" , sub->identifier);
      ESP_LOGD("wav", "sub chunk_size : %d"   , sub->chunk_size);
      */
    }
    if (memcmp(sub->identifier, "data", 4))
    {
      return false;
    }

    data_len = data_len > sizeof(wav_header_t) ? data_len - sizeof(wav_header_t) : 0;
    if (data_len > sub->chunk_size) { data_len = sub->chunk_size; }
    bool flg_16bit = (wav->bit_per_sample >> 4);
    return _play_raw( sub->data
                    , data_len >> flg_16bit
                    , flg_16bit
                    , flg_16bit
                    , wav->sample_rate
                    , wav->channel > 1
                    , repeat
                    , channel
                    , stop_current_sound
                    , false
                    );
  }

}
