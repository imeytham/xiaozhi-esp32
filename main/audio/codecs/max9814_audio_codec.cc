
#include "max9814_audio_codec.h"

#include <esp_log.h>
#include <esp_err.h>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <climits>
#include <vector>

#include <driver/i2s_std.h>
#include <soc/soc_caps.h>

#define TAG "Max9814Codec"

Max9814AudioCodec::Max9814AudioCodec(
    int input_sample_rate,
    int output_sample_rate,
    gpio_num_t spk_bclk,
    gpio_num_t spk_ws,
    gpio_num_t spk_dout,
    uint8_t mic_channel
) : mic_channel_(mic_channel) {

    duplex_ = false;
    input_sample_rate_ = input_sample_rate;
    output_sample_rate_ = output_sample_rate;

    input_channels_ = 1;
    output_channels_ = 1;

    // I2S1 برای بلندگوی MAX98357A
    i2s_chan_config_t chan_cfg = {
        .id = XIAOZHI_I2S_PORT(1),
        .role = I2S_ROLE_MASTER,
        .dma_desc_num = AUDIO_CODEC_DMA_DESC_NUM,
        .dma_frame_num = AUDIO_CODEC_DMA_FRAME_NUM,
        .auto_clear_after_cb = true,
        .auto_clear_before_cb = false,
        .intr_priority = 0,
    };

    ESP_ERROR_CHECK(
        i2s_new_channel(&chan_cfg, &tx_handle_, nullptr)
    );

    i2s_std_config_t std_cfg = {
        .clk_cfg = {
            .sample_rate_hz = (uint32_t)output_sample_rate_,
            .clk_src = I2S_CLK_SRC_DEFAULT,
            .mclk_multiple = I2S_MCLK_MULTIPLE_256,
#ifdef I2S_HW_VERSION_2
            .ext_clk_freq_hz = 0,
#endif
        },

        .slot_cfg = {
            .data_bit_width = I2S_DATA_BIT_WIDTH_32BIT,
            .slot_bit_width = I2S_SLOT_BIT_WIDTH_AUTO,
            .slot_mode = I2S_SLOT_MODE_MONO,
            .slot_mask = I2S_STD_SLOT_LEFT,
            .ws_width = I2S_DATA_BIT_WIDTH_32BIT,
            .ws_pol = false,
            .bit_shift = true,
#ifdef I2S_HW_VERSION_2
            .left_align = true,
            .big_endian = false,
            .bit_order_lsb = false,
#endif
        },

        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = spk_bclk,
            .ws = spk_ws,
            .dout = spk_dout,
            .din = I2S_GPIO_UNUSED,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false,
            },
        },
    };

    ESP_ERROR_CHECK(
        i2s_channel_init_std_mode(tx_handle_, &std_cfg)
    );

    // تنظیم ADC پیوسته برای MAX9814
    adc_continuous_handle_cfg_t adc_handle_cfg = {
        .max_store_buf_size = 4096,
        .conv_frame_size = 256,
    };

    ESP_ERROR_CHECK(
        adc_continuous_new_handle(
            &adc_handle_cfg,
            &adc_handle_
        )
    );

    adc_digi_pattern_config_t pattern = {
        .atten = ADC_ATTEN_DB_12,
        .channel = mic_channel_,
        .unit = ADC_UNIT_1,
        .bit_width = ADC_BITWIDTH_12,
    };

    adc_continuous_config_t adc_cfg = {
        .sample_freq_hz = (uint32_t)input_sample_rate_,
        .conv_mode = ADC_CONV_SINGLE_UNIT_1,
        .format = ADC_DIGI_OUTPUT_FORMAT_TYPE2,
        .pattern_num = 1,
        .adc_pattern = &pattern,
    };

    ESP_ERROR_CHECK(
        adc_continuous_config(adc_handle_, &adc_cfg)
    );

    ESP_LOGI(TAG, "MAX9814 ADC initialized");
}

Max9814AudioCodec::~Max9814AudioCodec() {

    if (adc_handle_ != nullptr) {
        if (input_enabled_) {
            adc_continuous_stop(adc_handle_);
        }

        adc_continuous_deinit(adc_handle_);
        adc_handle_ = nullptr;
    }

    if (tx_handle_ != nullptr) {
        if (output_enabled_) {
            i2s_channel_disable(tx_handle_);
        }

        i2s_del_channel(tx_handle_);
        tx_handle_ = nullptr;
    }
}

int Max9814AudioCodec::Write(
    const int16_t* data,
    int samples
) {
    if (tx_handle_ == nullptr || samples <= 0) {
        return 0;
    }

    std::lock_guard<std::mutex> lock(data_if_mutex_);

    std::vector<int32_t> buffer(samples);

    int32_t volume_factor =
        pow(double(output_volume_) / 100.0, 2) * 65536;

    for (int i = 0; i < samples; i++) {
        int64_t value =
            int64_t(data[i]) * volume_factor;

        if (value > INT32_MAX) {
            buffer[i] = INT32_MAX;
        } else if (value < INT32_MIN) {
            buffer[i] = INT32_MIN;
        } else {
            buffer[i] = (int32_t)value;
        }
    }

    size_t bytes_written = 0;

    esp_err_t err = i2s_channel_write(
        tx_handle_,
        buffer.data(),
        samples * sizeof(int32_t),
        &bytes_written,
        portMAX_DELAY
    );

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Speaker write failed");
        return 0;
    }

    return bytes_written / sizeof(int32_t);
}

int Max9814AudioCodec::Read(
    int16_t* dest,
    int samples
) {
    if (
        adc_handle_ == nullptr ||
        !input_enabled_ ||
        samples <= 0
    ) {
        return 0;
    }

    std::lock_guard<std::mutex> lock(data_if_mutex_);

    uint8_t adc_buffer[512];
    int collected = 0;

    while (collected < samples) {

        uint32_t bytes_read = 0;

        esp_err_t err = adc_continuous_read(
            adc_handle_,
            adc_buffer,
            sizeof(adc_buffer),
            &bytes_read,
            200
        );

        if (err == ESP_ERR_TIMEOUT) {
            break;
        }

        if (err != ESP_OK) {
            ESP_LOGE(TAG, "ADC read failed");
            break;
        }

        for (
            uint32_t offset = 0;
            offset + SOC_ADC_DIGI_RESULT_BYTES <= bytes_read &&
            collected < samples;
            offset += SOC_ADC_DIGI_RESULT_BYTES
        ) {

            adc_digi_output_data_t result;

            memcpy(
                &result,
                adc_buffer + offset,
                SOC_ADC_DIGI_RESULT_BYTES
            );

            if (
                result.type2.channel != mic_channel_
            ) {
                continue;
            }

            float sample = (float)result.type2.data;

            if (!dc_offset_initialized_) {
                dc_offset_ = sample;
                dc_offset_initialized_ = true;
            }

            float centered = sample - dc_offset_;

            dc_offset_ += centered * 0.0005f;

            float gain =
                input_gain_ > 0.0f ? input_gain_ : 1.0f;

            float amplified = centered * 16.0f * gain;

            int32_t pcm = (int32_t)amplified;

            if (pcm > INT16_MAX) {
                pcm = INT16_MAX;
            }

            if (pcm < INT16_MIN) {
                pcm = INT16_MIN;
            }

            dest[collected++] = (int16_t)pcm;
        }
    }

    for (int i = collected; i < samples; i++) {
        dest[i] = 0;
    }

    return collected;
}

void Max9814AudioCodec::EnableInput(bool enable) {

    std::lock_guard<std::mutex> lock(data_if_mutex_);

    if (enable == input_enabled_) {
        return;
    }

    esp_err_t err;

    if (enable) {
        err = adc_continuous_start(adc_handle_);
    } else {
        err = adc_continuous_stop(adc_handle_);
    }

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ADC start/stop failed");
        return;
    }

    AudioCodec::EnableInput(enable);
}

void Max9814AudioCodec::EnableOutput(bool enable) {

    std::lock_guard<std::mutex> lock(data_if_mutex_);

    if (enable == output_enabled_) {
        return;
    }

    esp_err_t err;

    if (enable) {
        err = i2s_channel_enable(tx_handle_);
    } else {
        err = i2s_channel_disable(tx_handle_);
    }

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2S output enable/disable failed");
        return;
    }

    AudioCodec::EnableOutput(enable);
}
