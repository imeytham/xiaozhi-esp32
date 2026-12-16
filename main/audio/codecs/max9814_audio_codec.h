#ifndef _MAX9814_AUDIO_CODEC_H
#define _MAX9814_AUDIO_CODEC_H

#include "audio_codec.h"

#include <driver/gpio.h>
#include <esp_adc/adc_continuous.h>
#include <mutex>

class Max9814AudioCodec : public AudioCodec {
public:
    Max9814AudioCodec(
        int input_sample_rate,
        int output_sample_rate,
        gpio_num_t spk_bclk,
        gpio_num_t spk_ws,
        gpio_num_t spk_dout,
        uint8_t mic_channel
    );

    virtual ~Max9814AudioCodec();

protected:
    virtual int Read(int16_t* dest, int samples) override;
    virtual int Write(const int16_t* data, int samples) override;

    virtual void EnableInput(bool enable) override;
    virtual void EnableOutput(bool enable) override;

private:
    std::mutex data_if_mutex_;
    adc_continuous_handle_t adc_handle_ = nullptr;

    uint8_t mic_channel_;
    float dc_offset_ = 0.0f;
    bool dc_offset_initialized_ = false;
};

#endif
