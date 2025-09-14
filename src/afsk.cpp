#include "afsk.h"
#include <driver/adc.h>
#include <Arduino.h>

// sin cos tables for quadrature demodulator
// At 9600Hz, 8 samples for each bit at 1200bps
static int32_t cos1200[8];
static int32_t sin1200[8];
static int32_t cos2200[8];
static int32_t sin2200[8];

static bool init_sintable = false;

void afsk_init()
{
    if (!init_sintable)
    {
        for(int i=0; i < 8; ++i)
        {
            float phase = i * 2 * M_PI / 9600;
            cos1200[i] = cosf(phase * 1200) * 256.;
            sin1200[i] = sinf(phase * 1200) * 256.;
            cos2200[i] = cosf(phase * 2200) * 256.;
            sin2200[i] = sinf(phase * 2200) * 256.;
        }
    }
    adc_digi_init_config_s icfg;
    icfg.max_store_buf_size = 8192*2;
    icfg.conv_num_each_intr = sizeof(adc_digi_output_data_t) * 4096;
    icfg.adc1_chan_mask = ADC1_CHANNEL_6;
    icfg.adc2_chan_mask = 0;
    adc_digi_initialize(&icfg);

    adc_digi_configuration_t cfg;
    cfg.conv_limit_en = false;
    cfg.sample_freq_hz = 9600;
    cfg.conv_mode = ADC_CONV_SINGLE_UNIT_1;
    cfg.format = ADC_DIGI_OUTPUT_FORMAT_TYPE2;

    adc_digi_pattern_config_t pcfg;
    pcfg.atten = ADC_ATTEN_DB_6;
    pcfg.channel = ADC_CHANNEL_6;
    pcfg.unit = 0;
    pcfg.bit_width = SOC_ADC_DIGI_MAX_BITWIDTH;
    cfg.adc_pattern = &pcfg;
    cfg.pattern_num = 1;

    adc_digi_controller_configure(&cfg);
    adc_digi_start();
}

static adc_digi_output_data_t buf[4096];

int32_t conv(int p, const int32_t *table)
{
    int32_t o = 0;
    for(int i=p-7; i <= p; ++i)
    {
        o += buf[i].type2.data * *(table++);
    }
    return o;
};

void sample(uint16_t bit)
{
}

void emit(uint8_t bit)
{
    static uint8_t last_bit = 0;
    static uint8_t sampling_phase = 0;
    static uint8_t phase = 0;

    if (bit != last_bit)
    {
        sampling_phase += 1;
        sampling_phase = sampling_phase % 8;
    }

    if (phase == sampling_phase)
    {
        sample(bit);
    }

    last_bit = bit;

    ++phase;
}

void afsk_loop()
{
    uint32_t len;
    Serial.println("Checking adc digi");
    esp_err_t err = adc_digi_read_bytes((uint8_t *)buf, sizeof(buf), &len, 100);
    if (err == ESP_OK)
    {
        uint32_t avg = 0;
        uint32_t max = 0;
        int nsamples = len/sizeof(buf[0]);
        for(int i=0; i < nsamples; ++i)
        {
            uint16_t val = buf[i].type2.data;
            avg += val;
            if (val > max)
                max = val;
            if (i > 8)
            {
                int32_t w1200 = abs(conv(i, sin1200) + conv(i, cos1200));
                int32_t w2200 = abs(conv(i, sin2200) + conv(i, cos2200));
                if (w1200 > w2200)
                    emit(1);
                else
                    emit(0);
            }
        }
        avg = avg / nsamples;
        Serial.printf("ADC Data received %u bytes, len %u: avg %u max %u\r\n", len, nsamples, avg, max);
    }

    if (err == ESP_ERR_INVALID_STATE)
    {
        Serial.println("  adc invalid state");
        adc_digi_stop();
        adc_digi_deinitialize();
        afsk_init();
    }
}
