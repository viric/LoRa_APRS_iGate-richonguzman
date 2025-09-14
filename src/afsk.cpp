#include "afsk.h"
#include <driver/adc.h>
#include <Arduino.h>

void afsk_init()
{
    adc_digi_init_config_s icfg;
    icfg.max_store_buf_size = 8192*2;
    icfg.conv_num_each_intr = sizeof(adc_digi_output_data_t) * 4096;
    icfg.adc1_chan_mask = ADC1_CHANNEL_6;
    icfg.adc2_chan_mask = 0;
    adc_digi_initialize(&icfg);

    adc_digi_configuration_t cfg;
    cfg.conv_limit_en = false;
    cfg.sample_freq_hz = 4400;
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
void afsk_loop()
{
    uint32_t len;
    Serial.println("Checking adc digi");
    esp_err_t err = adc_digi_read_bytes((uint8_t *)buf, sizeof(buf), &len, 100);
    if (err == ESP_OK)
    {
        uint32_t avg = 0;;
        uint32_t max = 0;;
        int nsamples = len/sizeof(buf[0]);
        for(int i=0; i < nsamples; ++i)
        {
            uint16_t val = buf[i].type2.data;
            avg += val;
            if (val > max)
                max = val;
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
