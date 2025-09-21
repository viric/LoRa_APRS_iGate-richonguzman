#include <driver/adc.h>
#include <Arduino.h>
#include <CRC16.h>
#include <sstream>
#include <vector>
#include "afsk.h"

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
            cos1200[i] = cosf(phase * 1200) * 256. * 256.;
            sin1200[i] = sinf(phase * 1200) * 256. * 256.;
            cos2200[i] = cosf(phase * 2200) * 256. * 256.;
            sin2200[i] = sinf(phase * 2200) * 256. * 256.;
        }
    }
    adc_digi_init_config_s icfg;
    /* We need more than 1050ms, usual pause between loop calls. 110% */
    icfg.max_store_buf_size = 9600*11/10*sizeof(adc_digi_output_data_t);
    icfg.conv_num_each_intr = sizeof(adc_digi_output_data_t) * 2048;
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

int32_t conv(const int16_t *p, const int32_t *table)
{
    int32_t o = 0;
    for(int i=0; i < 8; ++i)
    {
        o += *(p++) * *(table++);
    }
    return o;
};

static String packet;

String afsk_get_packet()
{
    String p = packet;
    packet = "";
    return p;
}

static void hdlc_frame(const uint8_t *bytes, int len)
{
    static CRC16 crc16(0x1021, 0xFFFF, 0xFFFF, true, true);

    if (len > 3)
    {
        crc16.restart();
        /* Subtract 1st byte + 2 bytes of crc from len */
        crc16.add(bytes+1, len-3);
        uint16_t crc = crc16.calc();
        uint16_t crcr = (bytes[len-1] << 8) + bytes[len-2];
        if (crc != crcr)
            return;
        Serial.printf("  CRC received: 0x%04hx == 0x%04hx\r\n", crcr, crc);
    }

    std::ostringstream ostr;
    ostr << "aaa"; // Fake LoRa 3 bytes

    Serial.printf("  AX.25 Address: \"");
    int i;
    enum { DEST, SRC, EXTRA } state = DEST;
    std::ostringstream dest;
    for(i=1; i < len; ++i)
    {
        bool is_ssid = (i-1) % 7 == 6;
        if (is_ssid)
        {
            int ssid = (bytes[i] >> 1) & 0xf;
            int c = (bytes[i] >> 7) & 0x1;
            Serial.printf("-%i-C%i, ", ssid, c);
            if (ssid > 0)
            {
                if (state == DEST)
                    dest << "-" << ssid;
                else
                {
                    ostr << "-" << ssid;
                    if (state == EXTRA && c)
                    {
                        // c is H-bit in extra fields
                        ostr << "*";
                    }
                }
            }
        }
        else
        {
            char c = bytes[i] >> 1;
            if (c != ' ')
            {
                if (state == DEST)
                    dest << c;
                else
                    ostr << c;
                Serial.printf("%c", c >= 32 ? c : '.');
            }
        }

        if (is_ssid)
        {
            if (state == DEST)
            {
                state = SRC;
            }
            else
            {
                if (state == SRC)
                {
                    // After printing the src we print the dest stored.
                    ostr << ">" << dest.str();
                }
                if (bytes[i] & 0x1)
                {
                    ostr << ':';
                    break;
                }
                else
                {
                    ostr << ',';
                    state = EXTRA;
                }
            }
        }
    }
    Serial.printf("\"\r\n");

    if (i < len)
    {
        ++i;
        Serial.printf("  AX.25 Control (0x3 UI Frame): %hhx\r\n", bytes[i++]);
    }
    if (i < len)
        Serial.printf("  AX.25 ProtocolID (0xf0 no layer3): %hhx\r\n", bytes[i++]);

    Serial.printf("  AX.25 Info: \"");
    for(; i < len - 2; ++i)
    {
        char c = bytes[i] & 0x7f;
        Serial.printf("%c", c >= 32 ? c : '.');
        ostr << c;
    }
    Serial.printf("\"\r\n");

    packet = String(ostr.str().c_str());
    Serial.printf("RECEIVED: \"%s\"\r\n", packet.substring(3).c_str());
}

static void hdlc_byte(uint8_t byte)
{
    static uint8_t frame[200];
    static uint8_t i;

    if (byte == 0x7e)
    {
        if (i > 16)
        {
            hdlc_frame(frame, i);
        }
        i = 1;
        frame[0] = 0x7e;
        return;
    }

    if (i > 0 && i < sizeof(frame))
    {
        frame[i++] = byte;
    }
}

static void sample(uint8_t bit)
{
    static uint8_t byte = 0xff;
    static uint8_t count = 0;
    static uint8_t ones = 0;
    static int errors = 0;

    if (ones == 5)
    {
        if (bit == 0)
        {
            ones = 0;
            return;
        }
    }
    if (!bit)
        ones=0;
    else if (ones < 8)
        ones++;

    byte = (bit << 7) | (byte >> 1);

    if (ones > 7)
    {
        // Errorr
        byte = 0xff;
        count = 0;
        errors++;
        return;
    }

    ++count;

    if (byte == 0x7e)
    {
        //Serial.printf("Errors: %i\r\n", errors);
        hdlc_byte(0x7e);
        count = 0;
        byte = 0xff;
        errors = 0;
        return;
    }

    if (count == 8)
    {
        hdlc_byte(byte);
        count = 0;
    }

}

static void sample_nrz(uint8_t bit)
{
    static uint8_t last = 0;
    sample(last == bit ? 1 : 0);
    last = bit;
}

static void emit(uint8_t bit)
{
    static uint8_t last_bit = 0;
    static uint8_t sampling_phase = 0;
    static uint8_t phase = 0;
    const int decimal = 4;

    if (bit != last_bit)
    {
        int8_t inc = ((8*decimal + sampling_phase - phase*decimal)%(8*decimal)) > 8*decimal/2 ? -1 : 1;
        sampling_phase = (sampling_phase + inc) % (8*decimal);
    }

    if (phase == sampling_phase/decimal)
    {
        sample_nrz(bit);
    }

    last_bit = bit;

    phase = (phase + 1) % 8;
}

static void sendserial(uint16_t val)
{
#if 0
    static uint16_t buf[2*9600];
    static uint16_t i = 0;

    buf[i++] = val;
    if (i == sizeof(buf)/sizeof(buf[0]))
    {
        Serial.write("----\n", 5);
        Serial.write((const char *)buf, sizeof(buf));
        Serial.write("----\n", 5);
        i = 0;
    }
#endif
}

void afsk_loop()
{
    static int16_t avg = 0;
    static adc_digi_output_data_t buf[4096];
    static int nsamples_total = 0;

    static uint32_t old_time_ms = 0;
    static uint32_t max_pause_ms = 0;

    uint32_t t_ms = millis();
    if (old_time_ms > 0)
    {
        max_pause_ms = max(max_pause_ms, t_ms - old_time_ms);
    }
    old_time_ms = t_ms;

    uint32_t len;
    //Serial.println("Checking adc digi");
    esp_err_t err = adc_digi_read_bytes((uint8_t *)(&buf[8]), sizeof(buf) - sizeof(buf[0])*8, &len, 10);
    if (err == ESP_OK)
    {
        int nsamples = len/sizeof(buf[0]);
        nsamples_total += nsamples;
        for(int i=8; i < nsamples+8; ++i)
        {
            int16_t val[8];
            int16_t newavg = 0;
            for(int j=0; j < 8; ++j)
            {
                val[j] = (int16_t) buf[i-7+j].type2.data;
                newavg += val[j];
            }
            sendserial(val[7]);
            newavg /= 8;
            if (newavg > avg)
                avg++;
            else if (newavg < avg)
                avg--;
            int16_t sum = 0;
            bool threshold = true;
            if (threshold)
            {
                for(int j=0; j < 8; ++j)
                {
                    val[j] -= avg;
                    sum += abs(val[j]);
                }
            }
            if (!threshold || sum > 0)
            {
                int32_t w1200 = abs(conv(val, sin1200)) + abs(conv(val, cos1200));
                int32_t w2200 = abs(conv(val, sin2200)) + abs(conv(val, cos2200));
                if (w1200 > w2200)
                    emit(0);
                else
                    emit(1);
            }
        }
        //Serial.printf("ADC Data received %u bytes, len %u: avg %u max %u\r\n", len, nsamples, avg, max);
        for(int i=1; i < 8; ++i)
        {
            buf[i] = buf[i+nsamples];
        }
    }

    if (err == ESP_ERR_INVALID_STATE)
    {
        Serial.printf("  adc invalid state after %i samples, max pause %u ms\r\n", nsamples_total, max_pause_ms);
        nsamples_total = 0;
        max_pause_ms = 0;
        adc_digi_stop();
        adc_digi_deinitialize();
        afsk_init();
    }
}
