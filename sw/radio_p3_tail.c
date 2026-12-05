/* radio_p3_tail.c -- AD9361 configuration for the array (sample rate, local oscillator, gain).
 * PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.
 */

#include <string.h>
#include <stdio.h>

static const struct {
    uint32_t fs;
    uint32_t rx[6];
    uint32_t tx[6];
} p3_rates[] = {
    { 30720000, {983040000, 245760000, 122880000, 61440000, 30720000, 30720000},
                {983040000, 122880000, 122880000, 61440000, 30720000, 30720000} },
    { 50000000, {800000000, 400000000, 200000000, 100000000, 50000000, 50000000},
                {800000000, 200000000, 200000000, 100000000, 50000000, 50000000} },
    { 61440000, {983040000, 245760000, 122880000, 61440000, 61440000, 61440000},
                {983040000, 122880000, 122880000, 61440000, 61440000, 61440000} },

    { 61430000, {982880000, 245720000, 122860000, 61430000, 61430000, 61430000},
                {982880000, 122860000, 122860000, 61430000, 61430000, 61430000} },
};

struct ad9361_rf_phy *p3_radio_init(uint64_t lo_hz, uint32_t fs, uint32_t bw,
                                    int gain_db, uint32_t txatt_mdb)
{
    unsigned i, n = sizeof p3_rates / sizeof p3_rates[0];
    int32_t ret;

    for (i = 0; i < n && p3_rates[i].fs != fs; i++) ;
    if (i == n) { printf("radio: fs %u not in the rate table (30.72, 50, 61.44 MS/s)\n", fs); return NULL; }
    memcpy(default_init_param.rx_path_clock_frequencies, p3_rates[i].rx, sizeof p3_rates[i].rx);
    memcpy(default_init_param.tx_path_clock_frequencies, p3_rates[i].tx, sizeof p3_rates[i].tx);
    default_init_param.rx_synthesizer_frequency_hz = lo_hz;
    default_init_param.tx_synthesizer_frequency_hz = lo_hz;
    default_init_param.rf_rx_bandwidth_hz = bw;
    default_init_param.rf_tx_bandwidth_hz = bw;

    default_init_param.tx_attenuation_mdB = txatt_mdb;
    default_init_param.gc_rx1_mode = RF_GAIN_MGC;
    default_init_param.gc_rx2_mode = RF_GAIN_MGC;
    default_init_param.ctrl_outs_index = 0x01;
    default_init_param.ctrl_outs_enable_mask = 0xE0;
    default_init_param.gpio_resetb = GPIO_RESET_PIN;
    default_init_param.gpio_sync = -1;
    default_init_param.gpio_cal_sw1 = -1;
    default_init_param.gpio_cal_sw2 = -1;

    gpio_init(default_init_param.gpio_resetb);
    gpio_direction(default_init_param.gpio_resetb, 1);
    spi_init(SPI_DEVICE_ID, 1, 0);

    ret = ad9361_init(&ad9361_phy, &default_init_param);
    if (ret < 0 || !ad9361_phy) { printf("radio: ad9361_init failed (%d)\n", (int)ret); return NULL; }

    ad9361_set_rx_rf_gain(ad9361_phy, 0, gain_db);
    ad9361_set_rx_rf_gain(ad9361_phy, 1, gain_db);
    ad9361_set_tx_attenuation(ad9361_phy, 0, txatt_mdb);
    ad9361_set_tx_attenuation(ad9361_phy, 1, txatt_mdb);

    dac_init(ad9361_phy, DATA_SEL_DDS, 0);
    for (i = 0; i < 8; i++) dds_set_scale(ad9361_phy, i, 0);

    ad9361_spi_write(ad9361_phy->spi, 0x035, 0x01);
    ad9361_spi_write(ad9361_phy->spi, 0x036, 0xE0);
    return ad9361_phy;
}

int p3_radio_reg(struct ad9361_rf_phy *phy, uint32_t reg)
{
    return ad9361_spi_read(phy->spi, reg);
}
