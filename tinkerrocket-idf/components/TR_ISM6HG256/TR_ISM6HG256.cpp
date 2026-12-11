#include <TR_ISM6HG256.h>
#include <cstring>
#include <esp_log.h>
#include <esp_rom_sys.h>
#include "ism6_whoami.h"

static_assert(ism6_whoami::WHOAMI_ISM6HG256X == ISM6HG256X_ID,
              "ism6_whoami.h must agree with ST's ISM6HG256X_ID");

static const char* ISM6_TAG = "TR_ISM6HG256";

// ---------------- Ctor / Dtor ----------------

TR_ISM6HG256::TR_ISM6HG256(spi_host_device_t host, uint8_t cs_pin, uint32_t clock_hz)
    : host_(host),
      cs_pin_(cs_pin),
      clock_hz_(clock_hz),
      acc_is_enabled(0),
      acc_hg_is_enabled(0),
      gyro_is_enabled(0),
      acc_odr(ISM6HG256X_ODR_AT_120Hz),
      acc_hg_odr(ISM6HG256X_HG_XL_ODR_AT_480Hz),
      gyro_odr(ISM6HG256X_ODR_AT_120Hz)
{
    reg_ctx.write_reg = io_write;
    reg_ctx.read_reg = io_read;
    reg_ctx.handle = (void *)this;
}

TR_ISM6HG256::~TR_ISM6HG256()
{
    if (spi_dev_) {
        spi_bus_remove_device(spi_dev_);
        spi_dev_ = nullptr;
    }
}

// ---------------- IDF setup helpers ----------------

void TR_ISM6HG256::configureCsPin_()
{
    gpio_config_t io = {};
    io.pin_bit_mask  = 1ULL << cs_pin_;
    io.mode          = GPIO_MODE_OUTPUT;
    io.pull_up_en    = GPIO_PULLUP_DISABLE;
    io.pull_down_en  = GPIO_PULLDOWN_DISABLE;
    io.intr_type     = GPIO_INTR_DISABLE;
    gpio_config(&io);
    csDeselect_();
}

bool TR_ISM6HG256::ensureSpiDevice_()
{
    if (spi_dev_) return true;

    // Configure CS as a GPIO output and idle HIGH first — the SPI master
    // does not own this pin (spics_io_num=-1) so we drive it ourselves.
    // Idempotent across the lazy-init path triggered by ReadWhoAmI().
    configureCsPin_();

    spi_device_interface_config_t devcfg = {};
    devcfg.clock_speed_hz = clock_hz_;
    devcfg.mode           = 0;          // SPI_MODE0 (ST convention)
    devcfg.spics_io_num   = -1;         // CS driven manually by this wrapper
    devcfg.queue_size     = 1;
    devcfg.command_bits   = 8;          // reg byte goes in t.cmd

    esp_err_t err = spi_bus_add_device(host_, &devcfg, &spi_dev_);
    if (err != ESP_OK) {
        ESP_LOGE(ISM6_TAG, "spi_bus_add_device failed: %s", esp_err_to_name(err));
        spi_dev_ = nullptr;
        return false;
    }
    return true;
}

// ---------------- Public API ----------------

TR_ISM6HG256Status TR_ISM6HG256::begin()
{
    uint8_t whoami = 0U;

    // CS + SPI device are configured here on the cold path (no prior
    // ReadWhoAmI), or skipped (idempotent) if SensorCollector probed
    // already.
    if (!ensureSpiDevice_()) return TR_ISM6HG256_ERROR;

    if (ReadWhoAmI(&whoami) != TR_ISM6HG256_OK) return TR_ISM6HG256_ERROR;
    if (!ism6_whoami::supported(whoami)) return TR_ISM6HG256_ERROR;

    if (ism6hg256x_mem_bank_set(&reg_ctx, ISM6HG256X_MAIN_MEM_BANK) != 0) return TR_ISM6HG256_ERROR;
    if (ism6hg256x_auto_increment_set(&reg_ctx, PROPERTY_ENABLE) != 0) return TR_ISM6HG256_ERROR;
    if (ism6hg256x_block_data_update_set(&reg_ctx, PROPERTY_ENABLE) != 0) return TR_ISM6HG256_ERROR;
    if (ism6hg256x_fifo_mode_set(&reg_ctx, ISM6HG256X_BYPASS_MODE) != 0) return TR_ISM6HG256_ERROR;

    acc_odr = ISM6HG256X_ODR_AT_120Hz;
    acc_hg_odr = ISM6HG256X_HG_XL_ODR_AT_480Hz;
    gyro_odr = ISM6HG256X_ODR_AT_120Hz;

    // #1713: the outputs go off here, so the enable flags must say so: a
    // retried bring-up's Enable_X()/Enable_HG_X()/Enable_G() would otherwise
    // return at once on a flag left set by the earlier try, and leave the
    // output off.
    acc_is_enabled    = 0;
    acc_hg_is_enabled = 0;
    gyro_is_enabled   = 0;
    if (ism6hg256x_xl_data_rate_set(&reg_ctx, ISM6HG256X_ODR_OFF) != 0) return TR_ISM6HG256_ERROR;
    if (ism6hg256x_hg_xl_data_rate_set(&reg_ctx, ISM6HG256X_HG_XL_ODR_OFF, PROPERTY_ENABLE) != 0) return TR_ISM6HG256_ERROR;
    if (ism6hg256x_gy_data_rate_set(&reg_ctx, ISM6HG256X_ODR_OFF) != 0) return TR_ISM6HG256_ERROR;

    if (ism6hg256x_xl_full_scale_set(&reg_ctx, ISM6HG256X_4g) != 0) return TR_ISM6HG256_ERROR;
    if (ism6hg256x_hg_xl_full_scale_set(&reg_ctx, ISM6HG256X_32g) != 0) return TR_ISM6HG256_ERROR;
    if (ism6hg256x_gy_full_scale_set(&reg_ctx, ISM6HG256X_2000dps) != 0) return TR_ISM6HG256_ERROR;

    return TR_ISM6HG256_OK;
}

TR_ISM6HG256Status TR_ISM6HG256::ReadWhoAmI(uint8_t *id)
{
    if (id == nullptr) return TR_ISM6HG256_ERROR;
    return (ism6hg256x_device_id_get(&reg_ctx, id) == 0) ? TR_ISM6HG256_OK : TR_ISM6HG256_ERROR;
}

TR_ISM6HG256Status TR_ISM6HG256::Enable_X()
{
    if (acc_is_enabled == 1U) return TR_ISM6HG256_OK;
    if (ism6hg256x_xl_data_rate_set(&reg_ctx, acc_odr) != 0) return TR_ISM6HG256_ERROR;
    acc_is_enabled = 1;
    return TR_ISM6HG256_OK;
}

TR_ISM6HG256Status TR_ISM6HG256::Enable_HG_X()
{
    if (acc_hg_is_enabled == 1U) return TR_ISM6HG256_OK;
    if (ism6hg256x_hg_xl_data_rate_set(&reg_ctx, acc_hg_odr, PROPERTY_ENABLE) != 0) return TR_ISM6HG256_ERROR;
    acc_hg_is_enabled = 1;
    return TR_ISM6HG256_OK;
}

TR_ISM6HG256Status TR_ISM6HG256::Enable_G()
{
    if (gyro_is_enabled == 1U) return TR_ISM6HG256_OK;
    if (ism6hg256x_gy_data_rate_set(&reg_ctx, gyro_odr) != 0) return TR_ISM6HG256_ERROR;
    gyro_is_enabled = 1;
    return TR_ISM6HG256_OK;
}

TR_ISM6HG256Status TR_ISM6HG256::Route_DRDY_To_INT1()
{
    ism6hg256x_pin_int_route_t route = {};
    route.drdy_xl = 1;
    route.drdy_g = 1;
    if (ism6hg256x_pin_int1_route_set(&reg_ctx, &route) != 0) return TR_ISM6HG256_ERROR;

    route.drdy_hg_xl = 1;
    if (ism6hg256x_pin_int1_route_hg_set(&reg_ctx, &route) != 0) return TR_ISM6HG256_ERROR;

    return TR_ISM6HG256_OK;
}

TR_ISM6HG256Status TR_ISM6HG256::ConfigureFifo(float rate_hz, uint8_t watermark_words)
{
    // One batch data rate for all three, matching the ODRs the collector sets.
    const ism6hg256x_fifo_xl_batch_t xl =
          (rate_hz <=  960.0f) ? ISM6HG256X_XL_BATCHED_AT_960Hz
        : (rate_hz <= 1920.0f) ? ISM6HG256X_XL_BATCHED_AT_1920Hz
        : (rate_hz <= 3840.0f) ? ISM6HG256X_XL_BATCHED_AT_3840Hz
        :                        ISM6HG256X_XL_BATCHED_AT_7680Hz;
    const ism6hg256x_fifo_gy_batch_t gy =
          (rate_hz <=  960.0f) ? ISM6HG256X_GY_BATCHED_AT_960Hz
        : (rate_hz <= 1920.0f) ? ISM6HG256X_GY_BATCHED_AT_1920Hz
        : (rate_hz <= 3840.0f) ? ISM6HG256X_GY_BATCHED_AT_3840Hz
        :                        ISM6HG256X_GY_BATCHED_AT_7680Hz;

    // Bypass first: it empties the FIFO, so no word from an old configuration
    // survives into the new one.
    if (ism6hg256x_fifo_mode_set(&reg_ctx, ISM6HG256X_BYPASS_MODE) != 0) return TR_ISM6HG256_ERROR;
    if (ism6hg256x_fifo_xl_batch_set(&reg_ctx, xl) != 0) return TR_ISM6HG256_ERROR;
    if (ism6hg256x_fifo_gy_batch_set(&reg_ctx, gy) != 0) return TR_ISM6HG256_ERROR;
    if (ism6hg256x_fifo_hg_xl_batch_set(&reg_ctx, PROPERTY_ENABLE) != 0) return TR_ISM6HG256_ERROR;
    if (ism6hg256x_fifo_timestamp_batch_set(&reg_ctx, ISM6HG256X_TMSTMP_NOT_BATCHED) != 0) return TR_ISM6HG256_ERROR;
    if (ism6hg256x_fifo_temp_batch_set(&reg_ctx, ISM6HG256X_TEMP_NOT_BATCHED) != 0) return TR_ISM6HG256_ERROR;
    if (ism6hg256x_fifo_watermark_set(&reg_ctx, watermark_words) != 0) return TR_ISM6HG256_ERROR;
    if (ism6hg256x_fifo_mode_set(&reg_ctx, ISM6HG256X_STREAM_MODE) != 0) return TR_ISM6HG256_ERROR;
    return TR_ISM6HG256_OK;
}

TR_ISM6HG256Status TR_ISM6HG256::Route_FifoThreshold_To_INT1()
{
    // Everything else off: INT1 means "the FIFO reached its threshold".
    ism6hg256x_pin_int_route_t route = {};
    route.fifo_th = 1;
    if (ism6hg256x_pin_int1_route_set(&reg_ctx, &route) != 0) return TR_ISM6HG256_ERROR;
    if (ism6hg256x_pin_int1_route_hg_set(&reg_ctx, &route) != 0) return TR_ISM6HG256_ERROR;
    return TR_ISM6HG256_OK;
}

TR_ISM6HG256Status TR_ISM6HG256::FlushFifo()
{
    if (ism6hg256x_fifo_mode_set(&reg_ctx, ISM6HG256X_BYPASS_MODE) != 0) return TR_ISM6HG256_ERROR;
    if (ism6hg256x_fifo_mode_set(&reg_ctx, ISM6HG256X_STREAM_MODE) != 0) return TR_ISM6HG256_ERROR;
    return TR_ISM6HG256_OK;
}

TR_ISM6HG256Status TR_ISM6HG256::ReadFifoStatus(uint16_t *level, bool *overrun)
{
    if (level == nullptr || overrun == nullptr) return TR_ISM6HG256_ERROR;
    // FIFO_STATUS1 = level[7:0]; FIFO_STATUS2 bit 0 = level[8], bit 3 =
    // overrun latched since the last read of this register, bit 6 = overrun now.
    uint8_t b[2] = {};
    if (IO_Read(b, ISM6HG256X_FIFO_STATUS1, 2) != 0) return TR_ISM6HG256_ERROR;
    *level = (uint16_t)((uint16_t)b[0] | ((uint16_t)(b[1] & 0x01u) << 8));
    *overrun = (b[1] & ((1u << 3) | (1u << 6))) != 0;
    return TR_ISM6HG256_OK;
}

TR_ISM6HG256Status TR_ISM6HG256::ReadOdrTrim(int8_t *freq_fine)
{
    if (freq_fine == nullptr) return TR_ISM6HG256_ERROR;
    return (ism6hg256x_odr_cal_reg_get(&reg_ctx, freq_fine) == 0) ? TR_ISM6HG256_OK : TR_ISM6HG256_ERROR;
}

TR_ISM6HG256Status TR_ISM6HG256::ReadTemperatureRaw(int16_t *raw)
{
    if (raw == nullptr) return TR_ISM6HG256_ERROR;
    return (ism6hg256x_temperature_raw_get(&reg_ctx, raw) == 0) ? TR_ISM6HG256_OK : TR_ISM6HG256_ERROR;
}

TR_ISM6HG256Status TR_ISM6HG256::ReadFifoWords(uint8_t *buf, uint16_t n_words)
{
    if (buf == nullptr) return TR_ISM6HG256_ERROR;
    if (n_words == 0) return TR_ISM6HG256_OK;
    // One burst from FIFO_DATA_OUT_TAG: with auto-increment the address wraps
    // from FIFO_DATA_OUT_Z_H back to the tag, so the words come out back to back.
    return (IO_Read(buf, ISM6HG256X_FIFO_DATA_OUT_TAG, (uint16_t)(n_words * 7u)) == 0)
               ? TR_ISM6HG256_OK : TR_ISM6HG256_ERROR;
}

TR_ISM6HG256Status TR_ISM6HG256::Set_X_OutputDataRate(float Odr)
{
    return (acc_is_enabled == 1U) ? Set_X_OutputDataRate_When_Enabled(Odr)
                                  : Set_X_OutputDataRate_When_Disabled(Odr);
}

TR_ISM6HG256Status TR_ISM6HG256::Set_HG_X_OutputDataRate(float Odr)
{
    return (acc_hg_is_enabled == 1U) ? Set_HG_X_OutputDataRate_When_Enabled(Odr)
                                     : Set_HG_X_OutputDataRate_When_Disabled(Odr);
}

TR_ISM6HG256Status TR_ISM6HG256::Set_G_OutputDataRate(float Odr)
{
    return (gyro_is_enabled == 1U) ? Set_G_OutputDataRate_When_Enabled(Odr)
                                   : Set_G_OutputDataRate_When_Disabled(Odr);
}

TR_ISM6HG256Status TR_ISM6HG256::Set_X_FullScale(int32_t FullScale)
{
    ism6hg256x_xl_full_scale_t new_fs;
    new_fs = (FullScale <= 2) ? ISM6HG256X_2g
           : (FullScale <= 4) ? ISM6HG256X_4g
           : (FullScale <= 8) ? ISM6HG256X_8g
           :                    ISM6HG256X_16g;
    return (ism6hg256x_xl_full_scale_set(&reg_ctx, new_fs) == 0) ? TR_ISM6HG256_OK : TR_ISM6HG256_ERROR;
}

TR_ISM6HG256Status TR_ISM6HG256::Set_HG_X_FullScale(int32_t FullScale)
{
    ism6hg256x_hg_xl_full_scale_t new_fs;
    new_fs = (FullScale <=  32) ? ISM6HG256X_32g
           : (FullScale <=  64) ? ISM6HG256X_64g
           : (FullScale <= 128) ? ISM6HG256X_128g
           :                      ISM6HG256X_256g;
    return (ism6hg256x_hg_xl_full_scale_set(&reg_ctx, new_fs) == 0) ? TR_ISM6HG256_OK : TR_ISM6HG256_ERROR;
}

TR_ISM6HG256Status TR_ISM6HG256::Set_G_FullScale(int32_t FullScale)
{
    ism6hg256x_gy_full_scale_t new_fs;
    new_fs = (FullScale <=  250) ? ISM6HG256X_250dps
           : (FullScale <=  500) ? ISM6HG256X_500dps
           : (FullScale <= 1000) ? ISM6HG256X_1000dps
           : (FullScale <= 2000) ? ISM6HG256X_2000dps
           :                       ISM6HG256X_4000dps;
    return (ism6hg256x_gy_full_scale_set(&reg_ctx, new_fs) == 0) ? TR_ISM6HG256_OK : TR_ISM6HG256_ERROR;
}

TR_ISM6HG256Status TR_ISM6HG256::Get_X_AxesRaw(TR_ISM6HG256_AxesRaw_t *Value)
{
    int16_t raw[3] = {0, 0, 0};
    if (ism6hg256x_acceleration_raw_get(&reg_ctx, raw) != 0) return TR_ISM6HG256_ERROR;
    Value->x = raw[0]; Value->y = raw[1]; Value->z = raw[2];
    return TR_ISM6HG256_OK;
}

TR_ISM6HG256Status TR_ISM6HG256::Get_HG_X_AxesRaw(TR_ISM6HG256_AxesRaw_t *Value)
{
    int16_t raw[3] = {0, 0, 0};
    if (ism6hg256x_hg_acceleration_raw_get(&reg_ctx, raw) != 0) return TR_ISM6HG256_ERROR;
    Value->x = raw[0]; Value->y = raw[1]; Value->z = raw[2];
    return TR_ISM6HG256_OK;
}

TR_ISM6HG256Status TR_ISM6HG256::Get_G_AxesRaw(TR_ISM6HG256_AxesRaw_t *Value)
{
    int16_t raw[3] = {0, 0, 0};
    if (ism6hg256x_angular_rate_raw_get(&reg_ctx, raw) != 0) return TR_ISM6HG256_ERROR;
    Value->x = raw[0]; Value->y = raw[1]; Value->z = raw[2];
    return TR_ISM6HG256_OK;
}

TR_ISM6HG256Status TR_ISM6HG256::Get_AllAxesRaw(TR_ISM6HG256_AxesRaw_t *gyro,
                                                  TR_ISM6HG256_AxesRaw_t *acc_lg,
                                                  TR_ISM6HG256_AxesRaw_t *acc_hg)
{
    // Single 24-byte read: 0x22 (OUTX_L_G) through 0x39 (OUTZ_H_A_OIS_HG).
    // Layout: gyro[6] | lg_accel[6] | ois_eis_gyro[6](skip) | hg_accel[6]
    uint8_t buf[24];
    if (IO_Read(buf, ISM6HG256X_OUTX_L_G, 24) != 0) return TR_ISM6HG256_ERROR;

    // Gyro: bytes 0-5
    gyro->x = (int16_t)((uint16_t)buf[1]  << 8 | buf[0]);
    gyro->y = (int16_t)((uint16_t)buf[3]  << 8 | buf[2]);
    gyro->z = (int16_t)((uint16_t)buf[5]  << 8 | buf[4]);

    // Low-G accel: bytes 6-11
    acc_lg->x = (int16_t)((uint16_t)buf[7]  << 8 | buf[6]);
    acc_lg->y = (int16_t)((uint16_t)buf[9]  << 8 | buf[8]);
    acc_lg->z = (int16_t)((uint16_t)buf[11] << 8 | buf[10]);

    // bytes 12-17: OIS/EIS gyro — skip

    // High-G accel: bytes 18-23
    acc_hg->x = (int16_t)((uint16_t)buf[19] << 8 | buf[18]);
    acc_hg->y = (int16_t)((uint16_t)buf[21] << 8 | buf[20]);
    acc_hg->z = (int16_t)((uint16_t)buf[23] << 8 | buf[22]);

    return TR_ISM6HG256_OK;
}

TR_ISM6HG256Status TR_ISM6HG256::Get_DRDY_Status(ism6hg256x_data_ready_t *Status)
{
    if (Status == nullptr) return TR_ISM6HG256_ERROR;
    return (ism6hg256x_flag_data_ready_get(&reg_ctx, Status) == 0) ? TR_ISM6HG256_OK : TR_ISM6HG256_ERROR;
}

TR_ISM6HG256Status TR_ISM6HG256::Get_X_DRDY_Status(uint8_t *Status)
{
    ism6hg256x_data_ready_t val;
    if (Get_DRDY_Status(&val) != TR_ISM6HG256_OK) return TR_ISM6HG256_ERROR;
    *Status = val.drdy_xl;
    return TR_ISM6HG256_OK;
}

TR_ISM6HG256Status TR_ISM6HG256::HG_X_Get_DRDY_Status(uint8_t *Status)
{
    ism6hg256x_data_ready_t val;
    if (Get_DRDY_Status(&val) != TR_ISM6HG256_OK) return TR_ISM6HG256_ERROR;
    *Status = val.drdy_hgxl;
    return TR_ISM6HG256_OK;
}

TR_ISM6HG256Status TR_ISM6HG256::Get_G_DRDY_Status(uint8_t *Status)
{
    ism6hg256x_data_ready_t val;
    if (Get_DRDY_Status(&val) != TR_ISM6HG256_OK) return TR_ISM6HG256_ERROR;
    *Status = val.drdy_gy;
    return TR_ISM6HG256_OK;
}

TR_ISM6HG256Status TR_ISM6HG256::Set_X_OutputDataRate_When_Enabled(float Odr)
{
    ism6hg256x_data_rate_t new_odr;
    new_odr = (Odr <=    1.875f) ? ISM6HG256X_ODR_AT_1Hz875
            : (Odr <=    7.5f)   ? ISM6HG256X_ODR_AT_7Hz5
            : (Odr <=   15.0f)   ? ISM6HG256X_ODR_AT_15Hz
            : (Odr <=   30.0f)   ? ISM6HG256X_ODR_AT_30Hz
            : (Odr <=   60.0f)   ? ISM6HG256X_ODR_AT_60Hz
            : (Odr <=  120.0f)   ? ISM6HG256X_ODR_AT_120Hz
            : (Odr <=  240.0f)   ? ISM6HG256X_ODR_AT_240Hz
            : (Odr <=  480.0f)   ? ISM6HG256X_ODR_AT_480Hz
            : (Odr <=  960.0f)   ? ISM6HG256X_ODR_AT_960Hz
            : (Odr <= 1920.0f)   ? ISM6HG256X_ODR_AT_1920Hz
            : (Odr <= 3840.0f)   ? ISM6HG256X_ODR_AT_3840Hz
            :                      ISM6HG256X_ODR_AT_7680Hz;
    return (ism6hg256x_xl_data_rate_set(&reg_ctx, new_odr) == 0) ? TR_ISM6HG256_OK : TR_ISM6HG256_ERROR;
}

TR_ISM6HG256Status TR_ISM6HG256::Set_X_OutputDataRate_When_Disabled(float Odr)
{
    acc_odr = (Odr <=    1.875f) ? ISM6HG256X_ODR_AT_1Hz875
            : (Odr <=    7.5f)   ? ISM6HG256X_ODR_AT_7Hz5
            : (Odr <=   15.0f)   ? ISM6HG256X_ODR_AT_15Hz
            : (Odr <=   30.0f)   ? ISM6HG256X_ODR_AT_30Hz
            : (Odr <=   60.0f)   ? ISM6HG256X_ODR_AT_60Hz
            : (Odr <=  120.0f)   ? ISM6HG256X_ODR_AT_120Hz
            : (Odr <=  240.0f)   ? ISM6HG256X_ODR_AT_240Hz
            : (Odr <=  480.0f)   ? ISM6HG256X_ODR_AT_480Hz
            : (Odr <=  960.0f)   ? ISM6HG256X_ODR_AT_960Hz
            : (Odr <= 1920.0f)   ? ISM6HG256X_ODR_AT_1920Hz
            : (Odr <= 3840.0f)   ? ISM6HG256X_ODR_AT_3840Hz
            :                      ISM6HG256X_ODR_AT_7680Hz;
    return TR_ISM6HG256_OK;
}

TR_ISM6HG256Status TR_ISM6HG256::Set_HG_X_OutputDataRate_When_Enabled(float Odr)
{
    ism6hg256x_hg_xl_data_rate_t new_odr;
    new_odr = (Odr <=  480.0f) ? ISM6HG256X_HG_XL_ODR_AT_480Hz
            : (Odr <=  960.0f) ? ISM6HG256X_HG_XL_ODR_AT_960Hz
            : (Odr <= 1920.0f) ? ISM6HG256X_HG_XL_ODR_AT_1920Hz
            : (Odr <= 3840.0f) ? ISM6HG256X_HG_XL_ODR_AT_3840Hz
            :                    ISM6HG256X_HG_XL_ODR_AT_7680Hz;
    return (ism6hg256x_hg_xl_data_rate_set(&reg_ctx, new_odr, PROPERTY_ENABLE) == 0) ? TR_ISM6HG256_OK : TR_ISM6HG256_ERROR;
}

TR_ISM6HG256Status TR_ISM6HG256::Set_HG_X_OutputDataRate_When_Disabled(float Odr)
{
    acc_hg_odr = (Odr <=  480.0f) ? ISM6HG256X_HG_XL_ODR_AT_480Hz
              : (Odr <=  960.0f) ? ISM6HG256X_HG_XL_ODR_AT_960Hz
              : (Odr <= 1920.0f) ? ISM6HG256X_HG_XL_ODR_AT_1920Hz
              : (Odr <= 3840.0f) ? ISM6HG256X_HG_XL_ODR_AT_3840Hz
              :                    ISM6HG256X_HG_XL_ODR_AT_7680Hz;
    return TR_ISM6HG256_OK;
}

TR_ISM6HG256Status TR_ISM6HG256::Set_G_OutputDataRate_When_Enabled(float Odr)
{
    ism6hg256x_data_rate_t new_odr;
    new_odr = (Odr <=    7.5f) ? ISM6HG256X_ODR_AT_7Hz5
            : (Odr <=   15.0f) ? ISM6HG256X_ODR_AT_15Hz
            : (Odr <=   30.0f) ? ISM6HG256X_ODR_AT_30Hz
            : (Odr <=   60.0f) ? ISM6HG256X_ODR_AT_60Hz
            : (Odr <=  120.0f) ? ISM6HG256X_ODR_AT_120Hz
            : (Odr <=  240.0f) ? ISM6HG256X_ODR_AT_240Hz
            : (Odr <=  480.0f) ? ISM6HG256X_ODR_AT_480Hz
            : (Odr <=  960.0f) ? ISM6HG256X_ODR_AT_960Hz
            : (Odr <= 1920.0f) ? ISM6HG256X_ODR_AT_1920Hz
            : (Odr <= 3840.0f) ? ISM6HG256X_ODR_AT_3840Hz
            :                    ISM6HG256X_ODR_AT_7680Hz;
    return (ism6hg256x_gy_data_rate_set(&reg_ctx, new_odr) == 0) ? TR_ISM6HG256_OK : TR_ISM6HG256_ERROR;
}

TR_ISM6HG256Status TR_ISM6HG256::Set_G_OutputDataRate_When_Disabled(float Odr)
{
    gyro_odr = (Odr <=    7.5f) ? ISM6HG256X_ODR_AT_7Hz5
             : (Odr <=   15.0f) ? ISM6HG256X_ODR_AT_15Hz
             : (Odr <=   30.0f) ? ISM6HG256X_ODR_AT_30Hz
             : (Odr <=   60.0f) ? ISM6HG256X_ODR_AT_60Hz
             : (Odr <=  120.0f) ? ISM6HG256X_ODR_AT_120Hz
             : (Odr <=  240.0f) ? ISM6HG256X_ODR_AT_240Hz
             : (Odr <=  480.0f) ? ISM6HG256X_ODR_AT_480Hz
             : (Odr <=  960.0f) ? ISM6HG256X_ODR_AT_960Hz
             : (Odr <= 1920.0f) ? ISM6HG256X_ODR_AT_1920Hz
             : (Odr <= 3840.0f) ? ISM6HG256X_ODR_AT_3840Hz
             :                    ISM6HG256X_ODR_AT_7680Hz;
    return TR_ISM6HG256_OK;
}

uint8_t TR_ISM6HG256::IO_Read(uint8_t *pBuffer, uint8_t RegisterAddr, uint16_t NumByteToRead)
{
    if (!pBuffer || NumByteToRead == 0) return 1;
    // SensorCollector calls ReadWhoAmI() before begin() to fail-fast on a
    // missing chip — initialise the SPI device lazily so that path works.
    if (!ensureSpiDevice_()) return 1;

    spi_transaction_t t = {};
    t.cmd       = static_cast<uint16_t>(RegisterAddr | 0x80);  // ST: bit7=1 for read, auto-increment via IF_INC
    t.length    = NumByteToRead * 8;
    t.rx_buffer = pBuffer;

    csSelect_();
    esp_err_t err = spi_device_polling_transmit(spi_dev_, &t);
    csDeselect_();

    return (err == ESP_OK) ? 0 : 1;
}

uint8_t TR_ISM6HG256::IO_Write(uint8_t *pBuffer, uint8_t RegisterAddr, uint16_t NumByteToWrite)
{
    if (!pBuffer || NumByteToWrite == 0) return 1;
    if (!ensureSpiDevice_()) return 1;

    spi_transaction_t t = {};
    t.cmd       = static_cast<uint16_t>(RegisterAddr & 0x7F);  // ST: bit7=0 for write
    t.length    = NumByteToWrite * 8;
    t.tx_buffer = pBuffer;

    csSelect_();
    esp_err_t err = spi_device_polling_transmit(spi_dev_, &t);
    csDeselect_();

    return (err == ESP_OK) ? 0 : 1;
}

int32_t TR_ISM6HG256::io_write(void *handle, uint8_t WriteAddr, uint8_t *pBuffer, uint16_t nBytesToWrite)
{
    return ((TR_ISM6HG256 *)handle)->IO_Write(pBuffer, WriteAddr, nBytesToWrite);
}

int32_t TR_ISM6HG256::io_read(void *handle, uint8_t ReadAddr, uint8_t *pBuffer, uint16_t nBytesToRead)
{
    return ((TR_ISM6HG256 *)handle)->IO_Read(pBuffer, ReadAddr, nBytesToRead);
}
