#ifndef SENSORCONVERTER_H
#define SENSORCONVERTER_H

#include <compat.h>
#include <RocketComputerTypes.h>

// ISM6HG256X user-facing full-scale selections
// Supported ranges:
//  - Low-g accel: ±2/±4/±8/±16 g
//  - High-g accel: ±32/±64/±128/±256 g
//  - Gyro: ±250/±500/±1000/±2000/±4000 dps
enum class ISM6LowGFullScale : 
    uint8_t {FS_2G = 2,
             FS_4G = 4,
             FS_8G = 8,
             FS_16G = 16 };
enum class ISM6HighGFullScale : 
    uint16_t {FS_32G = 32,
              FS_64G = 64,
              FS_128G = 128,
              FS_256G = 256 };
enum class ISM6GyroFullScale : 
    uint16_t {DPS_250 = 250,
              DPS_500 = 500,
              DPS_1000 = 1000,
              DPS_2000 = 2000,
              DPS_4000 = 4000 };

// SensorConverter
// - Converts packed raw sensor data to SI/human-readable structs.
// - Provides pack/unpack for LoRa telemetry payload.
class SensorConverter 
{
public:


    SensorConverter();
    
    // Configure ISM6HG256: pass full-scale ranges for each
    // component of the sensor.
    void configureISM6HG256FullScale(ISM6LowGFullScale low_g_fs,
                                     ISM6HighGFullScale high_g_fs,
                                     ISM6GyroFullScale gyro_fs);
    void configureISM6HG256RotationZ(float rotation_z_deg);
    void configureMMC5983MARotationZ(float rotation_z_deg);
    void configureIIS2MDCRotationZ(float rotation_z_deg);

    // #1312: which chip is behind the IIS2MDC-named count stream — a
    // MAG_TYPE_* value.  Sets the count→µT scale convertIIS2MDCData() uses:
    // MAG_TYPE_IIS2MDC (the default, 0.15 µT/LSB) or MAG_TYPE_QMC5883P
    // (100/3750 at ±8 G).  The FC sets it from SensorCollector::magType();
    // the OC from the FC's OUT_STATUS_QUERY v6 mag_type, so both ends scale
    // the same counts the same way.  An unknown value falls back to the
    // IIS2MDC, as a pre-v6 log reader would.
    void configureMagType(uint8_t mag_type);
    uint8_t magType() const { return mag_type_; }

    // Board→rocket mounting rotation (row-major 3x3, v_rocket = R * v_board).
    // Applied LAST in every vector conversion (after the per-chip Z rotation
    // and after bias subtraction, both of which are board-frame facts fixed
    // by the PCB), so changing the mounting never invalidates stored
    // calibrations.  Defaults to identity (board +X toward the nose).
    void configureBoardToRocket(const float R[9]);

    // Set high-g accelerometer bias (m/s², in body frame).
    // Subtracted from ISM6HG256 high-g output during conversion.
    void setHighGBias(float bx, float by, float bz);

    // Read-back of applied settings, for boards that build their own
    // OUT_STATUS_QUERY log snapshot (the mini has no FC→OC query wire, so
    // it snapshots the converter state it actually flies with).
    float highGBiasX() const { return hg_bias_x_; }
    float highGBiasY() const { return hg_bias_y_; }
    float highGBiasZ() const { return hg_bias_z_; }

    // The low-g accelerometer's hand-calibrated offset (m/s^2, board frame:
    // after the Z rotation, before the board->rocket mounting; #1629), taken
    // off the low-g AND the high-g reading -- the high-g bias is measured
    // against the raw low-g, so the pair keeps its meaning.  Off while
    // setLowGOffsetEnabled(false): in sim the counts are the truth's.  The
    // same switch turns the high-g alignment below off with it: both are the
    // six-face hand calibration of the real IMU.
    void setLowGOffset(float ox, float oy, float oz);
    void setLowGOffsetEnabled(bool on) { lg_off_on_ = on; }
    bool lowGOffsetApplied() const { return lg_off_on_ && (lg_off_x_ != 0.0f || lg_off_y_ != 0.0f || lg_off_z_ != 0.0f); }
    float lowGOffsetX() const { return lg_off_x_; }
    float lowGOffsetY() const { return lg_off_y_; }
    float lowGOffsetZ() const { return lg_off_z_; }
    // One sample's low-g reading in the board frame (m/s^2), with no offset and
    // no mounting rotation: what the six-face calibration averages.
    void lowGBoardRaw(const ISM6HG256Data& in, double out[3]) const;
    // And its high-g reading the same way: no alignment, bias or offset.
    void highGBoardRaw(const ISM6HG256Data& in, double out[3]) const;

    // The high-g accelerometer's alignment to the low-g (row-major 3x3, board
    // frame; RocketComputerTypes.h, HG_CAL_*): high = M * h - bias - offset.
    // The identity (the default, and what clearHighGAlignment() sets) leaves
    // the original arithmetic in place, bit for bit.
    void setHighGAlignment(const float m[9]);
    void clearHighGAlignment();
    bool highGAlignmentSet() const { return hg_m_set_; }
    bool highGAlignmentApplied() const { return lg_off_on_ && hg_m_set_; }
    void highGAlignment(float out[9]) const;
    float iis2mdcRotationZDeg() const
        { return iis2mdc_rot_z_rad * (180.0f / (float)PI); }

    // Set MMC5983MA hard-iron offset in centered-counts (issue #96).
    // The MMC chip has no on-board offset register, so the offset is
    // applied here — subtracted from the post-centering counts before
    // scaling to µT.  IIS2MDC has its own OFFSET_X/Y/Z registers so this
    // setter is irrelevant on the new PCB rev's mag path.
    void setMMCOffset(int32_t cx_counts, int32_t cy_counts, int32_t cz_counts);
    void mmcOffset(int32_t &cx_counts, int32_t &cy_counts, int32_t &cz_counts) const
    {
        cx_counts = mmc_offset_cx_;
        cy_counts = mmc_offset_cy_;
        cz_counts = mmc_offset_cz_;
    }

    // --- Data Conversion Functions ---
    // Convert from packed to human readable SI
    void convertGNSSData(const GNSSData& in, 
                         GNSSDataSI& out);
    void convertPowerData(const POWERData& in,
                          POWERDataSI& out);
    void convertBMP585Data(const BMP585Data& in,
                           BMP585DataSI& out);
    void convertISM6HG256Data(const ISM6HG256Data& in, 
                              ISM6HG256DataSI& out);
    void convertMMC5983MAData(const MMC5983MAData& in,
                              MMC5983MADataSI& out);
    void convertIIS2MDCData(const IIS2MDCData& in,
                            IIS2MDCDataSI& out);
    void convertNonSensorData(const NonSensorData& in, 
                              NonSensorDataSI& out);
    
    // --- SI -> Packed Power Data ---
    void packPowerData(const POWERDataSI& in, POWERData& out);

    // --- Pack and Unpack LoRa Data
    // #850: the downlink is two interleaved frames. LoRaDataSI is the whole
    // picture; each frame carries a subset, and each unpacker writes ONLY the
    // fields its frame contains — never clearing the rest — so a receiver can
    // hold one accumulator per rocket and forward-fill across frame types.
    void packLoRaHeader(const LoRaDataSI& in, LoRaFrameHeader& out, uint8_t frame_type);
    void unpackLoRaHeader(const LoRaFrameHeader& in, LoRaDataSI& out);

    void packLoRaFast(const LoRaDataSI& in, LoRaFastData& out);
    void unpackLoRaFast(const LoRaFastData& in, LoRaDataSI& out);
    void packLoRaSlow(const LoRaDataSI& in, LoRaSlowData& out);
    void unpackLoRaSlow(const LoRaSlowData& in, LoRaDataSI& out);

    void packLoRaFastBytes(const LoRaDataSI& in, uint8_t out_bytes[SIZE_OF_LORA_FAST]);
    void packLoRaSlowBytes(const LoRaDataSI& in, uint8_t out_bytes[SIZE_OF_LORA_SLOW]);
    void unpackLoRaFastBytes(const uint8_t in_bytes[SIZE_OF_LORA_FAST], LoRaDataSI& out);
    void unpackLoRaSlowBytes(const uint8_t in_bytes[SIZE_OF_LORA_SLOW], LoRaDataSI& out);
    // Older rockets' SLOW frames, each shorter: v7 without `pyro` and the
    // flight ID, v6 without `region` either, v5 without `status` either.
    void unpackLoRaSlowV7Bytes(const uint8_t in_bytes[SIZE_OF_LORA_SLOW_V7], LoRaDataSI& out);
    void unpackLoRaSlowV6Bytes(const uint8_t in_bytes[SIZE_OF_LORA_SLOW_V6], LoRaDataSI& out);
    void unpackLoRaSlowV5Bytes(const uint8_t in_bytes[SIZE_OF_LORA_SLOW_V5], LoRaDataSI& out);
                               
    
private:

private:
    float g_ms2 = 9.80665f;

    float acc_low_ms2_per_lsb  = 0.0f;
    float acc_high_ms2_per_lsb = 0.0f;
    float gyro_dps_per_lsb     = 0.0f;
    float ism6_rot_z_rad       = 0.0f;
    float mmc_rot_z_rad        = 0.0f;
    float iis2mdc_rot_z_rad    = 0.0f;

    // #1312: scale of the IIS2MDC-named count stream (see configureMagType).
    uint8_t mag_type_           = MAG_TYPE_IIS2MDC;
    double  iis2mdc_uT_per_lsb_ = MAG_UT_PER_LSB_IIS2MDC;

    // High-g accelerometer bias (m/s², body frame)
    float hg_bias_x_ = 0.0f, hg_bias_y_ = 0.0f, hg_bias_z_ = 0.0f;
    float lg_off_x_ = 0.0f, lg_off_y_ = 0.0f, lg_off_z_ = 0.0f;
    bool  lg_off_on_ = true;
    // The high-g alignment (row-major); hg_m_set_ false while it is the identity.
    float hg_m_[9] = {1.0f, 0.0f, 0.0f,
                      0.0f, 1.0f, 0.0f,
                      0.0f, 0.0f, 1.0f};
    bool  hg_m_set_ = false;

    // Board→rocket mounting rotation (row-major; identity by default).
    // b2r_identity_ short-circuits the matrix multiply on the hot path
    // for the standard +X-nose mounting.
    float b2r_[9] = {1.0f, 0.0f, 0.0f,
                     0.0f, 1.0f, 0.0f,
                     0.0f, 0.0f, 1.0f};
    bool  b2r_identity_ = true;

    // Apply board→rocket rotation in place (no-op when identity).
    inline void applyB2R(double &x, double &y, double &z) const
    {
        if (b2r_identity_) return;
        const double rx = b2r_[0] * x + b2r_[1] * y + b2r_[2] * z;
        const double ry = b2r_[3] * x + b2r_[4] * y + b2r_[5] * z;
        const double rz = b2r_[6] * x + b2r_[7] * y + b2r_[8] * z;
        x = rx; y = ry; z = rz;
    }

    // MMC5983MA hard-iron offset (centered-counts, issue #96).  Applied in
    // convertMMC5983MAData; zero by default so behaviour is unchanged
    // until the FC pushes a calibrated offset via setMMCOffset.
    int32_t mmc_offset_cx_ = 0, mmc_offset_cy_ = 0, mmc_offset_cz_ = 0;
  
    // --- Encode/Decode Helpers ---
    static float decodeVoltageFromInt(uint16_t raw);
    static float decodeCurrentFromInt(int16_t raw);
    static float decodeSOCFromInt(int16_t raw);

    static uint16_t encodeVoltage(float voltage_v);
    static int16_t  encodeCurrent(float current_ma);
    static int16_t  encodeSOC(float soc_pct);
    // #850: amps -> mA for POWERData.cam_ma / .servo_ma. NaN and negatives
    // encode as 0; over-range saturates rather than wrapping.
    static uint16_t encodeRailMilliamps(float amps);

    // --- ECEF to Geo ---
    static void ecefToLla(double x, 
                        double y,
                        double z,
                        double &lat_deg,
                        double &lon_deg,
                        double &alt_m);

    // ---- Generic helpers ----
    static inline float  clampf(float v, float lo, float hi)
        { return v < lo ? lo : (v > hi ? hi : v); }
    static inline double clampd(double v, double lo, double hi)
        { return v < lo ? lo : (v > hi ? hi : v); }
    static inline int32_t lroundi32(double x)
        { return (int32_t)llround(x); }

    // Little-endian i16 helpers
    static inline void put_i16(uint8_t* b, int16_t v)
    {
        b[0] = (uint8_t)(v & 0xFF);
        b[1] = (uint8_t)((v >> 8) & 0xFF);
    }
    static inline int16_t get_i16(const uint8_t* b)
    {
        return (int16_t)((int16_t)b[0] | ((int16_t)b[1] << 8));
    }

    // Little-endian signed i24 helpers (two's complement)
    static inline void put_i24(uint8_t* b, int32_t v)
    {
        b[0] = (uint8_t)(v & 0xFF);
        b[1] = (uint8_t)((v >> 8) & 0xFF);
        b[2] = (uint8_t)((v >> 16) & 0xFF);
    }
    static inline int32_t get_i24(const uint8_t* b)
    {
        int32_t v = (int32_t)b[0] | ((int32_t)b[1] << 8) | ((int32_t)b[2] << 16);
        if (v & 0x00800000) v |= 0xFF000000; // sign extend
        return v;
    }

    static inline i24le_t i24_from_i32(int32_t v)
    {
        // clamp to signed 24-bit
        if (v >  8388607) v =  8388607;
        if (v < -8388608) v = -8388608;
        i24le_t out;
        uint8_t* p = (uint8_t*)&out;
        put_i24(p, v);
        return out;
    }
    static inline int32_t i24_to_i32(i24le_t v)
    {
        const uint8_t* p = (const uint8_t*)&v;
        return get_i24(p);
    }

    // 0.01 V resolution, 2.00–10.00 V → 0…255 (uint8_t) used in LoRaData
    static inline uint8_t encodeVoltage_2_10_01(float v)
    {
        const float VMIN = 2.0f, VMAX = 10.0f;
        if (v < VMIN) v = VMIN;
        if (v > VMAX) v = VMAX;
        int raw = (int)lroundf((v - VMIN) * (255.0f / (VMAX - VMIN)));
        if (raw < 0) raw = 0;
        if (raw > 255) raw = 255;
        return (uint8_t)raw;
    }
    static inline float decodeVoltage_2_10_01(uint8_t raw)
    {
        const float VMIN = 2.0f, VMAX = 10.0f;
        return VMIN + ((float)raw * (VMAX - VMIN) / 255.0f);
    }

};

#endif
