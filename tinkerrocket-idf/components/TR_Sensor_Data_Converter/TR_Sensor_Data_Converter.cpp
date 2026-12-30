
#include <TR_Sensor_Data_Converter.h>
#include <BatteryType.h>

SensorConverter::SensorConverter()
{
    // Default to the current SensorCollector runtime configuration.
    configureISM6HG256FullScale(ISM6LowGFullScale::FS_16G,
                                ISM6HighGFullScale::FS_256G,
                                ISM6GyroFullScale::DPS_4000);
    configureISM6HG256RotationZ(0.0f);
    configureMMC5983MARotationZ(0.0f);
    configureIIS2MDCRotationZ(0.0f);
}

void SensorConverter::configureISM6HG256FullScale(
                                ISM6LowGFullScale low_g_fs,
                                ISM6HighGFullScale high_g_fs,
                                ISM6GyroFullScale gyro_fs)
{
    // Sensitivity mapping (per ISM6HG256X datasheet / ST ism6hg256x_reg.c):
    //   accel: the full ±32768 LSB span maps to the full scale, so
    //          mg/LSB = FS[g] * 1000 / 32768  (16g -> 0.488, 256g -> 7.81).
    //   gyro : ST gyros use a FIXED per-FS sensitivity, NOT FS/32768.  It is
    //          8.75 mdps/LSB at ±250 dps and DOUBLES each FS step (…70 @ ±2000,
    //          140 @ ±4000 dps) — i.e. mdps/LSB = FS[dps] * (8.75/250) = FS*0.035.
    //          Full scale is FS/sensitivity ≈ ±28571 LSB, not ±32768; the old
    //          FS/32768 form under-reported every gyro reading by ~12.8% (#369).

    const float denom = 32768.0f;

    const float low_fs_g    = static_cast<float>(static_cast<uint8_t>(low_g_fs));
    const float high_fs_g   = static_cast<float>(static_cast<uint16_t>(high_g_fs));
    const float gyro_fs_dps = static_cast<float>(static_cast<uint16_t>(gyro_fs));

    const float low_mg_per_lsb = (low_fs_g  * 1000.0f) / denom;
    const float high_mg_per_lsb = (high_fs_g * 1000.0f) / denom;
    // #369: fixed ST gyro sensitivity (0.035 mdps/LSB per dps of FS), NOT FS/32768.
    const float gyro_mdps_per_lsb = gyro_fs_dps * 0.035f;

    // mg/LSB -> m/s^2 per LSB
    acc_low_ms2_per_lsb  = (low_mg_per_lsb  * 1e-3f) * g_ms2;
    acc_high_ms2_per_lsb = (high_mg_per_lsb * 1e-3f) * g_ms2;

    // mdps/LSB -> dps per LSB
    gyro_dps_per_lsb = gyro_mdps_per_lsb * 1e-3f;

}

void SensorConverter::configureISM6HG256RotationZ(float rotation_z_deg)
{
    ism6_rot_z_rad = rotation_z_deg * (PI / 180.0f);
}

void SensorConverter::configureMMC5983MARotationZ(float rotation_z_deg)
{
    mmc_rot_z_rad = rotation_z_deg * (PI / 180.0f);
}

void SensorConverter::configureIIS2MDCRotationZ(float rotation_z_deg)
{
    iis2mdc_rot_z_rad = rotation_z_deg * (PI / 180.0f);
}

void SensorConverter::configureBoardToRocket(const float R[9])
{
    bool identity = true;
    for (int i = 0; i < 9; i++)
    {
        b2r_[i] = R[i];
        const float ref = (i % 4 == 0) ? 1.0f : 0.0f;
        if (fabsf(R[i] - ref) > 1e-6f) identity = false;
    }
    b2r_identity_ = identity;
}

void SensorConverter::setLowGOffset(float ox, float oy, float oz)
{
    lg_off_x_ = ox;
    lg_off_y_ = oy;
    lg_off_z_ = oz;
#ifdef ESP_PLATFORM
    ESP_LOGI("Converter", "Low-g offset set: %.4f, %.4f, %.4f m/s²", (double)ox, (double)oy, (double)oz);
#endif
}

void SensorConverter::lowGBoardRaw(const ISM6HG256Data& in, double out[3]) const
{
    const double c = (double)cosf(ism6_rot_z_rad);
    const double s = (double)sinf(ism6_rot_z_rad);
    const double lg_x = (double)in.acc_low_raw.x * (double)acc_low_ms2_per_lsb;
    const double lg_y = (double)in.acc_low_raw.y * (double)acc_low_ms2_per_lsb;
    out[0] = (lg_x * c) - (lg_y * s);
    out[1] = (lg_x * s) + (lg_y * c);
    out[2] = (double)in.acc_low_raw.z * (double)acc_low_ms2_per_lsb;
}

void SensorConverter::highGBoardRaw(const ISM6HG256Data& in, double out[3]) const
{
    const double c = (double)cosf(ism6_rot_z_rad);
    const double s = (double)sinf(ism6_rot_z_rad);
    const double hg_x = (double)in.acc_high_raw.x * (double)acc_high_ms2_per_lsb;
    const double hg_y = (double)in.acc_high_raw.y * (double)acc_high_ms2_per_lsb;
    out[0] = (hg_x * c) - (hg_y * s);
    out[1] = (hg_x * s) + (hg_y * c);
    out[2] = (double)in.acc_high_raw.z * (double)acc_high_ms2_per_lsb;
}

void SensorConverter::setHighGAlignment(const float m[9])
{
    bool identity = true;
    for (int i = 0; i < 9; i++)
    {
        hg_m_[i] = m[i];
        if (m[i] != ((i % 4 == 0) ? 1.0f : 0.0f)) identity = false;
    }
    hg_m_set_ = !identity;
#ifdef ESP_PLATFORM
    ESP_LOGI("Converter", "High-g alignment %s: [%.5f %.5f %.5f; %.5f %.5f %.5f; %.5f %.5f %.5f]",
             hg_m_set_ ? "set" : "identity (none)", (double)m[0], (double)m[1], (double)m[2],
             (double)m[3], (double)m[4], (double)m[5], (double)m[6], (double)m[7], (double)m[8]);
#endif
}

void SensorConverter::clearHighGAlignment()
{
    for (int i = 0; i < 9; i++) hg_m_[i] = (i % 4 == 0) ? 1.0f : 0.0f;
    hg_m_set_ = false;
}

void SensorConverter::highGAlignment(float out[9]) const
{
    for (int i = 0; i < 9; i++) out[i] = hg_m_[i];
}

void SensorConverter::setHighGBias(float bx, float by, float bz)
{
    if (bx == hg_bias_x_ && by == hg_bias_y_ && bz == hg_bias_z_)
    {
        return;  // No change
    }
    hg_bias_x_ = bx;
    hg_bias_y_ = by;
    hg_bias_z_ = bz;
#ifdef ESP_PLATFORM
    ESP_LOGI("Converter", "High-G bias set: %.3f, %.3f, %.3f m/s²",
             (double)bx, (double)by, (double)bz);
#endif
}

void SensorConverter::configureMagType(uint8_t mag_type)
{
    // Normalise the stored type to what the scale actually is, so magType()
    // never reports a value the conversion is not honouring.
    mag_type_ = (mag_type == MAG_TYPE_QMC5883P) ? MAG_TYPE_QMC5883P : MAG_TYPE_IIS2MDC;
    iis2mdc_uT_per_lsb_ = magTypeUtPerLsb(mag_type_);
#ifdef ESP_PLATFORM
    if (mag_type != mag_type_)
    {
        ESP_LOGW("Converter", "Unknown mag_type %u — scaling the mag stream as IIS2MDC",
                 (unsigned)mag_type);
    }
#endif
}

void SensorConverter::setMMCOffset(int32_t cx_counts, int32_t cy_counts, int32_t cz_counts)
{
    if (cx_counts == mmc_offset_cx_ && cy_counts == mmc_offset_cy_ && cz_counts == mmc_offset_cz_)
    {
        return;  // No change
    }
    mmc_offset_cx_ = cx_counts;
    mmc_offset_cy_ = cy_counts;
    mmc_offset_cz_ = cz_counts;
#ifdef ESP_PLATFORM
    ESP_LOGI("Converter", "MMC hard-iron offset set: %ld, %ld, %ld counts",
             (long)cx_counts, (long)cy_counts, (long)cz_counts);
#endif
}


// --- GNSS ---
void SensorConverter::convertGNSSData(const GNSSData& in, GNSSDataSI& out)
{
    out.time_us = in.time_us;

    out.year  = in.year;
    out.month = in.month;
    out.day   = in.day;
    out.hour  = in.hour;
    out.minute= in.minute;
    out.second= in.second;
    out.milli_second = in.milli_second;

    out.fix_mode = in.fix_mode;
    out.num_sats = in.num_sats;
    out.pdop     = (float)in.pdop_x10 / 10.0f;

    out.lat = (double)in.lat_e7 * 1e-7;
    out.lon = (double)in.lon_e7 * 1e-7;
    out.alt = (double)in.alt_mm * 1e-3;

    out.vel_e = (double)in.vel_e_mmps * 1e-3;
    out.vel_n = (double)in.vel_n_mmps * 1e-3;
    out.vel_u = (double)in.vel_u_mmps * 1e-3;

    out.horizontal_accuracy = (float)in.h_acc_m;
    out.vertical_accuracy   = (float)in.v_acc_m;
}

// --- Power ---
float SensorConverter::decodeVoltageFromInt(uint16_t raw)
{
    float ratio = (float)raw / 65535.0f;
    return ratio * 10.0f;
}

float SensorConverter::decodeCurrentFromInt(int16_t raw)
{
    float ratio = (float)raw / 32767.0f;
    return ratio * 10000.0f;
}

float SensorConverter::decodeSOCFromInt(int16_t raw)
{
    // A percentage is never negative here: those raws say what the pack is
    // instead (BatteryType.h, "The charge field").
    if (raw < 0) return battery::socForCode((uint8_t)-raw);
    return ((float)raw * 150.0f / 32767.0f) - 25.0f;
}

uint16_t SensorConverter::encodeVoltage(float voltage_v)
{
    voltage_v = clampf(voltage_v, 0.0f, 10.0f);
    return (uint16_t)lroundf((voltage_v / 10.0f) * 65535.0f);
}

int16_t SensorConverter::encodeCurrent(float current_ma)
{
    current_ma = SensorConverter::clampf(current_ma, -10000.0f, 10000.0f);
    return (int16_t)lroundf((current_ma / 10000.0f) * 32767.0f);
}

int16_t SensorConverter::encodeSOC(float soc_pct)
{
    if (const uint8_t code = battery::codeOf(soc_pct)) return (int16_t)-(int16_t)code;
    soc_pct = clampf(soc_pct, -25.0f, 125.0f);
    return (int16_t)lroundf((soc_pct + 25.0f) * (32767.0f / 150.0f));
}

// #850: high-side-switch load current, amps -> milliamps on the wire.
// NaN means "no monitor fitted or the read failed" and encodes as 0. Negative
// is nonphysical (the IMON is a current source) and means noise around zero,
// so it clamps to 0 rather than wrapping to 65 A. Over-range saturates at the
// ceiling so a fault always reads HIGH, never as a small number.
uint16_t SensorConverter::encodeRailMilliamps(float amps)
{
    if (!(amps == amps)) return 0U;          // NaN
    if (amps <= 0.0f)    return 0U;
    const float ma = amps * 1000.0f;
    if (ma >= 65535.0f) return 65535U;
    return (uint16_t)lroundf(ma);
}

void SensorConverter::convertPowerData(const POWERData& in, POWERDataSI& out)
{
    out.time_us = in.time_us;
    out.voltage = decodeVoltageFromInt(in.voltage_raw);
    out.current = decodeCurrentFromInt(in.current_raw);
    out.soc     = decodeSOCFromInt(in.soc_raw);
    // #850: straight mA on the wire, amps here. A board with no monitor sends
    // 0 and reads back 0.0 A — truthful, since its rails carry no measurement
    // rather than an unknown one.
    out.cam_current   = (float)in.cam_ma * 0.001f;
    out.servo_current = (float)in.servo_ma * 0.001f;
}

void SensorConverter::packPowerData(const POWERDataSI& in, POWERData& out)
{
    out.time_us     = in.time_us;
    out.voltage_raw = encodeVoltage(in.voltage);
    out.current_raw = encodeCurrent(in.current);
    out.soc_raw     = encodeSOC(in.soc);
    // #850: NaN (no monitor fitted / read failed) encodes as 0, and negatives
    // clamp to 0 — the IMON is a source, so a negative reading is nonphysical
    // and means noise around zero. Saturate at the uint16 ceiling rather than
    // wrapping, so an over-range fault reads as "very high", never as "low".
    out.cam_ma   = encodeRailMilliamps(in.cam_current);
    out.servo_ma = encodeRailMilliamps(in.servo_current);
}

// --- BMP585 ---
void SensorConverter::convertBMP585Data(const BMP585Data& in, BMP585DataSI& out)
{
    out.time_us     = in.time_us;
    out.temperature = (float)(in.temp_q16) / 65536.0f;
    out.pressure    = (float)(in.press_q6) / 64.0f;
}

// --- ISM6HG256 (low-g + high-g + gyro) ---
void SensorConverter::convertISM6HG256Data(const ISM6HG256Data& in, ISM6HG256DataSI& out)
{
    out.time_us = in.time_us;

    const double c = (double)cosf(ism6_rot_z_rad);
    const double s = (double)sinf(ism6_rot_z_rad);

    // Low-g accel (m/s^2), then rotate about +Z to board frame.
    const double lg_x = (double)in.acc_low_raw.x * (double)acc_low_ms2_per_lsb;
    const double lg_y = (double)in.acc_low_raw.y * (double)acc_low_ms2_per_lsb;
    out.low_g_acc_x = (lg_x * c) - (lg_y * s);
    out.low_g_acc_y = (lg_x * s) + (lg_y * c);
    out.low_g_acc_z = (double)in.acc_low_raw.z * (double)acc_low_ms2_per_lsb;
    // the hand-calibrated offset (board frame), off both accelerometers below
    const double ox = lg_off_on_ ? (double)lg_off_x_ : 0.0;
    const double oy = lg_off_on_ ? (double)lg_off_y_ : 0.0;
    const double oz = lg_off_on_ ? (double)lg_off_z_ : 0.0;
    out.low_g_acc_x -= ox;
    out.low_g_acc_y -= oy;
    out.low_g_acc_z -= oz;

    // High-g accel (m/s^2), rotate about +Z to board frame, subtract bias.
    // Bias is calibrated in board frame, so it must come off BEFORE the
    // board→rocket rotation below.
    const double hg_x = (double)in.acc_high_raw.x * (double)acc_high_ms2_per_lsb;
    const double hg_y = (double)in.acc_high_raw.y * (double)acc_high_ms2_per_lsb;
    if (!(lg_off_on_ && hg_m_set_))
    {
        out.high_g_acc_x = (hg_x * c) - (hg_y * s) - (double)hg_bias_x_ - ox;
        out.high_g_acc_y = (hg_x * s) + (hg_y * c) - (double)hg_bias_y_ - oy;
        out.high_g_acc_z = (double)in.acc_high_raw.z * (double)acc_high_ms2_per_lsb - (double)hg_bias_z_ - oz;
    }
    else
    {
        // The six-face alignment to the low-g (HG_CAL_*), board frame, before
        // the bias: high = M * h - bias - offset.
        const double h[3] = {(hg_x * c) - (hg_y * s), (hg_x * s) + (hg_y * c),
                             (double)in.acc_high_raw.z * (double)acc_high_ms2_per_lsb};
        double m[9];
        for (int i = 0; i < 9; i++) m[i] = (double)hg_m_[i];
        out.high_g_acc_x = m[0] * h[0] + m[1] * h[1] + m[2] * h[2] - (double)hg_bias_x_ - ox;
        out.high_g_acc_y = m[3] * h[0] + m[4] * h[1] + m[5] * h[2] - (double)hg_bias_y_ - oy;
        out.high_g_acc_z = m[6] * h[0] + m[7] * h[1] + m[8] * h[2] - (double)hg_bias_z_ - oz;
    }

    // Gyro (deg/s), then rotate about +Z to board frame.
    const double g_x = (double)in.gyro_raw.x * (double)gyro_dps_per_lsb;
    const double g_y = (double)in.gyro_raw.y * (double)gyro_dps_per_lsb;
    out.gyro_x = (g_x * c) - (g_y * s);
    out.gyro_y = (g_x * s) + (g_y * c);
    out.gyro_z = (double)in.gyro_raw.z * (double)gyro_dps_per_lsb;

    // Board frame → rocket frame (mounting orientation; identity when the
    // board's +X points at the nose).
    applyB2R(out.low_g_acc_x,  out.low_g_acc_y,  out.low_g_acc_z);
    applyB2R(out.high_g_acc_x, out.high_g_acc_y, out.high_g_acc_z);
    applyB2R(out.gyro_x,       out.gyro_y,       out.gyro_z);
}

// ---------------- MMC5983MA ----------------
static inline int32_t mmc5983ma_centered_counts(uint32_t raw18)
{
  raw18 &= 0x3FFFFu;             // keep 18 bits
  return (int32_t)raw18 - 131072; // center at 2^17
}
void SensorConverter::convertMMC5983MAData(const MMC5983MAData& in, MMC5983MADataSI& out)
{
  out.time_us = in.time_us;

  // Subtract the hard-iron offset (issue #96).  The MMC chip has no
  // on-board offset register, so the cal flow stores the offset in the
  // converter and we apply it post-centering.  Defaults to zero, so
  // behaviour is unchanged on uncalibrated boards.
  const int32_t cx = mmc5983ma_centered_counts(in.mag_x) - mmc_offset_cx_;
  const int32_t cy = mmc5983ma_centered_counts(in.mag_y) - mmc_offset_cy_;
  const int32_t cz = mmc5983ma_centered_counts(in.mag_z) - mmc_offset_cz_;

  // Gauss = centered * (8 / 131072)
  // SI: uT = Gauss * 100
  static constexpr double UT_PER_COUNT = MAG_UT_PER_COUNT_MMC5983MA; // 0.006103515625

  const double mx = (double)cx * UT_PER_COUNT;
  const double my = (double)cy * UT_PER_COUNT;
  const double mz = (double)cz * UT_PER_COUNT;

  const double c = (double)cosf(mmc_rot_z_rad);
  const double s = (double)sinf(mmc_rot_z_rad);

  // Rotate sensor frame -> board frame about +Z axis.
  out.mag_x_uT = (mx * c) - (my * s);
  out.mag_y_uT = (mx * s) + (my * c);
  out.mag_z_uT = mz;

  // Board frame → rocket frame (mounting orientation).
  applyB2R(out.mag_x_uT, out.mag_y_uT, out.mag_z_uT);
}

// --- IIS2MDC-named magnetometer stream (IIS2MDC, or the mini's QMC5883P) ---
// Sensitivity is the chip's (configureMagType, #1312): IIS2MDC datasheet 9.13,
// 1.5 mgauss/LSB = 0.15 uT/LSB; QMC5883P 100/3750 uT/LSB at ±8 G.  Raw is
// already signed int16 centered at 0; if the FC has loaded a hard-iron
// calibration (issue #96), it has already been subtracted upstream — by the
// IIS2MDC's OFFSET_X/Y/Z registers, or by the TR_QMC5883P driver in software
// — so no subtract is needed here on either part.  The chip's axis signs are
// the chip's too (magTypeChipSign): applied in the chip frame, so that
// iis2mdc_rot_z stays the placement rotation.
void SensorConverter::convertIIS2MDCData(const IIS2MDCData& in, IIS2MDCDataSI& out)
{
    out.time_us = in.time_us;

    const double UT_PER_LSB = iis2mdc_uT_per_lsb_;

    // Chip axes -> the chip's normalized frame (magTypeChipSign): right-
    // handed, Z out of the top.  The IIS2MDC's X is reversed (its axes are
    // left-handed, #1589); the QMC5883P's Y and Z are (its Z points into the
    // board as configured, #1590).
    const double mx = magTypeChipSign(mag_type_, 0) * (double)in.mag_x * UT_PER_LSB;
    const double my = magTypeChipSign(mag_type_, 1) * (double)in.mag_y * UT_PER_LSB;
    const double mz = magTypeChipSign(mag_type_, 2) * (double)in.mag_z * UT_PER_LSB;

    const double c = (double)cosf(iis2mdc_rot_z_rad);
    const double s = (double)sinf(iis2mdc_rot_z_rad);

    // Normalized sensor frame -> board frame, rotation about +Z.
    out.mag_x_uT = (mx * c) - (my * s);
    out.mag_y_uT = (mx * s) + (my * c);
    out.mag_z_uT = mz;

    // Board frame → rocket frame (mounting orientation).
    applyB2R(out.mag_x_uT, out.mag_y_uT, out.mag_z_uT);
}

// --- NonSensor ---
// Display Euler angles from a body-to-NED quaternion (scalar-first).
// Roll uses the gimbal-lock-free body-Z azimuth (the angle-controller
// formula, well-defined at all pitch angles); pitch/yaw use standard ZYX
// Euler (both well-behaved near vertical).  Shared by the NonSensorData
// path and the LoRa unpack — #191 dropped Euler from the LoRa wire, so
// the BS derives it here from the quaternion that is transmitted.
static void eulerFromQuat(float qw, float qx, float qy, float qz,
                          float& roll, float& pitch, float& yaw)
{
    // Roll — azimuth of body Z-axis in NED horizontal plane (gimbal-lock-free)
    float z_n = 2.0f * (qx * qz + qw * qy);
    float z_e = 2.0f * (qy * qz - qw * qx);
    roll = -atan2f(z_e, z_n) * (180.0f / (float)M_PI);

    // Pitch — standard Euler (well-defined at vertical)
    float sinp = 2.0f * (qw * qy - qz * qx);
    pitch = (fabsf(sinp) >= 1.0f)
            ? copysignf(90.0f, sinp)
            : asinf(sinp) * (180.0f / (float)M_PI);

    // Yaw — standard Euler
    yaw = atan2f(2.0f * (qw * qz + qx * qy),
                 1.0f - 2.0f * (qy * qy + qz * qz))
          * (180.0f / (float)M_PI);
}

void SensorConverter::convertNonSensorData(const NonSensorData& in, NonSensorDataSI& out)
{
    out.time_us  = in.time_us;

    // Unpack quaternion (int16 * 10000 → float, unit quaternion)
    out.q0 = (float)in.q0 / 10000.0f;
    out.q1 = (float)in.q1 / 10000.0f;
    out.q2 = (float)in.q2 / 10000.0f;
    out.q3 = (float)in.q3 / 10000.0f;

    eulerFromQuat(out.q0, out.q1, out.q2, out.q3,
                  out.roll, out.pitch, out.yaw);

    out.roll_cmd = (float)in.roll_cmd / 100.0f;

    // cm -> m
    out.e_pos = (double)in.e_pos * 0.01;
    out.n_pos = (double)in.n_pos * 0.01;
    out.u_pos = (double)in.u_pos * 0.01;

    // cm/s -> m/s
    out.e_vel = (double)in.e_vel * 0.01;
    out.n_vel = (double)in.n_vel * 0.01;
    out.u_vel = (double)in.u_vel * 0.01;

    // Altitude rate from FlightComputer KF; other metrics derived on OutComputer.
    out.pressure_alt  = 0.0f;
    out.altitude_rate = (float)in.baro_alt_rate_dmps * 0.1f;  // dm/s -> m/s
    out.max_alt       = 0.0f;
    out.max_speed     = 0.0f;

    out.alt_landed_flag   = (in.flags & NSF_ALT_LANDED) != 0;
    out.alt_apogee_flag   = (in.flags & NSF_ALT_APOGEE) != 0;
    out.vel_u_apogee_flag = (in.flags & NSF_VEL_APOGEE) != 0;
    out.launch_flag       = (in.flags & NSF_LAUNCH) != 0;

    out.rocket_state = (RocketState)in.rocket_state;
}

// --- LoRa pack/unpack ---
// ---------------------------------------------------------------------------
//  LoRa codec: two frames, one SI-domain model (#850)
// ---------------------------------------------------------------------------
// LoRaDataSI is the whole telemetry picture. Each frame carries a SUBSET of it,
// and each unpacker writes ONLY the fields its frame actually contains — it
// never zeroes the rest. That is what lets the base station keep one
// accumulator per rocket and forward-fill: a slow frame updates the battery
// and leaves the position alone, a fast frame the reverse, and every received
// frame yields a complete CSV row.
//
// Corollary: do not "tidy" an unpacker by clearing fields it does not carry.
// That would erase the other frame's contribution on every alternate packet.

void SensorConverter::packLoRaHeader(const LoRaDataSI& in, LoRaFrameHeader& out,
                                     uint8_t frame_type)
{
    out.network_id       = in.network_id;
    out.rocket_id        = in.rocket_id;
    out.next_channel_idx = in.next_channel_idx;
    out.seq              = in.seq;
    // v8 grew the SLOW frame only, so FAST keeps v7's number and a base station
    // from before v8 still takes it.
    out.ver_type         = loraVerType(frame_type == LORA_FRAME_SLOW ? LORA_PROTO_VERSION
                                                                     : LORA_PROTO_VERSION_FAST,
                                       frame_type);

    // flags + rocket_state in 1 byte. Shared by both frames so the state is
    // never more than one packet stale, whichever frame arrives.
    uint8_t packed = 0;
    if (in.launch_flag)       packed |= LORA_LAUNCH;
    if (in.vel_u_apogee_flag) packed |= LORA_VEL_APOGEE;
    if (in.alt_apogee_flag)   packed |= LORA_ALT_APOGEE;
    if (in.alt_landed_flag)   packed |= LORA_ALT_LANDED;
    if (in.camera_recording)  packed |= LORA_CAMERA_REC;
    // #386: clamp to the 3-bit field's full 0..7 range, not 0..4 — the old
    // clamp wire-mangled MAG_CALIBRATION (5) into LANDED (4), so a bench
    // mag-cal with the BS listening showed a fake LANDED (and closed the BS
    // log). The BS decoder already prints state 5 as MAG_CAL.
    uint8_t state = (uint8_t)(in.rocket_state > 7 ? 7 : in.rocket_state);
    packed |= (state & 0x07u) << LORA_STATE_SHIFT; // b4..b6
    out.flags_state = packed;
}

void SensorConverter::unpackLoRaHeader(const LoRaFrameHeader& in, LoRaDataSI& out)
{
    out.network_id       = in.network_id;
    out.rocket_id        = in.rocket_id;
    out.next_channel_idx = in.next_channel_idx;
    out.seq              = in.seq;

    out.launch_flag       = (in.flags_state & LORA_LAUNCH) != 0;
    out.vel_u_apogee_flag = (in.flags_state & LORA_VEL_APOGEE) != 0;
    out.alt_apogee_flag   = (in.flags_state & LORA_ALT_APOGEE) != 0;
    out.alt_landed_flag   = (in.flags_state & LORA_ALT_LANDED) != 0;
    out.camera_recording  = (in.flags_state & LORA_CAMERA_REC) != 0;
    out.rocket_state      = (in.flags_state >> LORA_STATE_SHIFT) & 0x07u;
}

void SensorConverter::packLoRaFast(const LoRaDataSI& in, LoRaFastData& out)
{
    packLoRaHeader(in, out.hdr, LORA_FRAME_FAST);

    // num_sats (bits 0-5) + sim_active (bit 6) + logging_active (bit 7).
    // Clamp is 63, not 127: bit 6 is LORA_SIM_BIT (#835 item 9). Real
    // constellations top out around 40 sats, so 6 bits still has headroom.
    out.num_sats = (uint8_t)lroundi32(clampf((float)in.num_sats, 0.f, 63.f));
    if (in.sim_active)     out.num_sats |= LORA_SIM_BIT;
    if (in.logging_active) out.num_sats |= LORA_LOGGING_BIT;

    out.pdop_u8 = (uint8_t)lroundi32(clampf(in.pdop, 0.f, 100.f));
    out.hacc_u8 = (uint8_t)lroundi32(clampf(in.horizontal_accuracy, 0.f, 100.f));

    // ECEF position (int24 meters)
    double ex = clampd(in.ecef_x, -7000000.0, 7000000.0);
    double ey = clampd(in.ecef_y, -7000000.0, 7000000.0);
    double ez = clampd(in.ecef_z, -7000000.0, 7000000.0);
    out.ecef_x_m = i24_from_i32(lroundi32(ex));
    out.ecef_y_m = i24_from_i32(lroundi32(ey));
    out.ecef_z_m = i24_from_i32(lroundi32(ez));

    // acceleration (x10) -> i16. #572: clamp at the WIRE max (+/-3276.7), not
    // the old +/-400 m/s^2 (~40.8 g), which silently flat-topped any boost
    // above ~40 g even though the high-g accelerometer reads to 256 g.
    auto enc_acc = [](float a)->int16_t {
        a = SensorConverter::clampf(a, -3276.7f, 3276.7f);
        return (int16_t)lroundf(a * 10.f);
    };
    out.acc_x_x10 = enc_acc(in.acc_x);
    out.acc_y_x10 = enc_acc(in.acc_y);
    out.acc_z_x10 = enc_acc(in.acc_z);

    // gyro (x10) -> i16. Clamp to +/-3276.7, NOT the sensor's +/-4500 dps FS:
    // x10 into an int16 tops out at 3276.7 dps, so the old bound let any
    // |rate| > 3276.7 dps (~546 rpm) overflow and wrap sign-flipped (#563).
    auto enc_gyro = [](float g)->int16_t {
        g = SensorConverter::clampf(g, -3276.7f, 3276.7f);
        return (int16_t)lroundf(g * 10.f);
    };
    out.gyro_x_x10 = enc_gyro(in.gyro_x);
    out.gyro_y_x10 = enc_gyro(in.gyro_y);
    out.gyro_z_x10 = enc_gyro(in.gyro_z);

    // quaternion x 10000 -> i16. (#191: roll/pitch/yaw and speed are not
    // packed — the RX side derives them from the quaternion and velocity.)
    auto enc_quat = [](float q)->int16_t {
        q = SensorConverter::clampf(q, -1.f, 1.f);
        return (int16_t)lroundf(q * 10000.f);
    };
    out.q0 = enc_quat(in.q0);
    out.q1 = enc_quat(in.q1);
    out.q2 = enc_quat(in.q2);
    out.q3 = enc_quat(in.q3);

    {
        float pa = SensorConverter::clampf(in.pressure_alt, -1000.f, 100000.f);
        out.pressure_alt_m = i24_from_i32(lroundi32(pa));
    }
    {
        float ar = clampf(in.altitude_rate, -2000.f, 2000.f);
        out.altitude_rate = (int16_t)lroundf(ar);
    }

    // #191: EKF ENU velocity (m/s -> dm/s i16)
    auto enc_vel_dms = [](float v)->int16_t {
        v = SensorConverter::clampf(v, -3276.7f, 3276.7f);
        return (int16_t)lroundf(v * 10.f);
    };
    out.vel_e_dms = enc_vel_dms(in.vel_e);
    out.vel_n_dms = enc_vel_dms(in.vel_n);
    out.vel_u_dms = enc_vel_dms(in.vel_u);

    out.sensor_health = in.sensor_health;  // #303 raw bitfield, no encoding

    out.flags2 = (uint8_t)((in.burnout_detected ? LORA2_BURNOUT : 0)
        | ((in.imu_orient_code & LORA2_ORIENT_CODE_MASK) << LORA2_ORIENT_CODE_SHIFT)
        | ((in.imu_orient_mode & LORA2_ORIENT_MODE_MASK) << LORA2_ORIENT_MODE_SHIFT));
}

void SensorConverter::unpackLoRaFast(const LoRaFastData& in, LoRaDataSI& out)
{
    unpackLoRaHeader(in.hdr, out);

    out.num_sats       = in.num_sats & LORA_NUM_SATS_MASK;  // bits 0-5
    out.sim_active     = (in.num_sats & LORA_SIM_BIT) != 0;      // #835 item 9
    out.logging_active = (in.num_sats & LORA_LOGGING_BIT) != 0;
    out.pdop           = (float)in.pdop_u8;
    out.horizontal_accuracy = (float)in.hacc_u8;

    out.ecef_x = (double)i24_to_i32(in.ecef_x_m);
    out.ecef_y = (double)i24_to_i32(in.ecef_y_m);
    out.ecef_z = (double)i24_to_i32(in.ecef_z_m);

    out.acc_x = (float)in.acc_x_x10 / 10.0f;
    out.acc_y = (float)in.acc_y_x10 / 10.0f;
    out.acc_z = (float)in.acc_z_x10 / 10.0f;

    out.gyro_x = (float)in.gyro_x_x10 / 10.0f;
    out.gyro_y = (float)in.gyro_y_x10 / 10.0f;
    out.gyro_z = (float)in.gyro_z_x10 / 10.0f;

    out.q0 = (float)in.q0 / 10000.0f;
    out.q1 = (float)in.q1 / 10000.0f;
    out.q2 = (float)in.q2 / 10000.0f;
    out.q3 = (float)in.q3 / 10000.0f;

    out.pressure_alt  = (float)i24_to_i32(in.pressure_alt_m);
    out.altitude_rate = (float)in.altitude_rate;

    out.vel_e = (float)in.vel_e_dms * 0.1f;
    out.vel_n = (float)in.vel_n_dms * 0.1f;
    out.vel_u = (float)in.vel_u_dms * 0.1f;

    out.sensor_health = in.sensor_health;  // #303

    out.burnout_detected = (in.flags2 & LORA2_BURNOUT) != 0;
    out.imu_orient_code = (uint8_t)((in.flags2 >> LORA2_ORIENT_CODE_SHIFT) & LORA2_ORIENT_CODE_MASK);
    out.imu_orient_mode = (uint8_t)((in.flags2 >> LORA2_ORIENT_MODE_SHIFT) & LORA2_ORIENT_MODE_MASK);

    // #191: Euler + instantaneous speed left the wire — derive them from the
    // quaternion / velocity so every downstream consumer keeps its values.
    // Both inputs ride THIS frame, so the derivation is always self-consistent
    // rather than mixing a fresh quaternion with a stale velocity.
    eulerFromQuat(out.q0, out.q1, out.q2, out.q3,
                  out.roll, out.pitch, out.yaw);
    out.speed = sqrtf(out.vel_e * out.vel_e +
                      out.vel_n * out.vel_n +
                      out.vel_u * out.vel_u);
}

void SensorConverter::packLoRaSlow(const LoRaDataSI& in, LoRaSlowData& out)
{
    packLoRaHeader(in, out.hdr, LORA_FRAME_SLOW);

    {
        float ma = SensorConverter::clampf(in.max_alt, -1000.f, 400000.f);
        out.max_alt_m = i24_from_i32(lroundi32(ma));
    }
    {
        float ms = clampf(in.max_speed, 0.f, 4000.f);
        out.max_speed = (int16_t)lroundf(ms);
    }
    {
        float t = clampf(in.temp, -40.f, 200.f);
        out.temp_x10 = (int16_t)lroundf(t * 10.f);
    }

    out.voltage_u8 = encodeVoltage_2_10_01(in.voltage);
    {
        float c = clampf(in.current, -10000.f, 10000.f);
        out.current_ma = (int16_t)lroundf(c);
    }
    {
        // A battery-type code goes as it is (BatteryType.h, "The charge field").
        float s = battery::codeOf(in.soc) ? battery::socForCode(battery::codeOf(in.soc))
                                          : clampf(in.soc, -25.f, 125.f);
        int val = (int)lroundf(s);
        if (val < -128) val = -128;
        if (val > 127)  val = 127;
        out.soc_i8 = (int8_t)val;
    }

    // #850: rail currents. encodeRailMilliamps handles NaN (no monitor
    // fitted) and negative noise as 0, and saturates rather than wrapping.
    out.cam_ma   = encodeRailMilliamps(in.cam_current);
    out.servo_ma = encodeRailMilliamps(in.servo_current);

    // v6: the gnss-sdr-dev board's IMU aiding (a SensorHealthState), (#1755)
    // an AUTO mounting's pad confirmation (another), why the navigation filter
    // started without GNSS (FCS_NO_GNSS_WHY_*), and whether the rocket takes
    // listening turns (LoraHopSchedule.h); the spare bit stays 0.
    out.status = (uint8_t)((in.gnss_imu & LORA_SLOW_GNSS_IMU_MASK)
                         | ((in.mount << LORA_SLOW_MOUNT_SHIFT) & LORA_SLOW_MOUNT_MASK)
                         | ((in.no_gnss_why << LORA_SLOW_NO_GNSS_SHIFT) & LORA_SLOW_NO_GNSS_MASK)
                         | (in.listen_turns ? LORA_SLOW_LISTENS_MASK : 0u));

    // v7: the LoRa region the rocket transmits under.
    out.region = in.region;

    // v8: which charges fired, and the pyro fault trip (LoraPyroReport.h).
    out.pyro = in.pyro;

    // v8 (#2210): the flight ID, as it is.
    out.flight_id = in.flight_id;
}

void SensorConverter::unpackLoRaSlow(const LoRaSlowData& in, LoRaDataSI& out)
{
    unpackLoRaHeader(in.hdr, out);

    out.max_alt   = (float)i24_to_i32(in.max_alt_m);
    out.max_speed = (float)in.max_speed;
    out.temp      = (float)in.temp_x10 / 10.0f;

    out.voltage = decodeVoltage_2_10_01(in.voltage_u8);
    out.current = (float)in.current_ma;
    out.soc     = (float)in.soc_i8;

    out.cam_current   = (float)in.cam_ma * 0.001f;
    out.servo_current = (float)in.servo_ma * 0.001f;

    // v6. A v5 frame (a rocket from before it) reaches here through
    // unpackLoRaSlowV5Bytes with the byte 0: no board reported, no mounting
    // state and no reason; a rocket from before #1755 sends bits 2-3 as 0 too,
    // one from before no_gnss_why bits 4-5, and one without listening turns bit 6.
    out.gnss_imu = (uint8_t)(in.status & LORA_SLOW_GNSS_IMU_MASK);
    out.mount    = (uint8_t)((in.status & LORA_SLOW_MOUNT_MASK) >> LORA_SLOW_MOUNT_SHIFT);
    out.no_gnss_why = (uint8_t)((in.status & LORA_SLOW_NO_GNSS_MASK) >> LORA_SLOW_NO_GNSS_SHIFT);
    out.listen_turns = (in.status & LORA_SLOW_LISTENS_MASK) != 0;

    // v7. A v6 or v5 frame reaches here with the byte 0: no region reported.
    out.region   = in.region;

    // v8. An older frame reaches here with the byte 0, which is not a report:
    // the base station goes by the frame's version (lora_pyro::Kept).
    out.pyro     = in.pyro;

    // v8 (#2210). An older frame reaches here with 0: no flight ID.
    out.flight_id = in.flight_id;
}

// --- byte-level wrappers -----------------------------------------------------

void SensorConverter::packLoRaFastBytes(const LoRaDataSI& in, uint8_t out_bytes[SIZE_OF_LORA_FAST])
{
    LoRaFastData p{};
    packLoRaFast(in, p);
    memcpy(out_bytes, &p, sizeof(LoRaFastData));
}

void SensorConverter::packLoRaSlowBytes(const LoRaDataSI& in, uint8_t out_bytes[SIZE_OF_LORA_SLOW])
{
    LoRaSlowData p{};
    packLoRaSlow(in, p);
    memcpy(out_bytes, &p, sizeof(LoRaSlowData));
}

void SensorConverter::unpackLoRaFastBytes(const uint8_t in_bytes[SIZE_OF_LORA_FAST], LoRaDataSI& out)
{
    LoRaFastData p{};
    memcpy(&p, in_bytes, sizeof(LoRaFastData));
    unpackLoRaFast(p, out);
}

void SensorConverter::unpackLoRaSlowBytes(const uint8_t in_bytes[SIZE_OF_LORA_SLOW], LoRaDataSI& out)
{
    LoRaSlowData p{};
    memcpy(&p, in_bytes, sizeof(LoRaSlowData));
    unpackLoRaSlow(p, out);
}

void SensorConverter::unpackLoRaSlowV7Bytes(const uint8_t in_bytes[SIZE_OF_LORA_SLOW_V7], LoRaDataSI& out)
{
    LoRaSlowData p{};   // pyro and the flight ID stay 0: a v7 frame has neither
    memcpy(&p, in_bytes, SIZE_OF_LORA_SLOW_V7);
    unpackLoRaSlow(p, out);
}

void SensorConverter::unpackLoRaSlowV6Bytes(const uint8_t in_bytes[SIZE_OF_LORA_SLOW_V6], LoRaDataSI& out)
{
    LoRaSlowData p{};   // region stays 0: a v6 frame has none
    memcpy(&p, in_bytes, SIZE_OF_LORA_SLOW_V6);
    unpackLoRaSlow(p, out);
}

void SensorConverter::unpackLoRaSlowV5Bytes(const uint8_t in_bytes[SIZE_OF_LORA_SLOW_V5], LoRaDataSI& out)
{
    LoRaSlowData p{};   // status stays 0: a v5 frame has none
    memcpy(&p, in_bytes, SIZE_OF_LORA_SLOW_V5);
    unpackLoRaSlow(p, out);
}
