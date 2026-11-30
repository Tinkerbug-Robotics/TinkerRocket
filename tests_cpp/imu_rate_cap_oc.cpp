// #1485: the OC's side of test_imu_rate_board_parity. Compiled against
// out_computer/main/config.h for one board (TR_BOARD_* from CMake).
#include <stdint.h>
#include <SPI.h>       // host shim: SPI_MODE0, which the OC config.h names
#include "config.h"
#include "gnss_type_view.h"

namespace
{
constexpr GnssTypeView kOcView = makeGnssTypeView(config::IMU_RATE_MAX_HZ);   // #1797: at compile time, as built
}  // namespace

uint16_t ocImuRateMaxHz() { return config::IMU_RATE_MAX_HZ; }
const GnssTypeView& ocGnssTypeView() { return kOcView; }
uint32_t ocI2sSampleRate() { return config::I2S_SAMPLE_RATE; }
