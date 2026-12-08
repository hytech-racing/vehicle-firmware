/**
 * @brief Dashboard <-> PDB CAN test (pair with PDB/src/main_can_test.cpp, env pdb_can_test).
 *        Dashboard sends 0x7A0 every 500 ms and prints everything it receives (the PDB sends 0x7A1).
 *        Build/flash: pio run -e dash_can_test -t upload
 *
 * @note Uses the shared STM32CANInterface driver (not the Dashboard's own HT_FDCAN), so the env sets
 *       -D HT_USE_SHARED_STM32_CAN and leaves out stm32h7xx_it.cpp.
 */
#include "STM32CANTestHarness.h"
#include "SysClock_Config.h"

constexpr uint32_t DASH_TEST_TX_ID = 0x7A0;
constexpr uint8_t DASH_TEST_MAGIC = 0xDA;

/**
 * @brief FDCAN1 on PD0 (RX) / PD1 (TX), classic CAN at 500 kbit/s: 25 MHz (HSE) / 1 / (1 + 42 + 7)
 */
const STM32CANConfig_s CAN_CONFIG = {
    .instance = FDCAN1,
    .rx_pin = PD0,
    .tx_pin = PD1,
    .kernel_clock_source = RCC_FDCANCLKSOURCE_HSE,
    .nominal_prescaler = 1,
    .nominal_sync_jump_width = 7,
    .nominal_time_seg1 = 42,
    .nominal_time_seg2 = 7,
    .auto_retransmission = false,
    .rx_fifo_elements = 8,
    .tx_fifo_elements = 8,
};

void setup()
{
    STM32CANTestHarness::setup(CAN_CONFIG, DASH_TEST_TX_ID, DASH_TEST_MAGIC, "DASH");
}

void loop()
{
    STM32CANTestHarness::loop();
}
