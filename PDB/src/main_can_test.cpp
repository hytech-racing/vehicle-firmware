/**
 * @brief PDB <-> Dashboard CAN test (pair with Dashboard/src/main_can_test.cpp, env dash_can_test).
 *        PDB sends 0x7A1 every 500 ms and prints everything it receives (the Dashboard sends 0x7A0).
 *        Build/flash: pio run -e pdb_can_test -t upload
 */
#include "PDB_Config.hpp"
#include "Pins.h"
#include "STM32CANTestHarness.h"

constexpr uint32_t PDB_TEST_TX_ID = 0x7A1;
constexpr uint8_t PDB_TEST_MAGIC = 0xBD;

/**
 * @brief FDCAN1, classic CAN at 500 kbit/s: 80 MHz (PLL1Q) / 10 / (1 + 13 + 2). Same as PDB prod.
 */
const STM32CANConfig_s CAN_CONFIG = {
    .instance = FDCAN1,
    .rx_pin = PDBPins::FDCAN1_RX,
    .tx_pin = PDBPins::FDCAN1_TX,
    .kernel_clock_source = RCC_FDCANCLKSOURCE_PLL,
    .nominal_prescaler = 10,
    .nominal_sync_jump_width = 2,
    .nominal_time_seg1 = 13,
    .nominal_time_seg2 = 2,
    .auto_retransmission = false,
    .rx_fifo_elements = 8,
    .tx_fifo_elements = 8,
};

void setup()
{
    MPU_Config();
    STM32CANTestHarness::setup(CAN_CONFIG, PDB_TEST_TX_ID, PDB_TEST_MAGIC, "PDB");
}

void loop()
{
    STM32CANTestHarness::loop();
}
