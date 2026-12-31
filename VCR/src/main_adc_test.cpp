#include "ADCInterface.hpp"
#include "Arduino.h"
#include "Logger.h"
#include "VCR_Constants.hpp"

const unsigned long DELAY = 100;
unsigned long last = millis();

void setup()
{
    SPI.begin();          // for ADC
    Serial.begin(115200); // for serial monitor

    // Instantiate ADC interface (same configuration as initialize_all_interfaces())
    ADCInterfaceInstance::create(
        ADCPinout_s{
            .spi_cs_pin = PinAssignments::ADC_CS,
            .spi_miso_pin = PinAssignments::ADC_MISO,
            .spi_mosi_pin = PinAssignments::ADC_MOSI,
            .spi_sck_pin = PinAssignments::ADC_SCK,
            .spi_speed = VCRInterfaces::ADC_SPI_SPEED},
        ADCChannels_s{
            .shdn_vcr_ok_channel = PinAssignments::TEENSY_SHDN_VCR_OK_SENSE_PIN,
            .bms_ok_channel = PinAssignments::TEENSY_BMS_OK_SENSE_PIN,
            .imd_ok_channel = PinAssignments::TEENSY_IMD_OK_SENSE_PIN,
            .bspd_ok_channel = PinAssignments::TEENSY_BSPD_OK_SENSE_PIN,
            .coolant_mass_flowrate_channel = PinAssignments::TEENSY_COOLANT_MASS_FLOWRATE_PIN,
            .thermistor_3_channel = PinAssignments::TEENSY_THERMISTOR_3_PIN,
            .inv_coolant_1_channel = VCRInterfaces::ADC_CHANNEL_INV_COOLANT_1,
            .inv_coolant_2_channel = VCRInterfaces::ADC_CHANNEL_INV_COOLANT_2,
            .motor_coolant_1_channel = VCRInterfaces::ADC_CHANNEL_MOTOR_COOLANT_1,
            .motor_coolant_2_channel = VCRInterfaces::ADC_CHANNEL_MOTOR_COOLANT_2,
            .rl_load_cell_channel = VCRInterfaces::ADC_CHANNEL_RL_LOAD_CELL,
            .rl_sus_pot_channel = VCRInterfaces::ADC_CHANNEL_RL_SUS_POT,
            .rr_sus_pot_channel = VCRInterfaces::ADC_CHANNEL_RR_SUS_POT,
            .rr_load_cell_channel = VCRInterfaces::ADC_CHANNEL_RR_LOAD_CELL,
            .shdn_L_channel = VCRInterfaces::ADC_CHANNEL_SHDN_L,
            .shdn_K_channel = VCRInterfaces::ADC_CHANNEL_SHDN_K,
            .shdn_J_channel = VCRInterfaces::ADC_CHANNEL_SHDN_J,
            .shdn_I_channel = VCRInterfaces::ADC_CHANNEL_SHDN_I,
            .shdn_H_channel = VCRInterfaces::ADC_CHANNEL_SHDN_H,
            .thermistor_0_channel = VCRInterfaces::ADC_CHANNEL_THERMISTOR_0,
            .thermistor_1_channel = VCRInterfaces::ADC_CHANNEL_THERMISTOR_1,
            .thermistor_2_channel = VCRInterfaces::ADC_CHANNEL_THERMISTOR_2},
        ADCScales_s{
            .shdn_vcr_ok_scale = VCRInterfaces::TEENSY_SHDN_VCR_OK_SENSE_SCALE,
            .bms_ok_scale = VCRInterfaces::TEENSY_BMS_OK_SENSE_SCALE,
            .imd_ok_scale = VCRInterfaces::TEENSY_IMD_OK_SENSE_SCALE,
            .bspd_ok_scale = VCRInterfaces::TEENSY_BSPD_OK_SENSE_SCALE,
            .thermistor_3_scale = VCRInterfaces::TEENSY_THERMISTOR_3_SCALE,
            .inv_coolant_1_scale = VCRInterfaces::INV_COOLANT_SCALE,
            .inv_coolant_2_scale = VCRInterfaces::INV_COOLANT_SCALE,
            .motor_coolant_1_scale = VCRInterfaces::MOTOR_COOLANT_SCALE,
            .motor_coolant_2_scale = VCRInterfaces::MOTOR_COOLANT_SCALE,
            .rl_load_cell_scale = VCRInterfaces::RL_LOADCELL_SCALE,
            .rl_sus_pot_scale = VCRInterfaces::RL_SUS_POT_SCALE,
            .rr_sus_pot_scale = VCRInterfaces::RR_SUS_POT_SCALE,
            .rr_load_cell_scale = VCRInterfaces::RR_LOADCELL_SCALE,
            .shdn_L_scale = VCRInterfaces::SHDN_SCALE,
            .shdn_K_scale = VCRInterfaces::SHDN_SCALE,
            .shdn_J_scale = VCRInterfaces::SHDN_SCALE,
            .shdn_I_scale = VCRInterfaces::SHDN_SCALE,
            .shdn_H_scale = VCRInterfaces::SHDN_SCALE,
            .thermistor_0_scale = VCRInterfaces::THERMISTOR_SCALE,
            .thermistor_1_scale = VCRInterfaces::THERMISTOR_SCALE,
            .thermistor_2_scale = VCRInterfaces::THERMISTOR_SCALE,
            .thermistor_temp_scale = VCRInterfaces::COOLANT_TEMP_SCALE},
        ADCOffsets_s{
            .shdn_vcr_ok_offset = VCRInterfaces::TEENSY_SHDN_VCR_OK_SENSE_OFFSET,
            .bms_ok_offset = VCRInterfaces::TEENSY_BMS_OK_SENSE_OFFSET,
            .imd_ok_offset = VCRInterfaces::TEENSY_IMD_OK_SENSE_OFFSET,
            .bspd_ok_offset = VCRInterfaces::TEENSY_BSPD_OK_SENSE_OFFSET,
            .thermistor_3_offset = VCRInterfaces::TEENSY_THERMISTOR_3_OFFSET,
            .inv_coolant_1_offset = VCRInterfaces::INV_COOLANT_OFFSET,
            .inv_coolant_2_offset = VCRInterfaces::INV_COOLANT_OFFSET,
            .motor_coolant_1_offset = VCRInterfaces::MOTOR_COOLANT_OFFSET,
            .motor_coolant_2_offset = VCRInterfaces::MOTOR_COOLANT_OFFSET,
            .rl_load_cell_offset = VCRInterfaces::RL_LOADCELL_OFFSET,
            .rl_sus_pot_offset = VCRInterfaces::RL_SUS_POT_OFFSET,
            .rr_sus_pot_offset = VCRInterfaces::RR_SUS_POT_OFFSET,
            .rr_load_cell_offset = VCRInterfaces::RR_LOADCELL_OFFSET,
            .shdn_L_offset = VCRInterfaces::SHDN_OFFSET,
            .shdn_K_offset = VCRInterfaces::SHDN_OFFSET,
            .shdn_J_offset = VCRInterfaces::SHDN_OFFSET,
            .shdn_I_offset = VCRInterfaces::SHDN_OFFSET,
            .shdn_H_offset = VCRInterfaces::SHDN_OFFSET,
            .thermistor_0_offset = VCRInterfaces::THERMISTOR_OFFSET,
            .thermistor_1_offset = VCRInterfaces::THERMISTOR_OFFSET,
            .thermistor_2_offset = VCRInterfaces::THERMISTOR_OFFSET,
            .thermistor_temp_offset = VCRInterfaces::COOLANT_TEMP_OFFSET});
    ADCInterfaceInstance::instance().init();
}

void loop()
{
    // Run the ADS7953 continuously; each tickADC() converts the last sweep and starts the next one.
    ADCInterfaceInstance::instance().tickADC();

    if (millis() - DELAY > last)
    {
        ADCInterface& adc = ADCInterfaceInstance::instance();
        adc.tickTeensy();

        Serial.printf("\n===== ADS7953 (sweeps: %lu) =====\n", static_cast<unsigned long>(adc.getSweepCount()));
        Serial.printf("Inv Coolant 1:            %d\n", adc.getInvCoolant1().raw);
        Serial.printf("Inv Coolant 2:            %d\n", adc.getInvCoolant2().raw);
        Serial.printf("Motor Coolant 1:          %d\n", adc.getMotorCoolant1().raw);
        Serial.printf("Motor Coolant 2:          %d\n", adc.getMotorCoolant2().raw);
        Serial.printf("RL Load Cell Raw:         %d\n", adc.getRLLoadCell().raw);
        Serial.printf("RL Sus Pot Raw:           %d\n", adc.getRLSusPot().raw);
        Serial.printf("RR Sus Pot Raw:           %d\n", adc.getRRSusPot().raw);
        Serial.printf("RR Load Cell Raw:         %d\n", adc.getRRLoadCell().raw);
        Serial.printf("SHDN L:                   %d\n", adc.getShdnL().raw);
        Serial.printf("SHDN K:                   %d\n", adc.getShdnK().raw);
        Serial.printf("SHDN J:                   %d\n", adc.getShdnJ().raw);
        Serial.printf("SHDN I:                   %d\n", adc.getShdnI().raw);
        Serial.printf("SHDN H:                   %d\n", adc.getShdnH().raw);
        Serial.printf("Therm 0:                  %d\n", adc.getThermistor0().raw);
        Serial.printf("Therm 1:                  %d\n", adc.getThermistor1().raw);
        Serial.printf("Therm 2:                  %d\n", adc.getThermistor2().raw);

        Serial.printf("\n===== Teensy reads =====\n");
        Serial.printf("SHDN VCR OK Sense:        %d\n", adc.getShdnVCROk().raw);
        Serial.printf("BMS OK Sense:             %d\n", adc.getBMSOk().raw);
        Serial.printf("IMD OK Sense:             %d\n", adc.getIMDOk().raw);
        Serial.printf("BSPD OK Sense:            %d\n", adc.getBSPDOk().raw);
        Serial.printf("Therm 3:                  %d\n", adc.getThermistor3().raw);

        last = millis();
    }
}
