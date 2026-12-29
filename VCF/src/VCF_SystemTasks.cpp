#include "VCF_SystemTasks.hpp"


void initializeAllSystems()
{
    /* Neopixel Controller */
    etl::delegate<void(uint16_t, uint32_t)> setPixelColor =
        etl::delegate<void(uint16_t, uint32_t)>::create<NeopixelInterface, &NeopixelInterface::setPixelColor>(NeopixelInterfaceInstance::instance());
    etl::delegate<void(uint8_t)> setBrightness =
        etl::delegate<void(uint8_t)>::create<NeopixelInterface, &NeopixelInterface::setBrightness>(NeopixelInterfaceInstance::instance());
    etl::delegate<void()> show = etl::delegate<void()>::create<NeopixelInterface, &NeopixelInterface::show>(NeopixelInterfaceInstance::instance());
    NeopixelControllerInstance::create(setPixelColor, setBrightness, show, VCFSystems::NEOPIXEL_COUNT);
    NeopixelControllerInstance::instance().init();

    /* Pedals System */
    VCFSystems::PedalsCalibrationEEPROM_s pedals_calibration{};
    TeensyEEPROMInterface::readOrInit(VCFSystems::PEDALS_CALIBRATION_ADDR,
                                      VCFSystems::PEDALS_CALIBRATION_MAGIC,
                                      VCFSystems::DEFAULT_PEDALS_CALIBRATION,
                                      pedals_calibration);

    AccelPedalParams_s accel_params = {
        .apps_1_min_pedal_travel_counts = pedals_calibration.apps_1_min_pedal_travel_counts,
        .apps_1_max_pedal_travel_counts = pedals_calibration.apps_1_max_pedal_travel_counts,
        .apps_2_min_pedal_travel_counts = pedals_calibration.apps_2_min_pedal_travel_counts,
        .apps_2_max_pedal_travel_counts = pedals_calibration.apps_2_max_pedal_travel_counts,
        .activation_threshold_percentage = VCFSystems::ACCEL_ACTIVATION_PERCENTAGE,
        .deadzone_margin = pedals_system_default_params::ACCEL_DEADZONE_MARGIN,
        .implausibility_margin = pedals_system_default_params::ACCEL_IMPLAUSIBILITY_MARGIN};

    BrakePedalParams_s brake_params = {
        .min_brake = pedals_calibration.min_brake,
        .max_brake = pedals_calibration.max_brake,
        .activation_threshold_percentage = VCFSystems::BRAKE_ACTIVATION_PERCENTAGE,
        .deadzone_margin = pedals_system_default_params::BRAKE_DEADZONE_MARGIN,
        .mechanical_activation_percentage = VCFSystems::BRAKE_MECHANICAL_ACTIVATION_PERCENTAGE,
        .brake_high_plausibility_percentage = VCFSystems::BRAKE_HIGH_PLAUSIBILITY_PERCENTAGE};

    PedalsSystemParams_s pedal_system_params = {
        .accel_pedal_params = accel_params,
        .brake_pedal_params = brake_params,
        .max_implausibility_duration_ms = pedals_system_default_params::MAX_IMPLAUSIBILITY_DURATION_MS,
        .max_implausibility_pedal_travel_percent = pedals_system_default_params::MAX_IMPLAUSIBILITY_PEDAL_TRAVEL_PERCENT,
        .acceleration_percent_limit = pedals_system_default_params::CLEAR_ACCEL_IMPLAUSE_PERCENT};
    PedalsSystemInstance::create(pedal_system_params);

    /* Steering System */
    VCFSystems::SteeringCalibrationEEPROM_s steering_calibration{};
    TeensyEEPROMInterface::readOrInit(VCFSystems::STEERING_CALIBRATION_ADDR,
                                      VCFSystems::STEERING_CALIBRATION_MAGIC,
                                      VCFSystems::DEFAULT_STEERING_CALIBRATION,
                                      steering_calibration);

    SteeringSystemParams_s steering_params = {
        .analog =
            {
                .deg_per_count = VCFSystems::DEG_PER_COUNT_ANALOG,
                .oor_tolerance_fraction = VCFSystems::ANALOG_TOLERANCE,
                .calibration_snapshot =
                    {
                        .min_raw = steering_calibration.analog_min_raw,
                        .max_raw = steering_calibration.analog_max_raw,
                    },
                .oor_bounds =
                    {
                        .min_valid_raw = steering_calibration.analog_min_valid_raw,
                        .max_valid_raw = steering_calibration.analog_max_valid_raw,
                    },
            },
        .digital =
            {
                .deg_per_count = VCFSystems::DEG_PER_COUNT_DIGITAL,
                .oor_tolerance_fraction = VCFSystems::DIGITAL_TOLERANCE,
                .calibration_snapshot =
                    {
                        .min_raw = steering_calibration.digital_min_raw,
                        .max_raw = steering_calibration.digital_max_raw,
                    },
                .oor_bounds =
                    {
                        .min_valid_raw = steering_calibration.digital_min_valid_raw,
                        .max_valid_raw = steering_calibration.digital_max_valid_raw,
                    },
            },
        .max_steering_rate_deg_per_s = VCFSystems::MAX_DTHETA_THRESHOLD,
        .max_sensor_disagreement_deg = VCFSystems::ERROR_BETWEEN_SENSORS_TOLERANCE,
    };

    // Derived calibration values (not stored in EEPROM)
    SteeringSensorCalibration_s& analog_calibration = steering_params.analog.calibration_snapshot;
    analog_calibration.span_raw = analog_calibration.max_raw - analog_calibration.min_raw;
    analog_calibration.center_raw = analog_calibration.min_raw + (analog_calibration.span_raw / 2);
    steering_params.analog.oor_tolerance_raw = static_cast<float>(analog_calibration.span_raw) * steering_params.analog.oor_tolerance_fraction;

    SteeringSensorCalibration_s& digital_calibration = steering_params.digital.calibration_snapshot;
    digital_calibration.span_raw = digital_calibration.max_raw - digital_calibration.min_raw;
    digital_calibration.center_raw = digital_calibration.min_raw + (digital_calibration.span_raw / 2);
    steering_params.digital.oor_tolerance_raw = static_cast<float>(digital_calibration.span_raw) * steering_params.digital.oor_tolerance_fraction;

    SteeringSystemInstance::create(steering_params);

    /* Buzzer Controller */
    BuzzerControllerInstance::create();
}

HT_TASK::TaskResponse samplePedalsTask(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info)
{
    ADCInterface& adc = ADCInterfaceInstance::instance();
    const PedalSensorData_s pedal_sensor_data = {
        .accel_1 = static_cast<uint16_t>(adc.getAccel1().raw),
        .accel_2 = static_cast<uint16_t>(adc.getAccel2().raw),
        .brake_load_cell = static_cast<uint16_t>(adc.getBrakeLoadCell().raw),
        .brake_high = adc.isBrakeHigh()};

    PedalsSystemInstance::instance().setPedalsSensorData(pedal_sensor_data); // kept for calibration and debug prints
    PedalsSystemInstance::instance().evaluatePedals(pedal_sensor_data, sys_time::hal_millis());
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse updatePedalsCalibrationTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    // Observed pedal values (ONLY USED FOR RECALIBRATION)
    // WARNING: These are the true min/max observed values, NOT the "value at min travel" and "value at max travel"
    //          that are defined in the PedalsParam struct.
    PedalsSystemInstance::instance().updateObservedPedalLimits(PedalsSystemInstance::instance().getPedalsSensorData());

    // Apply and save once, when calibration starts (rising edge), instead of rewriting EEPROM every period while the button is held.
    static bool was_calibrating = false;
    const bool is_calibrating = VCRInterfaceInstance::instance().arePedalsCalibrating();
    const bool did_calibration_start = is_calibrating && !was_calibrating;
    was_calibrating = is_calibrating;

    if (did_calibration_start)
    {
        // A sensor whose observed span is too small keeps its old calibration (see recalibrateMinMax()), so rewriting its
        // EEPROM values below just writes the same values back.
        PedalsSystem& pedals_system = PedalsSystemInstance::instance();
        pedals_system.recalibrateMinMax(pedals_system.getPedalsSensorData());

        const VCFSystems::PedalsCalibrationEEPROM_s pedals_calibration = {
            .apps_1_min_pedal_travel_counts = pedals_system.getAccelParams().apps_1_min_pedal_travel_counts,
            .apps_1_max_pedal_travel_counts = pedals_system.getAccelParams().apps_1_max_pedal_travel_counts,
            .apps_2_min_pedal_travel_counts = pedals_system.getAccelParams().apps_2_min_pedal_travel_counts,
            .apps_2_max_pedal_travel_counts = pedals_system.getAccelParams().apps_2_max_pedal_travel_counts,
            .min_brake = pedals_system.getBrakeParams().min_brake,
            .max_brake = pedals_system.getBrakeParams().max_brake};
        TeensyEEPROMInterface::writeWithMagic(VCFSystems::PEDALS_CALIBRATION_ADDR, VCFSystems::PEDALS_CALIBRATION_MAGIC, pedals_calibration);
    }

    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse evaluateSteeringTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& task_info)
{
    SteeringSystemInstance::instance().evaluateSteering(
        static_cast<uint32_t>(ADCInterfaceInstance::instance().getSteeringDegreesCW().raw),
        OrbisInterfaceInstance::instance().getLastReading(),
        sysMicros);
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse updateSteeringCalibrationTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    const uint32_t analog_raw = SteeringSystemInstance::instance().getSteeringSystemData().analog_raw;   // NOLINT thinks this is not initialized
    const uint32_t digital_raw = SteeringSystemInstance::instance().getSteeringSystemData().digital_raw; // NOLINT thinks this is not initialized

    SteeringSystemInstance::instance().updateObservedExtremes(analog_raw, digital_raw);


    if (VCRInterfaceInstance::instance().isSteeringCalibrating())
    {
        SteeringSystem& steering_system = SteeringSystemInstance::instance();
        steering_system.recalibrateSteering();

        const SteeringSystemParams_s& steering_params = steering_system.getSteeringParams();

        const VCFSystems::SteeringCalibrationEEPROM_s steering_calibration = {
            .analog_min_raw = steering_params.analog.calibration_snapshot.min_raw,
            .analog_max_raw = steering_params.analog.calibration_snapshot.max_raw,
            .digital_min_raw = steering_params.digital.calibration_snapshot.min_raw,
            .digital_max_raw = steering_params.digital.calibration_snapshot.max_raw,
            .analog_min_valid_raw = steering_params.analog.oor_bounds.min_valid_raw,
            .analog_max_valid_raw = steering_params.analog.oor_bounds.max_valid_raw,
            .digital_min_valid_raw = steering_params.digital.oor_bounds.min_valid_raw,
            .digital_max_valid_raw = steering_params.digital.oor_bounds.max_valid_raw};
        TeensyEEPROMInterface::writeWithMagic(VCFSystems::STEERING_CALIBRATION_ADDR, VCFSystems::STEERING_CALIBRATION_MAGIC, steering_calibration);
    }

    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse updateNeopixelsTask(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info)
{
    const NeopixelControllerInputs_s controller_inputs = {
        .are_pedals_calibrating = VCRInterfaceInstance::instance().arePedalsCalibrating(),
        .is_steering_calibrating = VCRInterfaceInstance::instance().isSteeringCalibrating(),
        .torque_limit_mode = VCRInterfaceInstance::instance().getTorqueLimitMode(),
        .vehicle_state = VCRInterfaceInstance::instance().getVehicleState(),
        .is_drivebrain_in_control = VCRInterfaceInstance::instance().isDrivebrainInControl(),
        .bus_voltages = VCRInterfaceInstance::instance().getDCBusVoltages().voltage,
        .is_inverter_errored = VCRInterfaceInstance::instance().isInverterErrored(),
        .is_imd_ok = DashboardInterfaceInstance::instance().isIMDOk(),
        .is_bms_ok = DashboardInterfaceInstance::instance().isBMSOk(),
        .min_cell_voltage = ACUInterfaceInstance::instance().getMinCellVoltage()};

    NeopixelControllerInstance::instance().refreshNeopixels(PedalsSystemInstance::instance().getPedalsSystemData(), controller_inputs);
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse init_buzzer_control_task(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    pinMode(VCFInterfaces::BUZZER_CONTROL_PIN, OUTPUT);
    return HT_TASK::TaskResponse::YIELD;
}

HT_TASK::TaskResponse run_buzzer_control_task(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{

    bool buzzer_is_active = BuzzerControllerInstance::instance().isBuzzerActive(sys_time::hal_millis()); // NOLINT

    digitalWrite(VCFInterfaces::BUZZER_CONTROL_PIN, buzzer_is_active);
    return HT_TASK::TaskResponse::YIELD;
}
