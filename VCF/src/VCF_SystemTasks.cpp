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
    AccelPedalParams_s accel_params = {
        .apps_1_min_pedal_travel_counts = static_cast<uint16_t>(EEPROMUtilities::read_eeprom_32bit(VCFSystems::ACCEL_1_MIN_ADDR)),
        .apps_1_max_pedal_travel_counts = static_cast<uint16_t>(EEPROMUtilities::read_eeprom_32bit(VCFSystems::ACCEL_1_MAX_ADDR)),
        .apps_2_min_pedal_travel_counts = static_cast<uint16_t>(EEPROMUtilities::read_eeprom_32bit(VCFSystems::ACCEL_2_MIN_ADDR)),
        .apps_2_max_pedal_travel_counts = static_cast<uint16_t>(EEPROMUtilities::read_eeprom_32bit(VCFSystems::ACCEL_2_MAX_ADDR)),
        .activation_threshold_percentage = VCFSystems::ACCEL_ACTIVATION_PERCENTAGE,
        .deadzone_margin = pedals_system_default_params::ACCEL_DEADZONE_MARGIN,
        .implausibility_margin = pedals_system_default_params::ACCEL_IMPLAUSIBILITY_MARGIN};

    BrakePedalParams_s brake_params = {
        .min_brake = static_cast<uint16_t>(EEPROMUtilities::read_eeprom_32bit(VCFSystems::BRAKE_MIN_ADDR)),
        .max_brake = static_cast<uint16_t>(EEPROMUtilities::read_eeprom_32bit(VCFSystems::BRAKE_MAX_ADDR)),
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
    SteeringSystemParams_s steering_params = {
        .analog =
            {
                .deg_per_count = VCFSystems::DEG_PER_COUNT_ANALOG,
                .oor_tolerance_fraction = VCFSystems::ANALOG_TOLERANCE,
                .calibration_snapshot =
                    {
                        .min_raw = EEPROMUtilities::read_eeprom_32bit(VCFSystems::MIN_STEERING_SIGNAL_ANALOG_ADDR),
                        .max_raw = EEPROMUtilities::read_eeprom_32bit(VCFSystems::MAX_STEERING_SIGNAL_ANALOG_ADDR),
                    },
                .oor_bounds =
                    {
                        .min_valid_raw = static_cast<int32_t>(EEPROMUtilities::read_eeprom_32bit(VCFSystems::ANALOG_MIN_WITH_MARGINS_ADDR)),
                        .max_valid_raw = static_cast<int32_t>(EEPROMUtilities::read_eeprom_32bit(VCFSystems::ANALOG_MAX_WITH_MARGINS_ADDR)),
                    },
            },
        .digital =
            {
                .deg_per_count = VCFSystems::DEG_PER_COUNT_DIGITAL,
                .oor_tolerance_fraction = VCFSystems::DIGITAL_TOLERANCE,
                .calibration_snapshot =
                    {
                        .min_raw = EEPROMUtilities::read_eeprom_32bit(VCFSystems::MIN_STEERING_SIGNAL_DIGITAL_ADDR),
                        .max_raw = EEPROMUtilities::read_eeprom_32bit(VCFSystems::MAX_STEERING_SIGNAL_DIGITAL_ADDR),
                    },
                .oor_bounds =
                    {
                        .min_valid_raw = static_cast<int32_t>(EEPROMUtilities::read_eeprom_32bit(VCFSystems::DIGITAL_MIN_WITH_MARGINS_ADDR)),
                        .max_valid_raw = static_cast<int32_t>(EEPROMUtilities::read_eeprom_32bit(VCFSystems::DIGITAL_MAX_WITH_MARGINS_ADDR)),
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

HT_TASK::TaskResponse enqueuePedalsCANDataTask(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info)
{
    PEDALS_SYSTEM_DATA_t pedals_data = {};

    pedals_data.accel_implausible = PedalsSystemInstance::instance().getPedalsSystemData().is_accel_pedal_implausible;
    pedals_data.brake_implausible = PedalsSystemInstance::instance().getPedalsSystemData().brake_is_implausible;
    pedals_data.brake_accel_implausibility = PedalsSystemInstance::instance().getPedalsSystemData().brake_and_accel_pressed_implausibility_high;

    pedals_data.accel_pedal_active = PedalsSystemInstance::instance().getPedalsSystemData().is_accel_pressed;
    pedals_data.brake_pedal_active = PedalsSystemInstance::instance().getPedalsSystemData().is_brake_pressed;
    pedals_data.mechanical_brake_active = PedalsSystemInstance::instance().getPedalsSystemData().is_mech_brake_active;
    pedals_data.implaus_exceeded_max_duration = PedalsSystemInstance::instance().getPedalsSystemData().implausibility_has_exceeded_max_duration;


    pedals_data.accel_pedal_ro = HT_CAN_accel_pedal_ro_toS(PedalsSystemInstance::instance().getPedalsSystemData().accel_percent);
    pedals_data.brake_pedal_ro = HT_CAN_brake_pedal_ro_toS(PedalsSystemInstance::instance().getPedalsSystemData().brake_percent);

    CAN_util::enqueue_msg(&pedals_data, &Pack_PEDALS_SYSTEM_DATA_ht_can, VCFCANInterfaceInstance::instance().telem_can_tx_buffer);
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
        PedalsSystemInstance::instance().recalibrateMinMax(PedalsSystemInstance::instance().getPedalsSensorData());
        EEPROMUtilities::write_eeprom_32bit(VCFSystems::ACCEL_1_MIN_ADDR, PedalsSystemInstance::instance().getAccelParams().apps_1_min_pedal_travel_counts);
        EEPROMUtilities::write_eeprom_32bit(VCFSystems::ACCEL_1_MAX_ADDR, PedalsSystemInstance::instance().getAccelParams().apps_1_max_pedal_travel_counts);
        EEPROMUtilities::write_eeprom_32bit(VCFSystems::ACCEL_2_MIN_ADDR, PedalsSystemInstance::instance().getAccelParams().apps_2_min_pedal_travel_counts);
        EEPROMUtilities::write_eeprom_32bit(VCFSystems::ACCEL_2_MAX_ADDR, PedalsSystemInstance::instance().getAccelParams().apps_2_max_pedal_travel_counts);
        EEPROMUtilities::write_eeprom_32bit(VCFSystems::BRAKE_MIN_ADDR, PedalsSystemInstance::instance().getBrakeParams().min_brake);
        EEPROMUtilities::write_eeprom_32bit(VCFSystems::BRAKE_MAX_ADDR, PedalsSystemInstance::instance().getBrakeParams().max_brake);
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

HT_TASK::TaskResponse enqueueSteeringCANDataTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo)
{
    STEERING_DATA_t msg_out;
    SteeringSystemData_s steering_system_data = SteeringSystemInstance::instance().getSteeringSystemData();

    msg_out.steering_analog_oor = steering_system_data.analog_oor_implausibility;
    msg_out.steering_both_sensors_fail = steering_system_data.both_sensors_fail;
    msg_out.steering_digital_oor = steering_system_data.digital_oor_implausibility;
    msg_out.steering_dtheta_exceeded_analog = steering_system_data.dtheta_exceeded_analog;
    msg_out.steering_dtheta_exceeded_digital = steering_system_data.dtheta_exceeded_digital;
    msg_out.steering_interface_sensor_error = steering_system_data.interface_sensor_error;
    msg_out.steering_output_steering_angle_ro = HT_CAN_steering_output_steering_angle_ro_toS(steering_system_data.output_steering_angle);
    msg_out.steering_sensor_disagreement = steering_system_data.sensor_disagreement_implausibility;
    msg_out.steering_analog_raw = steering_system_data.analog_raw;
    msg_out.steering_digital_raw = steering_system_data.digital_raw;

    CAN_util::enqueue_msg(&msg_out, &Pack_STEERING_DATA_ht_can, VCFCANInterfaceInstance::instance().telem_can_tx_buffer);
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

        EEPROMUtilities::write_eeprom_32bit(VCFSystems::MIN_STEERING_SIGNAL_ANALOG_ADDR, steering_params.analog.calibration_snapshot.min_raw);
        EEPROMUtilities::write_eeprom_32bit(VCFSystems::MAX_STEERING_SIGNAL_ANALOG_ADDR, steering_params.analog.calibration_snapshot.max_raw);
        EEPROMUtilities::write_eeprom_32bit(VCFSystems::MIN_STEERING_SIGNAL_DIGITAL_ADDR, steering_params.digital.calibration_snapshot.min_raw);
        EEPROMUtilities::write_eeprom_32bit(VCFSystems::MAX_STEERING_SIGNAL_DIGITAL_ADDR, steering_params.digital.calibration_snapshot.max_raw);

        EEPROMUtilities::write_eeprom_32bit(VCFSystems::ANALOG_MIN_WITH_MARGINS_ADDR, static_cast<uint32_t>(steering_params.analog.oor_bounds.min_valid_raw));
        EEPROMUtilities::write_eeprom_32bit(VCFSystems::ANALOG_MAX_WITH_MARGINS_ADDR, static_cast<uint32_t>(steering_params.analog.oor_bounds.max_valid_raw));
        EEPROMUtilities::write_eeprom_32bit(VCFSystems::DIGITAL_MIN_WITH_MARGINS_ADDR, static_cast<uint32_t>(steering_params.digital.oor_bounds.min_valid_raw));
        EEPROMUtilities::write_eeprom_32bit(VCFSystems::DIGITAL_MAX_WITH_MARGINS_ADDR, static_cast<uint32_t>(steering_params.digital.oor_bounds.max_valid_raw));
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
