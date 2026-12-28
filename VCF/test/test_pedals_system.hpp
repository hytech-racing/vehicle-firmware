#define PEDALS_SYSTEM_TEST
#include "PedalsSystem.hpp"

#include <gtest/gtest.h>

// Brake load cell test values (positive slope unless a test says otherwise)
constexpr uint16_t BRAKE_REST = 500;  // load cell at rest (0%)
constexpr uint16_t BRAKE_HALF = 2000; // 50%
constexpr uint16_t BRAKE_FULL = 3500; // 100%

// Builds the full PedalsSystem params from accel + brake params, with the system-wide defaults
PedalsSystemParams_s gen_pedals_system_params(const AccelPedalParams_s& accel_params, const BrakePedalParams_s& brake_params)
{
    return PedalsSystemParams_s{
        .accel_pedal_params = accel_params,
        .brake_pedal_params = brake_params,
        .max_implausibility_duration_ms = pedals_system_default_params::MAX_IMPLAUSIBILITY_DURATION_MS,
        .max_implausibility_pedal_travel_percent = pedals_system_default_params::MAX_IMPLAUSIBILITY_PEDAL_TRAVEL_PERCENT,
        .acceleration_percent_limit = pedals_system_default_params::CLEAR_ACCEL_IMPLAUSE_PERCENT};
}

AccelPedalParams_s gen_positive_and_negative_slope_params()
{
    AccelPedalParams_s params;
    params.apps_1_min_pedal_travel_counts = 90;
    params.apps_1_max_pedal_travel_counts = 4000;
    params.apps_2_min_pedal_travel_counts = 4000;
    params.apps_2_max_pedal_travel_counts = 90;
    params.activation_threshold_percentage = 0.25;
    params.deadzone_margin = .03;
    params.implausibility_margin = 0.1;
    return params;
}

BrakePedalParams_s gen_brake_params()
{
    BrakePedalParams_s params;
    params.min_brake = BRAKE_REST;
    params.max_brake = BRAKE_FULL;
    params.activation_threshold_percentage = 0.25;
    params.deadzone_margin = .03;
    params.mechanical_activation_percentage = 0.4;
    params.brake_high_plausibility_percentage = 0.05;
    return params;
}

void debug_print_pedals(PedalsSystemData_s data)
{
    std::cout << "is_accel_pedal_implausible " << data.is_accel_pedal_implausible << std::endl;
    std::cout << "brake_is_implausible " << data.brake_is_implausible << std::endl;
    std::cout << "is_brake_pressed " << data.is_brake_pressed << std::endl;
    std::cout << "is_accel_pressed " << data.is_accel_pressed << std::endl;
    std::cout << "is_mech_brake_active " << data.is_mech_brake_active << std::endl;
    std::cout << "brake_and_accel_pressed_implausibility_high " << data.brake_and_accel_pressed_implausibility_high << std::endl;
    std::cout << "implausibility_has_exceeded_max_duration " << data.implausibility_has_exceeded_max_duration << std::endl;
    std::cout << "accel_percent " << data.accel_percent << std::endl;
    std::cout << "brake_percent " << data.brake_percent << std::endl;
    std::cout << "regen_percent " << data.regen_percent << std::endl;
}

// returns true if implausibility has exceeded max duration
bool get_result_of_implausibility_duration_test(PedalsSystem& pedals, const PedalSensorData_s& sensor_data)
{
    pedals.evaluatePedals(sensor_data, 1000);
    pedals.evaluatePedals(sensor_data, 1110);
    return pedals.getPedalsSystemData().implausibility_has_exceeded_max_duration;
}

// resets implausibility time and returns true always
bool reset_pedals_system_implaus_time(PedalsSystem& pedals)
{
    // Populating the test data with plausible values for the pedals
    PedalSensorData_s test_pedal_data = {94, 3996, BRAKE_REST, false};

    pedals.evaluatePedals(test_pedal_data, 1000);
    pedals.evaluatePedals(test_pedal_data, 1110);

    // Always returns true because the plausible values were used
    return (!pedals.getPedalsSystemData().implausibility_has_exceeded_max_duration);
}

TEST(PedalsSystemTesting, test_good_pedals)
{
    AccelPedalParams_s accel_params;
    accel_params.apps_1_min_pedal_travel_counts = 2000;
    accel_params.apps_1_max_pedal_travel_counts = 3900; // inside the 90/4000 electrical fault window
    accel_params.apps_2_min_pedal_travel_counts = 3900;
    accel_params.apps_2_max_pedal_travel_counts = 2000;
    accel_params.activation_threshold_percentage = 0.05;
    accel_params.deadzone_margin = .03;
    accel_params.implausibility_margin = 0.1;

    BrakePedalParams_s brake_params;
    brake_params.min_brake = 2000;
    brake_params.max_brake = 3900;
    brake_params.activation_threshold_percentage = 0.05;
    brake_params.deadzone_margin = .03;
    brake_params.mechanical_activation_percentage = 0.4;
    brake_params.brake_high_plausibility_percentage = 0.05;
    PedalsSystem pedals(gen_pedals_system_params(accel_params, brake_params));

    PedalSensorData_s sense_data = {accel_params.apps_1_min_pedal_travel_counts, accel_params.apps_2_min_pedal_travel_counts, brake_params.min_brake, false};
    pedals.evaluatePedals(sense_data, 1000);
    debug_print_pedals(pedals.getPedalsSystemData());

    EXPECT_NEAR(pedals.getPedalsSystemData().accel_percent, 0.0, 0.001);
    sense_data = {3000, 3000, brake_params.min_brake, false};
    pedals.evaluatePedals(sense_data, 1010);
    debug_print_pedals(pedals.getPedalsSystemData());

    EXPECT_NEAR(pedals.getPedalsSystemData().accel_percent, 0.5, 0.001);
}


// T.4.3.4, T.4.2.7, T.4.2.10 FSAE rules 2025 v1
TEST(PedalsSystemTesting, test_accel_and_brake_limits_plausibility)
{
    PedalsSystem pedals(gen_pedals_system_params(gen_positive_and_negative_slope_params(), gen_brake_params()));

    // Create test pedal data
    PedalSensorData_s test_pedal_good_val = {2045, 2045, BRAKE_REST, false}; // All values in a good range

    // Create a vector of test cases for acceleration sensor implausibility
    std::vector<PedalSensorData_s> accel_test_cases = {
        {0, 5000, BRAKE_REST, false},
        {5000, 0, BRAKE_REST, false}};

    // Brake load cell implausibility: below/above its electrical range, and brake high asserted with the load cell at rest
    std::vector<PedalSensorData_s> brake_test_cases = {
        {94, 3996, 0, false},
        {94, 3996, 5000, false},
        {94, 3996, BRAKE_REST, true}};

    // T.4.2.4 and T.4.2.10 (accel out of ranges min/max) testing
    for (const auto& test : accel_test_cases)
    {
        bool t_4_2_7 = get_result_of_implausibility_duration_test(pedals, test);
        EXPECT_TRUE(t_4_2_7); // Expecting implausibility duration to be exceed for all because all values are out of range and beyond 100 ms duration
        EXPECT_TRUE(reset_pedals_system_implaus_time(pedals));
    }

    // Ensure that all good is still good
    bool t_4_2_7 = get_result_of_implausibility_duration_test(pedals, test_pedal_good_val);
    EXPECT_FALSE(t_4_2_7);
    EXPECT_TRUE(reset_pedals_system_implaus_time(pedals));

    // T.4.3.4 brake testing
    for (const auto& test : brake_test_cases)
    {
        bool t_4_3_4 = get_result_of_implausibility_duration_test(pedals, test);
        EXPECT_TRUE(t_4_3_4);
        EXPECT_TRUE(reset_pedals_system_implaus_time(pedals));
    }

    // Ensure that all good is still good
    bool t_4_3_4 = get_result_of_implausibility_duration_test(pedals, test_pedal_good_val);
    EXPECT_FALSE(t_4_3_4);
    EXPECT_TRUE(reset_pedals_system_implaus_time(pedals));
}

// T.4.2.4 FSAE rules 2025 v1 (accel vals not within 10 percent of each other)
TEST(PedalsSystemTesting, test_accel_percentages_implausibility)
{
    PedalsSystem pedals(gen_pedals_system_params(gen_positive_and_negative_slope_params(), gen_brake_params()));

    PedalSensorData_s test_pedal_half_pressed_one = {2045, 94, BRAKE_REST, false};
    PedalSensorData_s test_pedal_half_pressed_two = {94, 2045, BRAKE_REST, false};
    PedalSensorData_s test_pedal_not_pressed = {94, 3996, BRAKE_REST, false};
    PedalSensorData_s test_pedal_half_pressed = {2045, 2045, BRAKE_REST, false};

    std::vector<std::tuple<PedalSensorData_s, bool>> test_cases = {
        {test_pedal_half_pressed_one, true},
        {test_pedal_half_pressed_two, true},
        {test_pedal_not_pressed, false},
        {test_pedal_half_pressed, false},
    };

    for (const auto& test_case : test_cases)
    {
        const auto& sensor_data = std::get<0>(test_case);
        bool expected_result = std::get<1>(test_case);

        bool res = get_result_of_implausibility_duration_test(pedals, sensor_data);
        EXPECT_EQ(res, expected_result);
        EXPECT_TRUE(reset_pedals_system_implaus_time(pedals));
    }
}

// EV.4.7.1 and EV 4.7.2 FSAE rules 2025 v1
TEST(PedalsSystemTesting, test_accel_and_brake_pressed_at_same_time_and_activation)
{
    PedalsSystem pedals(gen_pedals_system_params(gen_positive_and_negative_slope_params(), gen_brake_params()));

    // testing with example half pressed values
    PedalSensorData_s test_pedal_val_half_pressed = {2045, 2045, BRAKE_HALF, false};

    pedals.evaluatePedals(test_pedal_val_half_pressed, 1000);
    EXPECT_TRUE(pedals.getPedalsSystemData().is_accel_pressed);
    EXPECT_TRUE(pedals.getPedalsSystemData().is_brake_pressed);
    EXPECT_TRUE(pedals.getPedalsSystemData().brake_and_accel_pressed_implausibility_high);

    // remove pressing both pedals
    PedalSensorData_s test_pedal_val_unpressed = {94, 3996, BRAKE_REST, false};
    pedals.evaluatePedals(test_pedal_val_unpressed, 1100);
    EXPECT_FALSE(pedals.getPedalsSystemData().is_accel_pressed);
    EXPECT_FALSE(pedals.getPedalsSystemData().is_brake_pressed);
    EXPECT_FALSE(pedals.getPedalsSystemData().brake_and_accel_pressed_implausibility_high);
}

// T.4.2.5 FSAE rules 2025 v1
TEST(PedalsSystemTesting, test_implausibility_duration)
{
    PedalsSystem pedals(gen_pedals_system_params(gen_positive_and_negative_slope_params(), gen_brake_params()));

    PedalSensorData_s test_pedal_data = {2045, 2045, BRAKE_HALF, false};

    // Testing accel and brake pressed together
    pedals.evaluatePedals(test_pedal_data, 1000);
    EXPECT_TRUE(pedals.getPedalsSystemData().brake_and_accel_pressed_implausibility_high);
    EXPECT_TRUE(pedals.getPedalsSystemData().is_brake_pressed);
    EXPECT_TRUE(pedals.getPedalsSystemData().is_accel_pressed);
    EXPECT_FALSE(pedals.getPedalsSystemData().implausibility_has_exceeded_max_duration);

    pedals.evaluatePedals(test_pedal_data, 1110);
    EXPECT_TRUE(pedals.getPedalsSystemData().implausibility_has_exceeded_max_duration);
}

// EV.4.7.2 a FSAE rules 2025 v1
TEST(PedalsSystemTesting, implausibility_latching_until_accel_released)
{
    PedalsSystem pedals(gen_pedals_system_params(gen_positive_and_negative_slope_params(), gen_brake_params()));

    // create test data with both pedals pressed
    PedalSensorData_s test_pedal_data = {2045, 2045, BRAKE_HALF, false};

    // create an implausibility in the acceleration pedal
    EXPECT_TRUE(get_result_of_implausibility_duration_test(pedals, test_pedal_data));

    // make acceleration pedal go out of range
    test_pedal_data.accel_1 = 5000;
    test_pedal_data.accel_2 = 0;
    EXPECT_TRUE(get_result_of_implausibility_duration_test(pedals, test_pedal_data));

    // Release both pedals and ensure implausibility sets to false
    test_pedal_data = {94, 3996, BRAKE_REST, false};
    EXPECT_FALSE(get_result_of_implausibility_duration_test(pedals, test_pedal_data));
}

TEST(PedalsSystemTesting, implausibility_latching_and_accel_is_zero)
{
    PedalsSystem pedals(gen_pedals_system_params(gen_positive_and_negative_slope_params(), gen_brake_params()));

    // create an implausibility by pressing both pedals
    PedalSensorData_s test_pedal_data = {2045, 2045, BRAKE_HALF, false};
    EXPECT_TRUE(get_result_of_implausibility_duration_test(pedals, test_pedal_data));

    // release the brake but keep accel near full: the implausibility is latched, so accel stays 0
    PedalSensorData_s accel_full_brake_released = {3950, 140, BRAKE_REST, false};
    pedals.evaluatePedals(accel_full_brake_released, 1200);
    debug_print_pedals(pedals.getPedalsSystemData());
    EXPECT_EQ(pedals.getPedalsSystemData().accel_percent, 0);

    // release accel: this resets the latch
    PedalSensorData_s released = {94, 3996, BRAKE_REST, false};
    pedals.evaluatePedals(released, 1210);
    EXPECT_EQ(pedals.getPedalsSystemData().accel_percent, 0);

    // accel works again
    pedals.evaluatePedals(accel_full_brake_released, 1220);
    debug_print_pedals(pedals.getPedalsSystemData());
    EXPECT_EQ(pedals.getPedalsSystemData().accel_percent, 1);
}

// testing accel and brake pedal percentage accuracies with deadzone
TEST(PedalsSystemTesting, deadzone_removal_calc)
{
    PedalsSystem pedals(gen_pedals_system_params(gen_positive_and_negative_slope_params(), gen_brake_params()));

    // Test accel pedal with good values (0%, 50%, 100%)
    PedalSensorData_s test_pedal_data = {94, 3996, BRAKE_REST, false};
    pedals.evaluatePedals(test_pedal_data, 1000);
    EXPECT_NEAR(pedals.getPedalsSystemData().accel_percent, 0.0, 0.001);

    test_pedal_data = {2045, 2045, BRAKE_REST, false};
    pedals.evaluatePedals(test_pedal_data, 1100);
    EXPECT_NEAR(pedals.getPedalsSystemData().accel_percent, 0.5, 0.001);

    test_pedal_data = {3996, 94, BRAKE_REST, false};
    pedals.evaluatePedals(test_pedal_data, 1200);
    EXPECT_NEAR(pedals.getPedalsSystemData().accel_percent, 1, .001);

    // Testing brake pedal with good values (0%, 50%, 100%)
    PedalSensorData_s test_brake_pedal_data = {94, 3996, BRAKE_REST, false};
    pedals.evaluatePedals(test_brake_pedal_data, 1000);
    EXPECT_NEAR(pedals.getPedalsSystemData().brake_percent, 0.0, 0.001);

    test_brake_pedal_data = {94, 3996, BRAKE_HALF, false};
    pedals.evaluatePedals(test_brake_pedal_data, 1100);
    EXPECT_NEAR(pedals.getPedalsSystemData().brake_percent, 0.5, .001);

    test_brake_pedal_data = {94, 3996, BRAKE_FULL, false};
    pedals.evaluatePedals(test_brake_pedal_data, 1200);
    EXPECT_NEAR(pedals.getPedalsSystemData().brake_percent, 1, .001);
}

// testing mechanical brake and brake activation
TEST(PedalsSystemTesting, brake_value_testing)
{
    auto brake_params = gen_brake_params();
    brake_params.deadzone_margin = 0;
    PedalsSystem pedals(gen_pedals_system_params(gen_positive_and_negative_slope_params(), brake_params));

    PedalSensorData_s test_pedal_data = {94, 3996, 1100, false}; // 20%
    pedals.evaluatePedals(test_pedal_data, 1000);
    EXPECT_NEAR(pedals.getPedalsSystemData().brake_percent, 0.2, 0.001);
    EXPECT_FALSE(pedals.getPedalsSystemData().is_brake_pressed);
    EXPECT_FALSE(pedals.getPedalsSystemData().is_mech_brake_active);

    test_pedal_data = {94, 3996, BRAKE_HALF, false};
    pedals.evaluatePedals(test_pedal_data, 1100);
    EXPECT_NEAR(pedals.getPedalsSystemData().brake_percent, 0.5, 0.001);
    EXPECT_TRUE(pedals.getPedalsSystemData().is_brake_pressed);
    EXPECT_TRUE(pedals.getPedalsSystemData().is_mech_brake_active);
}

// checking to see that accel pedal can never be negative
TEST(PedalsSystemTesting, check_accel_never_negative)
{
    PedalSensorData_s test_pedal_data = {0, 0, BRAKE_REST, false}; // both APPS below MIN_VALID_SENSOR_COUNTS (open circuit)
    PedalsSystem pedals(gen_pedals_system_params(gen_positive_and_negative_slope_params(), gen_brake_params()));

    pedals.evaluatePedals(test_pedal_data, 1000);
    EXPECT_TRUE(pedals.getPedalsSystemData().is_accel_pedal_implausible);
    EXPECT_EQ(pedals.getPedalsSystemData().accel_percent, 0.0);
}

// testing that accel pedal marks as pressed
TEST(PedalsSystemTesting, check_accel_pressed)
{
    auto params = gen_positive_and_negative_slope_params();
    params.deadzone_margin = .0;
    const auto brake_params = gen_brake_params();

    std::vector<std::tuple<PedalSensorData_s, bool>> test_cases = {
        {{2045, 2045, BRAKE_REST, false}, true},
        {{2145, 1945, BRAKE_REST, false}, true},
        {{static_cast<uint16_t>(params.apps_1_min_pedal_travel_counts + 2), static_cast<uint16_t>(params.apps_2_min_pedal_travel_counts - 4), BRAKE_REST, false}, false},
        {{94, 3996, BRAKE_REST, false}, false},
        {{194, 3896, BRAKE_REST, false}, false},
        {{294, 3796, BRAKE_REST, false}, false},
        {{1094, 2996, BRAKE_REST, false}, true},
        {{1194, 2896, BRAKE_REST, false}, true},
    };

    for (const auto& test_case : test_cases)
    {
        PedalsSystem pedals(gen_pedals_system_params(params, brake_params));
        pedals.evaluatePedals(std::get<0>(test_case), 1000);
        EXPECT_EQ(pedals.getPedalsSystemData().is_accel_pressed, std::get<1>(test_case));
    }

    PedalsSystem pedals(gen_pedals_system_params(params, brake_params));
    pedals.evaluatePedals({872, 3218, BRAKE_REST, false}, 1000);
    EXPECT_FALSE(pedals.getPedalsSystemData().is_accel_pressed);
    EXPECT_NEAR(pedals.getPedalsSystemData().accel_percent, 0.2, 0.001);
}

TEST(PedalsSystemTesting, check_brake_pressed)
{
    auto brake_params = gen_brake_params();
    brake_params.deadzone_margin = .0;

    PedalsSystem pedals(gen_pedals_system_params(gen_positive_and_negative_slope_params(), brake_params));
    pedals.evaluatePedals({94, 3996, BRAKE_HALF, false}, 1000);
    EXPECT_TRUE(pedals.getPedalsSystemData().is_brake_pressed);

    PedalsSystem pedals2(gen_pedals_system_params(gen_positive_and_negative_slope_params(), brake_params));
    pedals2.evaluatePedals({94, 3996, 1100, false}, 1000); // 20%, below the 25% activation
    EXPECT_FALSE(pedals2.getPedalsSystemData().is_brake_pressed);
    EXPECT_NEAR(pedals2.getPedalsSystemData().brake_percent, 0.2, 0.001);
}

// testing that accel percent and accel implaus is marked when pedals are out of range
TEST(PedalsSystemTesting, check_accel_oor)
{
    PedalSensorData_s test_pedal_oor_hi_val_accel = {5000, 0, BRAKE_REST, false};
    PedalSensorData_s test_pedal_oor_lo_val_accel = {0, 5000, BRAKE_REST, false};

    PedalsSystem pedals(gen_pedals_system_params(gen_positive_and_negative_slope_params(), gen_brake_params()));

    pedals.evaluatePedals(test_pedal_oor_hi_val_accel, 1000);
    EXPECT_NEAR(pedals.getPedalsSystemData().accel_percent, 0.0, 0.001);
    EXPECT_TRUE(pedals.getPedalsSystemData().is_accel_pedal_implausible);
    pedals.evaluatePedals(test_pedal_oor_lo_val_accel, 1000);
    EXPECT_NEAR(pedals.getPedalsSystemData().accel_percent, 0.0, 0.001);
    EXPECT_TRUE(pedals.getPedalsSystemData().is_accel_pedal_implausible);
}

// T.4.2.4 FSAE rules 2025 v1 (accel vals not within 10 percent of each other) and no time has passed
TEST(PedalsSystemTesting, test_accel_percentages_implausibility_immediate_zero)
{
    PedalsSystem pedals(gen_pedals_system_params(gen_positive_and_negative_slope_params(), gen_brake_params()));

    PedalSensorData_s test_pedal_half_pressed_one = {2045, 94, BRAKE_REST, false};
    PedalSensorData_s test_pedal_half_pressed = {2045, 2045, BRAKE_REST, false};
    PedalSensorData_s test_pedal_not_pressed = {94, 3996, BRAKE_REST, false};

    pedals.evaluatePedals(test_pedal_half_pressed_one, 1000);

    EXPECT_TRUE(pedals.getPedalsSystemData().is_accel_pedal_implausible);
    EXPECT_NEAR(pedals.getPedalsSystemData().accel_percent, 0.0, 0.001);
    // ensure that even if we go back to being plausible we are latching the fault
    pedals.evaluatePedals(test_pedal_half_pressed, 1000);
    EXPECT_FALSE(pedals.getPedalsSystemData().is_accel_pedal_implausible);
    // this is false, but accel should still be zero
    EXPECT_FALSE(pedals.getPedalsSystemData().implausibility_has_exceeded_max_duration);
    EXPECT_NEAR(pedals.getPedalsSystemData().accel_percent, 0.0, 0.001);

    // ensure that even as time passes the implaus stays
    pedals.evaluatePedals(test_pedal_half_pressed_one, 2000);
    EXPECT_TRUE(pedals.getPedalsSystemData().is_accel_pedal_implausible);
    EXPECT_NEAR(pedals.getPedalsSystemData().accel_percent, 0.0, 0.001);

    pedals.evaluatePedals(test_pedal_not_pressed, 3000);

    EXPECT_FALSE(pedals.getPedalsSystemData().is_accel_pedal_implausible);
    EXPECT_FALSE(pedals.getPedalsSystemData().implausibility_has_exceeded_max_duration);
}

/* -------------------- Brake load cell -------------------- */

// Brake high asserted while the load cell reads (almost) nothing: the load cell has likely failed low or is unplugged
TEST(PedalsSystemTesting, brake_high_with_load_cell_at_rest_is_implausible)
{
    PedalsSystem pedals(gen_pedals_system_params(gen_positive_and_negative_slope_params(), gen_brake_params()));

    pedals.evaluatePedals({94, 3996, BRAKE_REST, true}, 1000);
    EXPECT_TRUE(pedals.getPedalsSystemData().brake_is_implausible);

    // holding accel while the mismatch lasts past 100 ms cuts accel
    PedalSensorData_s accel_with_mismatch = {2045, 2045, BRAKE_REST, true};
    EXPECT_TRUE(get_result_of_implausibility_duration_test(pedals, accel_with_mismatch));
    EXPECT_EQ(pedals.getPedalsSystemData().accel_percent, 0);
}

TEST(PedalsSystemTesting, brake_high_agreeing_with_load_cell_is_plausible)
{
    PedalsSystem pedals(gen_pedals_system_params(gen_positive_and_negative_slope_params(), gen_brake_params()));

    // hard braking, BSPD agrees
    pedals.evaluatePedals({94, 3996, BRAKE_HALF, true}, 1000);
    EXPECT_FALSE(pedals.getPedalsSystemData().brake_is_implausible);

    // moderate braking below the BSPD threshold is normal
    pedals.evaluatePedals({94, 3996, BRAKE_HALF, false}, 1010);
    EXPECT_FALSE(pedals.getPedalsSystemData().brake_is_implausible);
}

// A load cell reading below its rest value (drift) must not count as braking
TEST(PedalsSystemTesting, brake_below_rest_is_not_braking)
{
    PedalsSystem pedals(gen_pedals_system_params(gen_positive_and_negative_slope_params(), gen_brake_params()));

    pedals.evaluatePedals({94, 3996, BRAKE_REST - 200, false}, 1000);
    EXPECT_NEAR(pedals.getPedalsSystemData().brake_percent, 0.0, 0.001);
    EXPECT_FALSE(pedals.getPedalsSystemData().is_brake_pressed);
    EXPECT_FALSE(pedals.getPedalsSystemData().brake_is_implausible);
}

TEST(PedalsSystemTesting, brake_negative_slope_load_cell)
{
    auto brake_params = gen_brake_params();
    brake_params.min_brake = BRAKE_FULL; // rest reads high
    brake_params.max_brake = BRAKE_REST; // full braking reads low
    brake_params.deadzone_margin = 0;
    PedalsSystem pedals(gen_pedals_system_params(gen_positive_and_negative_slope_params(), brake_params));

    pedals.evaluatePedals({94, 3996, BRAKE_FULL, false}, 1000);
    EXPECT_NEAR(pedals.getPedalsSystemData().brake_percent, 0.0, 0.001);

    pedals.evaluatePedals({94, 3996, BRAKE_HALF, false}, 1010);
    EXPECT_NEAR(pedals.getPedalsSystemData().brake_percent, 0.5, 0.001);

    pedals.evaluatePedals({94, 3996, BRAKE_FULL + 200, false}, 1020); // above rest for a negative slope cell
    EXPECT_NEAR(pedals.getPedalsSystemData().brake_percent, 0.0, 0.001);
}

// Load cell outside its electrical range: implausible, and brake percent is forced to 0
TEST(PedalsSystemTesting, brake_oor_zeroes_brake_percent)
{
    PedalsSystem pedals(gen_pedals_system_params(gen_positive_and_negative_slope_params(), gen_brake_params()));

    pedals.evaluatePedals({94, 3996, 4050, false}, 1000);
    EXPECT_TRUE(pedals.getPedalsSystemData().brake_is_implausible);
    EXPECT_NEAR(pedals.getPedalsSystemData().brake_percent, 0.0, 0.001);

    pedals.evaluatePedals({94, 3996, 50, false}, 1010);
    EXPECT_TRUE(pedals.getPedalsSystemData().brake_is_implausible);
    EXPECT_NEAR(pedals.getPedalsSystemData().brake_percent, 0.0, 0.001);
}

TEST(PedalsSystemTesting, recalibrate_min_max)
{
    PedalsSystem pedals(gen_pedals_system_params(gen_positive_and_negative_slope_params(), gen_brake_params()));

    // sweep both pedals through their travel
    pedals.updateObservedPedalLimits({100, 3950, 480, false});
    pedals.updateObservedPedalLimits({3900, 150, 3400, false});

    // recalibrate with both pedals released
    EXPECT_TRUE(pedals.recalibrateMinMax({100, 3950, 480, false}));

    EXPECT_EQ(pedals.getAccelParams().apps_1_min_pedal_travel_counts, 100u);
    EXPECT_EQ(pedals.getAccelParams().apps_1_max_pedal_travel_counts, 3900u);
    EXPECT_EQ(pedals.getAccelParams().apps_2_min_pedal_travel_counts, 3950u); // negative slope
    EXPECT_EQ(pedals.getAccelParams().apps_2_max_pedal_travel_counts, 150u);
    EXPECT_EQ(pedals.getBrakeParams().min_brake, 480u);
    EXPECT_EQ(pedals.getBrakeParams().max_brake, 3400u);
}

// recalibrating without pressing the pedals through their travel must keep the old calibration
TEST(PedalsSystemTesting, recalibrate_min_max_rejects_small_span)
{
    auto accel_params = gen_positive_and_negative_slope_params();
    auto brake_params = gen_brake_params();
    PedalsSystem pedals(gen_pedals_system_params(accel_params, brake_params));

    // pedals only wiggled around rest
    pedals.updateObservedPedalLimits({100, 3950, 480, false});
    pedals.updateObservedPedalLimits({110, 3940, 490, false});

    EXPECT_FALSE(pedals.recalibrateMinMax({100, 3950, 480, false}));
    EXPECT_EQ(pedals.getAccelParams().apps_1_min_pedal_travel_counts, accel_params.apps_1_min_pedal_travel_counts);
    EXPECT_EQ(pedals.getAccelParams().apps_1_max_pedal_travel_counts, accel_params.apps_1_max_pedal_travel_counts);
    EXPECT_EQ(pedals.getAccelParams().apps_2_min_pedal_travel_counts, accel_params.apps_2_min_pedal_travel_counts);
    EXPECT_EQ(pedals.getAccelParams().apps_2_max_pedal_travel_counts, accel_params.apps_2_max_pedal_travel_counts);
    EXPECT_EQ(pedals.getBrakeParams().min_brake, brake_params.min_brake);
    EXPECT_EQ(pedals.getBrakeParams().max_brake, brake_params.max_brake);
}
