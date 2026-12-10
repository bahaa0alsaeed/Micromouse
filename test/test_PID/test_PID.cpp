/**
 * @file test_PID.cpp
 * @brief Native Unity tests for the hardware-independent PID controller.
 *
 * The tests use only the public PID API. Expected numeric values are derived
 * independently from the documented formulas, and failed operations are
 * checked for both their error code and their transactional state guarantee.
 */

#include <unity.h>

#include "PID.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace
{

// ============================================================
// Shared constants and configuration helpers
// ============================================================

const float FLOAT_MAX = std::numeric_limits<float>::max();
const float NAN_VALUE = std::numeric_limits<float>::quiet_NaN();
const float INF_VALUE = std::numeric_limits<float>::infinity();

/// A baseline configuration that is valid for every supported gain value.
PIDConfig validConfig()
{
    PIDConfig config;
    config.kp = 0.0f;
    config.ki = 0.0f;
    config.kd = 0.0f;
    config.N = 0.0f;
    config.outputMin = -100.0f;
    config.outputMax = 100.0f;
    config.integralMin = -100.0f;
    config.integralMax = 100.0f;
    return config;
}

PIDConfig pOnly(float kp)
{
    PIDConfig config = validConfig();
    config.kp = kp;
    return config;
}

PIDConfig iOnly(float ki)
{
    PIDConfig config = validConfig();
    config.ki = ki;
    return config;
}

PIDConfig dOnly(float kd, float N)
{
    PIDConfig config = validConfig();
    config.kd = kd;
    config.N = N;
    return config;
}

/// Wide-limit configuration for tests that must not hit output saturation.
PIDConfig pidConfig(float kp, float ki, float kd, float N)
{
    PIDConfig config = validConfig();
    config.kp = kp;
    config.ki = ki;
    config.kd = kd;
    config.N = N;
    config.outputMin = -1000.0f;
    config.outputMax = 1000.0f;
    config.integralMin = -1000.0f;
    config.integralMax = 1000.0f;
    return config;
}

// ============================================================
// Assertion helpers
// ============================================================

/// Absolute/relative floating-point comparison implemented with Unity.
void assertNear(float expected, float actual, const char* context = "numeric value")
{
    const float tolerance = std::max(1e-4f, std::fabs(expected) * 1e-5f);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(tolerance, expected, actual, context);
}

void assertError(PIDError expected, const PIDResult& result, const char* context = "PIDResult error")
{
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(expected),
                                  static_cast<int>(result.error), context);
}

void assertValid(const PIDResult& result, const char* context = "result should be valid")
{
    TEST_ASSERT_TRUE_MESSAGE(result.isValid(), context);
}

/// Asserts that a computation succeeded before comparing its output.
void assertOutput(float expected, const PIDResult& result, const char* context)
{
    assertValid(result, context);
    assertNear(expected, result.output, context);
}

void assertFinite(float value, const char* context = "value should be finite")
{
    TEST_ASSERT_TRUE_MESSAGE(std::isfinite(value), context);
}

void assertWithinOutputLimits(const PIDResult& result, float minimum, float maximum,
                              const char* context = "output should respect limits")
{
    assertValid(result, context);
    TEST_ASSERT_TRUE_MESSAGE(result.output >= minimum, context);
    TEST_ASSERT_TRUE_MESSAGE(result.output <= maximum, context);
}

void assertBeginAccepts(const PIDConfig& config, const char* context = "config should be accepted")
{
    PID pid(config);
    TEST_ASSERT_TRUE_MESSAGE(pid.begin(), context);
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::None),
                                  static_cast<int>(pid.getLastError()), context);
}

void assertBeginRejects(const PIDConfig& config, PIDError expected,
                        const char* context = "config should be rejected")
{
    PID pid(config);
    TEST_ASSERT_FALSE_MESSAGE(pid.begin(), context);
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(expected),
                                  static_cast<int>(pid.getLastError()), context);
}

/**
 * Drives a valid P-only controller, records a known output, submits one
 * invalid input, and verifies rejection, output preservation, error reporting,
 * and recovery on the next valid call.
 */
void assertInvalidInputRejected(float setpoint, float measurement, float dt,
                                float feedforward, PIDError expected,
                                const char* context)
{
    PIDConfig config = pOnly(1.0f);
    PID pid(config);

    TEST_ASSERT_TRUE_MESSAGE(pid.begin(), context);

    const PIDResult initial = pid.compute(5.0f, 0.0f, 0.1f);
    assertValid(initial, context);
    assertOutput(5.0f, initial, context);

    const PIDResult rejected = pid.compute(setpoint, measurement, dt, feedforward);
    TEST_ASSERT_FALSE_MESSAGE(rejected.isValid(), context);
    assertError(expected, rejected, context);
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(expected),
                                  static_cast<int>(pid.getLastError()), context);
    assertNear(5.0f, rejected.output, context);

    const PIDResult recovered = pid.compute(5.0f, 0.0f, 0.1f);
    assertValid(recovered, context);
    assertOutput(5.0f, recovered, context);
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::None),
                                  static_cast<int>(pid.getLastError()), context);
}

// ============================================================
// Shared operation sequences
// ============================================================

struct Step
{
    float setpoint;
    float measurement;
    float dt;
    float feedforward;
};

PIDResult runStep(PID& pid, const Step& step)
{
    return pid.compute(step.setpoint, step.measurement, step.dt, step.feedforward);
}

const Step TRANSACTION_INITIAL[] = {
    {1.0f, 0.2f, 0.10f, 0.0f},
    {2.0f, 0.7f, 0.10f, 0.3f},
    {1.5f, 1.1f, 0.20f, -0.2f},
};

const Step TRANSACTION_FOLLOW_UP[] = {
    {2.5f, 1.3f, 0.10f, 0.1f},
    {2.0f, 1.8f, 0.15f, 0.0f},
    {1.0f, 1.9f, 0.05f, 0.4f},
};

const int TRANSACTION_STEP_COUNT =
    static_cast<int>(sizeof(TRANSACTION_INITIAL) / sizeof(TRANSACTION_INITIAL[0]));
const int TRANSACTION_FOLLOW_UP_COUNT =
    static_cast<int>(sizeof(TRANSACTION_FOLLOW_UP) / sizeof(TRANSACTION_FOLLOW_UP[0]));

using InvalidOperation = PIDResult (*)(PID&);

PIDResult rejectInvalidSampleTime(PID& pid)
{
    return pid.compute(2.0f, 1.0f, 0.0f, 0.0f);
}

PIDResult rejectInvalidSetpoint(PID& pid)
{
    return pid.compute(NAN_VALUE, 1.0f, 0.1f, 0.0f);
}

PIDResult rejectInvalidMeasurement(PID& pid)
{
    return pid.compute(2.0f, NAN_VALUE, 0.1f, 0.0f);
}

PIDResult rejectInvalidFeedforward(PID& pid)
{
    return pid.compute(2.0f, 1.0f, 0.1f, NAN_VALUE);
}

PIDResult rejectNumericalError(PID& pid)
{
    return pid.compute(FLOAT_MAX, -FLOAT_MAX, 0.1f, 0.0f);
}

void assertControllersAgree(PID& first, PID& second, const Step* steps, int count,
                            const char* context)
{
    for (int i = 0; i < count; ++i)
    {
        const PIDResult firstResult = runStep(first, steps[i]);
        const PIDResult secondResult = runStep(second, steps[i]);

        assertValid(firstResult, context);
        assertValid(secondResult, context);
        assertOutput(firstResult.output, secondResult, context);
    }
}

/**
 * Runs an identical successful sequence on two controllers, injects one
 * rejected compute call into the second controller, and then verifies that
 * both controllers still produce identical outputs.
 */
void assertTransactionalPreservation(InvalidOperation operation, PIDError expected,
                                     const char* context)
{
    PIDConfig config = pidConfig(1.5f, 0.5f, 0.25f, 2.0f);
    PID reference(config);
    PID tested(config);

    TEST_ASSERT_TRUE_MESSAGE(reference.begin(), context);
    TEST_ASSERT_TRUE_MESSAGE(tested.begin(), context);

    float lastOutput = 0.0f;

    for (int i = 0; i < TRANSACTION_STEP_COUNT; ++i)
    {
        const PIDResult referenceResult = runStep(reference, TRANSACTION_INITIAL[i]);
        const PIDResult testedResult = runStep(tested, TRANSACTION_INITIAL[i]);

        assertValid(referenceResult, context);
        assertValid(testedResult, context);
        assertOutput(referenceResult.output, testedResult, context);
        lastOutput = testedResult.output;
    }

    const PIDResult rejected = operation(tested);
    TEST_ASSERT_FALSE_MESSAGE(rejected.isValid(), context);
    assertError(expected, rejected, context);
    assertNear(lastOutput, rejected.output, context);
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(expected),
                                  static_cast<int>(tested.getLastError()), context);
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::None),
                                  static_cast<int>(reference.getLastError()), context);

    assertControllersAgree(reference, tested, TRANSACTION_FOLLOW_UP,
                           TRANSACTION_FOLLOW_UP_COUNT, context);

    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::None),
                                  static_cast<int>(tested.getLastError()), context);
}

/**
 * Verifies a rejected changeParameters() call keeps both the old configuration
 * and the old dynamic state by comparing against an untouched controller.
 */
void assertFailedChangePreservesState(const PIDConfig& invalidConfig,
                                      PIDError expected, const char* context)
{
    PIDConfig config = pidConfig(1.5f, 0.5f, 0.25f, 2.0f);
    PID reference(config);
    PID tested(config);

    TEST_ASSERT_TRUE_MESSAGE(reference.begin(), context);
    TEST_ASSERT_TRUE_MESSAGE(tested.begin(), context);

    assertControllersAgree(reference, tested, TRANSACTION_INITIAL,
                           TRANSACTION_STEP_COUNT, context);

    TEST_ASSERT_FALSE_MESSAGE(tested.changeParameters(invalidConfig), context);
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(expected),
                                  static_cast<int>(tested.getLastError()), context);

    assertControllersAgree(reference, tested, TRANSACTION_FOLLOW_UP,
                           TRANSACTION_FOLLOW_UP_COUNT, context);

    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::None),
                                  static_cast<int>(tested.getLastError()), context);
}

// ============================================================
// 1. Configuration validation
// ============================================================

void test_begin_accepts_zero_gains()
{
    assertBeginAccepts(validConfig(), "zero gains are finite");
}

void test_begin_accepts_positive_and_negative_gains()
{
    struct GainCase
    {
        const char* name;
        float kp;
        float ki;
        float kd;
    };

    const GainCase cases[] = {
        {"all positive", 3.0f, 2.0f, 1.0f},
        {"all negative", -3.0f, -2.0f, -1.0f},
        {"mixed signs", 2.0f, -1.0f, 0.5f},
        {"zero", 0.0f, 0.0f, 0.0f},
        {"large finite", 1.0e20f, -1.0e20f, 1.0e15f},
    };

    for (const GainCase& item : cases)
    {
        PIDConfig config = validConfig();
        config.kp = item.kp;
        config.ki = item.ki;
        config.kd = item.kd;
        assertBeginAccepts(config, item.name);
    }
}

void test_begin_rejects_nan_gains()
{
    PIDConfig config = validConfig();
    config.kp = NAN_VALUE;
    assertBeginRejects(config, PIDError::InvalidGains, "kp is NaN");

    config = validConfig();
    config.ki = NAN_VALUE;
    assertBeginRejects(config, PIDError::InvalidGains, "ki is NaN");

    config = validConfig();
    config.kd = NAN_VALUE;
    assertBeginRejects(config, PIDError::InvalidGains, "kd is NaN");
}

void test_begin_rejects_positive_infinite_gains()
{
    PIDConfig config = validConfig();
    config.kp = INF_VALUE;
    assertBeginRejects(config, PIDError::InvalidGains, "kp is +infinity");

    config = validConfig();
    config.ki = INF_VALUE;
    assertBeginRejects(config, PIDError::InvalidGains, "ki is +infinity");

    config = validConfig();
    config.kd = INF_VALUE;
    assertBeginRejects(config, PIDError::InvalidGains, "kd is +infinity");
}

void test_begin_rejects_negative_infinite_gains()
{
    PIDConfig config = validConfig();
    config.kp = -INF_VALUE;
    assertBeginRejects(config, PIDError::InvalidGains, "kp is -infinity");

    config = validConfig();
    config.ki = -INF_VALUE;
    assertBeginRejects(config, PIDError::InvalidGains, "ki is -infinity");

    config = validConfig();
    config.kd = -INF_VALUE;
    assertBeginRejects(config, PIDError::InvalidGains, "kd is -infinity");
}

void test_begin_accepts_zero_filter_parameter()
{
    PIDConfig config = validConfig();
    config.N = 0.0f;
    assertBeginAccepts(config, "N = 0 is valid");
}

void test_begin_accepts_positive_filter_parameter()
{
    PIDConfig config = validConfig();
    config.N = 25.0f;
    assertBeginAccepts(config, "positive N is valid");
}

void test_begin_rejects_negative_filter_parameter()
{
    const float values[] = {-1.0f, -0.001f, -1.0e20f};

    for (float value : values)
    {
        PIDConfig config = validConfig();
        config.N = value;
        assertBeginRejects(config, PIDError::InvalidFilterParameter, "negative N");
    }
}

void test_begin_rejects_nan_filter_parameter()
{
    PIDConfig config = validConfig();
    config.N = NAN_VALUE;
    assertBeginRejects(config, PIDError::InvalidFilterParameter, "N is NaN");
}

void test_begin_rejects_positive_infinite_filter_parameter()
{
    PIDConfig config = validConfig();
    config.N = INF_VALUE;
    assertBeginRejects(config, PIDError::InvalidFilterParameter, "N is +infinity");
}

void test_begin_rejects_negative_infinite_filter_parameter()
{
    PIDConfig config = validConfig();
    config.N = -INF_VALUE;
    assertBeginRejects(config, PIDError::InvalidFilterParameter, "N is -infinity");
}

void test_begin_accepts_valid_output_limits()
{
    struct LimitCase
    {
        const char* name;
        float minimum;
        float maximum;
    };

    const LimitCase cases[] = {
        {"symmetric", -100.0f, 100.0f},
        {"negative bias", -2.0f, 5.0f},
        {"positive bias", -5.0f, 2.0f},
        {"zero lower bound", 0.0f, 5.0f},
        {"large finite", -1.0e20f, 1.0e20f},
    };

    for (const LimitCase& item : cases)
    {
        PIDConfig config = validConfig();
        config.outputMin = item.minimum;
        config.outputMax = item.maximum;
        assertBeginAccepts(config, item.name);
    }
}

void test_begin_rejects_equal_output_limits()
{
    struct LimitCase
    {
        const char* name;
        float value;
    };

    const LimitCase cases[] = {
        {"positive", 5.0f},
        {"negative", -5.0f},
        {"zero", 0.0f},
    };

    for (const LimitCase& item : cases)
    {
        PIDConfig config = validConfig();
        config.outputMin = item.value;
        config.outputMax = item.value;
        assertBeginRejects(config, PIDError::InvalidOutputLimits, item.name);
    }
}

void test_begin_rejects_inverted_output_limits()
{
    PIDConfig config = validConfig();
    config.outputMin = 10.0f;
    config.outputMax = -10.0f;
    assertBeginRejects(config, PIDError::InvalidOutputLimits, "outputMin > outputMax");

    config = validConfig();
    config.outputMin = 0.0f;
    config.outputMax = -1.0f;
    assertBeginRejects(config, PIDError::InvalidOutputLimits, "zero above negative limit");
}

void test_begin_rejects_nan_output_limits()
{
    PIDConfig config = validConfig();
    config.outputMin = NAN_VALUE;
    assertBeginRejects(config, PIDError::InvalidOutputLimits, "outputMin is NaN");

    config = validConfig();
    config.outputMax = NAN_VALUE;
    assertBeginRejects(config, PIDError::InvalidOutputLimits, "outputMax is NaN");
}

void test_begin_rejects_infinite_output_limits()
{
    PIDConfig config = validConfig();
    config.outputMin = INF_VALUE;
    assertBeginRejects(config, PIDError::InvalidOutputLimits, "outputMin is +infinity");

    config = validConfig();
    config.outputMin = -INF_VALUE;
    assertBeginRejects(config, PIDError::InvalidOutputLimits, "outputMin is -infinity");

    config = validConfig();
    config.outputMax = INF_VALUE;
    assertBeginRejects(config, PIDError::InvalidOutputLimits, "outputMax is +infinity");

    config = validConfig();
    config.outputMax = -INF_VALUE;
    assertBeginRejects(config, PIDError::InvalidOutputLimits, "outputMax is -infinity");
}

void test_begin_accepts_valid_integral_limits()
{
    struct LimitCase
    {
        const char* name;
        float minimum;
        float maximum;
    };

    const LimitCase cases[] = {
        {"symmetric", -100.0f, 100.0f},
        {"asymmetric", -5.0f, 20.0f},
        {"zero upper bound", -5.0f, 0.0f},
        {"large finite", -1.0e20f, 1.0e20f},
    };

    for (const LimitCase& item : cases)
    {
        PIDConfig config = iOnly(1.0f);
        config.integralMin = item.minimum;
        config.integralMax = item.maximum;
        assertBeginAccepts(config, item.name);
    }
}

void test_begin_rejects_inverted_integral_limits()
{
    PIDConfig config = iOnly(1.0f);
    config.integralMin = 5.0f;
    config.integralMax = -5.0f;
    assertBeginRejects(config, PIDError::InvalidIntegralLimits, "integralMin > integralMax");

    config = iOnly(0.0f);
    config.integralMin = 1.0f;
    config.integralMax = 0.0f;
    assertBeginRejects(config, PIDError::InvalidIntegralLimits,
                       "inverted limits with ki = 0");
}

void test_begin_rejects_equal_integral_limits_with_nonzero_ki()
{
    const float values[] = {0.0f, 5.0f, -5.0f};

    for (float value : values)
    {
        PIDConfig config = iOnly(1.0f);
        config.integralMin = value;
        config.integralMax = value;
        assertBeginRejects(config, PIDError::InvalidIntegralLimits,
                           "equal limits with nonzero ki");
    }
}

void test_begin_accepts_equal_integral_limits_with_zero_ki()
{
    const float values[] = {0.0f, 5.0f, -5.0f};

    for (float value : values)
    {
        PIDConfig config = iOnly(0.0f);
        config.integralMin = value;
        config.integralMax = value;
        assertBeginAccepts(config, "equal limits with ki = 0");
    }
}

void test_begin_rejects_nan_integral_limits()
{
    PIDConfig config = validConfig();
    config.integralMin = NAN_VALUE;
    assertBeginRejects(config, PIDError::InvalidIntegralLimits, "integralMin is NaN");

    config = validConfig();
    config.integralMax = NAN_VALUE;
    assertBeginRejects(config, PIDError::InvalidIntegralLimits, "integralMax is NaN");
}

void test_begin_rejects_infinite_integral_limits()
{
    PIDConfig config = validConfig();
    config.integralMin = INF_VALUE;
    assertBeginRejects(config, PIDError::InvalidIntegralLimits, "integralMin is +infinity");

    config = validConfig();
    config.integralMin = -INF_VALUE;
    assertBeginRejects(config, PIDError::InvalidIntegralLimits, "integralMin is -infinity");

    config = validConfig();
    config.integralMax = INF_VALUE;
    assertBeginRejects(config, PIDError::InvalidIntegralLimits, "integralMax is +infinity");

    config = validConfig();
    config.integralMax = -INF_VALUE;
    assertBeginRejects(config, PIDError::InvalidIntegralLimits, "integralMax is -infinity");
}

void test_begin_rejects_default_config()
{
    PIDConfig config;
    assertBeginRejects(config, PIDError::InvalidOutputLimits,
                       "default output limits are NaN");
}

// ============================================================
// 2. Lifecycle and initialization
// ============================================================

void test_constructor_reports_not_initialized()
{
    PID pid(validConfig());
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::NotInitialized),
                                  static_cast<int>(pid.getLastError()),
                                  "new controller should be uninitialized");
}

void test_compute_before_begin_fails_without_starting()
{
    PID pid(validConfig());
    const PIDResult result = pid.compute(1.0f, 0.0f, 0.1f);

    TEST_ASSERT_FALSE_MESSAGE(result.isValid(), "compute before begin must fail");
    assertError(PIDError::NotInitialized, result, "compute before begin");
    assertNear(0.0f, result.output, "previous output is the initial zero");
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::NotInitialized),
                                  static_cast<int>(pid.getLastError()),
                                  "last error stays NotInitialized");
}

void test_begin_success_reports_no_error()
{
    PID pid(validConfig());
    TEST_ASSERT_TRUE_MESSAGE(pid.begin(), "valid config should be accepted");
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::None),
                                  static_cast<int>(pid.getLastError()),
                                  "successful begin clears the error");
}

void test_begin_failure_reports_specific_configuration_error()
{
    PIDConfig config = validConfig();
    config.outputMin = 1.0f;
    config.outputMax = 1.0f;

    PID pid(config);
    TEST_ASSERT_FALSE_MESSAGE(pid.begin(), "equal output limits are invalid");
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::InvalidOutputLimits),
                                  static_cast<int>(pid.getLastError()),
                                  "failed begin reports the configuration error");
}

void test_compute_after_failed_begin_propagates_configuration_error()
{
    PIDConfig config = validConfig();
    config.outputMin = 1.0f;
    config.outputMax = 1.0f;

    PID pid(config);
    TEST_ASSERT_FALSE_MESSAGE(pid.begin(), "equal output limits are invalid");

    const PIDResult result = pid.compute(0.0f, 0.0f, 1.0f);
    TEST_ASSERT_FALSE_MESSAGE(result.isValid(), "compute after failed begin must fail");
    assertError(PIDError::InvalidOutputLimits, result,
                "compute propagates the begin failure");
    assertNear(0.0f, result.output, "no output was ever committed");
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::InvalidOutputLimits),
                                  static_cast<int>(pid.getLastError()),
                                  "last error keeps the configuration error");
}

void test_repeated_begin_on_configured_controller_resets_integral()
{
    PID pid(iOnly(1.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(2.0f, pid.compute(2.0f, 0.0f, 1.0f), "first integral step");
    assertOutput(4.0f, pid.compute(2.0f, 0.0f, 1.0f), "second integral step");

    TEST_ASSERT_TRUE_MESSAGE(pid.begin(), "a second begin with a valid config succeeds");
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::None),
                                  static_cast<int>(pid.getLastError()),
                                  "second begin clears the error");
    assertOutput(2.0f, pid.compute(2.0f, 0.0f, 1.0f),
               "begin resets the integral accumulator");
}

void test_begin_after_computes_resets_derivative_history()
{
    PID pid(dOnly(1.0f, 2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(0.0f, pid.compute(0.0f, 0.0f, 0.5f), "first sample derivative is zero");
    assertOutput(-1.0f, pid.compute(0.0f, 1.0f, 0.5f), "filtered derivative step");

    TEST_ASSERT_TRUE_MESSAGE(pid.begin(), "begin reinitializes the controller");
    assertOutput(0.0f, pid.compute(0.0f, 1.0f, 0.5f),
               "begin clears derivative history and the first sample is zero");
    assertOutput(-1.0f, pid.compute(0.0f, 2.0f, 0.5f),
               "new derivative history starts from the reset measurement");
}

void test_reset_before_begin_keeps_not_initialized()
{
    PID pid(validConfig());
    pid.reset();

    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::NotInitialized),
                                  static_cast<int>(pid.getLastError()),
                                  "reset without configuration keeps NotInitialized");

    const PIDResult result = pid.compute(0.0f, 0.0f, 1.0f);
    TEST_ASSERT_FALSE_MESSAGE(result.isValid(), "controller is still not ready");
    assertError(PIDError::NotInitialized, result, "compute after reset before begin");
}

void test_reset_after_begin_allows_immediate_compute()
{
    PID pid(pOnly(2.0f));
    TEST_ASSERT_TRUE(pid.begin());
    pid.reset();

    const PIDResult result = pid.compute(3.0f, 1.0f, 0.01f);
    assertValid(result, "configured reset controller can compute");
    assertOutput(4.0f, result, "reset does not change the proportional gain");
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::None),
                                  static_cast<int>(pid.getLastError()),
                                  "reset clears the previous error");
}

void test_reset_after_computes_clears_integral_history()
{
    PID pid(iOnly(1.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(2.0f, pid.compute(2.0f, 0.0f, 1.0f), "first integral step");
    assertOutput(4.0f, pid.compute(2.0f, 0.0f, 1.0f), "second integral step");

    pid.reset();
    assertOutput(2.0f, pid.compute(2.0f, 0.0f, 1.0f),
               "reset clears the accumulated integral");
}

void test_reset_after_failed_compute_clears_history()
{
    PID pid(iOnly(1.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(3.0f, pid.compute(3.0f, 0.0f, 1.0f), "integral before the failure");

    const PIDResult rejected = pid.compute(NAN_VALUE, 0.0f, 1.0f);
    assertError(PIDError::InvalidSetpoint, rejected, "failed compute");
    assertNear(3.0f, rejected.output, "failed compute preserves the output");

    pid.reset();
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::None),
                                  static_cast<int>(pid.getLastError()),
                                  "reset clears the compute error");

    assertOutput(3.0f, pid.compute(3.0f, 0.0f, 1.0f),
               "reset clears the integral accumulated before the failure");
}

void test_reset_preserves_configuration()
{
    PID pid(pOnly(2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(4.0f, pid.compute(3.0f, 1.0f, 0.01f), "proportional output");
    pid.reset();
    assertOutput(4.0f, pid.compute(3.0f, 1.0f, 0.01f),
               "reset does not alter the configured gain");
}

void test_reset_after_failed_begin_preserves_configuration_error()
{
    PIDConfig config = validConfig();
    config.outputMin = 1.0f;
    config.outputMax = 1.0f;

    PID pid(config);
    TEST_ASSERT_FALSE(pid.begin());
    pid.reset();

    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::InvalidOutputLimits),
                                  static_cast<int>(pid.getLastError()),
                                  "reset does not hide the configuration error");

    const PIDResult result = pid.compute(0.0f, 0.0f, 1.0f);
    assertError(PIDError::InvalidOutputLimits, result,
                "unconfigured controller still rejects compute");
    assertNear(0.0f, result.output, "no output was committed");
}

// ============================================================
// 3. Proportional controller
// ============================================================

void test_proportional_positive_error()
{
    PID pid(pOnly(2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    const PIDResult result = pid.compute(3.0f, 1.0f, 0.01f);
    assertOutput(4.0f, result, "kp * (setpoint - measurement) = 4");
}

void test_proportional_negative_error()
{
    PID pid(pOnly(2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    const PIDResult result = pid.compute(1.0f, 3.0f, 0.01f);
    assertOutput(-4.0f, result, "kp * (setpoint - measurement) = -4");
}

void test_proportional_zero_error()
{
    PID pid(pOnly(2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    const PIDResult result = pid.compute(5.0f, 5.0f, 0.01f);
    assertOutput(0.0f, result, "zero error gives zero proportional output");
}

void test_proportional_gain_scaling()
{
    struct GainCase
    {
        const char* name;
        float kp;
        float expected;
    };

    const GainCase cases[] = {
        {"kp = 1", 1.0f, 3.0f},
        {"kp = 2", 2.0f, 6.0f},
        {"kp = 0.5", 0.5f, 1.5f},
        {"kp = -0.5", -0.5f, -1.5f},
        {"kp = -2", -2.0f, -6.0f},
    };

    for (const GainCase& item : cases)
    {
        PID pid(pOnly(item.kp));
        TEST_ASSERT_TRUE(pid.begin());
        const PIDResult result = pid.compute(4.0f, 1.0f, 0.1f);
        assertOutput(item.expected, result, item.name);
    }
}

void test_proportional_tracks_increasing_setpoints()
{
    PID pid(pOnly(2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(2.0f, pid.compute(1.0f, 0.0f, 0.1f), "setpoint 1");
    assertOutput(4.0f, pid.compute(2.0f, 0.0f, 0.1f), "setpoint 2");
    assertOutput(6.0f, pid.compute(3.0f, 0.0f, 0.1f), "setpoint 3");
}

void test_proportional_tracks_decreasing_setpoints()
{
    PID pid(pOnly(2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(6.0f, pid.compute(3.0f, 0.0f, 0.1f), "setpoint 3");
    assertOutput(4.0f, pid.compute(2.0f, 0.0f, 0.1f), "setpoint 2");
    assertOutput(2.0f, pid.compute(1.0f, 0.0f, 0.1f), "setpoint 1");
}

void test_proportional_measurement_above_and_below_setpoint()
{
    PID pid(pOnly(2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(2.0f, pid.compute(1.0f, 0.0f, 0.1f),
               "measurement below setpoint");
    assertOutput(-2.0f, pid.compute(1.0f, 2.0f, 0.1f),
               "measurement above setpoint");
}

void test_proportional_ignores_integral_and_derivative_state()
{
    PID pid(pOnly(2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(4.0f, pid.compute(3.0f, 1.0f, 0.5f),
               "P-only first sample");

    // The same input must not acquire an accidental I or D contribution.
    assertOutput(4.0f, pid.compute(3.0f, 1.0f, 0.5f),
               "P-only second sample");
}

// ============================================================
// 4. Integral controller
// ============================================================

void test_integral_first_step_and_consecutive_accumulation()
{
    PID pid(iOnly(2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    // error = 3, dt = 0.5, so the raw accumulator is 1.5 after one step.
    // The integral contribution is ki * 1.5 = 3.
    assertOutput(3.0f, pid.compute(3.0f, 0.0f, 0.5f), "first integral contribution");

    // A second identical step makes the accumulator 3.0 and the contribution 6.
    assertOutput(6.0f, pid.compute(3.0f, 0.0f, 0.5f), "second integral contribution");
}

void test_integral_positive_accumulation()
{
    PID pid(iOnly(1.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(2.0f, pid.compute(2.0f, 0.0f, 1.0f), "first positive step");
    assertOutput(4.0f, pid.compute(2.0f, 0.0f, 1.0f), "second positive step");
    assertOutput(6.0f, pid.compute(2.0f, 0.0f, 1.0f), "third positive step");
}

void test_integral_negative_accumulation()
{
    PID pid(iOnly(1.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(-2.0f, pid.compute(0.0f, 2.0f, 1.0f), "first negative step");
    assertOutput(-4.0f, pid.compute(0.0f, 2.0f, 1.0f), "second negative step");
    assertOutput(-6.0f, pid.compute(0.0f, 2.0f, 1.0f), "third negative step");
}

void test_integral_zero_error_preserves_accumulator()
{
    PID pid(iOnly(1.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(1.0f, pid.compute(1.0f, 0.0f, 1.0f), "accumulate one unit");
    assertOutput(1.0f, pid.compute(0.0f, 0.0f, 1.0f), "zero error keeps the accumulator");
    assertOutput(1.0f, pid.compute(0.0f, 0.0f, 1.0f), "another zero-error step");
}

void test_integral_sample_time_scaling()
{
    PID pid(iOnly(1.0f));
    TEST_ASSERT_TRUE(pid.begin());

    // error = 2 each time; accumulator increments are 0.5, 1.0 and 2.0.
    assertOutput(0.5f, pid.compute(2.0f, 0.0f, 0.25f), "dt = 0.25");
    assertOutput(1.5f, pid.compute(2.0f, 0.0f, 0.50f), "dt = 0.50");
    assertOutput(3.5f, pid.compute(2.0f, 0.0f, 1.00f), "dt = 1.00");
}

void test_integral_zero_gain_produces_zero_output()
{
    PID pid(iOnly(0.0f));
    TEST_ASSERT_TRUE(pid.begin());

    // Integral arithmetic is still performed internally, but its contribution
    // is zero because ki is zero.
    assertOutput(0.0f, pid.compute(3.0f, 0.0f, 1.0f), "ki = 0 first step");
    assertOutput(0.0f, pid.compute(3.0f, 0.0f, 1.0f), "ki = 0 second step");
}

void test_integral_negative_gain()
{
    PID pid(iOnly(-2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    // Accumulator 1.5 after the first step, contribution -2 * 1.5 = -3.
    assertOutput(-3.0f, pid.compute(3.0f, 0.0f, 0.5f), "negative gain first step");
    assertOutput(-6.0f, pid.compute(3.0f, 0.0f, 0.5f), "negative gain second step");
}

void test_integral_clamps_at_upper_limit()
{
    PIDConfig config = iOnly(1.0f);
    config.integralMin = -5.0f;
    config.integralMax = 5.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(5.0f, pid.compute(10.0f, 0.0f, 1.0f),
               "first step is clamped to integralMax");
    assertOutput(5.0f, pid.compute(10.0f, 0.0f, 1.0f),
               "continued error stays at integralMax");
}

void test_integral_clamps_at_lower_limit()
{
    PIDConfig config = iOnly(1.0f);
    config.integralMin = -5.0f;
    config.integralMax = 5.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(-5.0f, pid.compute(0.0f, 10.0f, 1.0f),
               "first step is clamped to integralMin");
    assertOutput(-5.0f, pid.compute(0.0f, 10.0f, 1.0f),
               "continued error stays at integralMin");
}

void test_integral_clamping_sticks_after_limit()
{
    PIDConfig config = iOnly(1.0f);
    config.integralMin = -2.0f;
    config.integralMax = 2.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(1.0f, pid.compute(1.0f, 0.0f, 1.0f), "accumulator 1");
    assertOutput(2.0f, pid.compute(1.0f, 0.0f, 1.0f), "accumulator reaches limit 2");
    assertOutput(2.0f, pid.compute(1.0f, 0.0f, 1.0f), "accumulator stays clamped");
    assertOutput(2.0f, pid.compute(1.0f, 0.0f, 1.0f), "still clamped");
}

void test_integral_resets_after_reset()
{
    PID pid(iOnly(1.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(3.0f, pid.compute(3.0f, 0.0f, 1.0f), "accumulate before reset");
    pid.reset();
    assertOutput(1.5f, pid.compute(3.0f, 0.0f, 0.5f),
               "reset discards the previous accumulator");
}

void test_integral_resets_after_change_parameters()
{
    PID pid(iOnly(1.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(3.0f, pid.compute(3.0f, 0.0f, 1.0f), "accumulate before change");

    TEST_ASSERT_TRUE_MESSAGE(pid.changeParameters(iOnly(1.0f)),
                             "valid parameter change");
    assertOutput(1.5f, pid.compute(3.0f, 0.0f, 0.5f),
               "changeParameters resets the integral accumulator");
}

void test_integral_range_not_containing_zero_clamps_from_zero()
{
    // Design note: this behavior is documented by this test, not endorsed.
    // A reset accumulator starts at zero and is immediately clamped into a
    // range that does not contain zero, producing output at zero error.
    PIDConfig positiveRange = iOnly(1.0f);
    positiveRange.integralMin = 1.0f;
    positiveRange.integralMax = 5.0f;

    PID positive(positiveRange);
    TEST_ASSERT_TRUE(positive.begin());
    assertOutput(1.0f, positive.compute(0.0f, 0.0f, 1.0f),
               "zero error clamps the accumulator to integralMin");
    assertOutput(1.0f, positive.compute(0.0f, 0.0f, 1.0f),
               "the clamped accumulator remains at integralMin");

    PIDConfig negativeRange = iOnly(1.0f);
    negativeRange.integralMin = -5.0f;
    negativeRange.integralMax = -1.0f;

    PID negative(negativeRange);
    TEST_ASSERT_TRUE(negative.begin());
    assertOutput(-1.0f, negative.compute(0.0f, 0.0f, 1.0f),
               "zero error clamps the accumulator to integralMax");
}

// ============================================================
// 5. Derivative controller
// ============================================================

void test_derivative_first_sample_is_zero()
{
    PID pid(dOnly(3.0f, 2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    const PIDResult result = pid.compute(0.0f, 5.0f, 0.5f);
    assertOutput(0.0f, result, "the first sample has no derivative history");
}

void test_derivative_constant_measurement_is_zero()
{
    PID pid(dOnly(3.0f, 2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(0.0f, pid.compute(0.0f, 0.0f, 0.5f), "first constant sample");
    assertOutput(0.0f, pid.compute(0.0f, 0.0f, 0.5f), "second constant sample");
    assertOutput(0.0f, pid.compute(0.0f, 0.0f, 0.5f), "third constant sample");
}

void test_derivative_increasing_measurement_produces_negative_output()
{
    PID pid(dOnly(3.0f, 2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    // N = 2, dt = 0.5 -> alpha = 0.5, beta = 1.
    assertOutput(0.0f, pid.compute(0.0f, 0.0f, 0.5f), "d(1) = 0");
    assertOutput(-3.0f, pid.compute(0.0f, 1.0f, 0.5f),
               "d(2) = 1, output = -kd * d = -3");
    assertOutput(-4.5f, pid.compute(0.0f, 2.0f, 0.5f),
               "d(3) = 1.5, output = -4.5");
}

void test_derivative_decreasing_measurement_produces_positive_output()
{
    PID pid(dOnly(3.0f, 2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(0.0f, pid.compute(0.0f, 0.0f, 0.5f), "d(1) = 0");
    assertOutput(3.0f, pid.compute(0.0f, -1.0f, 0.5f),
               "d(2) = -1, output = +3");
    assertOutput(4.5f, pid.compute(0.0f, -2.0f, 0.5f),
               "d(3) = -1.5, output = +4.5");
}

void test_derivative_sample_time_affects_response()
{
    PID fast(dOnly(1.0f, 2.0f));
    TEST_ASSERT_TRUE(fast.begin());
    fast.compute(0.0f, 0.0f, 0.5f);
    assertOutput(-1.0f, fast.compute(0.0f, 1.0f, 0.5f),
               "dt = 0.5 gives alpha = 0.5, beta = 1");

    PID slow(dOnly(1.0f, 2.0f));
    TEST_ASSERT_TRUE(slow.begin());
    slow.compute(0.0f, 0.0f, 1.0f);
    assertOutput(-2.0f / 3.0f, slow.compute(0.0f, 1.0f, 1.0f),
               "dt = 1 gives alpha = 1/3, beta = 2/3");
}

void test_derivative_filter_parameter_affects_response()
{
    PID filtered(dOnly(1.0f, 2.0f));
    TEST_ASSERT_TRUE(filtered.begin());
    filtered.compute(0.0f, 0.0f, 0.5f);
    assertOutput(-1.0f, filtered.compute(0.0f, 1.0f, 0.5f),
               "N = 2 gives beta = 1");

    PID slower(dOnly(1.0f, 0.5f));
    TEST_ASSERT_TRUE(slower.begin());
    slower.compute(0.0f, 0.0f, 0.5f);
    assertOutput(-0.4f, slower.compute(0.0f, 1.0f, 0.5f),
               "N = 0.5 gives beta = 0.4");
}

void test_derivative_zero_filter_parameter_disables_derivative()
{
    PID pid(dOnly(1.0f, 0.0f));
    TEST_ASSERT_TRUE(pid.begin());

    // With N = 0, beta = 0 and alpha = 1. The derivative starts at zero and
    // therefore remains zero forever.
    assertOutput(0.0f, pid.compute(0.0f, 0.0f, 1.0f), "N = 0 first sample");
    assertOutput(0.0f, pid.compute(0.0f, 5.0f, 1.0f), "N = 0 after a jump");
    assertOutput(0.0f, pid.compute(0.0f, 10.0f, 1.0f), "N = 0 after another jump");
}

void test_derivative_first_order_filter_recurrence()
{
    PID pid(dOnly(1.0f, 2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    // Measurements 0, 1, 2, 3, 4 with alpha = 0.5, beta = 1.
    // d = 0, 1, 1.5, 1.75, 1.875.
    assertOutput(0.0f, pid.compute(0.0f, 0.0f, 0.5f), "d(1) = 0");
    assertOutput(-1.0f, pid.compute(0.0f, 1.0f, 0.5f), "d(2) = 1");
    assertOutput(-1.5f, pid.compute(0.0f, 2.0f, 0.5f), "d(3) = 1.5");
    assertOutput(-1.75f, pid.compute(0.0f, 3.0f, 0.5f), "d(4) = 1.75");
    assertOutput(-1.875f, pid.compute(0.0f, 4.0f, 0.5f), "d(5) = 1.875");
}

void test_derivative_reset_clears_history()
{
    PID pid(dOnly(3.0f, 2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(0.0f, pid.compute(0.0f, 0.0f, 0.5f), "first sample");
    assertOutput(-3.0f, pid.compute(0.0f, 1.0f, 0.5f), "derivative before reset");

    pid.reset();

    assertOutput(0.0f, pid.compute(0.0f, 1.0f, 0.5f),
               "reset makes the next sample a first sample");
    assertOutput(-3.0f, pid.compute(0.0f, 2.0f, 0.5f),
               "new derivative history starts after reset");
}

void test_derivative_change_parameters_resets_history()
{
    PID pid(dOnly(1.0f, 2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(0.0f, pid.compute(0.0f, 0.0f, 0.5f), "first sample");
    assertOutput(-1.0f, pid.compute(0.0f, 1.0f, 0.5f), "derivative before change");

    TEST_ASSERT_TRUE_MESSAGE(pid.changeParameters(dOnly(3.0f, 2.0f)),
                             "valid parameter change");

    assertOutput(0.0f, pid.compute(0.0f, 1.0f, 0.5f),
               "changeParameters clears derivative history");
    assertOutput(-3.0f, pid.compute(0.0f, 2.0f, 0.5f),
               "new kd and derivative history apply immediately");
}

void test_derivative_history_survives_invalid_compute()
{
    PID pid(dOnly(1.0f, 2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(0.0f, pid.compute(0.0f, 0.0f, 0.5f), "establish measurement 0");

    const PIDResult rejected = pid.compute(0.0f, 5.0f, 0.0f);
    assertError(PIDError::InvalidSampleTime, rejected, "invalid dt is rejected");
    assertNear(0.0f, rejected.output, "rejected compute preserves the output");

    // The invalid call used measurement 5 but must not update the history.
    // The next valid delta is therefore 1 - 0, not 1 - 5.
    assertOutput(-1.0f, pid.compute(0.0f, 1.0f, 0.5f),
               "derivative uses the last successfully committed measurement");
}

void test_derivative_setpoint_change_does_not_kick()
{
    PID pid(dOnly(1.0f, 2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(0.0f, pid.compute(0.0f, 0.0f, 0.5f), "initial sample");
    assertOutput(0.0f, pid.compute(100.0f, 0.0f, 0.5f),
               "setpoint jump with constant measurement gives no derivative kick");
    assertOutput(0.0f, pid.compute(-100.0f, 0.0f, 0.5f),
               "negative setpoint jump also gives no kick");
}

void test_derivative_negative_gain_inverts_sign()
{
    PID pid(dOnly(-2.0f, 2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(0.0f, pid.compute(0.0f, 0.0f, 0.5f), "first sample");
    // d = 1, contribution = -kd * d = -(-2) * 1 = +2.
    assertOutput(2.0f, pid.compute(0.0f, 1.0f, 0.5f),
               "negative kd inverts the derivative contribution");
}

// ============================================================
// 6. Feedforward
// ============================================================

void test_feedforward_passes_through_with_zero_gains()
{
    struct FeedforwardCase
    {
        const char* name;
        float value;
        float expected;
    };

    const FeedforwardCase cases[] = {
        {"zero", 0.0f, 0.0f},
        {"positive", 7.5f, 7.5f},
        {"negative", -7.5f, -7.5f},
        {"larger positive", 12.5f, 12.5f},
        {"larger negative", -12.5f, -12.5f},
    };

    for (const FeedforwardCase& item : cases)
    {
        PID pid(validConfig());
        TEST_ASSERT_TRUE(pid.begin());
        const PIDResult result = pid.compute(0.0f, 0.0f, 1.0f, item.value);
        assertOutput(item.expected, result, item.name);
    }
}

void test_feedforward_combined_with_proportional()
{
    PID pid(pOnly(2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    // P = 2 * (3 - 1) = 4, feedforward = 5.
    const PIDResult result = pid.compute(3.0f, 1.0f, 0.1f, 5.0f);
    assertOutput(9.0f, result, "P + feedforward");
}

void test_feedforward_combined_with_integral()
{
    PID pid(iOnly(1.0f));
    TEST_ASSERT_TRUE(pid.begin());

    // One step: accumulator = 2 * 0.5 = 1, I = 1, feedforward = 5.
    const PIDResult result = pid.compute(2.0f, 0.0f, 0.5f, 5.0f);
    assertOutput(6.0f, result, "I + feedforward");
}

void test_feedforward_combined_with_derivative()
{
    PID pid(dOnly(1.0f, 2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(3.0f, pid.compute(0.0f, 0.0f, 0.5f, 3.0f),
               "feedforward on the first sample");
    assertOutput(2.0f, pid.compute(0.0f, 1.0f, 0.5f, 3.0f),
               "D = -1 plus feedforward 3");
}

void test_feedforward_combined_with_all_terms()
{
    PID pid(pidConfig(2.0f, 1.0f, 3.0f, 2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    // First sample: P = 4, I = 1, D = 0, FF = 2 -> 7.
    assertOutput(7.0f, pid.compute(3.0f, 1.0f, 0.5f, 2.0f),
               "P + I + D + FF first sample");

    // Second sample: P = 2, I = 1.5, D = -3, FF = 2 -> 2.5.
    assertOutput(2.5f, pid.compute(3.0f, 2.0f, 0.5f, 2.0f),
               "P + I + D + FF second sample");
}

void test_feedforward_causing_saturation()
{
    PIDConfig config = validConfig();
    config.outputMin = -5.0f;
    config.outputMax = 5.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(5.0f, pid.compute(0.0f, 0.0f, 1.0f, 10.0f),
               "positive feedforward saturates at outputMax");
    assertOutput(-5.0f, pid.compute(0.0f, 0.0f, 1.0f, -10.0f),
               "negative feedforward saturates at outputMin");
}

// ============================================================
// 7. Combined PID
// ============================================================

void test_combined_proportional_integral()
{
    PID pid(pidConfig(2.0f, 1.0f, 0.0f, 0.0f));
    TEST_ASSERT_TRUE(pid.begin());

    // error = 2, P = 4; accumulator = 2, I = 2.
    const PIDResult result = pid.compute(10.0f, 8.0f, 1.0f);
    assertOutput(6.0f, result, "P + I");
}

void test_combined_proportional_derivative()
{
    PID pid(pidConfig(2.0f, 0.0f, 1.0f, 2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(0.0f, pid.compute(0.0f, 0.0f, 0.5f), "first sample");
    // error = -1 -> P = -2; d = 1 -> D = -1.
    assertOutput(-3.0f, pid.compute(0.0f, 1.0f, 0.5f), "P + D");
}

void test_combined_integral_derivative()
{
    PID pid(pidConfig(0.0f, 1.0f, 1.0f, 2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    // First sample: error = 1, accumulator = 0.5, I = 0.5, D = 0.
    assertOutput(0.5f, pid.compute(1.0f, 0.0f, 0.5f), "I + D first sample");

    // Second sample: error = 0, I stays 0.5, d = 1, D = -1.
    assertOutput(-0.5f, pid.compute(1.0f, 1.0f, 0.5f), "I + D second sample");
}

void test_combined_proportional_integral_derivative()
{
    PID pid(pidConfig(2.0f, 1.0f, 3.0f, 2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    // First sample: P = 4, I = 1, D = 0 -> 5.
    assertOutput(5.0f, pid.compute(3.0f, 1.0f, 0.5f), "P + I + D first sample");

    // Second sample: P = 2, I = 1.5, D = -3 -> 0.5.
    assertOutput(0.5f, pid.compute(3.0f, 2.0f, 0.5f), "P + I + D second sample");
}

void test_combined_pid_with_feedforward()
{
    PID pid(pidConfig(2.0f, 1.0f, 3.0f, 2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(7.0f, pid.compute(3.0f, 1.0f, 0.5f, 2.0f),
               "P + I + D + FF first sample");
    assertOutput(2.5f, pid.compute(3.0f, 2.0f, 0.5f, 2.0f),
               "P + I + D + FF second sample");
}

void test_combined_pid_negative_error()
{
    PID pid(pidConfig(2.0f, 1.0f, 0.0f, 0.0f));
    TEST_ASSERT_TRUE(pid.begin());

    // error = -2, P = -4, accumulator = -2, I = -2.
    const PIDResult result = pid.compute(1.0f, 3.0f, 1.0f);
    assertOutput(-6.0f, result, "P + I with negative error");
}

void test_combined_pid_varying_sample_time()
{
    PID pid(pidConfig(1.0f, 2.0f, 0.0f, 0.0f));
    TEST_ASSERT_TRUE(pid.begin());

    // Fixed error 1. dt = 0.25: P = 1, accumulator = 0.25, I = 0.5.
    assertOutput(1.5f, pid.compute(1.0f, 0.0f, 0.25f),
               "P + I at dt = 0.25");

    // dt = 0.5: accumulator = 0.75, I = 1.5, P = 1.
    assertOutput(2.5f, pid.compute(1.0f, 0.0f, 0.5f),
               "P + I at dt = 0.5");
}

void test_combined_pid_varying_gains()
{
    struct GainCase
    {
        const char* name;
        float kp;
        float ki;
        float expected;
    };

    const GainCase cases[] = {
        {"kp 1, ki 1", 1.0f, 1.0f, 3.0f},
        {"kp 2, ki -1", 2.0f, -1.0f, 3.0f},
        {"kp -1, ki 2", -1.0f, 2.0f, 0.0f},
        {"kp 0.5, ki 0.5", 0.5f, 0.5f, 1.5f},
    };

    for (const GainCase& item : cases)
    {
        PID pid(pidConfig(item.kp, item.ki, 0.0f, 0.0f));
        TEST_ASSERT_TRUE(pid.begin());

        // error = 2, dt = 0.5 -> P = 2 * kp, accumulator = 1, I = ki.
        const PIDResult result = pid.compute(2.0f, 0.0f, 0.5f);
        assertOutput(item.expected, result, item.name);
    }
}

// ============================================================
// 8. Output saturation
// ============================================================

void test_output_strictly_within_limits()
{
    PIDConfig config = pOnly(2.0f);
    config.outputMin = -5.0f;
    config.outputMax = 5.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    const PIDResult result = pid.compute(2.0f, 0.0f, 0.1f);
    assertWithinOutputLimits(result, -5.0f, 5.0f, "output inside limits");
    assertOutput(4.0f, result, "unsaturated output");
}

void test_output_exactly_at_upper_limit()
{
    PIDConfig config = pOnly(2.0f);
    config.outputMin = -5.0f;
    config.outputMax = 5.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    const PIDResult result = pid.compute(2.5f, 0.0f, 0.1f);
    assertWithinOutputLimits(result, -5.0f, 5.0f, "output at upper limit");
    assertOutput(5.0f, result, "output equals outputMax");
}

void test_output_exactly_at_lower_limit()
{
    PIDConfig config = pOnly(2.0f);
    config.outputMin = -5.0f;
    config.outputMax = 5.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    const PIDResult result = pid.compute(-2.5f, 0.0f, 0.1f);
    assertWithinOutputLimits(result, -5.0f, 5.0f, "output at lower limit");
    assertOutput(-5.0f, result, "output equals outputMin");
}

void test_output_clamped_above_upper_limit()
{
    PIDConfig config = pOnly(10.0f);
    config.outputMin = -5.0f;
    config.outputMax = 5.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    const PIDResult result = pid.compute(1.0f, 0.0f, 0.1f);
    assertWithinOutputLimits(result, -5.0f, 5.0f, "positive saturation");
    assertOutput(5.0f, result, "output is clamped to outputMax");
}

void test_output_clamped_below_lower_limit()
{
    PIDConfig config = pOnly(10.0f);
    config.outputMin = -5.0f;
    config.outputMax = 5.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    const PIDResult result = pid.compute(-1.0f, 0.0f, 0.1f);
    assertWithinOutputLimits(result, -5.0f, 5.0f, "negative saturation");
    assertOutput(-5.0f, result, "output is clamped to outputMin");
}

void test_positive_saturation_from_proportional()
{
    PIDConfig config = pOnly(20.0f);
    config.outputMin = -3.0f;
    config.outputMax = 4.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    const PIDResult result = pid.compute(1.0f, 0.0f, 0.1f);
    assertOutput(4.0f, result, "P term saturates the positive output");
}

void test_negative_saturation_from_proportional()
{
    PIDConfig config = pOnly(20.0f);
    config.outputMin = -3.0f;
    config.outputMax = 4.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    const PIDResult result = pid.compute(-1.0f, 0.0f, 0.1f);
    assertOutput(-3.0f, result, "P term saturates the negative output");
}

void test_saturation_from_integral()
{
    PIDConfig config = iOnly(1.0f);
    config.outputMin = -10.0f;
    config.outputMax = 2.0f;
    config.integralMin = -10.0f;
    config.integralMax = 10.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(1.0f, pid.compute(1.0f, 0.0f, 1.0f), "integral reaches 1");
    assertOutput(2.0f, pid.compute(1.0f, 0.0f, 1.0f), "integral reaches 2");
    assertOutput(2.0f, pid.compute(1.0f, 0.0f, 1.0f),
               "integral output is held at outputMax by anti-windup");
}

void test_saturation_from_derivative()
{
    PIDConfig config = dOnly(1.0f, 1.0f);
    config.outputMin = -1.0f;
    config.outputMax = 1.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(0.0f, pid.compute(0.0f, 0.0f, 1.0f), "first sample");
    // d = 0.5 * 10 = 5, D = -5, clamped to outputMin.
    assertOutput(-1.0f, pid.compute(0.0f, 10.0f, 1.0f),
               "increasing measurement saturates the negative output");

    PID pidNegative(config);
    TEST_ASSERT_TRUE(pidNegative.begin());
    assertOutput(0.0f, pidNegative.compute(0.0f, 0.0f, 1.0f), "first sample");
    // d = -5, D = +5, clamped to outputMax.
    assertOutput(1.0f, pidNegative.compute(0.0f, -10.0f, 1.0f),
               "decreasing measurement saturates the positive output");
}

void test_saturation_from_feedforward()
{
    PIDConfig config = validConfig();
    config.outputMin = -5.0f;
    config.outputMax = 5.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(5.0f, pid.compute(0.0f, 0.0f, 1.0f, 10.0f),
               "positive feedforward reaches outputMax");
    assertOutput(-5.0f, pid.compute(0.0f, 0.0f, 1.0f, -10.0f),
               "negative feedforward reaches outputMin");
}

void test_saturation_from_combined_terms()
{
    PIDConfig config = validConfig();
    config.kp = 2.0f;
    config.ki = 1.0f;
    config.outputMin = -5.0f;
    config.outputMax = 5.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    // P = 20, candidate I = 10, so the unsaturated output is 30.
    // The integral is frozen and the output is clamped to 5.
    assertOutput(5.0f, pid.compute(10.0f, 0.0f, 1.0f),
               "P + I saturates at outputMax");
    assertOutput(0.0f, pid.compute(10.0f, 10.0f, 1.0f),
               "zero error after saturation does not expose a wound-up integral");
}

void test_asymmetric_output_limits()
{
    PIDConfig config = pOnly(10.0f);
    config.outputMin = -2.0f;
    config.outputMax = 5.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(5.0f, pid.compute(1.0f, 0.0f, 1.0f),
               "positive output uses the asymmetric upper limit");
    assertOutput(-2.0f, pid.compute(-1.0f, 0.0f, 1.0f),
               "negative output uses the asymmetric lower limit");
    assertOutput(1.0f, pid.compute(0.1f, 0.0f, 1.0f),
               "output inside the asymmetric range is not clamped");
}

void test_successful_compute_always_stays_within_limits()
{
    PIDConfig proportional = pOnly(10.0f);
    proportional.outputMin = -5.0f;
    proportional.outputMax = 5.0f;

    PIDConfig integral = iOnly(1.0f);
    integral.outputMin = -3.0f;
    integral.outputMax = 3.0f;
    integral.integralMin = -100.0f;
    integral.integralMax = 100.0f;

    PIDConfig combined = pidConfig(2.0f, 1.0f, 1.0f, 2.0f);
    combined.outputMin = -10.0f;
    combined.outputMax = 10.0f;

    PID pController(proportional);
    PID iController(integral);
    PID pidController(combined);
    TEST_ASSERT_TRUE(pController.begin());
    TEST_ASSERT_TRUE(iController.begin());
    TEST_ASSERT_TRUE(pidController.begin());

    const Step steps[] = {
        {1.0f, 0.0f, 0.1f, 0.0f},
        {-1.0f, 0.0f, 0.2f, 0.0f},
        {10.0f, 0.0f, 0.5f, 0.0f},
        {0.0f, 10.0f, 0.5f, 0.0f},
        {3.0f, 1.0f, 0.1f, 2.0f},
        {-3.0f, -1.0f, 0.1f, -2.0f},
    };

    for (const Step& step : steps)
    {
        assertWithinOutputLimits(runStep(pController, step), -5.0f, 5.0f,
                                 "proportional output stays bounded");
        assertWithinOutputLimits(runStep(iController, step), -3.0f, 3.0f,
                                 "integral output stays bounded");
        assertWithinOutputLimits(runStep(pidController, step), -10.0f, 10.0f,
                                 "combined output stays bounded");
    }
}

// ============================================================
// 9. Anti-windup
// ============================================================

void test_antiwindup_freezes_integral_on_upper_saturation()
{
    PIDConfig config = validConfig();
    config.kp = 10.0f;
    config.ki = 1.0f;
    config.outputMin = -5.0f;
    config.outputMax = 5.0f;
    config.integralMin = -100.0f;
    config.integralMax = 100.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    // P = 10, candidate I = 1, unsaturated output 11 -> clamp to 5 and freeze I.
    assertOutput(5.0f, pid.compute(1.0f, 0.0f, 1.0f),
               "output saturates at the upper limit");

    // If the integral had been committed, zero error would reveal ki * 1 = 1.
    assertOutput(0.0f, pid.compute(1.0f, 1.0f, 1.0f),
               "zero error reveals that the integral was frozen");
}

void test_antiwindup_freezes_integral_on_lower_saturation()
{
    PIDConfig config = validConfig();
    config.kp = 10.0f;
    config.ki = 1.0f;
    config.outputMin = -5.0f;
    config.outputMax = 5.0f;
    config.integralMin = -100.0f;
    config.integralMax = 100.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(-5.0f, pid.compute(-1.0f, 0.0f, 1.0f),
               "output saturates at the lower limit");
    assertOutput(0.0f, pid.compute(-1.0f, -1.0f, 1.0f),
               "zero error reveals that the negative integral was frozen");
}

void test_antiwindup_allows_integration_that_helps_upper_recovery()
{
    PIDConfig config = validConfig();
    config.ki = 1.0f;
    config.outputMin = -100.0f;
    config.outputMax = 5.0f;
    config.integralMin = -100.0f;
    config.integralMax = 100.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    // Feedforward keeps the output saturated high.
    assertOutput(5.0f, pid.compute(0.0f, 0.0f, 1.0f, 10.0f),
               "feedforward saturates the output");

    // Negative error would reduce the output, so its integration is allowed.
    assertOutput(5.0f, pid.compute(-1.0f, 0.0f, 1.0f, 10.0f),
               "output remains saturated while integration helps recovery");

    // Removing feedforward and error reveals the committed negative integral.
    assertOutput(-1.0f, pid.compute(0.0f, 0.0f, 1.0f, 0.0f),
               "integration that helped recovery was accepted");
}

void test_antiwindup_allows_integration_that_helps_lower_recovery()
{
    PIDConfig config = validConfig();
    config.ki = 1.0f;
    config.outputMin = -5.0f;
    config.outputMax = 100.0f;
    config.integralMin = -100.0f;
    config.integralMax = 100.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(-5.0f, pid.compute(0.0f, 0.0f, 1.0f, -10.0f),
               "negative feedforward saturates the output");

    // Positive error would raise the output, so it is allowed while saturated.
    assertOutput(-5.0f, pid.compute(1.0f, 0.0f, 1.0f, -10.0f),
               "output remains saturated while integration helps recovery");

    assertOutput(1.0f, pid.compute(0.0f, 0.0f, 1.0f, 0.0f),
               "positive integration that helped recovery was accepted");
}

void test_recovery_from_upper_saturation()
{
    PIDConfig config = validConfig();
    config.kp = 3.0f;
    config.ki = 1.0f;
    config.outputMin = -5.0f;
    config.outputMax = 5.0f;
    config.integralMin = -100.0f;
    config.integralMax = 100.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    // P = 6 pushes into upper saturation; the integral is frozen at zero.
    assertOutput(5.0f, pid.compute(2.0f, 0.0f, 1.0f),
               "upper saturation without windup");
    // Error reverses: P = -3, candidate accumulator = -1 -> output -4.
    assertOutput(-4.0f, pid.compute(-1.0f, 0.0f, 1.0f),
               "controller recovers through the allowed integral change");
    // Zero error now exposes the single committed integral step.
    assertOutput(-1.0f, pid.compute(0.0f, 0.0f, 1.0f),
               "only the recovery step was integrated");
}

void test_recovery_from_lower_saturation()
{
    PIDConfig config = validConfig();
    config.kp = 3.0f;
    config.ki = 1.0f;
    config.outputMin = -5.0f;
    config.outputMax = 5.0f;
    config.integralMin = -100.0f;
    config.integralMax = 100.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(-5.0f, pid.compute(-2.0f, 0.0f, 1.0f),
               "lower saturation without windup");
    assertOutput(4.0f, pid.compute(1.0f, 0.0f, 1.0f),
               "controller recovers through the allowed integral change");
    assertOutput(1.0f, pid.compute(0.0f, 0.0f, 1.0f),
               "only the recovery step was integrated");
}

void test_integral_limits_and_antiwindup_work_together()
{
    PIDConfig config = validConfig();
    config.kp = 10.0f;
    config.ki = 1.0f;
    config.outputMin = -5.0f;
    config.outputMax = 5.0f;
    config.integralMin = -2.0f;
    config.integralMax = 2.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    // The candidate accumulator (1) is inside the integral limits, but the
    // output is already saturated, so the integral must still be frozen.
    assertOutput(5.0f, pid.compute(1.0f, 0.0f, 1.0f),
               "output saturates despite the integral being below its limit");
    assertOutput(5.0f, pid.compute(1.0f, 0.0f, 1.0f),
               "repeated saturation still does not accumulate integral");
    assertOutput(0.0f, pid.compute(1.0f, 1.0f, 1.0f),
               "zero error confirms the freeze despite an available limit");
}

void test_antiwindup_does_not_freeze_inside_limits()
{
    PIDConfig config = iOnly(1.0f);
    config.outputMin = -100.0f;
    config.outputMax = 100.0f;
    config.integralMin = -100.0f;
    config.integralMax = 100.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(1.0f, pid.compute(1.0f, 0.0f, 1.0f), "first step");
    assertOutput(2.0f, pid.compute(1.0f, 0.0f, 1.0f), "second step");
    assertOutput(3.0f, pid.compute(1.0f, 0.0f, 1.0f),
               "integration is not frozen while the output is inside limits");
}

void test_antiwindup_negative_ki_upper_saturation()
{
    PIDConfig config = validConfig();
    config.kp = 10.0f;
    config.ki = -1.0f;
    config.outputMin = -5.0f;
    config.outputMax = 5.0f;
    config.integralMin = -100.0f;
    config.integralMax = 100.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    // P = 10, candidate I = 1, unsaturated = 10 + (-1)*1 = 9 > 5.
    // A negative ki makes this integral change reduce the output, so it must
    // not be frozen even though the output is saturated high.
    assertOutput(5.0f, pid.compute(1.0f, 0.0f, 1.0f),
                 "output saturates at the upper limit");

    // Zero error exposes the accepted integral: (-1) * 1 = -1.
    assertOutput(-1.0f, pid.compute(1.0f, 1.0f, 1.0f),
                 "zero error reveals the accepted integral");
}

void test_antiwindup_negative_ki_lower_saturation()
{
    PIDConfig config = validConfig();
    config.kp = 10.0f;
    config.ki = -1.0f;
    config.outputMin = -5.0f;
    config.outputMax = 5.0f;
    config.integralMin = -100.0f;
    config.integralMax = 100.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    // P = -10, candidate I = -1, unsaturated = -10 + (-1)*(-1) = -9 < -5.
    // The integral change is +1, which raises the output, so it must not be
    // frozen even though the output is saturated low.
    assertOutput(-5.0f, pid.compute(-1.0f, 0.0f, 1.0f),
                 "output saturates at the lower limit");

    // Zero error exposes the accepted integral: (-1) * (-1) = +1.
    assertOutput(1.0f, pid.compute(-1.0f, -1.0f, 1.0f),
                 "zero error reveals the accepted integral");
}

void test_antiwindup_negative_ki_integration_helps_recovery()
{
    PIDConfig config = validConfig();
    config.kp = 10.0f;
    config.ki = -1.0f;
    config.outputMin = -5.0f;
    config.outputMax = 5.0f;
    config.integralMin = -100.0f;
    config.integralMax = 100.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    // P = 10 saturates high; the negative-ki integral is accepted because it
    // reduces the output.
    assertOutput(5.0f, pid.compute(1.0f, 0.0f, 1.0f),
                 "output saturates at the upper limit");

    // Smaller proportional demand: P = 3, I = (-1)*1.3 = -1.3 -> output 1.7.
    // The accepted integral has pulled the output out of saturation.
    assertOutput(1.7f, pid.compute(0.3f, 0.0f, 1.0f),
                 "accepted integral helps the output leave saturation");
}

void test_antiwindup_negative_ki_integration_deepens_saturation_is_frozen()
{
    PIDConfig config = validConfig();
    config.kp = 1.0f;
    config.ki = -1.0f;
    config.outputMin = -5.0f;
    config.outputMax = 5.0f;
    config.integralMin = -100.0f;
    config.integralMax = 100.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    // Step 1: base = P + FF = 1 + 10 = 11, candidate I = 1.
    // Unsaturated = 11 - 1 = 10 > 5, but the change is -1 (reduces output),
    // so the integral is accepted and the output is clamped to 5.
    assertOutput(5.0f, pid.compute(1.0f, 0.0f, 1.0f, 10.0f),
                 "output saturates at the upper limit");

    // Step 2: error = -1, so the candidate integral becomes 0.
    // Change = -1 * (0 - 1) = +1; with negative ki, lowering the integral
    // raises the output, so the change pushes deeper into saturation and must
    // be frozen.
    assertOutput(5.0f, pid.compute(0.0f, 1.0f, 1.0f, 10.0f),
                 "integration pushing deeper into saturation is frozen");

    // Zero error without feedforward exposes the frozen accumulator I = 1.
    assertOutput(-1.0f, pid.compute(1.0f, 1.0f, 1.0f, 0.0f),
                 "frozen accumulator is revealed as -1");
}

// ============================================================
// 10. Input validation
// ============================================================

void test_compute_rejects_invalid_sample_time()
{
    const float values[] = {0.0f, -1.0f, NAN_VALUE, INF_VALUE, -INF_VALUE};

    for (float value : values)
    {
        assertInvalidInputRejected(1.0f, 0.0f, value, 0.0f,
                                   PIDError::InvalidSampleTime, "invalid sample time");
    }
}

void test_compute_rejects_nonfinite_setpoint()
{
    const float values[] = {NAN_VALUE, INF_VALUE, -INF_VALUE};

    for (float value : values)
    {
        assertInvalidInputRejected(value, 0.0f, 0.1f, 0.0f,
                                   PIDError::InvalidSetpoint, "non-finite setpoint");
    }
}

void test_compute_rejects_nonfinite_measurement()
{
    const float values[] = {NAN_VALUE, INF_VALUE, -INF_VALUE};

    for (float value : values)
    {
        assertInvalidInputRejected(1.0f, value, 0.1f, 0.0f,
                                   PIDError::InvalidMeasurement, "non-finite measurement");
    }
}

void test_compute_rejects_nonfinite_feedforward()
{
    const float values[] = {NAN_VALUE, INF_VALUE, -INF_VALUE};

    for (float value : values)
    {
        assertInvalidInputRejected(1.0f, 0.0f, 0.1f, value,
                                   PIDError::InvalidFeedforward, "non-finite feedforward");
    }
}

void test_input_validation_precedence()
{
    PID pid(validConfig());
    TEST_ASSERT_TRUE(pid.begin());

    // dt is checked first.
    PIDResult result = pid.compute(NAN_VALUE, NAN_VALUE, 0.0f, NAN_VALUE);
    assertError(PIDError::InvalidSampleTime, result, "dt has highest priority");

    // Then setpoint.
    result = pid.compute(NAN_VALUE, NAN_VALUE, 1.0f, NAN_VALUE);
    assertError(PIDError::InvalidSetpoint, result, "setpoint precedes measurement");

    // Then measurement.
    result = pid.compute(1.0f, NAN_VALUE, 1.0f, NAN_VALUE);
    assertError(PIDError::InvalidMeasurement, result, "measurement precedes feedforward");

    // Finally feedforward.
    result = pid.compute(1.0f, 0.0f, 1.0f, NAN_VALUE);
    assertError(PIDError::InvalidFeedforward, result, "feedforward is checked last");
}

// ============================================================
// 11. Numerical errors
// ============================================================

void test_numerical_error_from_error_overflow()
{
    PIDConfig config = pOnly(1.0f);
    config.outputMin = -FLOAT_MAX;
    config.outputMax = FLOAT_MAX;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    const PIDResult result = pid.compute(FLOAT_MAX, -FLOAT_MAX, 1.0f);
    assertError(PIDError::NumericalError, result,
                "setpoint - measurement overflows");
    assertNear(0.0f, result.output, "no output was committed");
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::NumericalError),
                                  static_cast<int>(pid.getLastError()),
                                  "last error is NumericalError");
}

void test_numerical_error_from_proportional_product_overflow()
{
    PIDConfig config = pOnly(FLOAT_MAX);
    config.outputMin = -FLOAT_MAX;
    config.outputMax = FLOAT_MAX;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    const PIDResult result = pid.compute(3.0f, 0.0f, 1.0f);
    assertError(PIDError::NumericalError, result, "kp * error overflows");
    assertNear(0.0f, result.output, "no output was committed");
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::NumericalError),
                                  static_cast<int>(pid.getLastError()),
                                  "last error is NumericalError");
}

void test_numerical_error_from_derivative_overflow()
{
    PIDConfig config = dOnly(1.0f, 1.0f);
    config.outputMin = -FLOAT_MAX;
    config.outputMax = FLOAT_MAX;
    config.integralMin = -FLOAT_MAX;
    config.integralMax = FLOAT_MAX;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    assertValid(pid.compute(0.0f, -FLOAT_MAX, 1.0f),
                "first sample establishes the previous measurement");
    const PIDResult result = pid.compute(0.0f, FLOAT_MAX, 1.0f);
    assertError(PIDError::NumericalError, result,
                "measurement difference overflows in the derivative");
    assertNear(0.0f, result.output, "no output was committed");
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::NumericalError),
                                  static_cast<int>(pid.getLastError()),
                                  "last error is NumericalError");
}

void test_numerical_error_from_filter_denominator_overflow()
{
    PIDConfig config = dOnly(1.0f, FLOAT_MAX);
    config.outputMin = -FLOAT_MAX;
    config.outputMax = FLOAT_MAX;
    config.integralMin = -FLOAT_MAX;
    config.integralMax = FLOAT_MAX;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    assertValid(pid.compute(0.0f, 0.0f, 1.0f),
                "first sample with a large but finite N");
    const PIDResult result = pid.compute(0.0f, 1.0f, 2.0f);
    assertError(PIDError::NumericalError, result,
                "N * dt overflows in the filter denominator");
    assertNear(0.0f, result.output, "no output was committed");
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::NumericalError),
                                  static_cast<int>(pid.getLastError()),
                                  "last error is NumericalError");
}

void test_numerical_error_from_error_times_dt_overflow()
{
    PIDConfig config = iOnly(1.0f);
    config.outputMin = -FLOAT_MAX;
    config.outputMax = FLOAT_MAX;
    config.integralMin = -FLOAT_MAX;
    config.integralMax = FLOAT_MAX;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    const PIDResult result = pid.compute(FLOAT_MAX, 0.0f, 2.0f);
    assertError(PIDError::NumericalError, result, "error * dt overflows");
    assertNear(0.0f, result.output, "no output was committed");
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::NumericalError),
                                  static_cast<int>(pid.getLastError()),
                                  "last error is NumericalError");
}

void test_numerical_error_from_error_times_dt_when_ki_is_zero()
{
    // The implementation computes error * dt even when ki == 0. This test
    // documents that behavior: a zero integral gain does not skip the
    // accumulator arithmetic, so a large finite error can still overflow it.
    PIDConfig config = pOnly(1.0f); // ki = 0
    config.outputMin = -FLOAT_MAX;
    config.outputMax = FLOAT_MAX;
    config.integralMin = -FLOAT_MAX;
    config.integralMax = FLOAT_MAX;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    const PIDResult prior = pid.compute(5.0f, 0.0f, 1.0f);
    assertOutput(5.0f, prior, "prior proportional output");

    // error = FLOAT_MAX, dt = 2 -> error * dt overflows although ki == 0.
    const PIDResult result = pid.compute(FLOAT_MAX, 0.0f, 2.0f);
    assertError(PIDError::NumericalError, result,
                "error * dt overflows even with ki == 0");
    assertNear(5.0f, result.output, "failed compute preserves the previous output");
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::NumericalError),
                                  static_cast<int>(pid.getLastError()),
                                  "last error is NumericalError");
}

void test_numerical_error_from_ki_product_overflow()
{
    PIDConfig config = iOnly(FLOAT_MAX);
    config.outputMin = -FLOAT_MAX;
    config.outputMax = FLOAT_MAX;
    config.integralMin = -100.0f;
    config.integralMax = 100.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    const PIDResult result = pid.compute(2.0f, 0.0f, 1.0f);
    assertError(PIDError::NumericalError, result, "ki * accumulator overflows");
    assertNear(0.0f, result.output, "no output was committed");
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::NumericalError),
                                  static_cast<int>(pid.getLastError()),
                                  "last error is NumericalError");
}

void test_numerical_error_from_output_sum_overflow()
{
    PIDConfig config = pidConfig(1.0f, 1.0f, 0.0f, 0.0f);
    config.outputMin = -FLOAT_MAX;
    config.outputMax = FLOAT_MAX;
    config.integralMin = -FLOAT_MAX;
    config.integralMax = FLOAT_MAX;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    const PIDResult result = pid.compute(FLOAT_MAX * 0.75f, 0.0f, 1.0f);
    assertError(PIDError::NumericalError, result,
                "P and I together overflow the output sum");
    assertNear(0.0f, result.output, "no output was committed");
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::NumericalError),
                                  static_cast<int>(pid.getLastError()),
                                  "last error is NumericalError");
}

void test_numerical_error_from_feedforward_sum_overflow()
{
    // P-only controller: the proportional product and the feedforward term are
    // each finite, but their sum overflows the float range.
    PIDConfig config = pOnly(1.0f);
    config.outputMin = -FLOAT_MAX;
    config.outputMax = FLOAT_MAX;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    const PIDResult prior = pid.compute(5.0f, 0.0f, 1.0f);
    assertOutput(5.0f, prior, "prior proportional output");

    // kp * error = FLOAT_MAX and feedforward = FLOAT_MAX are both finite.
    const PIDResult result = pid.compute(FLOAT_MAX, 0.0f, 1.0f, FLOAT_MAX);
    assertError(PIDError::NumericalError, result,
                "proportional plus feedforward overflows");
    assertNear(5.0f, result.output, "failed compute preserves the previous output");
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::NumericalError),
                                  static_cast<int>(pid.getLastError()),
                                  "last error is NumericalError");
}

void test_numerical_error_from_integral_accumulator_overflow()
{
    PIDConfig config = iOnly(1.0f);
    config.outputMin = -FLOAT_MAX;
    config.outputMax = FLOAT_MAX;
    config.integralMin = -FLOAT_MAX;
    config.integralMax = FLOAT_MAX;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    const PIDResult first = pid.compute(FLOAT_MAX, 0.0f, 1.0f);
    assertValid(first, "first accumulation reaches the finite maximum");
    assertOutput(FLOAT_MAX, first, "finite maximum output");

    const PIDResult second = pid.compute(FLOAT_MAX, 0.0f, 1.0f);
    assertError(PIDError::NumericalError, second,
                "accumulator addition overflows on the second step");
    assertNear(FLOAT_MAX, second.output, "failed compute preserves the previous output");
}

void test_numerical_error_from_derivative_contribution_overflow()
{
    PIDConfig config = dOnly(FLOAT_MAX, 1000.0f);
    config.outputMin = -FLOAT_MAX;
    config.outputMax = FLOAT_MAX;
    config.integralMin = -FLOAT_MAX;
    config.integralMax = FLOAT_MAX;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    assertValid(pid.compute(0.0f, 0.0f, 1.0f), "first sample");
    const PIDResult result = pid.compute(0.0f, 3.0f, 1.0f);
    assertError(PIDError::NumericalError, result,
                "kd * filtered derivative overflows");
    assertNear(0.0f, result.output, "no output was committed");
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::NumericalError),
                                  static_cast<int>(pid.getLastError()),
                                  "last error is NumericalError");
}

// ============================================================
// 12. Transactional state preservation
// ============================================================

void test_failed_compute_preserves_state_invalid_sample_time()
{
    assertTransactionalPreservation(rejectInvalidSampleTime,
                                    PIDError::InvalidSampleTime,
                                    "invalid dt must not change state");
}

void test_failed_compute_preserves_state_invalid_setpoint()
{
    assertTransactionalPreservation(rejectInvalidSetpoint,
                                    PIDError::InvalidSetpoint,
                                    "invalid setpoint must not change state");
}

void test_failed_compute_preserves_state_invalid_measurement()
{
    assertTransactionalPreservation(rejectInvalidMeasurement,
                                    PIDError::InvalidMeasurement,
                                    "invalid measurement must not change state");
}

void test_failed_compute_preserves_state_invalid_feedforward()
{
    assertTransactionalPreservation(rejectInvalidFeedforward,
                                    PIDError::InvalidFeedforward,
                                    "invalid feedforward must not change state");
}

void test_failed_compute_preserves_state_after_numerical_error()
{
    assertTransactionalPreservation(rejectNumericalError,
                                    PIDError::NumericalError,
                                    "numerical error must not change state");
}

void test_failed_compute_preserves_integral_history()
{
    PID reference(iOnly(1.0f));
    PID tested(iOnly(1.0f));
    TEST_ASSERT_TRUE(reference.begin());
    TEST_ASSERT_TRUE(tested.begin());

    assertOutput(2.0f, reference.compute(2.0f, 0.0f, 1.0f), "reference step");
    assertOutput(2.0f, tested.compute(2.0f, 0.0f, 1.0f), "tested step");

    const PIDResult rejected = tested.compute(2.0f, 0.0f, 0.0f);
    assertError(PIDError::InvalidSampleTime, rejected, "rejected compute");
    assertNear(2.0f, rejected.output, "previous output is preserved");

    // A zero-error step exposes the accumulator: it must still be 2.
    const PIDResult referenceResult = reference.compute(0.0f, 0.0f, 1.0f);
    const PIDResult testedResult = tested.compute(0.0f, 0.0f, 1.0f);
    assertOutput(2.0f, referenceResult, "reference accumulator");
    assertOutput(referenceResult.output, testedResult,
               "failed compute did not modify the integral history");
}

void test_failed_compute_preserves_derivative_history()
{
    PID reference(dOnly(1.0f, 2.0f));
    PID tested(dOnly(1.0f, 2.0f));
    TEST_ASSERT_TRUE(reference.begin());
    TEST_ASSERT_TRUE(tested.begin());

    assertOutput(0.0f, reference.compute(0.0f, 0.0f, 0.5f), "reference first sample");
    assertOutput(0.0f, tested.compute(0.0f, 0.0f, 0.5f), "tested first sample");
    assertOutput(-1.0f, reference.compute(0.0f, 1.0f, 0.5f), "reference derivative");
    assertOutput(-1.0f, tested.compute(0.0f, 1.0f, 0.5f), "tested derivative");

    const PIDResult rejected = tested.compute(0.0f, 100.0f, 0.0f);
    assertError(PIDError::InvalidSampleTime, rejected, "rejected derivative update");
    assertNear(-1.0f, rejected.output, "previous output is preserved");

    // The rejected measurement of 100 must not become previousMeasurement.
    const PIDResult referenceResult = reference.compute(0.0f, 2.0f, 0.5f);
    const PIDResult testedResult = tested.compute(0.0f, 2.0f, 0.5f);
    assertOutput(-1.5f, referenceResult, "reference filtered derivative");
    assertOutput(referenceResult.output, testedResult,
               "failed compute did not modify derivative or measurement history");
}

void test_failed_compute_late_numerical_error_preserves_all_history()
{
    // Input validation, the derivative, the base output, and the integral
    // accumulator all succeed, but the final baseOutput + ki * nextIntegral
    // sum overflows. This fails after tentative derivative and integral values
    // were computed, so the controller must roll both of them back.
    PIDConfig config = pidConfig(0.0f, 1.0f, 1.0f, 1.0e6f);
    config.outputMin = -FLOAT_MAX;
    config.outputMax = -1.0e38f;
    config.integralMin = -FLOAT_MAX;
    config.integralMax = FLOAT_MAX;

    PID reference(config);
    PID tested(config);
    TEST_ASSERT_TRUE(reference.begin());
    TEST_ASSERT_TRUE(tested.begin());

    // Step 1 drives a large negative error and feedforward so the derivative
    // history and the accumulator both start far from zero.
    const PIDResult initialReference =
        reference.compute(-3.0e38f, 0.0f, 1.0f, 3.0e38f);
    const PIDResult initialTested =
        tested.compute(-3.0e38f, 0.0f, 1.0f, 3.0e38f);
    assertOutput(-1.0e38f, initialReference, "reference first extreme step");
    assertOutput(initialReference.output, initialTested,
                 "tested first extreme step");

    // Step 2 leaves both controllers with a large derivative history and an
    // accumulator clamped at its negative limit.
    const PIDResult secondReference =
        reference.compute(-2.0e38f, -2.0e38f, 1.0f, 1.0e38f);
    const PIDResult secondTested =
        tested.compute(-2.0e38f, -2.0e38f, 1.0f, 1.0e38f);
    assertOutput(-1.0e38f, secondReference, "reference second extreme step");
    assertOutput(secondReference.output, secondTested,
                 "tested second extreme step");

    // The tested controller reaches the late failure: baseOutput and
    // rawIntegral are finite, but the final output sum overflows.
    const PIDResult rejected =
        tested.compute(0.5e38f, -2.5e38f, 1.0f, -1.0e38f);
    assertError(PIDError::NumericalError, rejected,
                "late output sum overflow is rejected");
    assertNear(-1.0e38f, rejected.output,
               "failed compute preserves the previous output");
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::NumericalError),
                                  static_cast<int>(tested.getLastError()),
                                  "last error is NumericalError");

    // The reference controller skips the failing call and keeps the state from
    // the two successful steps. A correct rollback leaves the tested controller
    // in exactly the same state.
    const PIDResult followUpReference =
        reference.compute(0.0f, 0.0f, 1.0f, 3.0e38f);
    const PIDResult followUpTested =
        tested.compute(0.0f, 0.0f, 1.0f, 3.0e38f);
    assertOutput(-2.0e38f, followUpReference, "reference first follow-up");
    assertOutput(followUpReference.output, followUpTested,
                 "failed compute preserved the derivative and integral history");

    // Committing the rejected measurement/derivative would make the first
    // follow-up about -2.5e38; committing the rejected accumulator would make
    // it about -1e38. Both differ by far more than the comparison tolerance.

    // With no feedforward the accumulator is exposed again: about -3e38.
    const PIDResult finalReference =
        reference.compute(0.0f, 0.0f, 1.0f, 0.0f);
    const PIDResult finalTested =
        tested.compute(0.0f, 0.0f, 1.0f, 0.0f);
    assertOutput(-3.0e38f, finalReference, "reference second follow-up");
    assertOutput(finalReference.output, finalTested,
                 "accumulator still matches after the late failure");
}

// ============================================================
// 13. changeParameters
// ============================================================

void test_change_parameters_replaces_gains()
{
    PID pid(pOnly(1.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(2.0f, pid.compute(2.0f, 0.0f, 0.1f), "old gain");

    TEST_ASSERT_TRUE_MESSAGE(pid.changeParameters(pOnly(5.0f)),
                             "valid gain change");
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::None),
                                  static_cast<int>(pid.getLastError()),
                                  "successful change clears the error");
    assertOutput(10.0f, pid.compute(2.0f, 0.0f, 0.1f), "new gain");
}

void test_change_parameters_replaces_output_limits()
{
    PIDConfig wide = pOnly(10.0f);
    wide.outputMin = -100.0f;
    wide.outputMax = 100.0f;

    PIDConfig narrow = pOnly(10.0f);
    narrow.outputMin = -5.0f;
    narrow.outputMax = 5.0f;

    PID pid(wide);
    TEST_ASSERT_TRUE(pid.begin());
    assertOutput(10.0f, pid.compute(1.0f, 0.0f, 0.1f), "old output limit");

    TEST_ASSERT_TRUE_MESSAGE(pid.changeParameters(narrow), "valid limit change");
    assertOutput(5.0f, pid.compute(1.0f, 0.0f, 0.1f),
               "new upper output limit");
    assertOutput(-5.0f, pid.compute(-1.0f, 0.0f, 0.1f),
               "new lower output limit");
}

void test_change_parameters_replaces_integral_limits()
{
    PIDConfig wide = iOnly(1.0f);
    wide.integralMin = -100.0f;
    wide.integralMax = 100.0f;

    PIDConfig narrow = iOnly(1.0f);
    narrow.integralMin = -5.0f;
    narrow.integralMax = 5.0f;

    PID pid(wide);
    TEST_ASSERT_TRUE(pid.begin());
    assertOutput(10.0f, pid.compute(10.0f, 0.0f, 1.0f),
               "old integral limit");

    TEST_ASSERT_TRUE_MESSAGE(pid.changeParameters(narrow), "valid integral limit change");
    assertOutput(5.0f, pid.compute(10.0f, 0.0f, 1.0f),
               "new integral limit is applied");
}

void test_change_parameters_replaces_filter_parameter()
{
    PID pid(dOnly(1.0f, 0.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(0.0f, pid.compute(0.0f, 0.0f, 0.5f), "N = 0 first sample");
    assertOutput(0.0f, pid.compute(0.0f, 1.0f, 0.5f),
               "N = 0 disables the derivative");

    TEST_ASSERT_TRUE_MESSAGE(pid.changeParameters(dOnly(1.0f, 2.0f)),
                             "valid filter change");

    assertOutput(0.0f, pid.compute(0.0f, 1.0f, 0.5f),
               "first sample after the change");
    assertOutput(-1.0f, pid.compute(0.0f, 2.0f, 0.5f),
               "new N produces a nonzero filtered derivative");
}

void test_change_parameters_resets_integral_history()
{
    PID pid(iOnly(1.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(2.0f, pid.compute(2.0f, 0.0f, 1.0f), "first step");
    assertOutput(4.0f, pid.compute(2.0f, 0.0f, 1.0f), "second step");

    TEST_ASSERT_TRUE_MESSAGE(pid.changeParameters(iOnly(1.0f)), "valid change");
    assertOutput(2.0f, pid.compute(2.0f, 0.0f, 1.0f),
               "integral history was cleared");
}

void test_change_parameters_resets_derivative_history()
{
    PID pid(dOnly(1.0f, 2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(0.0f, pid.compute(0.0f, 0.0f, 0.5f), "first sample");
    assertOutput(-1.0f, pid.compute(0.0f, 1.0f, 0.5f), "derivative before change");

    TEST_ASSERT_TRUE_MESSAGE(pid.changeParameters(dOnly(1.0f, 2.0f)), "valid change");
    assertOutput(0.0f, pid.compute(0.0f, 1.0f, 0.5f),
               "derivative history was cleared");
    assertOutput(-1.0f, pid.compute(0.0f, 2.0f, 0.5f),
               "new derivative history");
}

void test_change_parameters_resets_output_history()
{
    PID pid(pOnly(1.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(5.0f, pid.compute(5.0f, 0.0f, 0.1f), "old output");

    TEST_ASSERT_TRUE_MESSAGE(pid.changeParameters(pOnly(1.0f)), "valid change");

    // A rejected compute returns the stored output, which changeParameters
    // has reset to zero.
    const PIDResult rejected = pid.compute(NAN_VALUE, 0.0f, 0.1f);
    assertError(PIDError::InvalidSetpoint, rejected, "rejected compute after change");
    assertNear(0.0f, rejected.output, "changeParameters resets the previous output");
}

void test_change_parameters_before_begin_accepts_valid_config()
{
    PID pid(PIDConfig{});
    TEST_ASSERT_TRUE_MESSAGE(pid.changeParameters(validConfig()),
                             "valid change before begin configures the controller");
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::None),
                                  static_cast<int>(pid.getLastError()),
                                  "successful change before begin clears the error");

    const PIDResult result = pid.compute(0.0f, 0.0f, 1.0f);
    assertValid(result, "controller can compute after changeParameters");
    assertOutput(0.0f, result, "zero-output configuration");
}

void test_change_parameters_rejects_each_invalid_configuration_and_preserves_state()
{
    PIDConfig invalidGains = pidConfig(1.5f, 0.5f, 0.25f, 2.0f);
    invalidGains.kp = NAN_VALUE;

    PIDConfig invalidFilter = pidConfig(1.5f, 0.5f, 0.25f, 2.0f);
    invalidFilter.N = -1.0f;

    PIDConfig invalidOutput = pidConfig(1.5f, 0.5f, 0.25f, 2.0f);
    invalidOutput.outputMin = 1.0f;
    invalidOutput.outputMax = 1.0f;

    PIDConfig invalidIntegral = pidConfig(1.5f, 0.5f, 0.25f, 2.0f);
    invalidIntegral.integralMin = 1.0f;
    invalidIntegral.integralMax = -1.0f;

    struct ChangeCase
    {
        const char* name;
        PIDConfig config;
        PIDError error;
    };

    const ChangeCase cases[] = {
        {"invalid gains", invalidGains, PIDError::InvalidGains},
        {"invalid filter", invalidFilter, PIDError::InvalidFilterParameter},
        {"invalid output limits", invalidOutput, PIDError::InvalidOutputLimits},
        {"invalid integral limits", invalidIntegral, PIDError::InvalidIntegralLimits},
    };

    for (const ChangeCase& item : cases)
    {
        assertFailedChangePreservesState(item.config, item.error, item.name);
    }
}

void test_failed_change_parameters_error_cleared_by_successful_compute()
{
    PID pid(pidConfig(1.5f, 0.5f, 0.25f, 2.0f));
    TEST_ASSERT_TRUE(pid.begin());
    assertValid(pid.compute(1.0f, 0.0f, 0.1f), "initial valid compute");

    PIDConfig invalid = pidConfig(1.5f, 0.5f, 0.25f, 2.0f);
    invalid.outputMin = 1.0f;
    invalid.outputMax = 1.0f;

    TEST_ASSERT_FALSE_MESSAGE(pid.changeParameters(invalid), "invalid change is rejected");
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::InvalidOutputLimits),
                                  static_cast<int>(pid.getLastError()),
                                  "failed change reports its specific error");

    const PIDResult result = pid.compute(1.0f, 0.0f, 0.1f);
    assertValid(result, "old configuration still computes");
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::None),
                                  static_cast<int>(pid.getLastError()),
                                  "successful compute clears the change error");
}

// ============================================================
// 14. Error reporting
// ============================================================

void test_error_message_after_construction()
{
    PID pid(validConfig());

    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::NotInitialized),
                                  static_cast<int>(pid.getLastError()),
                                  "construction error");

    const char* message = pid.getErrorMessage();
    TEST_ASSERT_NOT_NULL_MESSAGE(message, "construction message must not be null");
    TEST_ASSERT_TRUE_MESSAGE(message[0] != '\0', "construction message must not be empty");
}

void test_error_message_after_successful_compute()
{
    PID pid(validConfig());
    TEST_ASSERT_TRUE(pid.begin());
    assertValid(pid.compute(0.0f, 0.0f, 1.0f), "successful compute");

    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::None),
                                  static_cast<int>(pid.getLastError()),
                                  "successful compute has no error");

    const char* message = pid.getErrorMessage();
    TEST_ASSERT_NOT_NULL_MESSAGE(message, "no-error message must not be null");
    TEST_ASSERT_TRUE_MESSAGE(message[0] != '\0', "no-error message must not be empty");
}

void test_error_messages_for_all_error_values_are_nonempty_and_distinct()
{
    std::vector<std::string> messages;

    const auto record = [&messages](PID& pid) {
        const char* message = pid.getErrorMessage();
        TEST_ASSERT_NOT_NULL_MESSAGE(message, "error message must not be null");
        messages.emplace_back(message);
    };

    // None
    {
        PID pid(validConfig());
        TEST_ASSERT_TRUE(pid.begin());
        pid.compute(0.0f, 0.0f, 1.0f);
        TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::None),
                                      static_cast<int>(pid.getLastError()),
                                      "PIDError::None");
        record(pid);
    }

    // NotInitialized
    {
        PID pid(validConfig());
        TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::NotInitialized),
                                      static_cast<int>(pid.getLastError()),
                                      "PIDError::NotInitialized");
        record(pid);
    }

    // InvalidGains
    {
        PIDConfig config = validConfig();
        config.kp = NAN_VALUE;
        PID pid(config);
        TEST_ASSERT_FALSE(pid.begin());
        TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::InvalidGains),
                                      static_cast<int>(pid.getLastError()),
                                      "PIDError::InvalidGains");
        record(pid);
    }

    // InvalidFilterParameter
    {
        PIDConfig config = validConfig();
        config.N = -1.0f;
        PID pid(config);
        TEST_ASSERT_FALSE(pid.begin());
        TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::InvalidFilterParameter),
                                      static_cast<int>(pid.getLastError()),
                                      "PIDError::InvalidFilterParameter");
        record(pid);
    }

    // InvalidOutputLimits
    {
        PIDConfig config = validConfig();
        config.outputMin = 1.0f;
        config.outputMax = 1.0f;
        PID pid(config);
        TEST_ASSERT_FALSE(pid.begin());
        TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::InvalidOutputLimits),
                                      static_cast<int>(pid.getLastError()),
                                      "PIDError::InvalidOutputLimits");
        record(pid);
    }

    // InvalidIntegralLimits
    {
        PIDConfig config = validConfig();
        config.integralMin = 1.0f;
        config.integralMax = -1.0f;
        PID pid(config);
        TEST_ASSERT_FALSE(pid.begin());
        TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::InvalidIntegralLimits),
                                      static_cast<int>(pid.getLastError()),
                                      "PIDError::InvalidIntegralLimits");
        record(pid);
    }

    // InvalidSampleTime
    {
        PID pid(validConfig());
        TEST_ASSERT_TRUE(pid.begin());
        pid.compute(1.0f, 0.0f, 0.0f);
        TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::InvalidSampleTime),
                                      static_cast<int>(pid.getLastError()),
                                      "PIDError::InvalidSampleTime");
        record(pid);
    }

    // InvalidSetpoint
    {
        PID pid(validConfig());
        TEST_ASSERT_TRUE(pid.begin());
        pid.compute(NAN_VALUE, 0.0f, 1.0f);
        TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::InvalidSetpoint),
                                      static_cast<int>(pid.getLastError()),
                                      "PIDError::InvalidSetpoint");
        record(pid);
    }

    // InvalidMeasurement
    {
        PID pid(validConfig());
        TEST_ASSERT_TRUE(pid.begin());
        pid.compute(1.0f, NAN_VALUE, 1.0f);
        TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::InvalidMeasurement),
                                      static_cast<int>(pid.getLastError()),
                                      "PIDError::InvalidMeasurement");
        record(pid);
    }

    // InvalidFeedforward
    {
        PID pid(validConfig());
        TEST_ASSERT_TRUE(pid.begin());
        pid.compute(1.0f, 0.0f, 1.0f, NAN_VALUE);
        TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::InvalidFeedforward),
                                      static_cast<int>(pid.getLastError()),
                                      "PIDError::InvalidFeedforward");
        record(pid);
    }

    // NumericalError
    {
        PID pid(pidConfig(FLOAT_MAX, 0.0f, 0.0f, 0.0f));
        TEST_ASSERT_TRUE(pid.begin());
        pid.compute(3.0f, 0.0f, 1.0f);
        TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::NumericalError),
                                      static_cast<int>(pid.getLastError()),
                                      "PIDError::NumericalError");
        record(pid);
    }

    TEST_ASSERT_EQUAL_INT_MESSAGE(11, static_cast<int>(messages.size()),
                                  "every PIDError value should be covered");

    for (const std::string& message : messages)
    {
        TEST_ASSERT_FALSE_MESSAGE(message.empty(), "error message must not be empty");
    }

    for (int i = 0; i < static_cast<int>(messages.size()); ++i)
    {
        for (int j = i + 1; j < static_cast<int>(messages.size()); ++j)
        {
            TEST_ASSERT_TRUE_MESSAGE(messages[i] != messages[j],
                                     "errors should have distinct messages");
        }
    }
}

// ============================================================
// 15. Long-running sequences
// ============================================================

void test_sequence_begin_compute_reset_compute()
{
    PID pid(iOnly(1.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(2.0f, pid.compute(2.0f, 0.0f, 1.0f), "first compute");
    assertOutput(4.0f, pid.compute(2.0f, 0.0f, 1.0f), "second compute");
    assertOutput(6.0f, pid.compute(2.0f, 0.0f, 1.0f), "third compute");

    pid.reset();
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::None),
                                  static_cast<int>(pid.getLastError()),
                                  "reset clears the error");

    assertOutput(2.0f, pid.compute(2.0f, 0.0f, 1.0f),
               "compute after reset starts from a clean accumulator");
}

void test_sequence_change_valid_then_invalid_parameters()
{
    PID pid(pOnly(1.0f));
    TEST_ASSERT_TRUE(pid.begin());

    assertOutput(2.0f, pid.compute(10.0f, 8.0f, 0.1f), "initial gain");

    TEST_ASSERT_TRUE_MESSAGE(pid.changeParameters(pOnly(5.0f)), "valid change");
    assertOutput(10.0f, pid.compute(10.0f, 8.0f, 0.1f), "new gain");

    PIDConfig invalid = pOnly(5.0f);
    invalid.kp = NAN_VALUE;
    TEST_ASSERT_FALSE_MESSAGE(pid.changeParameters(invalid), "invalid change rejected");
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::InvalidGains),
                                  static_cast<int>(pid.getLastError()),
                                  "invalid change error");

    assertOutput(10.0f, pid.compute(10.0f, 8.0f, 0.1f),
               "previous configuration remains active");
    TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::None),
                                  static_cast<int>(pid.getLastError()),
                                  "successful compute clears the change error");
}

void test_long_run_constant_error_accumulates_linearly()
{
    PID pid(iOnly(0.5f));
    TEST_ASSERT_TRUE(pid.begin());

    // error = 2, dt = 0.1, ki = 0.5 -> integral output = 0.1 * n.
    for (int n = 1; n <= 100; ++n)
    {
        const PIDResult result = pid.compute(2.0f, 0.0f, 0.1f);
        assertValid(result, "constant-error sequence");
        assertOutput(0.1f * static_cast<float>(n), result,
                   "integrator should accumulate linearly");
    }
}

void test_long_run_changing_setpoints()
{
    PID pid(pOnly(2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    for (int setpoint = 1; setpoint <= 10; ++setpoint)
    {
        const PIDResult result = pid.compute(static_cast<float>(setpoint), 0.0f, 0.1f);
        assertValid(result, "changing-setpoint sequence");
        assertOutput(2.0f * static_cast<float>(setpoint), result,
                   "proportional output should track the setpoint");
    }
}

void test_long_run_changing_measurements_matches_filter_model()
{
    PID pid(dOnly(1.0f, 2.0f));
    TEST_ASSERT_TRUE(pid.begin());

    // Measurements 0, 1, ..., 19 with alpha = 0.5, beta = 1.
    // The closed form is d(0) = 0 and d(n) = 2 * (1 - 0.5^n) for n >= 1.
    for (int n = 0; n < 20; ++n)
    {
        const float measurement = static_cast<float>(n);
        const PIDResult result = pid.compute(measurement, measurement, 0.5f);

        float expected = 0.0f;
        if (n > 0)
        {
            expected = -2.0f * (1.0f - std::pow(0.5f, static_cast<float>(n)));
        }

        assertValid(result, "changing-measurement sequence");
        assertOutput(expected, result, "filtered derivative closed form");
    }
}

void test_long_run_alternating_errors_cancel()
{
    PID pid(iOnly(1.0f));
    TEST_ASSERT_TRUE(pid.begin());

    for (int n = 1; n <= 20; ++n)
    {
        const bool positive = (n % 2) == 1;
        const float error = positive ? 2.0f : -2.0f;
        const PIDResult result = pid.compute(error, 0.0f, 1.0f);

        const float expected = positive ? 2.0f : 0.0f;
        assertValid(result, "alternating-error sequence");
        assertOutput(expected, result, "alternating errors cancel in pairs");
    }
}

void test_long_run_repeated_saturation_and_recovery()
{
    PIDConfig config = validConfig();
    config.kp = 2.0f;
    config.ki = 1.0f;
    config.outputMin = -5.0f;
    config.outputMax = 5.0f;
    config.integralMin = -100.0f;
    config.integralMax = 100.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    for (int cycle = 0; cycle < 5; ++cycle)
    {
        assertOutput(5.0f, pid.compute(10.0f, 0.0f, 1.0f),
                   "saturated high without windup");
        assertOutput(0.0f, pid.compute(0.0f, 0.0f, 1.0f),
                   "recovery to zero without accumulated integral");
    }
}

void test_long_run_varying_sample_times()
{
    PID pid(iOnly(1.0f));
    TEST_ASSERT_TRUE(pid.begin());

    float expectedIntegral = 0.0f;

    for (int n = 1; n <= 10; ++n)
    {
        const float dt = 0.05f * static_cast<float>(n);
        expectedIntegral += 2.0f * dt;

        const PIDResult result = pid.compute(2.0f, 0.0f, dt);
        assertValid(result, "varying-dt sequence");
        assertOutput(expectedIntegral, result,
                   "integral should follow the sum of error * dt");
    }
}

void test_long_run_full_pid_stays_finite_and_bounded()
{
    PIDConfig config = pidConfig(1.5f, 0.5f, 0.25f, 2.0f);
    config.outputMin = -1000.0f;
    config.outputMax = 1000.0f;

    PID pid(config);
    TEST_ASSERT_TRUE(pid.begin());

    for (int i = 0; i < 200; ++i)
    {
        const float setpoint = static_cast<float>((i % 20) - 10);
        const float measurement = static_cast<float>((i % 13) - 6);
        const float dt = 0.01f + 0.001f * static_cast<float>(i % 5);
        const float feedforward = 0.5f * static_cast<float>((i % 7) - 3);

        const PIDResult result = pid.compute(setpoint, measurement, dt, feedforward);

        assertValid(result, "long full-PID sequence");
        assertFinite(result.output, "long full-PID output must be finite");
        assertWithinOutputLimits(result, -1000.0f, 1000.0f,
                                 "long full-PID output must stay bounded");
        TEST_ASSERT_EQUAL_INT_MESSAGE(static_cast<int>(PIDError::None),
                                      static_cast<int>(pid.getLastError()),
                                      "long full-PID sequence has no error");
    }
}

} // namespace

int main()
{
    UNITY_BEGIN();

    // 1. Configuration validation
    RUN_TEST(test_begin_accepts_zero_gains);
    RUN_TEST(test_begin_accepts_positive_and_negative_gains);
    RUN_TEST(test_begin_rejects_nan_gains);
    RUN_TEST(test_begin_rejects_positive_infinite_gains);
    RUN_TEST(test_begin_rejects_negative_infinite_gains);
    RUN_TEST(test_begin_accepts_zero_filter_parameter);
    RUN_TEST(test_begin_accepts_positive_filter_parameter);
    RUN_TEST(test_begin_rejects_negative_filter_parameter);
    RUN_TEST(test_begin_rejects_nan_filter_parameter);
    RUN_TEST(test_begin_rejects_positive_infinite_filter_parameter);
    RUN_TEST(test_begin_rejects_negative_infinite_filter_parameter);
    RUN_TEST(test_begin_accepts_valid_output_limits);
    RUN_TEST(test_begin_rejects_equal_output_limits);
    RUN_TEST(test_begin_rejects_inverted_output_limits);
    RUN_TEST(test_begin_rejects_nan_output_limits);
    RUN_TEST(test_begin_rejects_infinite_output_limits);
    RUN_TEST(test_begin_accepts_valid_integral_limits);
    RUN_TEST(test_begin_rejects_inverted_integral_limits);
    RUN_TEST(test_begin_rejects_equal_integral_limits_with_nonzero_ki);
    RUN_TEST(test_begin_accepts_equal_integral_limits_with_zero_ki);
    RUN_TEST(test_begin_rejects_nan_integral_limits);
    RUN_TEST(test_begin_rejects_infinite_integral_limits);
    RUN_TEST(test_begin_rejects_default_config);

    // 2. Lifecycle and initialization
    RUN_TEST(test_constructor_reports_not_initialized);
    RUN_TEST(test_compute_before_begin_fails_without_starting);
    RUN_TEST(test_begin_success_reports_no_error);
    RUN_TEST(test_begin_failure_reports_specific_configuration_error);
    RUN_TEST(test_compute_after_failed_begin_propagates_configuration_error);
    RUN_TEST(test_repeated_begin_on_configured_controller_resets_integral);
    RUN_TEST(test_begin_after_computes_resets_derivative_history);
    RUN_TEST(test_reset_before_begin_keeps_not_initialized);
    RUN_TEST(test_reset_after_begin_allows_immediate_compute);
    RUN_TEST(test_reset_after_computes_clears_integral_history);
    RUN_TEST(test_reset_after_failed_compute_clears_history);
    RUN_TEST(test_reset_preserves_configuration);
    RUN_TEST(test_reset_after_failed_begin_preserves_configuration_error);

    // 3. Proportional controller
    RUN_TEST(test_proportional_positive_error);
    RUN_TEST(test_proportional_negative_error);
    RUN_TEST(test_proportional_zero_error);
    RUN_TEST(test_proportional_gain_scaling);
    RUN_TEST(test_proportional_tracks_increasing_setpoints);
    RUN_TEST(test_proportional_tracks_decreasing_setpoints);
    RUN_TEST(test_proportional_measurement_above_and_below_setpoint);
    RUN_TEST(test_proportional_ignores_integral_and_derivative_state);

    // 4. Integral controller
    RUN_TEST(test_integral_first_step_and_consecutive_accumulation);
    RUN_TEST(test_integral_positive_accumulation);
    RUN_TEST(test_integral_negative_accumulation);
    RUN_TEST(test_integral_zero_error_preserves_accumulator);
    RUN_TEST(test_integral_sample_time_scaling);
    RUN_TEST(test_integral_zero_gain_produces_zero_output);
    RUN_TEST(test_integral_negative_gain);
    RUN_TEST(test_integral_clamps_at_upper_limit);
    RUN_TEST(test_integral_clamps_at_lower_limit);
    RUN_TEST(test_integral_clamping_sticks_after_limit);
    RUN_TEST(test_integral_resets_after_reset);
    RUN_TEST(test_integral_resets_after_change_parameters);
    RUN_TEST(test_integral_range_not_containing_zero_clamps_from_zero);

    // 5. Derivative controller
    RUN_TEST(test_derivative_first_sample_is_zero);
    RUN_TEST(test_derivative_constant_measurement_is_zero);
    RUN_TEST(test_derivative_increasing_measurement_produces_negative_output);
    RUN_TEST(test_derivative_decreasing_measurement_produces_positive_output);
    RUN_TEST(test_derivative_sample_time_affects_response);
    RUN_TEST(test_derivative_filter_parameter_affects_response);
    RUN_TEST(test_derivative_zero_filter_parameter_disables_derivative);
    RUN_TEST(test_derivative_first_order_filter_recurrence);
    RUN_TEST(test_derivative_reset_clears_history);
    RUN_TEST(test_derivative_change_parameters_resets_history);
    RUN_TEST(test_derivative_history_survives_invalid_compute);
    RUN_TEST(test_derivative_setpoint_change_does_not_kick);
    RUN_TEST(test_derivative_negative_gain_inverts_sign);

    // 6. Feedforward
    RUN_TEST(test_feedforward_passes_through_with_zero_gains);
    RUN_TEST(test_feedforward_combined_with_proportional);
    RUN_TEST(test_feedforward_combined_with_integral);
    RUN_TEST(test_feedforward_combined_with_derivative);
    RUN_TEST(test_feedforward_combined_with_all_terms);
    RUN_TEST(test_feedforward_causing_saturation);

    // 7. Combined PID
    RUN_TEST(test_combined_proportional_integral);
    RUN_TEST(test_combined_proportional_derivative);
    RUN_TEST(test_combined_integral_derivative);
    RUN_TEST(test_combined_proportional_integral_derivative);
    RUN_TEST(test_combined_pid_with_feedforward);
    RUN_TEST(test_combined_pid_negative_error);
    RUN_TEST(test_combined_pid_varying_sample_time);
    RUN_TEST(test_combined_pid_varying_gains);

    // 8. Output saturation
    RUN_TEST(test_output_strictly_within_limits);
    RUN_TEST(test_output_exactly_at_upper_limit);
    RUN_TEST(test_output_exactly_at_lower_limit);
    RUN_TEST(test_output_clamped_above_upper_limit);
    RUN_TEST(test_output_clamped_below_lower_limit);
    RUN_TEST(test_positive_saturation_from_proportional);
    RUN_TEST(test_negative_saturation_from_proportional);
    RUN_TEST(test_saturation_from_integral);
    RUN_TEST(test_saturation_from_derivative);
    RUN_TEST(test_saturation_from_feedforward);
    RUN_TEST(test_saturation_from_combined_terms);
    RUN_TEST(test_asymmetric_output_limits);
    RUN_TEST(test_successful_compute_always_stays_within_limits);

    // 9. Anti-windup
    RUN_TEST(test_antiwindup_freezes_integral_on_upper_saturation);
    RUN_TEST(test_antiwindup_freezes_integral_on_lower_saturation);
    RUN_TEST(test_antiwindup_allows_integration_that_helps_upper_recovery);
    RUN_TEST(test_antiwindup_allows_integration_that_helps_lower_recovery);
    RUN_TEST(test_recovery_from_upper_saturation);
    RUN_TEST(test_recovery_from_lower_saturation);
    RUN_TEST(test_integral_limits_and_antiwindup_work_together);
    RUN_TEST(test_antiwindup_does_not_freeze_inside_limits);
    RUN_TEST(test_antiwindup_negative_ki_upper_saturation);
    RUN_TEST(test_antiwindup_negative_ki_lower_saturation);
    RUN_TEST(test_antiwindup_negative_ki_integration_helps_recovery);
    RUN_TEST(test_antiwindup_negative_ki_integration_deepens_saturation_is_frozen);

    // 10. Input validation
    RUN_TEST(test_compute_rejects_invalid_sample_time);
    RUN_TEST(test_compute_rejects_nonfinite_setpoint);
    RUN_TEST(test_compute_rejects_nonfinite_measurement);
    RUN_TEST(test_compute_rejects_nonfinite_feedforward);
    RUN_TEST(test_input_validation_precedence);

    // 11. Numerical errors
    RUN_TEST(test_numerical_error_from_error_overflow);
    RUN_TEST(test_numerical_error_from_proportional_product_overflow);
    RUN_TEST(test_numerical_error_from_derivative_overflow);
    RUN_TEST(test_numerical_error_from_filter_denominator_overflow);
    RUN_TEST(test_numerical_error_from_error_times_dt_overflow);
    RUN_TEST(test_numerical_error_from_error_times_dt_when_ki_is_zero);
    RUN_TEST(test_numerical_error_from_ki_product_overflow);
    RUN_TEST(test_numerical_error_from_output_sum_overflow);
    RUN_TEST(test_numerical_error_from_feedforward_sum_overflow);
    RUN_TEST(test_numerical_error_from_integral_accumulator_overflow);
    RUN_TEST(test_numerical_error_from_derivative_contribution_overflow);

    // 12. Transactional state preservation
    RUN_TEST(test_failed_compute_preserves_state_invalid_sample_time);
    RUN_TEST(test_failed_compute_preserves_state_invalid_setpoint);
    RUN_TEST(test_failed_compute_preserves_state_invalid_measurement);
    RUN_TEST(test_failed_compute_preserves_state_invalid_feedforward);
    RUN_TEST(test_failed_compute_preserves_state_after_numerical_error);
    RUN_TEST(test_failed_compute_preserves_integral_history);
    RUN_TEST(test_failed_compute_preserves_derivative_history);
    RUN_TEST(test_failed_compute_late_numerical_error_preserves_all_history);

    // 13. changeParameters
    RUN_TEST(test_change_parameters_replaces_gains);
    RUN_TEST(test_change_parameters_replaces_output_limits);
    RUN_TEST(test_change_parameters_replaces_integral_limits);
    RUN_TEST(test_change_parameters_replaces_filter_parameter);
    RUN_TEST(test_change_parameters_resets_integral_history);
    RUN_TEST(test_change_parameters_resets_derivative_history);
    RUN_TEST(test_change_parameters_resets_output_history);
    RUN_TEST(test_change_parameters_before_begin_accepts_valid_config);
    RUN_TEST(test_change_parameters_rejects_each_invalid_configuration_and_preserves_state);
    RUN_TEST(test_failed_change_parameters_error_cleared_by_successful_compute);

    // 14. Error reporting
    RUN_TEST(test_error_message_after_construction);
    RUN_TEST(test_error_message_after_successful_compute);
    RUN_TEST(test_error_messages_for_all_error_values_are_nonempty_and_distinct);

    // 15. Long-running sequences
    RUN_TEST(test_sequence_begin_compute_reset_compute);
    RUN_TEST(test_sequence_change_valid_then_invalid_parameters);
    RUN_TEST(test_long_run_constant_error_accumulates_linearly);
    RUN_TEST(test_long_run_changing_setpoints);
    RUN_TEST(test_long_run_changing_measurements_matches_filter_model);
    RUN_TEST(test_long_run_alternating_errors_cancel);
    RUN_TEST(test_long_run_repeated_saturation_and_recovery);
    RUN_TEST(test_long_run_varying_sample_times);
    RUN_TEST(test_long_run_full_pid_stays_finite_and_bounded);

    return UNITY_END();
}
