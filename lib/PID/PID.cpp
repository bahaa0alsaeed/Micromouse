/**
 * @file PID.cpp
 * @brief Implementation of the PID controller declared in PID.h.
 */

#include "PID.h"
#include <cmath>

// Clamps value to [minimum, maximum].
static float clampValue(float value, float minimum, float maximum)
{
    if (value > maximum)
        return maximum;

    if (value < minimum)
        return minimum;

    return value;
}

PID::PID(const PIDConfig& config)
{
    m_config = config;
}

// Checks gains, filter pole, output bounds (min < max), and integral bounds.
PIDError PID::validateConfig(const PIDConfig& newConfig)
{
    if (!std::isfinite(newConfig.kp) ||
        !std::isfinite(newConfig.ki) ||
        !std::isfinite(newConfig.kd))
    {
        return PIDError::InvalidGains;
    }

    if (!std::isfinite(newConfig.N) ||
        newConfig.N < 0.0f)
    {
        return PIDError::InvalidFilterParameter;
    }

    if (!std::isfinite(newConfig.outputMin) ||
        !std::isfinite(newConfig.outputMax) ||
        newConfig.outputMin >= newConfig.outputMax)
    {
        return PIDError::InvalidOutputLimits;
    }

    if (!std::isfinite(newConfig.integralMin) ||
        !std::isfinite(newConfig.integralMax) ||
        newConfig.integralMin > newConfig.integralMax ||
        (newConfig.ki != 0.0f && newConfig.integralMin == newConfig.integralMax))
    {
        return PIDError::InvalidIntegralLimits;
    }

    return PIDError::None;
}

// Checks dt (> 0 and finite) first, then setpoint, measurement, and feedforward.
PIDError PID::validateInputs(float setpoint, float measurement, float dt, float feedforward)
{
    if (!std::isfinite(dt) || dt <= 0.0f)
        return PIDError::InvalidSampleTime;

    if (!std::isfinite(setpoint))
        return PIDError::InvalidSetpoint;

    if (!std::isfinite(measurement))
        return PIDError::InvalidMeasurement;

    if (!std::isfinite(feedforward))
        return PIDError::InvalidFeedforward;

    return PIDError::None;
}

// Computes first-order filtered derivative on measurement (avoids setpoint kick):
// d_k = alpha * d_(k-1) + beta * (m_k - m_(k-1)), alpha = 1/(1+N*dt), beta = N/(1+N*dt).
PIDError PID::calculateDerivative(float measurement, float dt, float& nextDerivative) const
{
    // The first sample has no history to differentiate against.
    nextDerivative = 0.0f;

    if (!m_initialized || m_config.kd == 0.0f)
        return PIDError::None;

    const float denominator = 1.0f + m_config.N * dt;

    if (!std::isfinite(denominator) || denominator <= 0.0f)
        return PIDError::NumericalError;

    const float alpha = 1.0f / denominator;
    const float beta = m_config.N / denominator;

    // Differentiate the measurement, not the error, to avoid setpoint kicks.
    nextDerivative =
        alpha * m_previousDerivative +
        beta * (measurement - m_previousMeasurement);

    if (!std::isfinite(nextDerivative))
        return PIDError::NumericalError;

    return PIDError::None;
}

// Computes output and next integral with integral clamping and anti-windup freeze.
PIDError PID::calculateControlOutput(float error, float derivative, float dt,
    float feedforward, float& nextIntegral, float& nextOutput) const
{
    // P, D and feedforward are independent of the accumulator, so add them first.
    const float baseOutput =
        m_config.kp * error -
        m_config.kd * derivative +
        feedforward;

    if (!std::isfinite(baseOutput))
        return PIDError::NumericalError;

    // Tentative accumulation; not yet visible to the rest of the controller.
    const float rawIntegral = m_integral + error * dt;

    if (!std::isfinite(rawIntegral))
        return PIDError::NumericalError;

    const float clampedIntegral = clampValue(
        rawIntegral,
        m_config.integralMin,
        m_config.integralMax
    );

    const float unsaturatedOutput =
        baseOutput + m_config.ki * clampedIntegral;

    const float integralChange =
        m_config.ki * (clampedIntegral - m_integral);

    if (!std::isfinite(unsaturatedOutput) ||
        !std::isfinite(integralChange))
    {
        return PIDError::NumericalError;
    }

    // Freeze the accumulator while it would only push the output deeper into saturation.
    const bool windupHigh =
        unsaturatedOutput > m_config.outputMax &&
        integralChange > 0.0f;

    const bool windupLow =
        unsaturatedOutput < m_config.outputMin &&
        integralChange < 0.0f;

    nextIntegral = (windupHigh || windupLow)
        ? m_integral
        : clampedIntegral;

    // Final output, saturated by the configured actuator limits.
    const float rawOutput =
        baseOutput + m_config.ki * nextIntegral;

    if (!std::isfinite(rawOutput))
        return PIDError::NumericalError;

    nextOutput = clampValue(
        rawOutput,
        m_config.outputMin,
        m_config.outputMax
    );

    return PIDError::None;
}

// Resets state first so stale history does not remain if validation fails.
bool PID::begin()
{
    m_configured = false;
    reset();

    lastError = validateConfig(m_config);

    m_configured = (lastError == PIDError::None);

    return m_configured;
}

// Runs validation, derivative, and output stages; commits state only on full success.
PIDResult PID::compute(float setpoint, float measurement, float dt, float feedforward)
{
    if (!m_configured)
    {
        // begin() failed and left a specific reason, otherwise the caller simply skipped it.
        const PIDError error = (lastError == PIDError::None)
            ? PIDError::NotInitialized
            : lastError;

        return fail(error);
    }

    // Step 1: validate inputs.
    const PIDError inputError = validateInputs(
        setpoint, measurement, dt, feedforward
    );

    if (inputError != PIDError::None)
        return fail(inputError);

    // Step 2: control error drives the proportional and integral terms.
    const float error = setpoint - measurement;

    if (!std::isfinite(error))
        return fail(PIDError::NumericalError);

    // Step 3: filtered derivative, taken on the measurement to avoid setpoint kicks.
    float nextDerivative = 0.0f;

    const PIDError derivativeError = calculateDerivative(
        measurement, dt, nextDerivative
    );

    if (derivativeError != PIDError::None)
        return fail(derivativeError);

    // Step 4: tentative output and integral, still detached from the object state.
    float nextIntegral = m_integral;
    float nextOutput = m_output;

    const PIDError controlError = calculateControlOutput(
        error,
        nextDerivative,
        dt,
        feedforward,
        nextIntegral,
        nextOutput
    );

    if (controlError != PIDError::None)
        return fail(controlError);

    // Step 5: every stage succeeded, so commit the state as one atomic update.
    m_integral = nextIntegral;
    m_output = nextOutput;

    m_previousMeasurement = measurement;
    m_previousDerivative = nextDerivative;

    m_initialized = true;
    lastError = PIDError::None;

    return PIDResult{
        m_output,
        PIDError::None
    };
}

// Validates newConfig first; replaces config and resets state only if valid.
bool PID::changeParameters(const PIDConfig& newConfig)
{
    const PIDError validationError = validateConfig(newConfig);

    // Reject invalid parameters and preserve controller state.
    if (validationError != PIDError::None)
    {
        lastError = validationError;
        return false;
    }

    m_config = newConfig;
    m_configured = true;

    // History from the old gains is meaningless for the new ones.
    reset();

    return true;
}

// Clears dynamic history without altering configuration.
void PID::reset()
{
    m_previousMeasurement = 0.0f;
    m_integral = 0.0f;
    m_previousDerivative = 0.0f;
    m_output = 0.0f;

    m_initialized = false;

    // While unconfigured, begin() owns lastError, so leave it untouched.
    if (m_configured)
        lastError = PIDError::None;
}

// Records error and returns previous output without changing state.
PIDResult PID::fail(PIDError error)
{
    lastError = error;

    return PIDResult{
        m_output,
        error
    };
}

PIDError PID::getLastError() const
{
    return lastError;
}

// Returns a static message for lastError.
const char* PID::getErrorMessage() const
{
    switch (lastError)
    {
        case PIDError::None:
            return "PID: no error.";

        case PIDError::NotInitialized:
            return "PID: call begin() before compute().";

        case PIDError::InvalidGains:
            return "PID: kp, ki, and kd must be finite.";

        case PIDError::InvalidFilterParameter:
            return "PID: N must be finite and >= 0.";

        case PIDError::InvalidOutputLimits:
            return "PID: output limits must be finite with min < max.";

        case PIDError::InvalidIntegralLimits:
            return "PID: invalid integral limits.";

        case PIDError::InvalidSampleTime:
            return "PID: dt must be finite and greater than zero.";

        case PIDError::InvalidSetpoint:
            return "PID: setpoint must be finite.";

        case PIDError::InvalidMeasurement:
            return "PID: measurement must be finite.";

        case PIDError::InvalidFeedforward:
            return "PID: feedforward must be finite.";

        case PIDError::NumericalError:
            return "PID: numerical overflow or invalid calculation.";
    }

    return "PID: unknown error.";
}
