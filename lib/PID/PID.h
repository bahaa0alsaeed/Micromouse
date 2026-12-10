/**
 * @file PID.h
 * @brief Single-threaded PID controller with filtered derivative, feedforward, and anti-windup.
 *
 * Usage: construct with PIDConfig, call begin(), call compute() per tick, and check
 * PIDResult::isValid(). State updates only after all stages succeed; failures keep
 * previous state intact and report the error.
 *
 * @note All times are in seconds; all values are float.
 */

#pragma once

#include <limits>

enum class PIDError
{
    None,
    NotInitialized,         // compute() was called before initialization succeeded.
    InvalidGains,           // kp, ki, or kd is not a finite number.
    InvalidFilterParameter, // N is negative or not finite.
    InvalidOutputLimits,    // outputMin/outputMax are not finite or min >= max.
    InvalidIntegralLimits,  // Non-finite or inverted integration limits, or equal limits with k_i != 0.
    InvalidSampleTime,      // dt is not finite or is not greater than zero.
    InvalidSetpoint,        // The setpoint is not a finite number.
    InvalidMeasurement,     // The measurement is not a finite number.
    InvalidFeedforward,     // The feedforward term is not a finite number.
    NumericalError          // An intermediate result overflowed or became non-finite.
};

struct PIDResult
{
    float output;
    PIDError error;

    bool isValid() const
    {
        return error == PIDError::None;
    };
};

struct PIDConfig
{
    float kp = 0.0f;
    float ki = 0.0f;
    float kd = 0.0f;

    // Derivative filter pole in rad/s (>= 0): higher values give faster response but more noise.
    float N = 0.0f;

    float outputMin = std::numeric_limits<float>::quiet_NaN();

    float outputMax = std::numeric_limits<float>::quiet_NaN();

    float integralMin = 0.0f;

    float integralMax = 0.0f;
};

/**
 * @brief PID controller with filtered derivative, feedforward and anti-windup.
 *
 * Typical usage:
 * @code
 * PIDConfig cfg;
 * cfg.kp = 2.0f;              // proportional gain
 * cfg.ki = 0.5f;              // integral gain
 * cfg.kd = 0.1f;              // derivative gain
 * cfg.N  = 20.0f;             // derivative filter pole, 1/s
 * cfg.outputMin = -1.0f;      // actuator limits
 * cfg.outputMax = 1.0f;
 *
 * PID pid(cfg);
 * if (!pid.begin())
 *     logError(pid.getErrorMessage());
 *
 * PIDResult result = pid.compute(target, measurement, 0.01f);
 * if (result.isValid())
 *     applyToActuator(result.output);
 * @endcode
 *
 * @warning Not thread-safe; call it from a single control context only.
 */
class PID
{

public:
    explicit PID(const PIDConfig& config);

    /**
     * @brief Validates configuration and resets state.
     * @return true if valid and ready for compute(); false on rejection (see getLastError()).
     */
    bool begin();

    /**
     * @brief Runs one PID step (with derivative filtering and anti-windup)
     * and returns the actuator output; keeps old state if invalid.
     *
     * @param setpoint    Target value (finite).
     * @param measurement Current value (finite).
     * @param dt          Time step in seconds (finite and positive).
     * @param feedforward Optional feed-forward term (default 0).
     * @return Result with saturated output (or previous output plus error if rejected).
     */
    PIDResult compute(float setpoint, float measurement, float dt, float feedforward = 0.0f);

    /**
     * @brief Validates and applies a new config without begin(),
     * resetting state on success; keeps old config and state if rejected.
     *
     * @param newConfig New configuration.
     * @return true if applied; false if rejected.
     */
    bool changeParameters(const PIDConfig& newConfig);

    // Clears the integral, derivative and output history.
    void reset();

    PIDError getLastError() const;

    const char* getErrorMessage() const;

private:

    PIDConfig m_config = {};

    float m_previousMeasurement = 0.0f;
    float m_integral = 0.0f;
    float m_previousDerivative = 0.0f;
    float m_output = 0.0f;

    bool m_initialized = false;  // True once at least one compute() succeeded.
    bool m_configured = false;   // True when begin() or changeParameters() accepted the config.

    PIDError lastError = PIDError::NotInitialized;

    static PIDError validateConfig(const PIDConfig& newConfig);

    static PIDError validateInputs(float setpoint, float measurement, float dt, float feedforward);

    PIDError calculateDerivative(float measurement, float dt, float& nextDerivative) const;

    PIDError calculateControlOutput(float error, float derivative, float dt,
        float feedforward, float& nextIntegral, float& nextOutput) const;

    PIDResult fail(PIDError error);

};