/**
 * Line-follower cruise control simulation
 *
 * A small differential-drive car (CLineCarModel) follows a line through
 * straights and curves. The controller runs every 10 ms:
 *   - line position from 5 digital IR sensors (CLineCruise),
 *   - base speed from the cruise control (CLineCruise),
 *   - steering as a PD controller on the line position (CPid).
 *
 * Scenarios:
 *   1. Cruise control on, battery sagging 100% -> 80%: the car must never
 *      lose the line, must be clearly slower in the tight curve than on the
 *      straights, and must finish the track in time.
 *   2. Cruise control off, constant full speed, full battery: the car must
 *      lose the line - proves the track actually needs the cruise control.
 *
 * Requirements verified in scenario 1 (see requirements.json):
 *   LCC-SAF-001   With cruise control on, the car never loses the line.
 *   LCC-PERF-002  With cruise control on, the car finishes the track within TimeLimit.
 *   LCC-PERF-003  Peak speed in the tight curve is at most CurveSlowdown x the peak
 *                 speed on the straights.
 * Scenario 2 has its own rule, traced to no requirement: it checks the test itself.
 */

#include "cppmodel/CModel.h"
#include "CLineCruise.h"
#include "CPid.h"
#include "models/CLineCarModel.h"

#include <math.h>
#include <stdint.h>

#define STEP_MS 10UL      /* simulation step = controller period */
#define PLANT_SUBSTEPS 10 /* car model integrated at 1 ms */
#define SCENARIO_MS 12000UL
#define SCENARIO_COUNT 2
#define TIGHT_CURVE_SEGMENT 3

static LineCarModel car;
static LineCruiseState cruiseState;
static LinePositionState positionState;
static PIDState steerState;

static double linePosition;
static uint8_t lineDetected;
static double baseSpeed;

static uint8_t lineLost;
static double peakLineOffset_mm; /* largest |line offset at the sensors| this scenario */
static double peakStraightSpeed;
static double peakTightCurveSpeed;
static unsigned long finishTime_ms;

static CppModelRule_t neverLoseLineRule;
static CppModelRule_t finishInTimeRule;
static CppModelRule_t curveSlowdownRule;
static CppModelRule_t cruiseOffLosesLineRule;

static double clamp(double value, double low, double high)
{
    return value < low ? low : (value > high ? high : value);
}

static const LineCarSegment track[] = {
    {1.0, 0.0},        /* straight */
    {0.7854, 2.0},     /* gentle left, R = 0.5 m, 90 deg */
    {0.8, 0.0},        /* straight */
    {0.4712, 6.6667},  /* tight left, R = 0.15 m, 180 deg */
    {0.5, 0.0},        /* straight */
    {0.4712, 3.3333},  /* S-bend left, R = 0.3 m, 90 deg */
    {0.4712, -3.3333}, /* S-bend right, R = 0.3 m, 90 deg */
    {1.0, 0.0},        /* straight to finish */
};

static void InitScenario(void)
{
    car.config.wheelbase = 0.12;
    car.config.max_speed = 1.0;
    car.config.motor_tau = 0.1;
    car.config.sensor_ahead = 0.06;
    car.config.sensor_pitch = 0.015;
    car.config.line_width = 0.019;
    car.config.segment_count = sizeof(track) / sizeof(track[0]);
    for (int i = 0; i < car.config.segment_count; i++)
    {
        car.config.track[i] = track[i];
    }
    car.actuators.pwm_left = 0.0;
    car.actuators.pwm_right = 0.0;
    line_car_model_reset(&car);

    cruiseState = (LineCruiseState){0};
    positionState = (LinePositionState){0};
    steerState = (PIDState){0};
    linePosition = 0.0;
    lineDetected = 1;
    baseSpeed = 0.0;

    lineLost = 0;
    peakLineOffset_mm = 0.0;
    peakStraightSpeed = 0.0;
    peakTightCurveSpeed = 0.0;
    finishTime_ms = 0;
}

static void Init(CModelSimulation_ts *self, unsigned long stepTime_ms)
{
    const double timeLimit_s = CppModel_getParameterF64(self, "TimeLimit", 11.0);
    (void)stepTime_ms;

    neverLoseLineRule = CppModel_ruleAlways(self, "LCC-SAF-001 never loses the line", 0.0);
    CppModel_ruleSignal(neverLoseLineRule, "LineOffsetAtSensors [mm]");
    finishInTimeRule = CppModel_ruleResponse(self, "LCC-PERF-002 finishes within time limit", timeLimit_s, 0.0);
    CppModel_ruleSignal(finishInTimeRule, "Finished");
    curveSlowdownRule = CppModel_ruleAlways(self, "LCC-PERF-003 slower in tight curve", 0.0);
    cruiseOffLosesLineRule = CppModel_ruleAlways(self, "Scenario 2 cruise off loses line", 0.0);
    CppModel_ruleSignal(cruiseOffLosesLineRule, "LineLost");
}

CMODEL_CYCLIC()
{
    const int scenario = (int)(currentTime_ms / SCENARIO_MS) + 1;
    const unsigned long localTime = currentTime_ms % SCENARIO_MS;
    const uint8_t cruiseEnabled = scenario == 1;

    if (scenario > SCENARIO_COUNT)
    {
        /* CppModel also runs the step at exactly the end time */
        return;
    }
    if (localTime == 0)
    {
        InitScenario();
    }

    LineCruiseConfig cruise = {
        .max_speed = CppModel_getParameterF64(self, "MaxSpeed", 1.0),
        .min_speed = CppModel_getParameterF64(self, "MinSpeed", 0.35),
        .error_full_slow = CppModel_getParameterF64(self, "ErrorFullSlow", 0.6),
        .filter_tau = CppModel_getParameterF64(self, "FilterTau", 0.03),
        .accel_rate = CppModel_getParameterF64(self, "AccelRate", 1.0),
        .decel_rate = CppModel_getParameterF64(self, "DecelRate", 8.0),
    };
    const double kp = CppModel_getParameterF64(self, "SteerKp", 0.6);
    const double kd = CppModel_getParameterF64(self, "SteerKd", 0.015);
    const double batteryEnd = CppModel_getParameterF64(self, "BatteryEnd", 0.8);
    const double curveSlowdown = CppModel_getParameterF64(self, "CurveSlowdown", 0.8);

    /* Environment: battery sag the controller cannot see */
    car.battery_factor = cruiseEnabled ? 1.0 - (1.0 - batteryEnd) * localTime / (double)SCENARIO_MS : 1.0;

    /* Controller */
    const double dt = STEP_MS / 1000.0;
    linePosition = line_position_cyclic(car.sensors.ir, LINE_CAR_SENSOR_COUNT, &lineDetected, &positionState);
    baseSpeed = cruiseEnabled ? line_cruise_cyclic(&cruise, linePosition, lineDetected, &cruiseState, dt)
                              : cruise.max_speed;
    const double steer = pid_cyclic(kp, 0.0, kd, linePosition, &steerState, dt);

    /* Line is lost once it is outside the outermost sensors (no gaps between them) */
    const double lineVisibleLimit_mm =
        (0.5 * (LINE_CAR_SENSOR_COUNT - 1) * car.config.sensor_pitch + 0.5 * car.config.line_width) * 1000.0;
    const uint8_t finishedBeforeStep = car.finished;
    uint8_t lostThisStep = 0;
    double stepLineOffset_mm = 0.0;

    /* Stop at the finish line, and once the line is lost in scenario 2 */
    const uint8_t stop = car.finished || (!cruiseEnabled && lineLost);
    car.actuators.pwm_left = stop ? 0.0 : clamp(baseSpeed - steer, -1.0, 1.0);
    car.actuators.pwm_right = stop ? 0.0 : clamp(baseSpeed + steer, -1.0, 1.0);

    /* Plant, with bookkeeping for the assertions at every sub-step */
    double carSpeed = 0.0;
    for (int i = 0; i < PLANT_SUBSTEPS; i++)
    {
        line_car_model_cyclic(&car, dt / PLANT_SUBSTEPS);

        carSpeed = 0.5 * (car.speed_left + car.speed_right);
        uint8_t lineVisible = 0;
        for (int s = 0; s < LINE_CAR_SENSOR_COUNT; s++)
        {
            lineVisible |= car.sensors.ir[s];
        }
        if (!car.finished)
        {
            const double offset_mm = fabs(car.line_offset_at_sensors) * 1000.0;
            stepLineOffset_mm = offset_mm > stepLineOffset_mm ? offset_mm : stepLineOffset_mm;
            if (!lineVisible)
            {
                lineLost = 1;
                lostThisStep = 1;
            }
        }
        if (car.finished && finishTime_ms == 0)
        {
            finishTime_ms = localTime + STEP_MS;
        }
        if (!car.finished)
        {
            if (car.config.track[car.segment].curvature == 0.0 && carSpeed > peakStraightSpeed)
            {
                peakStraightSpeed = carSpeed;
            }
            if (car.segment == TIGHT_CURVE_SEGMENT && carSpeed > peakTightCurveSpeed)
            {
                peakTightCurveSpeed = carSpeed;
            }
        }
    }

    peakLineOffset_mm = stepLineOffset_mm > peakLineOffset_mm ? stepLineOffset_mm : peakLineOffset_mm;

    /* Verification */
    if (cruiseEnabled)
    {
        CppModel_verifyRequirement(self, "LCC-PERF-002");
        CppModel_updateResponse(finishInTimeRule, localTime == 0, car.finished);

        if (!finishedBeforeStep)
        {
            const CppModelCondition_ts lineKept = {!lostThisStep, lineVisibleLimit_mm - stepLineOffset_mm};
            CppModel_verifyRequirement(self, "LCC-SAF-001");
            CppModel_updateAlways(neverLoseLineRule, lineKept);
        }
        if (car.finished)
        {
            CppModel_verifyRequirement(self, "LCC-PERF-003");
            CppModel_updateAlways(curveSlowdownRule, CppModel_atMost(peakTightCurveSpeed, curveSlowdown * peakStraightSpeed));
        }
    }
    else if (localTime == SCENARIO_MS - STEP_MS)
    {
        const CppModelCondition_ts lineWasLost = {lineLost, peakLineOffset_mm - lineVisibleLimit_mm};
        CppModel_updateAlways(cruiseOffLosesLineRule, lineWasLost);
    }

    CppModel_setOutputU8(self, "internalStepNumber", (uint8_t)scenario);
    CppModel_setOutputF64(self, "Distance [m]", car.distance);
    CppModel_setOutputF64(self, "LateralOffset [mm]", car.lateral_offset * 1000.0);
    CppModel_setOutputF64(self, "LineOffsetAtSensors [mm]", car.line_offset_at_sensors * 1000.0);
    CppModel_setOutputF64(self, "LinePosition", linePosition);
    CppModel_setOutputU8(self, "LineDetected", lineDetected);
    CppModel_setOutputU8(self, "LineLost", lineLost);
    CppModel_setOutputF64(self, "BaseSpeed", baseSpeed);
    CppModel_setOutputF64(self, "PwmLeft", car.actuators.pwm_left);
    CppModel_setOutputF64(self, "PwmRight", car.actuators.pwm_right);
    CppModel_setOutputF64(self, "CarSpeed [m/s]", carSpeed);
    CppModel_setOutputF64(self, "Battery", car.battery_factor);
    CppModel_setOutputU8(self, "Segment", (uint8_t)car.segment);
    CppModel_setOutputU8(self, "Finished", car.finished);
    CppModel_setOutputF64(self, "FinishTime [s]", finishTime_ms / 1000.0);
}

int main(void)
{
    CModelSimulation_ts *simulation = CppModel_create("CLineCruiseSim", SCENARIO_COUNT * SCENARIO_MS, STEP_MS);
    int result;
    if (simulation == NULL)
        return 1;
    CppModel_setInitFunction(simulation, Init);
    CppModel_setRunStepFunction(simulation, RunCyclic);
    CppModel_Simulate(simulation);
    result = CppModel_getSimulationResult(simulation);
    CppModel_destroy(simulation);
    return result == 0 ? 0 : 1;
}
