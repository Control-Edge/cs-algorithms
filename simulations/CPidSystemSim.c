/**
 * PID controller on a first-order plant (C)
 *
 * Requirements verified (see requirements.json):
 *   PID-PERF-001  After a setpoint change, the output enters setpoint +/- SettlingTolerance
 *                 within SettlingTime and stays there for 1 s.
 *   PID-PERF-002  Once SettlingTime has passed since the last setpoint change, the output
 *                 stays within setpoint +/- SettlingTolerance.
 */

#include "cppmodel/CModel.h"
#include "CPid.h"
#include "CFirstOrder.h"

#include <math.h>

#define SETTLE_STAY_S 1.0

double plantOutput = 0.0; // Initial output of the plant

double simulationTime = 20.0; // Total simulation time in seconds
double timeStep = 0.01;       // Simulation time step in seconds

static PIDState pidState = {0};
static FirstOrderState firstOrderState = {0};

static double settlingTime;
static double settlingTolerance;
static double lastSetpoint;
static unsigned long setpointChangeTime_ms;
static unsigned long lastTime_ms;

static CppModelRule_t settleRule;
static CppModelRule_t stayInBandRule;

static void Init(CModelSimulation_ts *self, unsigned long stepTime_ms)
{
    (void)stepTime_ms;
    pidState = (PIDState){0};
    firstOrderState = (FirstOrderState){0};
    plantOutput = 0.0;
    lastSetpoint = 0.0;
    setpointChangeTime_ms = 0;
    lastTime_ms = 0;

    settlingTime = CppModel_getParameterF64(self, "SettlingTime", 2.0);
    settlingTolerance = CppModel_getParameterF64(self, "SettlingTolerance", 0.02);

    settleRule = CppModel_ruleSettle(self, "PID-PERF-001 settles after setpoint change", settlingTolerance, settlingTime,
                                     SETTLE_STAY_S, NAN);
    CppModel_ruleSignal(settleRule, "PlantOutput");
    stayInBandRule = CppModel_ruleAlways(self, "PID-PERF-002 stays in band once settled", 0.0);
    CppModel_ruleSignal(stayInBandRule, "PlantOutput");

    CppModel_verifyRequirement(self, "PID-PERF-001");
    CppModel_verifyRequirement(self, "PID-PERF-002");
}

CMODEL_CYCLIC()
{
    double dt = (currentTime_ms - lastTime_ms) / 1000.0; // Convert to seconds
    lastTime_ms = currentTime_ms;
    if (currentTime_ms == 0)
    {
        dt = timeStep; // Use default time step for the first iteration
    }

    double Kp = CppModel_getParameterF64(self, "Kp", 2.7);
    double Ki = CppModel_getParameterF64(self, "Ki", 2.6);
    double Kd = CppModel_getParameterF64(self, "Kd", 0.01);
    double tau = CppModel_getParameterF64(self, "Tau", 1.0);

    double simulationSetpoint = CppModel_getInputF64(self, "Setpoint", 1.0);
    if (currentTime_ms == 0 || simulationSetpoint != lastSetpoint)
    {
        lastSetpoint = simulationSetpoint;
        setpointChangeTime_ms = currentTime_ms;
    }

    double toleranceMin = simulationSetpoint - settlingTolerance;
    double toleranceMax = simulationSetpoint + settlingTolerance;

    double error = simulationSetpoint - plantOutput;

    double controlSignal = pid_cyclic(Kp, Ki, Kd, error, &pidState, dt);
    plantOutput = first_order_cyclic(tau, dt, controlSignal, &firstOrderState);

    // CppModel_setOutputF64(self, "ControlOutput", controlSignal);
    CppModel_setOutputF64(self, "PlantOutput", plantOutput);
    // CppModel_setOutputF64(self, "Error", error);

    /* Verification */
    uint8_t isSettled = (currentTime_ms - setpointChangeTime_ms) / 1000.0 >= settlingTime;
    /* Step 0 records the plant at rest (target 0), so the initial setpoint counts as a change */
    CppModel_updateSettle(settleRule, plantOutput, currentTime_ms == 0 ? 0.0 : simulationSetpoint);
    if (isSettled)
    {
        CppModel_updateAlways(stayInBandRule, CppModel_near(plantOutput, simulationSetpoint, settlingTolerance));
    }

    CppModel_setOutputF64(self, "ToleranceMin", toleranceMin);
    CppModel_setOutputF64(self, "ToleranceMax", toleranceMax);
    CppModel_setOutputF64(self, "Settled", isSettled ? 1.0 : 0.0);
}

int main(void)
{
    CModelSimulation_ts *simulation = CppModel_create("CPidSystemSim", simulationTime * 1000, timeStep * 1000);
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
