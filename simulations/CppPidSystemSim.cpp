/**
 * PID controller on a first-order plant (C++)
 *
 * Requirements verified (see requirements.json):
 *   PID-PERF-001  After a setpoint change, the output enters setpoint +/- SettlingTolerance
 *                 within SettlingTime and stays there for 1 s.
 *   PID-PERF-002  Once SettlingTime has passed since the last setpoint change, the output
 *                 stays within setpoint +/- SettlingTolerance.
 */

#include "PIDController.hpp"
#include "FirstOrder.hpp"

#include <cppmodel/Simulation.h>

#include <memory>
#include <optional>

namespace verify = cppmodel::verify;

class ClosedLoopSimulation : public CppModelBase::Simulation
{
    static constexpr double settleStay_s = 1.0;

    double previousTime = 0.0;
    double plantOutput = 0.0; // Initial output of the plant

    double settlingTime = 2.0;
    double settlingTolerance = 0.02;
    double lastSetpoint = 0.0;
    double setpointChangeTime = 0.0;

    std::unique_ptr<PIDController> pid;
    std::unique_ptr<FirstOrderPlant> plant;

    // Created in Init, once the parameters that set their thresholds are known
    std::optional<verify::Settle> settle;
    std::optional<verify::Always> stayInBand;

public:
    ClosedLoopSimulation(std::string name, double duration, double dt)
    {
        this->name = name;
        this->time_ms = (unsigned long long)(duration * 1000.0);
        this->stepSize_ms = (unsigned long long)(dt * 1000.0);
    }

    void Init() override
    {
        double Kp = GetParameter("Kp", 2.7);
        double Ki = GetParameter("Ki", 2.6);
        double Kd = GetParameter("Kd", 0.1);
        double tau = GetParameter("Tau", 1.0);
        settlingTime = GetParameter("SettlingTime", 2.0);
        settlingTolerance = GetParameter("SettlingTolerance", 0.02);

        pid = std::make_unique<PIDController>(Kp, Ki, Kd);
        plant = std::make_unique<FirstOrderPlant>(tau);
        previousTime = 0.0;
        plantOutput = 0.0;

        settle.emplace(*this, "PID-PERF-001 settles after setpoint change", settlingTolerance, settlingTime, settleStay_s);
        settle->Signal("PlantOutput");
        stayInBand.emplace(*this, "PID-PERF-002 stays in band once settled");
        stayInBand->Signal("PlantOutput");

        VerifyRequirement("PID-PERF-001");
        VerifyRequirement("PID-PERF-002");
    }

    void RunCyclic(unsigned long long simulationTime_ms) override
    {
        double simulationTime = simulationTime_ms / 1000.0;
        double dt = simulationTime - previousTime;
        previousTime = simulationTime;

        double simulationSetpoint = inputs.GetSafe("Setpoint", 1.0);
        if (simulationTime_ms == 0 || simulationSetpoint != lastSetpoint)
        {
            lastSetpoint = simulationSetpoint;
            setpointChangeTime = simulationTime;
        }

        double error = simulationSetpoint - plantOutput;

        double controlSignal = pid->update(error, dt);
        plantOutput = plant->update(controlSignal, dt);

        // outputs["ControlOutput"] = controlSignal;
        outputs["PlantOutput"] = plantOutput;
        outputs["Error"] = error;

        // Verification
        bool isSettled = simulationTime - setpointChangeTime >= settlingTime;
        // Step 0 records the plant at rest (target 0), so the initial setpoint counts as a change
        (*settle)(plantOutput, simulationTime_ms == 0 ? 0.0 : simulationSetpoint);
        if (isSettled)
        {
            (*stayInBand)(verify::Near(plantOutput, simulationSetpoint, settlingTolerance));
        }
    }
};

int main()
{
    ClosedLoopSimulation simulation("CppPIDSystemSim", 20., 0.01);

    simulation.Simulate();

    return simulation.GetSimulationResult();
}
