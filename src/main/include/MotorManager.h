#pragma once

#include <frc2/command/SubsystemBase.h>
#include <frc/controller/PIDController.h>
#include <frc/simulation/DCMotorSim.h>
#include <frc/system/plant/DCMotor.h>

#include <rev/SparkFlex.h>
#include <rev/sim/SparkFlexSim.h>

#include <memory>

class MotorManager: public frc2::SubsystemBase {
public:
    MotorManager();
    
public:
    void Reconfig();
    void LoadConfig();

public:
    void Periodic() override;
    void SimulationPeriodic() override;
    void InitSendable(wpi::SendableBuilder &builder) override;
    void InitDashboard();

private:
    int manager_id_;
    std::unique_ptr<rev::spark::SparkFlex> motor_;
    std::unique_ptr<rev::spark::SparkFlex> follower_;
    rev::spark::SparkBaseConfig config_;
    frc::PIDController pid_config_;

private:  // sim
    frc::sim::DCMotorSim model_;
    frc::DCMotor motor_spec_{frc::DCMotor::NeoVortex(1)};
    std::unique_ptr<rev::spark::SparkFlexSim> sim_state_;

private:
    static int num_managers;
};