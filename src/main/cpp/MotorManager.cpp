#include "MotorManager.h"

#include <frc/RobotBase.h>
#include <frc/system/plant/LinearSystemId.h>
#include <frc/smartdashboard/SmartDashboard.h>

#include <wpi/sendable/SendableBuilder.h>

int MotorManager::num_managers = 0;

MotorManager::MotorManager():
    manager_id_{num_managers++},
    pid_config_{0, 0, 0},
    model_{
        frc::LinearSystemId::DCMotorSystem(frc::DCMotor::NeoVortex(1), 0.001_kg_sq_m, 1),
        motor_spec_}
{
    const auto model = frc::DCMotor::NeoVortex(1);

    config_.Inverted(false);
    config_.SetIdleMode(rev::spark::SparkBaseConfig::kBrake);
    config_.encoder
        .VelocityConversionFactor(1.0/60.0) // per second instead of minute
        .UvwMeasurementPeriod(10 /* ms */)
        .UvwAverageDepth(2)
    ;


    //src: https://docs.revrobotics.com/revlib/spark/closed-loop/feed-forward-control#kv-velocity-gain
    using rev_kv_type = decltype(1_V/1_tps);
    config_.closedLoop
        .feedForward.kV(rev_kv_type{12_V/model.freeSpeed}.value())
                    .kS(0.0)
    ;

    config_.VoltageCompensation(12);

    InitDashboard();
}

void MotorManager::Reconfig() {
    config_.closedLoop.P(pid_config_.GetP());
    config_.closedLoop.I(pid_config_.GetI());
    config_.closedLoop.D(pid_config_.GetD());
    config_.closedLoop.IZone(pid_config_.GetIZone());

    if (motor_)
        motor_->Configure(
            config_,
            rev::ResetMode::kNoResetSafeParameters,
            rev::PersistMode::kPersistParameters
        );
}

void MotorManager::LoadConfig() {
}

void MotorManager::Periodic() {
}

void MotorManager::SimulationPeriodic() {
    if (!sim_state_) return;

    sim_state_->SetBusVoltage(12);
    const auto output = sim_state_->GetAppliedOutput();

    model_.SetInputVoltage(output*12_V);
    model_.Update(20_ms);
    sim_state_->iterate(
        units::turns_per_second_t{model_.GetAngularVelocity()}.value(),
        12, 0.02
    );
}

void MotorManager::InitSendable(wpi::SendableBuilder &builder) {
    builder.SetSmartDashboardType("NeoVortexConfigurer");
    builder.SetSafeState([this] {
        if (motor_) motor_->StopMotor();
    });
    builder.SetActuator(true);
    builder.AddIntegerProperty("id",
        [this] {if (motor_) return motor_->GetDeviceId(); else return -1;},
        [this] (int64_t id) {
            motor_ = std::make_unique<rev::spark::SparkFlex>(
                id, rev::spark::SparkFlex::MotorType::kBrushless);
            Reconfig();
            if constexpr (frc::RobotBase::IsSimulation()) {
                sim_state_ = std::make_unique<rev::spark::SparkFlexSim>(motor_.get(), &motor_spec_);
            }
        }
    );
    builder.AddDoubleProperty("config/p",
        [this] {return pid_config_.GetP();},
        [this](double val) {pid_config_.SetP(val); Reconfig();}
    );
    builder.AddDoubleProperty("config/i",
        [this] {return pid_config_.GetI();},
        [this](double val) {pid_config_.SetI(val); Reconfig();}
    );
    builder.AddDoubleProperty("config/d",
        [this] {return pid_config_.GetD();},
        [this](double val) {pid_config_.SetD(val); Reconfig();}
    );
    builder.AddDoubleProperty("config/izone",
        [this] {return pid_config_.GetIZone();},
        [this](double val) {pid_config_.SetIZone(val); Reconfig();}
    );
    builder.AddDoubleProperty("run/setpoint",
        [this] {if (motor_) return motor_->GetClosedLoopController().GetSetpoint(); else return 0.0;},
        [this](double val) {if (motor_) motor_->GetClosedLoopController().SetSetpoint(val, rev::spark::SparkFlex::ControlType::kVelocity);}
    );
    builder.AddDoubleProperty("telemetry/output_voltage",
        [this] {if (motor_) return motor_->GetAppliedOutput()*12; else return 0.0;}, nullptr);
    builder.AddDoubleProperty("telemetry/current",
        [this] {if (motor_) return motor_->GetOutputCurrent(); else return 0.0;}, nullptr);
    builder.AddDoubleProperty("telemetry/velocity",
        [this] {if (motor_) return motor_->GetEncoder().GetVelocity(); else return 0.0;}, nullptr);
    builder.AddDoubleProperty("telemetry/temperature",
        [this] {if (motor_) return motor_->GetMotorTemperature(); else return 0.0;}, nullptr);
}

void MotorManager::InitDashboard() {
    const auto manager_key = fmt::format("manager_{}", manager_id_);

    frc::SmartDashboard::PutData(manager_key, this);
}
