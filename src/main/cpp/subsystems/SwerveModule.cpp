#include "subsystems/SwerveModule.h"

//creates drive/steer motors and encoder objects
SwerveModule::SwerveModule(int driveMotorID, int steerMotorID, int encoderID, std::string canBus) : driveMotor(driveMotorID, canBus),
                                                                                                            steerMotor(steerMotorID, canBus),
                                                                                                            encoder(encoderID, canBus) {};

//input is in turns or turns per sec depending on controlType                                                                                                            
void SwerveModule::setMotor(control controlType, MotorType motorType, double input) {
    switch (controlType) {
        case control::VELOCITY:
            if (motorType == MotorType::DRIVE) {
                driveMotor.SetControl(velocityVoltage.WithVelocity(units::turns_per_second_t(input / (0.1016 * M_PI) * ModuleConstants::kDriveGearRatio)).WithSlot(0));
            }
            else {
                steerMotor.SetControl(velocityVoltage.WithVelocity(units::turns_per_second_t(input / (0.1016 * M_PI) * ModuleConstants::kDriveGearRatio)).WithSlot(0));
            }
            break;
        
        case control::POSITION: 
            if (motorType == MotorType::DRIVE) {
                driveMotor.SetControl(positionVoltage.WithPosition(units::turn_t(input)).WithSlot(0));
            }
            else {
                steerMotor.SetControl(positionVoltage.WithPosition(units::turn_t(input)).WithSlot(0));
            }
    }
}

void SwerveModule::stopModule() {
    setMotor(VELOCITY, DRIVE, 0.0);
    setMotor(VELOCITY, STEER, 0.0);
}

void SwerveModule::initHardware() {
    // Drive Configs
    driveConfigs.Slot0.kP = 0.35;   // An error of 1 rotation per second results in [] output
    driveConfigs.Slot0.kI = 0.0;    // An error of 1 rotation per second increases output by [] every second
    driveConfigs.Slot0.kD = 0.0; // A change of 1 rotation per second squared results in []] volts output
    driveConfigs.Slot0.kV = 0.0;   // Falcon 500 is a 500kV motor, 500rpm per V = 8.333 rps per V, 1/8.33 = 0.12 volts / Rotation per second
    driveConfigs.Slot0.kS = 0.00;

    driveConfigs.TorqueCurrent.PeakForwardTorqueCurrent = units::ampere_t(10);
    driveConfigs.TorqueCurrent.PeakReverseTorqueCurrent = units::ampere_t(-10);

    driveConfigs.CurrentLimits.SupplyCurrentLimit = 40.0_A; //breaker limit
    driveConfigs.CurrentLimits.SupplyCurrentLimitEnable = true;

    driveConfigs.CurrentLimits.StatorCurrentLimit = 80.0_A; //motor limit
    driveConfigs.CurrentLimits.StatorCurrentLimitEnable = true;

    driveConfigs.MotorOutput.NeutralMode = ctre::phoenix6::signals::NeutralModeValue::Brake;
    driveConfigs.MotorOutput.Inverted = ctre::phoenix6::signals::InvertedValue::Clockwise_Positive;

    driveConfigs.MotorOutput.PeakForwardDutyCycle = 1.0;  
    driveConfigs.MotorOutput.PeakReverseDutyCycle = -1.0;
    driveMotor.GetConfigurator().Apply(driveConfigs);


    // Steer Configs
    steerConfigs.Slot0.kP = 0.9;   // An error of 1 rotation per second results in [] output
    steerConfigs.Slot0.kI = 0.0;    // An error of 1 rotation per second increases output by [] every second
    steerConfigs.Slot0.kD = 0.0; // A change of 1 rotation per second squared results in []] volts output
    steerConfigs.Slot0.kV = 0.0;   // Falcon 500 is a 500kV motor, 500rpm per V = 8.333 rps per V, 1/8.33 = 0.12 volts / Rotation per second
    steerConfigs.Slot0.kS = 0.00;

    steerConfigs.TorqueCurrent.PeakForwardTorqueCurrent = units::ampere_t(10);
    steerConfigs.TorqueCurrent.PeakReverseTorqueCurrent = units::ampere_t(-10);

    steerConfigs.CurrentLimits.SupplyCurrentLimit = 20.0_A; //breaker limit
    steerConfigs.CurrentLimits.SupplyCurrentLimitEnable = true;

    steerConfigs.CurrentLimits.StatorCurrentLimit = 55.0_A; //motor limit
    steerConfigs.CurrentLimits.StatorCurrentLimitEnable = true;

    steerConfigs.MotorOutput.NeutralMode = ctre::phoenix6::signals::NeutralModeValue::Brake;
    steerConfigs.MotorOutput.Inverted = ctre::phoenix6::signals::InvertedValue::Clockwise_Positive;

    steerConfigs.MotorOutput.PeakForwardDutyCycle = 1.0;  
    steerConfigs.MotorOutput.PeakReverseDutyCycle = -1.0;
    steerMotor.GetConfigurator().Apply(steerConfigs);


    // Encoder
    encoderConfigs.MagnetSensor.WithSensorDirection(ctre::phoenix6::signals::SensorDirectionValue::CounterClockwise_Positive);
    moduleOffset = encoderConfigs.MagnetSensor.MagnetOffset.value();
}

void SwerveModule::invertModule(ctre::phoenix6::signals::InvertedValue value, bool steer, bool drive) {
    if (steer) {
        steerConfigs.MotorOutput.Inverted = value;
        steerMotor.GetConfigurator().Apply(steerConfigs);
    }
    if (drive) {
        driveConfigs.MotorOutput.Inverted = value;
        driveMotor.GetConfigurator().Apply(driveConfigs);
    }
}

//determines setpoint
void SwerveModule::setDesiredState(frc::SwerveModuleState& state) {
    // Use the steer motor's own sensor as the current angle. The steer PID runs in the motor's
    // frame, so optimizing against the CANcoder instead lets the two disagree whenever the
    // motor was zeroed slightly off, which makes Optimize flip the target by 180 deg repeatedly.
    double currentTurns = steerMotor.GetPosition().GetValueAsDouble() / ModuleConstants::kSteerGearRatio; // wheel turns, unwrapped
    frc::Rotation2d currentAngle{units::turn_t(currentTurns)};

    auto optimizedState = frc::SwerveModuleState::Optimize(state, currentAngle);
    frc::SmartDashboard::PutNumber("encoder pos", encoder.GetAbsolutePosition().GetValueAsDouble());

    // Pick the equivalent target closest to where the module already is, so it never unwinds
    // a full rotation to reach an angle that is only a few degrees away.
    double targetTurns = optimizedState.angle.Radians().value() / MathConstants::TWO_PI;
    double deltaTurns = std::remainder(targetTurns - currentTurns, 1.0);

    setMotor(VELOCITY, DRIVE, optimizedState.speed.value());
    setMotor(POSITION, STEER, (currentTurns + deltaTurns) * ModuleConstants::kSteerGearRatio);
}

frc::SwerveModulePosition SwerveModule::getPosition() {
    double conversionFactor = M_PI * 0.1016 / ModuleConstants::kDriveGearRatio;
    return frc::SwerveModulePosition{units::meter_t(driveMotor.GetPosition().GetValueAsDouble() * conversionFactor),
                                     units::radian_t(encoder.GetAbsolutePosition().GetValueAsDouble() * MathConstants::TWO_PI - moduleOffset)
    };
}

void SwerveModule::zeroModule() {
    // Without waiting, the first read can return 0 before any CAN frame has arrived, which
    // zeroes the steer motor to the wrong angle.
    auto& absSignal = encoder.GetAbsolutePosition();
    absSignal.WaitForUpdate(0.5_s);
    double absPos = absSignal.GetValueAsDouble();
    double corrected = absPos - moduleOffset;

    corrected = std::fmod(corrected, 1.0);
    if (corrected < 0) corrected += 1.0;

    double motorRotations = corrected * ModuleConstants::kSteerGearRatio;

    steerMotor.SetPosition(units::turn_t(motorRotations));
}