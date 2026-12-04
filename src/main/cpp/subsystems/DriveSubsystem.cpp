// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "subsystems/DriveSubsystem.h"
#include "frc/smartdashboard/SmartDashboard.h"

DriveSubsystem::DriveSubsystem() {}

//fieldRelative always true in swervedrive
void DriveSubsystem::Drive(double vx, double vy, double rot, bool fieldRelative) {
  frc::ChassisSpeeds speeds;

  double xSpeedLimit = vx * ModuleConstants::speedMultiplier;
  double ySpeedLimit = vy * ModuleConstants::speedMultiplier;
  
  if (fieldRelative) {
    speeds = frc::ChassisSpeeds::FromFieldRelativeSpeeds(units::meters_per_second_t(xSpeedLimit), units::meters_per_second_t(ySpeedLimit), units::radians_per_second_t(rot), QuestNav::getInstance().getRotation2d());
  }
  else {
    speeds = frc::ChassisSpeeds{units::meters_per_second_t(xSpeedLimit), units::meters_per_second_t(ySpeedLimit), units::radians_per_second_t(rot)};
  }

  auto states = kinematics.ToSwerveModuleStates(speeds);
  kinematics.DesaturateWheelSpeeds(&states, units::meters_per_second_t(ModuleConstants::moduleMaxMPS));

  frontLeft.setDesiredState(states[1]);
  frontRight.setDesiredState(states[3]);
  backLeft.setDesiredState(states[0]);
  backRight.setDesiredState(states[2]);
}

void DriveSubsystem::updateOdometry() {
  odometry.Update(
    QuestNav::getInstance().getRotation2d(), 
    { 
      frontLeft.getPosition(),
      frontRight.getPosition(),
      backLeft.getPosition(),
      backRight.getPosition()
    });
}

//resets origin
void DriveSubsystem::resetOdometry(frc::Pose2d pose) {
  odometry.ResetPosition(
    QuestNav::getInstance().getRotation2d(),
    {
      frontLeft.getPosition(),
      frontRight.getPosition(),
      backLeft.getPosition(),
      backRight.getPosition()
    },
    pose
  );
}

frc::SwerveDrivePoseEstimator<4> DriveSubsystem::getPoseEstimator() {
  return odometry;
}

//gets robot position
frc::Pose2d DriveSubsystem::getPose() {
  return odometry.GetEstimatedPosition();
}

//initializes swerve modules
void DriveSubsystem::initModules() {
  frontLeft.initHardware();
  frontRight.initHardware();
  backLeft.initHardware();
  backRight.initHardware();

  // Front right's steer motor turns the opposite way from its CANcoder (wheel went 60 deg left
  // when commanded 60 deg right). Flip the steer direction before zeroing so the motor's
  // position, which is seeded from the CANcoder, agrees with physical wheel direction.
  frontRight.invertModule(ctre::phoenix6::signals::InvertedValue::CounterClockwise_Positive, true, false);

  frontLeft.zeroModule();
  frontRight.zeroModule();
  backLeft.zeroModule();
  backRight.zeroModule();

  // backRight.invertModule(ctre::phoenix6::signals::InvertedValue::CounterClockwise_Positive, false, true);
  // backLeft.invertModule(ctre::phoenix6::signals::InvertedValue::CounterClockwise_Positive, false, true);
  frontLeft.invertModule(ctre::phoenix6::signals::InvertedValue::CounterClockwise_Positive, false, true);
  frontRight.invertModule(ctre::phoenix6::signals::InvertedValue::CounterClockwise_Positive, false, true);
}

void DriveSubsystem::resetGyro() {
  QuestNav::getInstance().ZeroGyro();
}

bool DriveSubsystem::gyroConnected() {
  return QuestNav::getInstance().isConnected();
}

void DriveSubsystem::stopAllModules() {
  frontLeft.stopModule();
  frontRight.stopModule();
  backLeft.stopModule();
  backRight.stopModule();
}

void DriveSubsystem::AddVisionMeasurement(frc::Pose2d pose, units::second_t timestamp) {
  odometry.AddVisionMeasurement(pose, timestamp);
}

//initializes gyro and sets current gyro situation to zero
void DriveSubsystem::initGyro() {
}