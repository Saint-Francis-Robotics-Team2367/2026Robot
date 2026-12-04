// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <frc2/command/CommandPtr.h>
#include "frc2/command/Commands.h"
#include <frc2/command/button/CommandPS5Controller.h>
#include "frc/smartdashboard/SendableChooser.h"

#include "Constants.h"

#include "subsystems/DriveSubsystem.h"

#include "frc/filter/SlewRateLimiter.h"
#include "frc/MathUtil.h"
#include "frc/smartdashboard/SmartDashboard.h"

class RobotContainer {
 public:
  RobotContainer();

  frc2::CommandPtr GetAutonomousCommand();

  DriveSubsystem drivetrain;

  frc2::CommandPS5Controller driverCtr{0}; //drive controller should be first controller that is plugged in

  frc::SendableChooser<std::string> positionChooser;
  const std::string topTrench = "Top Trench";
  const std::string topBump = "Top Bump";
  const std::string frontHub = "Front Hub";
  const std::string bottomBump = "Bottom Bump";
  const std::string bottomTrench = "Bottom Trench";

  frc::SendableChooser<std::string> allianceChooser;
  const std::string blueAlliance = "Blue Alliance";
  const std::string redAlliance = "Red Alliance";

  frc::Pose2d startPose{0_m, 0_m, 0_rad};
  std::string allianceColor;
  std::string fieldPosition;

  frc::SlewRateLimiter<units::scalar> xLimiter{ControllerConstants::slewRate / 1_s};
  frc::SlewRateLimiter<units::scalar> yLimiter{ControllerConstants::slewRate / 1_s};
  frc::SlewRateLimiter<units::scalar> rotLimiter{ControllerConstants::slewRate / 1_s};

  void ConfigureBindings();
  void InitializeStartPose();
};
