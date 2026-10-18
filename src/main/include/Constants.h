// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <cmath>
#include <numbers>
#include "frc2/command/Commands.h"
#include "frc2/command/CommandPtr.h"
#include "subsystems/vision/QuestNav.h"

/**
 * The Constants header provides a convenient place for teams to hold robot-wide
 * numerical or boolean constants.  This should not be used for any other
 * purpose.
 *
 * It is generally a good idea to place constants into subsystem- or
 * command-specific namespaces within this header, which can then be used where
 * they are needed.
 */


 //refer with [namespace]::[varname]

namespace ModuleConstants {
    static constexpr double kDriveGearRatio = 5.357142857142857; // L3+
    static constexpr double kSteerGearRatio = 21.428571428571427; // 150/7:1
    static constexpr double kWheelRadius = 2.0; // inches
    static constexpr double kWheelDiameter = 4.0; // inches
    static constexpr double moduleMaxMPS = 5.2154328; //meters per second
    static constexpr double moduleMaxRot = 2.0; // rad

    static constexpr double speedMultiplier = 0.75;
}

namespace MathConstants {
    static constexpr double TWO_PI = M_PI * 2;
}

namespace HardwareIDs { 
    static constexpr int FLsteerID = 7; 
    static constexpr int FLdriveID = 8; 
    static constexpr int FLencoderID = 9; 
    
    static constexpr int FRsteerID = 11;
    static constexpr int FRdriveID = 10;
    static constexpr int FRencoderID = 12;

    static constexpr int BLsteerID = 5; 
    static constexpr int BLdriveID = 4; 
    static constexpr int BLencoderID = 0; 

    static constexpr int BRsteerID = 1; 
    static constexpr int BRdriveID = 2; 
    static constexpr int BRencoderID = 3; 

    // static constexpr int pigeonID = 0;
}


namespace ControllerConstants {
    static constexpr double deadband = 0.05; //prevents joystick drift
    static constexpr double slewRate = 5.2;
}


namespace ShooterConstants {
    static constexpr double SHOOTERWHEELDIAMETER = 0.1; // in meters
    static constexpr double GRAVITY = 9.81;
    static constexpr double PI = M_PI;
    static constexpr double SHOOTEREFFICIENCY = 0.60;
    static constexpr double motorGearRatio = 116.8831;
    static constexpr double shooterTurnRatio = 1.0;

    // CAN IDs
    static constexpr int ShooterID = 36; // Wheel
    static constexpr int RackMotorID = 27; // Kraken
    static constexpr int RackEncoderID = 59; // ThroughBore
    static constexpr int FeederID = 21; // Feeder

    // PID Constants Feeder
    static constexpr double FeederP = 0.5;
    static constexpr double FeederI = 0.0;
    static constexpr double FeederD = 0.0;
    static constexpr double FeederV = 0.0;

    // PID Constants Shooter
    static constexpr double FlywheelP = 0.25;
    static constexpr double FlywheelI = 0.0;
    static constexpr double FlywheelD = 0.0;
    static constexpr double FlywheelV = 0.12;
    static constexpr double FlywheelS = 0.1;
    
    // PID Constants Rack
    static constexpr double RackP = 0.2;
    static constexpr double RackI = 0.0;
    static constexpr double RackD = 0.0;
    static constexpr double RackG = 0.01;
}

namespace SpindexerConstants {
    static constexpr int SpindexerMotorID = 23;
    static constexpr double SpindexerP = 0.0;
    static constexpr double SpindexerI = 0.0;
    static constexpr double SpindexerD = 0.0;
    static constexpr double SpindexerV = 0.0;

    static constexpr double spindexerStallCurrent = 30.0; // amps — tune based on observed stall current
    static constexpr double spindexerStallVelocityThreshold = 0.5; // turns/sec — near-zero means stalled
}

namespace IntakeConstants {
    static constexpr int backLeftIntakeID = 38; // negative
    static constexpr int backRightIntakeID = 34; // positive
    static constexpr int intakeRollerID = 41;
}

namespace TurretConstants {
    static constexpr int turretEncoderID = 60;
    static constexpr int turretMotorID = 42;
    static constexpr double turretTurnRatio = 1.0;

    //TURRET CONSTANTS
    //need to tune
    // Turret PID gains (tuned for smoother vision tracking)
    static constexpr double turretkP = 0.75;
    static constexpr double turretkI = 0.0;
    static constexpr double turretkD = 0.15;

    static constexpr double turretPulleyRatio = 49.2; //big wheel to small wheel (encoder) ratio
    static constexpr double turretTbRatio = 8.77778;
    static constexpr double turretMaxAngle = 950.0; // deg, mechanical hard limit
    static constexpr double turretDeadband = 0.1;

    static constexpr int turretNoTagResetThreshold = 50; // in frames

    // Manual (no-vision) shoot: turret is limited to +/- this many degrees from
    // wherever the turret sat when the robot booted, since we have no tag to trust.
    static constexpr double manualTurretRange = 45.0; // deg
    static constexpr double manualTurretStep = 0.5;   // deg per scheduler loop while D-pad held
}

namespace ManualShootConstants {
    // Generic no-Limelight shot. Spindexer waits until the flywheel reaches
    // flywheelReadyFraction of this RPM before feeding.
    static constexpr double flywheelRPM = 2000.0;
    static constexpr double flywheelReadyFraction = 0.95;
    static constexpr double spindexerRPM = 6250.0;

    static constexpr double startingHoodAngle = 45.0; // deg
    static constexpr double hoodStep = 0.5;           // deg per scheduler loop while D-pad held
    static constexpr double hoodMinAngle = 31.0;      // deg, matches setHoodPosition's limits
    static constexpr double hoodMaxAngle = 68.0;      // deg, resting/max angle

    // The hood angle convention is unverified on hardware: if a larger angle number
    // actually aims the hood LOWER, flip this to false so D-pad Up still raises it.
    static constexpr bool hoodUpIncreasesAngle = true;

    // Flywheel sign is genuinely ambiguous in this codebase: the R2 auto-shot commands
    // a NEGATIVE RPM while the Cross/Square manual shots command POSITIVE. Only one
    // direction actually shoots. Set to +1.0 to match Cross (same 2000 RPM manual shot
    // this sequence is modeled on); flip to -1.0 if it turns out R2 has it right.
    // The 95%-ready check uses getShooterVelocity(), which is absolute, so it holds
    // either way.
    static constexpr double flywheelDirection = 1.0;
}

namespace PoseConstants {
    static constexpr double BluehubX = 4.625594;         // meters (182.11 inches)
    static constexpr double RedhubX = 4.625594 + 7.2898; // meters (469.11 inches)
    static constexpr double hubPoseY = 4.034790;         // meters (158.85 inches)

    static constexpr double alliancePoseOffset = 8.4836; // meters (334.0 inches)
}