#pragma once

#include "./devilLib/devils.h"
#include "./autonomous/matchAuto.hpp"
// #include "./autonomous/skillsAuto.hpp"
#include "./autonomous/testingAuto.hpp"
#include "./autonomous/moaSkillsAuto.hpp"
#include "./autonomous/moaSkillsAutoNew.hpp"
#include "./autonomous/matchAuto.hpp"
#include "./autonomous/scuffedRiceLakeAuto.hpp"
#include "./subsystems/liftSystem.hpp"
#include "./subsystems/clawSystem.hpp"
#include "./subsystems/wristSystem.hpp"
#include "./subsystems/grabberSystem.hpp"
#include "./subsystems/intakeSystem.hpp"
#include "./subsystems/scoreTask.hpp"
#include "devilLib/chassis/swerveConstants.hpp"
#include "devilLib/odom/swerveOdom2.hpp"
#include "devilLib/vexbridge/VBOdom.hpp"

pros::ADILed strip('G', 15);

namespace devils
{
    struct BlazeRobot : Robot
    {
        Ports ports = Ports(Ports::Robot::BLAZE);

        // Swerve Modules
        SmartMotorGroup frontLeftMotorA = SmartMotorGroup("FrontLeftMotorA", {4});
        SmartMotorGroup frontLeftMotorB = SmartMotorGroup("FrontLeftMotorB", {3});
        SmartMotorGroup frontRightMotorA = SmartMotorGroup("FrontRightMotorA", {16});
        SmartMotorGroup frontRightMotorB = SmartMotorGroup("FrontRightMotorB", {17});
        SmartMotorGroup backLeftMotorA = SmartMotorGroup("BackLeftMotorA", {2});
        SmartMotorGroup backLeftMotorB = SmartMotorGroup("BackLeftMotorB", {1});
        SmartMotorGroup backRightMotorA = SmartMotorGroup("BackRightMotorA", {18});
        SmartMotorGroup backRightMotorB = SmartMotorGroup("BackRightMotorB", {19});

        ADIAnalogInput frontLeftEncoder = ADIAnalogInput("FrontLeftEncoder", 'A', false);
        ADIAnalogInput frontRightEncoder = ADIAnalogInput("FrontRightEncoder", 'B', true);
        ADIAnalogInput backLeftEncoder = ADIAnalogInput("BackLeftEncoder", 'C', false);
        ADIAnalogInput backRightEncoder = ADIAnalogInput("BackRightEncoder", 'D', false);

        SwerveConstants swerveConstants = SwerveConstants(0, 9.0, 10.5);
        SwerveModule frontLeftModule = SwerveModule(frontLeftMotorA, frontLeftMotorB, frontLeftEncoder, swerveConstants, 0, 2.25);
        SwerveModule frontRightModule = SwerveModule(frontRightMotorA, frontRightMotorB, frontRightEncoder, swerveConstants, 1, 1.7);
        SwerveModule backLeftModule = SwerveModule(backLeftMotorA, backLeftMotorB, backLeftEncoder, swerveConstants, 2, 0.4);
        SwerveModule backRightModule = SwerveModule(backRightMotorA, backRightMotorB, backRightEncoder, swerveConstants, 3, 5.15);
        SwerveChassis swerve = SwerveChassis(
            frontLeftModule, frontRightModule, backLeftModule, backRightModule, swerveConstants, false);

        // Pneumatics
        ADIPneumaticGroup togglesPnematics = ADIPneumaticGroup("TogglePneumatics", {'H'}, false);
        // Motors
        SmartMotorGroup liftMotorsLeft = SmartMotorGroup("LiftMotorsLeft", {6, 8});
        SmartMotorGroup liftMotorsRight = SmartMotorGroup("LiftMotorsRight", {-7, -12});
        SmartMotorGroup topIntakeMotors = SmartMotorGroup("TopIntakeMotors", {20});
        SmartMotorGroup bottomIntakeMotors = SmartMotorGroup("BottomIntakeMotors", {-13});
        SmartMotorGroup throughtakeIntakeMotors = SmartMotorGroup("ThroughtakeIntakeMotors", {11});
        SmartMotorGroup grabberMotors = SmartMotorGroup("GrabberMotors", {10});
        SmartMotorGroup wristMotorGroup = SmartMotorGroup("WristMotorGroup", {9});

        // Sensors

        // Subsystems
        LiftSystem lift = LiftSystem(liftMotorsLeft, liftMotorsRight, 27.0f, 0.7874f);
        WristSystem wrist = WristSystem(wristMotorGroup);
        GrabberSystem grabber = GrabberSystem(grabberMotors);
        IntakeSystem intake = IntakeSystem(topIntakeMotors, bottomIntakeMotors, throughtakeIntakeMotors);
        std::shared_ptr<ScoreTask> scorer = std::make_shared<ScoreTask>(wrist, lift, grabber);

        RotationSensor verticalSensor = RotationSensor("VerticalOdom", -18);
        RotationSensor horizontalSensor = RotationSensor("HorizontalOdom", -19);
        InertialSensor imu = InertialSensor("IMU", 14);

        std::shared_ptr<LedManager> led = std::make_shared<LedManager>('G', 15, 0x0000FF);
        std::shared_ptr<LedManager> led2 = std::make_shared<LedManager>('E', 13, 0x0000FF);

        std::shared_ptr<SwerveOdometry2> odometry = std::make_shared<SwerveOdometry2>(
            swerve,
            swerveConstants);

        // Displays
        // std::shared_ptr<DevilBotsDisplay> devilBotsDisplay = std::make_shared<DevilBotsDisplay>();
        std::shared_ptr<ToastDisplay> toastDisplay = std::make_shared<ToastDisplay>();

        // Vexbridge (yikes)
        VEXBridge bridge = VEXBridge();
        VBValue<float> odoXPos = VBValue("X", 0.0f);
        VBValue<float> odoYPos = VBValue("Y", 0.0f);
        VBValue<float> odoHeading = VBValue("Heading", 0.0f);

        VBValue<float> currentLiftPosition = VBValue("LiftPosition", 0.0f);
        VBValue<float> targetLiftPosition = VBValue("LiftTarget", 0.0f);
        VBValue<float> liftError = VBValue("Lift Error", 0.0f);

        // VBOdom odom = VBOdom("swodo", odometry);

        BlazeRobot()
        {
            imu.calibrate();

            odometry->useIMU(&imu);
            odometry->start();

            // devilBotsDisplay->start();
            toastDisplay->start();

            led->start();
            led2->start();

            constexpr auto joystickOptions = ControllerAxis::Options{
                .deadzone = 0.05f,       // <-- Minimum input to register
                .startingValue = 0.075f, // <-- Jumps to 15% to overcome motor friction
                .exponent = 1.0f         // <-- Cubes the input for finer control at low speeds
            };
            // Drive controls
            mainController.leftX.setOptions(joystickOptions);
            mainController.leftY.setOptions(joystickOptions);
            mainController.rightX.setOptions(joystickOptions);
            mainController.rightY.setOptions(joystickOptions);
            // Lift controls
            mainController.l1.setMode(ControllerButton::JUST_PRESSED);
            mainController.l2.setMode(ControllerButton::JUST_PRESSED);

            mainController.left.setMode(ControllerButton::JUST_PRESSED);
            // mainController.down.setMode(ControllerButton::JUST_PRESSED);
            // mainController.up.setMode(ControllerButton::JUST_PRESSED);

            mainController.r1.setMode(ControllerButton::JUST_PRESSED);
            mainController.r2.setMode(ControllerButton::JUST_PRESSED);
            mainController.b.setMode(ControllerButton::JUST_PRESSED);
            mainController.x.setMode(ControllerButton::JUST_PRESSED);

            mainController.a.setMode(ControllerButton::JUST_PRESSED);

            // Field centric button
            // mainController.left.setMode(ControllerButton::JUST_PRESSED);

            // wristMotorGroup.setBrakeMode(MOTOR_BRAKE_HOLD);
            // led->thomas_shelby();
            // led2->thomas_shelby();
            // led->sigma();
            // led2->sigma();

            lift.calibrateLift();
            scorer->start();
        }

        void autonomous() override
        {
            imu.waitUntilDoneCalibrated();
            // MoaSkillsAutoNew::run(swerve, *odometry.get(), lift, claw, true);
            MatchAuto::run(swerve, lift, wrist, grabber, intake, togglesPnematics, *odometry.get());
            // TestingAuto::run(swerve, *odometry.get());
        }

        void opcontrol() override
        {
            // pros::ADILed strip1('G', 15);
            // pros::ADILed strip2('E', 13);

            led->startAnim();
            led2->startAnim();

            // Stop autonomous
            AutoStep::stopAll();
            // True to not run the outtake or intake
            bool testQuietly = false;

            // Loop
            while (true)
            {
                // Take Controller Inputs
                const float leftY = -mainController.leftY;
                const float leftX = -mainController.leftX;
                const float rightY = mainController.rightY;
                const float rightX = mainController.rightX;

                // Lift inputs
                bool upOnePinButton = mainController.r1;
                bool downOnePinButton = mainController.r2;
                // bool maxHeightButton = mainController.x;
                bool minHeightButton = mainController.b;

                bool toggleButton = mainController.x;
                bool plantButton = mainController.down;

                // grabber inputs
                bool grabberOutButton = mainController.up;

                // Wrist inputs
                bool wristUp = mainController.l1;
                bool wristDown = mainController.l2;

                bool resetFieldCentricButton = mainController.left;
                bool scoreButton = mainController.a;

                bool intakeInButton = mainController.y;
                bool intakeButton = mainController.right;

                // Testing flag to make things nicer while working on other things
                if (!testQuietly)
                {
                    if (intakeInButton)
                    {
                        intake.matchLoad(1.0f);
                        wrist.setTarget(-1);
                    }
                    else if (intakeButton)
                    {
                        intake.runIntake(1);
                        wrist.setTarget(-1);
                    }
                    else
                    {
                        intake.runIntake(rightY);
                    }
                }

                // Drive the robot with the left joystick
                // Turn the robot with the right joystick
                // Drive the robot
                // Plant if we aren't moving
                if (leftY == 0 && leftX == 0 && rightX == 0)
                {
                    // swerve.plant();
                    // swerve.move(0, 0, 0);
                    swerve.home();
                }
                else
                {
                    // swerve.move(leftY, leftX, rightX); // aiden controls
                    swerve.move(leftY, rightX / 2, leftX); // normal controls

                    // swerve.moveFieldCentric(leftY, rightX, leftX, heading);
                }
                // swerve.home();

                if (resetFieldCentricButton)
                {
                    swerve.calibrateFieldCentric();
                }

                if (scorer->getIsScore() == false)
                {
                    if (upOnePinButton)
                    {
                        if (lift.getTargetPosition() == 0.0f)
                            wrist.setTarget(0);
                        lift.moveToPosition(lift.getTargetPosition() + lift.pinsToInches(1)); // Move up one pin
                    }
                    else if (downOnePinButton)
                        lift.moveToPosition(lift.getTargetPosition() + lift.pinsToInches(-1)); // Move down one pin
                    // else if (maxHeightButton)
                    //     lift.moveToPosition(lift.getMaxHeight()); // Move to max height (in pins)
                    else if (minHeightButton)
                        lift.moveToPosition(0.0f); // Move to min height (in pins)

                    // Fine tweak the lift position with the right joystick
                    // lift.globalLiftOffset += rightY * 0.05;

                    // Testing flag to not run motors all the time
                    if (!testQuietly)
                    {
                        // run grabber
                        if (grabberOutButton)
                            grabber.moveGrabber(-1);
                        else
                            grabber.moveGrabber(0.75f);
                    }

                    if (toggleButton)
                    {
                        togglesPnematics.setExtended(!togglesPnematics.getExtended());
                    }

                    // Should more efficiently move the wrist
                    if (wristUp)
                    {
                        wrist.setTarget(wrist.targetState + 1);
                        // prevent objects from clipping when placed in grabber by intake
                        if (lift.getTargetPosition() <= 1.0f)
                        {
                            if (wrist.getTargetState() > -1)
                            {
                                printf("wrist position: %f\n", wrist.getTargetState());
                                wrist.setTarget(0);
                                lift.moveToPosition(lift.pinsToInches(1));
                            }
                        }
                    }
                    else if (wristDown)
                    {
                        // if (wrist.getTargetState() - 1 < 0 && lift.getTargetPosition() >= 1.0f)
                        //     wrist.setTarget(wrist.targetState); // prevent wrist from going to down position when lift is raised

                        wrist.setTarget(wrist.targetState - 1);
                    }

                    // Moves the wrist to the up position whenever the lift is going up
                    // if (lift.getTargetPosition() > lift.getAveragePosition())
                    //     wrist.moveUp();
                }

                // if(wristUp){
                //     wrist.moveUp();
                // }
                // if(wristNeutral){
                //     wrist.moveNeutral();
                // }
                // if(wristDown){
                //     wrist.moveDown();
                // }

                if (scoreButton)
                {
                    // scorer.setState(ScoreSystem::State::SCORING);
                    scorer->setIsScore(!scorer->getIsScore());
                }

                if (plantButton)
                {
                    swerve.plant();
                }

                wrist.update();
                // printf("Wrist target position: %f\n", wrist.getTargetPosition());

                lift.update();

                grabber.update();

                // Odo telemetry for tuning (vbOdom is curretly broken)
                odoXPos.set(odometry->getPose().x);
                odoYPos.set(odometry->getPose().y);
                odoHeading.set(odometry->getPose().rotation);

                currentLiftPosition.set(lift.getAveragePosition());
                targetLiftPosition.set(lift.getTargetPosition());
                liftError.set(lift.getError());

                // strip1.set_all(0x0000FF);
                // strip2.set_all(0x0000FF);

                // Delay to prevent the CPU from being overloaded
                pros::delay(10);
            }
        }

        void disabled() override
        {
            // Stop the robot
            swerve.stop();

            // Stop autonomousMain
            AutoStep::stopAll();
        }
    };
}
