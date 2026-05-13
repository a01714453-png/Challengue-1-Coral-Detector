package frc.robot.constants

import edu.wpi.first.units.Units


class RobotConstants{

    object identification{
        //The id for all the driving motors inside each swerve module
        val frontRightDrive = 0
        val frontLeftDrive = 0
        val backLeftDrive = 0
        val backRightDrive = 0

        //The ide for all the steering motors inside each swerve module
        val frontRightSteer = 0
        val frontLeftSteer = 0
        val backRightSteer = 0
        val backLeftSteer = 0
    }
    object robotProperties{
        val robotWeight = Units.Kilograms.of(50.8)

        //Proportional Gain, how aggresively the robot will move on the x and y
        val kpSpeed = 0.225
        val kpRot = 0.225
    }
}