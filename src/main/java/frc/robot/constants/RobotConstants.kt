package frc.robot.constants

import edu.wpi.first.units.Units
import frc.robot.generated.TunerConstants


class RobotConstants{

    companion object RobotProperties{

         val MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.`in`(Units.MetersPerSecond) // kSpeedAt12Volts desired top speed;
         val MaxAngularRate = Units.RotationsPerSecond.of(0.75).`in`(Units.RadiansPerSecond) // 3/4 of a rotation per second max angular velocity;

        //Control how aggresively the robot moves.
        val kp = 0.3
    }
}