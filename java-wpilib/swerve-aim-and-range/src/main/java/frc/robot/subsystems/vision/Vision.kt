package frc.robot.subsystems.vision

import edu.wpi.first.networktables.NetworkTable
import edu.wpi.first.networktables.NetworkTableInstance
import edu.wpi.first.units.Units
import edu.wpi.first.wpilibj.DriverStation
import frc.robot.constants.RobotConstants
import frc.robot.constants.RobotConstants.robotProperties.kpSpeed
import frc.robot.constants.VisionConstants
import frc.robot.subsystems.drivetrain.Drivetrain
import kotlin.math.abs

class Vision{
/**
*  This fuction calculates the distance from the limelight to the coral via trigonometry.
* By substracting [VisionConstants.limelightValues.limelightHeight] to the [VisionConstants.coralValues.UprightCoralHeight] and dividing it to the tan
* of the angle towards the coral, angle defined by adding the [VisionConstants.limelightValues.limelightMountingAngle] and the tx value given by the limelight helper
* the fuction is able to return in a double the distance from the limelight to the coral.
* @return distance to coral as a double
* */

    fun getDistance() : Double{
         var coralAngleToLimelight = LimelightHelpers.getTX("limelight-front")
         var angleToCoral = VisionConstants.limelightValues.limelightMountingAngle + coralAngleToLimelight

        var trueCoralHeight = VisionConstants.coralValues.UprightCoralHeight - VisionConstants.limelightValues.limelightHeight

        /**Since  the angle of the limelight and the lenght of the adjecent catet are known,
        *we can use geometry to get the lenght of the hypotenuse, AKA distance between limelight
        * and coral.
        * */
        var distance = trueCoralHeight/Math.tan(Math.toRadians(angleToCoral))

        return distance

        }
    /**
    * Returns a target rotational velocity by verifying if the coral
    * is aligned by checking if the angle respetive to the coral does not exceed
    * the set tolerance in [VisionConstants.limelightValues.alignTolerance] and if it does,
    * returning a target rotation towards the coral. Otherwise setting the target rotation to 0.
    * @Return 0 if angle is within range or +- rotational speed depending on the coral location.
    * */

    fun assistAlign() : Double{
        var angleToCoral = LimelightHelpers.getTX("limelight-front")
        var targetRotation :Double

        if (abs(angleToCoral) > (VisionConstants.limelightValues.alignTolerance + VisionConstants.limelightValues.alignToleranceRange) && abs(angleToCoral) < (VisionConstants.limelightValues.alignTolerance - VisionConstants.limelightValues.alignToleranceRange)){
            targetRotation = 0.0
        }else {
            targetRotation = angleToCoral * RobotConstants.robotProperties.kpSpeed
        }
        return targetRotation
    }

    /**
     * Works by verifying if the robot is as close as defined in [VisionConstants.limelightValues.approachTolerance]
     * If the camera is not close enough it returns an targetSpeed that decreases as the robot
     * approaches the coral.
     * Once the robot reaches the coral it sets the targetSpeed to 0
     * @return 0 if close enough to the coral, otherwise returns a targetSpeed defined by the distance
     * between the coral and robot.
     * **/

    fun assistApproach() : Double{
        var targetSpeed :Double

        var distance = getDistance()

        if(distance > VisionConstants.limelightValues.approachTolerance){
            targetSpeed = (distance - VisionConstants.limelightValues.approachTolerance) * RobotConstants.robotProperties.kpSpeed
        }else{
            targetSpeed = 0.0
        }

        return targetSpeed

    }

}