package frc.robot.subsystems.vision

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard
import edu.wpi.first.wpilibj2.command.SubsystemBase
import frc.robot.constants.RobotConstants
import frc.robot.constants.VisionConstants
import kotlin.math.abs
import frc.robot.LimelightHelpers
import frc.robot.Robot
import kotlin.math.sign
import kotlin.math.tan

class Vision : SubsystemBase() {
    //Important Variables
    var distanceArea : Double = 0.0
    var coralArea : Double = 0.0
    var previousDistance = 0.0

    var angleToCoral = 0.0

    var targetRotation : Double = 0.0
    var previousAngleToCoral = 0.0



    @Override
    override fun periodic() {

        /**
         * Updating these values constantly so that the robot reactions are live even
         * while moving.
         * */

        angleToCoral = LimelightHelpers.getTX("limelight-left")

         coralArea = LimelightHelpers.getTA("limelight-left")
         distanceArea = VisionConstants.interpolationOfDistance.distanceByArea.get(coralArea)

        SmartDashboard.putNumber("coralArea", coralArea)
        SmartDashboard.putNumber("distanceWithArea", distanceArea)

    }

    /**
     * Calculates the distance with interpolation based  on the
     * relation between ta, the area that the coral
     * takes on the limelight camera, and the distance to the robot.
     * @return The distance towards the detected coral
     * */
    fun getDistanceToCoral() : Double {
        return distanceArea
    }

    /**
     * Checks if the robot is close enough to the coral and if there is a coral.
     * If it stops detecting the coral after trying to approach it, it will keep moving for a little while
     * based on the last time it detected the coral for a few cycles.
     *
     * @return Speed that needs to be driven so that the robot approaches the coral,
     * it returns 0.0 if the is already close enough to the coral
     * */
    fun computeSpeed()  : Double {
        if(getDistanceToCoral() > VisionConstants.limelightValues.approachTolerance && coralArea != 0.0 ) {
            SmartDashboard.putBoolean("MustApproach", true)
            previousDistance = getDistanceToCoral()
            SmartDashboard.putNumber("Previous Distance", previousDistance)
            return (1.0 * RobotConstants.MaxSpeed * RobotConstants.kp)

        }else if(previousDistance > VisionConstants.limelightValues.approachTolerance){
            previousDistance -= 10
            SmartDashboard.putBoolean("MustApproach", true)
            SmartDashboard.putNumber("Previous Distance", previousDistance)
            return (1.0* RobotConstants.MaxSpeed * RobotConstants.kp)
        }else {
            return 0.0

        }
    }

    /**
     * Checks if the angle of the coral is within [VisionConstants.limelightValues.alignTolerance]
     * and if not, it returns a target rotation based on the distance from the center of the coral
     * to the limelight's crosshair, if the distance is not enough to make the robot move, it returns a
     * fixed target rotation.
     * @return a target rotation in Radians towards the center of the coral
     * */
    fun assistAlign() : Double {
        if (abs(angleToCoral) < (VisionConstants.limelightValues.alignTolerance ) && abs(angleToCoral) > (-VisionConstants.limelightValues.alignTolerance) && coralArea != 0.0){
            targetRotation = 0.0
            previousAngleToCoral = angleToCoral
        }else if (abs(previousAngleToCoral) > (VisionConstants.limelightValues.alignTolerance ) && abs(previousAngleToCoral) < (-VisionConstants.limelightValues.alignTolerance)){
            targetRotation = Math.toRadians( -Math.signum(previousAngleToCoral) * Math.max(abs(previousAngleToCoral),30.0) * RobotConstants.MaxAngularRate * RobotConstants.kp)
            previousAngleToCoral = angleToCoral
        }else{
            targetRotation = Math.toRadians( -Math.signum(angleToCoral) * Math.max(abs(angleToCoral),30.0) * RobotConstants.MaxAngularRate * RobotConstants.kp)
        }

        SmartDashboard.putNumber("targetRotation", targetRotation)
        SmartDashboard.putNumber("previousAngleToCoral", previousAngleToCoral)

        return targetRotation
    }



}