package frc.robot.constants

class VisionConstants{
    //Distance from the floor to the center of the coral
    object coralValues{
        val UprightCoralHeight = 0.3
    }

    object limelightValues{
        //Distance from the lens limelight to the floor
        val limelightHeight = 3
        //Difference in angle between limelight and being perfectly vertical
        var limelightMountingAngle = 20

        var alignTolerance = 0.05
        var alignToleranceRange = 0.02

        var approachTolerance = 1



    }

}