package frc.robot.constants

import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap

class VisionConstants{
    object limelightValues{
        var alignTolerance = 4.0
        var approachTolerance = 26.0
    }

    object interpolationOfDistance{
        val distanceByArea = InterpolatingDoubleTreeMap()

        /**
         * First Value is area and the second is distance
         * */
        init {
            distanceByArea.put(35.0, 10.0)
            distanceByArea.put(18.0, 20.0)
            distanceByArea.put(10.0, 30.0)
            distanceByArea.put(7.7, 40.0)
            distanceByArea.put(4.8, 50.0)
            distanceByArea.put(3.7, 60.0)
            distanceByArea.put(3.1, 72.0)
        }

    }



}