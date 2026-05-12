## Individual Component - Arfeen

### File 1: `ConceptAprilTagOptimizeExposure.java`

**Code Snippet (Full File):**

```java
/* Copyright (c) 2023 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY\"S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * \"AS IS\" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.robotcontroller.external.samples;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.concurrent.TimeUnit;

/*
 * This OpMode determines the best Exposure for minimizing image motion-blur on a Webcam
 * Note that it is not possible to control the exposure for a Phone Camera, so if you are using a Phone for the Robot Controller
 * this OpMode/Feature only applies to an externally connected Webcam
 *
 * The goal is to determine the smallest (shortest) Exposure value that still provides reliable Tag Detection.
 * Starting with the minimum Exposure and maximum Gain, the exposure is slowly increased until the Tag is
 * detected reliably from the likely operational distance.
 *
 *
 * The best way to run this optimization is to view the camera preview screen while changing the exposure and gains.
 *
 * To do this, you need to view the RobotController screen directly (not from Driver Station)
 * This can be done directly from a RC phone screen (if you are using an external Webcam), but for a Control Hub you must either plug an
 * HDMI monitor into the Control Hub HDMI port, or use an external viewer program like ScrCpy (https://scrcpy.org/)
 *
 * Use Android Studio to Copy this Class, and Paste it into the TeamCode/src/main/java/org/firstinspires/ftc/teamcode folder.
 * Remove or comment out the @Disabled line to add this OpMode to the Driver Station OpMode list.
 */

@TeleOp(name=\"Optimize AprilTag Exposure\", group = \"Concept\")
@Disabled
public class ConceptAprilTagOptimizeExposure extends LinearOpMode
{
    private VisionPortal visionPortal = null;        // Used to manage the video source.
    private AprilTagProcessor aprilTag;              // Used for managing the AprilTag detection process.
    private int     myExposure  ;
    private int     minExposure ;
    private int     maxExposure ;
    private int     myGain      ;
    private int     minGain ;
    private int     maxGain ;

    boolean thisExpUp = false;
    boolean thisExpDn = false;
    boolean thisGainUp = false;
    boolean thisGainDn = false;

    boolean lastExpUp = false;
    boolean lastExpDn = false;
    boolean lastGainUp = false;
    boolean lastGainDn = false;
    @Override public void runOpMode()
    {
        // Initialize the Apriltag Detection process
        initAprilTag();

        // Establish Min and Max Gains and Exposure.  Then set a low exposure with high gain
        getCameraSetting();
        myExposure = Math.min(5, minExposure);
        myGain = maxGain;
        setManualExposure(myExposure, myGain);

        // Wait for the match to begin.
        telemetry.addData(\"Camera preview on/off\", \"3 dots, Camera Stream\");
        telemetry.addData(\">\", \"Touch START to start OpMode\");
        telemetry.update();
        waitForStart();

        while (opModeIsActive())
        {
            telemetry.addLine(\"Find lowest Exposure that gives reliable detection.\");
            telemetry.addLine(\"Use Left bump/trig to adjust Exposure.\");
            telemetry.addLine(\"Use Right bump/trig to adjust Gain.\n\");

            // Display how many Tags Detected
            List<AprilTagDetection> currentDetections = aprilTag.getDetections();
            int numTags = currentDetections.size();
            if (numTags > 0 )
                telemetry.addData(\"Tag\", \"####### %d Detected  ######\", currentDetections.size());
            else
                telemetry.addData(\"Tag\", \"----------- none - ----------\");

            telemetry.addData(\"Exposure\",\"%d  (%d - %d)\", myExposure, minExposure, maxExposure);
            telemetry.addData(\"Gain\",\"%d  (%d - %d)\", myGain, minGain, maxGain);
            telemetry.update();

            // check to see if we need to change exposure or gain.
            thisExpUp = gamepad1.left_bumper;
            thisExpDn = gamepad1.left_trigger > 0.25;
            thisGainUp = gamepad1.right_bumper;
            thisGainDn = gamepad1.right_trigger > 0.25;

            // look for clicks to change exposure
            if (thisExpUp && !lastExpUp) {
                myExposure = Range.clip(myExposure + 1, minExposure, maxExposure);
                setManualExposure(myExposure, myGain);
            } else if (thisExpDn && !lastExpDn) {
                myExposure = Range.clip(myExposure - 1, minExposure, maxExposure);
                setManualExposure(myExposure, myGain);
            }

            // look for clicks to change the gain
            if (thisGainUp && !lastGainUp) {
                myGain = Range.clip(myGain + 1, minGain, maxGain );
                setManualExposure(myExposure, myGain);
            } else if (thisGainDn && !lastGainDn) {
                myGain = Range.clip(myGain - 1, minGain, maxGain );
                setManualExposure(myExposure, myGain);
            }

            lastExpUp = thisExpUp;
            lastExpDn = thisExpDn;
            lastGainUp = thisGainUp;
            lastGainDn = thisGainDn;

            sleep(20);
        }
    }

    /**
     * Initialize the AprilTag processor.
     */
    private void initAprilTag() {
        // Create the AprilTag processor by using a builder.
        aprilTag = new AprilTagProcessor.Builder().build();

        // Create the WEBCAM vision portal by using a builder.
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, \"Webcam 1\"))
                .addProcessor(aprilTag)
                .build();
    }

    /*
        Manually set the camera gain and exposure.
        Can only be called AFTER calling initAprilTag();
        Returns true if controls are set.
     */
    private boolean    setManualExposure(int exposureMS, int gain) {
        // Ensure Vision Portal has been setup.
        if (visionPortal == null) {
            return false;
        }

        // Wait for the camera to be open
        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            telemetry.addData(\"Camera\", \"Waiting\");
            telemetry.update();
            while (!isStopRequested() && (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING)) {
                sleep(20);
            }
            telemetry.addData(\"Camera\", \"Ready\");
            telemetry.update();
        }

        // Set camera controls unless we are stopping.
        if (!isStopRequested())
        {
            // Set exposure.  Make sure we are in Manual Mode for these values to take effect.
            ExposureControl exposureControl = visionPortal.getCameraControl(ExposureControl.class);
            if (exposureControl.getMode() != ExposureControl.Mode.Manual) {
                exposureControl.setMode(ExposureControl.Mode.Manual);
                sleep(50);
            }
            exposureControl.setExposure((long)exposureMS, TimeUnit.MILLISECONDS);
            sleep(20);

            // Set Gain.
            GainControl gainControl = visionPortal.getCameraControl(GainControl.class);
            gainControl.setGain(gain);
            sleep(20);
            return (true);
        } else {
            return (false);
        }
    }

    /*
        Read this camera\"s minimum and maximum Exposure and Gain settings.
        Can only be called AFTER calling initAprilTag();
     */
    private void getCameraSetting() {
        // Ensure Vision Portal has been setup.
        if (visionPortal == null) {
            return;
        }

        // Wait for the camera to be open
        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            telemetry.addData(\"Camera\", \"Waiting\");
            telemetry.update();
            while (!isStopRequested() && (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING)) {
                sleep(20);
            }
            telemetry.addData(\"Camera\", \"Ready\");
            telemetry.update();
        }

        // Get camera control values unless we are stopping.
        if (!isStopRequested()) {
            ExposureControl exposureControl = visionPortal.getCameraControl(ExposureControl.class);
            minExposure = (int)exposureControl.getMinExposure(TimeUnit.MILLISECONDS) + 1;
            maxExposure = (int)exposureControl.getMaxExposure(TimeUnit.MILLISECONDS);

            GainControl gainControl = visionPortal.getCameraControl(GainControl.class);
            minGain = gainControl.getMinGain();
            maxGain = gainControl.getMaxGain();
        }
    }
}
```

**Manual Calculations for `runOpMode()` method:**

*   **Lines of Code (LOC):** 143 (from `cloc` analysis)

*   **Cyclomatic Complexity (CC):**
    *   Start with 1 (for the method itself).
    *   `while (opModeIsActive())`: +1
    *   `if (numTags > 0)`: +1
    *   `if (thisExpUp && !lastExpUp)`: +1
    *   `else if (thisExpDn && !lastExpDn)`: +1
    *   `if (thisGainUp && !lastGainUp)`: +1
    *   `else if (thisGainDn && !lastGainDn)`: +1
    *   **Total CC = 1 + 1 + 1 + 1 + 1 + 1 + 1 = 7**

*   **Cognitive Complexity (Step-by-step calculation for `runOpMode()`):**
    *   `runOpMode()`: Base = 0
    *   `while (opModeIsActive())`: +1 (nesting level 1)
        *   `if (numTags > 0)`: +1 (nesting level 2)
        *   `if (thisExpUp && !lastExpUp)`: +1 (nesting level 2)
        *   `else if (thisExpDn && !lastExpDn)`: +1 (nesting level 2)
        *   `if (thisGainUp && !lastGainUp)`: +1 (nesting level 2)
        *   `else if (thisGainDn && !lastGainDn)`: +1 (nesting level 2)
    *   **Total Cognitive Complexity = 0 + 1 + 1 + 1 + 1 + 1 + 1 = 6**

*   **Comment Density:**
    *   Total Lines of Code (including comments and blanks): 246
    *   Code Lines (from cloc): 143
    *   Comment Lines (from cloc): 76
    *   Blank Lines (from cloc): 27
    *   **Comment Density = (Comment Lines / Total Lines) * 100 = (76 / 246) * 100 ≈ 30.89%**

**Interpretation (1-2 paragraphs):**

The `runOpMode()` method in `ConceptAprilTagOptimizeExposure.java` presents a moderate level of complexity, with a Cyclomatic Complexity of 7 and a Cognitive Complexity of 6. This is primarily due to the nested conditional logic involved in adjusting exposure and gain settings based on gamepad input and AprilTag detection status. The method continuously monitors gamepad buttons to increment or decrement exposure and gain, and it updates telemetry to provide feedback to the user. While the logic is functional, the repeated `if-else if` structures contribute to the cognitive load, making it slightly harder to grasp at a glance compared to simpler, linear methods.

Observed risks include potential for off-by-one errors in the `Range.clip` operations or issues with gamepad input debouncing, although the current implementation seems robust. The technical debt implications are minor; the code is generally clear, but refactoring the input handling into a separate helper method could reduce the `runOpMode()`\"s cognitive complexity further. Maintenance concerns would involve ensuring the exposure and gain adjustments remain effective across different camera models and lighting conditions, and that the gamepad input logic correctly captures user intent without being overly sensitive or unresponsive. The comment density of approximately 30.89% is reasonable, providing context for the various sections of the code.

