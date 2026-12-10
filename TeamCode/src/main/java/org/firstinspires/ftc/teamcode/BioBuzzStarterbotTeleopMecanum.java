package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.aprilTagWebcam;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.index;
import org.firstinspires.ftc.teamcode.subsystems.intake;
import org.firstinspires.ftc.teamcode.subsystems.launcher;

/**
 * driver-controlled opmode with two controllers (PS4 layout)
 *
 * GAMEPAD 1 - DRIVER (movement)
 *   left stick   : drive / strafe          right stick X : rotate
 *   L3 (stick click): toggle slow mode (50% speed)
 *   Square       : jitter (hold) - rapid forward/back shake to un-jam balls
 *   Circle (M1)  : 180 degree snap turn (right stick or jitter cancels it)
 *
 * GAMEPAD 2 - OPERATOR (shooting, intake, index)
 *   R1           : intake                  L1 : outtake
 *   R2           : launcher (flywheel)     L2 : spin index servo (manual, hold)
 *   Triangle tap : flip index direction (manual L2)
 *   Triangle hold >1s : toggle AUTO index mode (controller rumbles)
 *   Circle (M1) hold : jitter + launch together, both controllers rumble; the index waits for
 *                      the flywheel (like auto mode) and then feeds toward the launcher.
 *                      NOTE: this takes over the drivetrain from the driver while held.
 *
 * auto index mode:
 *   intake  -> index spins toward the launcher
 *   launch  -> index waits for the flywheel to reach speed, then spins toward the launcher
 *   outtake -> index spins away from the launcher
 * L2 still works as a manual override in auto mode.
 *
 * priorities: outtake beats intake and launcher; launcher beats intake for the index
 */
@TeleOp(name = "Mec BioBuzz StarterBot Teleop", group = "StarterBot")
public class BioBuzzStarterbotTeleopMecanum extends OpMode {

    private aprilTagWebcam findTag;
    private final drivetrain drivetrain = new drivetrain();
    private final intake intake = new intake();
    private final launcher launcher = new launcher();
    private final index index = new index();

    // gamepad1 state
    private boolean slowMode = false;                 // L3 toggle
    private boolean lastLeftStickButton = false;
    private boolean lastDriverCircle = false;         // 180 snap

    // jitter tuning
    private static final double JITTER_POWER = 0.5;     // 0 to 1, higher = harder shake
    private static final double JITTER_HALF_S = 0.08;   // seconds per direction, lower = faster
    private final ElapsedTime jitterTimer = new ElapsedTime();
    private boolean lastJittering = false;

    // gamepad2 state
    // Circle hold = jitter + launch
    private boolean lastOperatorCircle = false;
    private boolean jitterLaunch = false;
    private final ElapsedTime circleTimer = new ElapsedTime();
    private final ElapsedTime rumbleTimer = new ElapsedTime();

    // index servo modes (Triangle)
    private boolean indexTowardLauncher = true;       // direction used by manual L2
    private boolean autoIndex = false;
    private boolean lastTriangle = false;
    private boolean triangleHoldHandled = false;
    private final ElapsedTime triangleTimer = new ElapsedTime();

    @Override
    public void init() {
        drivetrain.init(hardwareMap);
        drivetrain.initImu(hardwareMap);   // needed for the 180 snap
        intake.init(hardwareMap);
        launcher.init(hardwareMap);
        index.init(hardwareMap);
        findTag=new aprilTagWebcam(drivetrain,31);
        findTag.init(hardwareMap);
        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void loop() {
        // debug: build marker and raw inputs
        telemetry.addData("BUILD", "dual controller v6");
        telemetry.addData("GP1 inputs", "L3=%b Sq=%b Circle=%b",
                gamepad1.left_stick_button, gamepad1.square, gamepad1.circle);
        telemetry.addData("GP2 inputs", "R1=%b R2=%.2f L1=%b L2=%.2f Tri=%b Circle=%b",
                gamepad2.right_bumper, gamepad2.right_trigger,
                gamepad2.left_bumper, gamepad2.left_trigger,
                gamepad2.triangle, gamepad2.circle);

        // operator goes first so the drive code knows whether jitter + launch is active
        updateJitterLaunch();
        updateDriver();
        updateOperator();

        if(gamepad2.x){
            if(!findTag.start) {
                findTag.find();
            }else{
                findTag.stop();
            }
        }

        // telemetry
        telemetry.addData("Slow mode", slowMode ? "ON (GP1 L3 to toggle)" : "off (GP1 L3 to toggle)");
        telemetry.addData("Index mode", autoIndex ? "AUTO" : "manual (GP2 hold Triangle 1s)");
        telemetry.addData("Manual index dir", indexTowardLauncher ? "toward launcher" : "away");
        telemetry.addData("Jitter + launch", jitterLaunch ? "ACTIVE" : "off (GP2 hold Circle)");
        drivetrain.addTelemetry(telemetry);
        intake.addTelemetry(telemetry);
        launcher.addTelemetry(telemetry);
        index.addTelemetry(telemetry);
    }

    /** gamepad2 Circle: hold to jitter + launch. */
    private void updateJitterLaunch() {
        boolean circle = gamepad2.circle;
        if (circle && !lastOperatorCircle) {              // just pressed
            circleTimer.reset();
        }
        lastOperatorCircle = circle;

        if (!circle) {
            jitterLaunch = false;
            return;
        }

        boolean justStarted = !jitterLaunch && circleTimer.seconds() >= robotConstants.CIRCLE_HOLD_S;
        if (justStarted) jitterLaunch = true;

        // buzz on start, then keep buzzing; the driver feels it too because jitter takes over
        if (justStarted || (jitterLaunch && rumbleTimer.seconds() >= robotConstants.RUMBLE_REPEAT_S)) {
            gamepad1.rumble(robotConstants.RUMBLE_MS);
            gamepad2.rumble(robotConstants.RUMBLE_MS);
            rumbleTimer.reset();
        }
    }

    /** gamepad1: everything that moves the robot. */
    private void updateDriver() {
        // slow mode toggle (L3)
        boolean leftStickButton = gamepad1.left_stick_button;
        if (leftStickButton && !lastLeftStickButton) {
            slowMode = !slowMode;
        }
        lastLeftStickButton = leftStickButton;

        // 180 snap (Circle)
        boolean circle = gamepad1.circle;
        if (circle && !lastDriverCircle) {
            drivetrain.startSnap180();
        }
        lastDriverCircle = circle;

        boolean jittering = gamepad1.square || jitterLaunch;
        if (Math.abs(gamepad1.right_stick_x) > 0.6 || jittering) {
            drivetrain.cancelSnap();                      // manual rotation or jitter takes over
        }

        // drive, or jitter forward/back
        if (jittering) {
            if (!lastJittering) jitterTimer.reset();      // always start with the forward stroke
            boolean forward = ((int) (jitterTimer.seconds() / JITTER_HALF_S)) % 2 == 0;
            drivetrain.drive(forward ? JITTER_POWER : -JITTER_POWER, 0, 0);
        } else {
            // stick y is negative when pushed forward so invert it
            double scale = slowMode ? robotConstants.SLOW_MODE_SCALE : 1.0;
            drivetrain.drive(-gamepad1.left_stick_y * scale,
                    gamepad1.left_stick_x * scale,
                    gamepad1.right_stick_x * scale);
        }
        lastJittering = jittering;
    }

    /** gamepad2: launcher, intake/outtake and index servo. */
    private void updateOperator() {
        // Triangle: tap flips index direction, hold toggles auto index
        boolean triangle = gamepad2.triangle;
        if (triangle && !lastTriangle) {                  // just pressed
            triangleTimer.reset();
            triangleHoldHandled = false;
        }
        if (triangle && !triangleHoldHandled
                && triangleTimer.seconds() >= robotConstants.TRIANGLE_HOLD_S) {
            autoIndex = !autoIndex;                       // held long enough: toggle auto mode
            triangleHoldHandled = true;
            if (autoIndex) gamepad2.rumbleBlips(2);       // two blips = auto ON
            else gamepad2.rumble(400);                    // one long buzz = auto OFF
        }
        if (!triangle && lastTriangle && !triangleHoldHandled) {
            indexTowardLauncher = !indexTowardLauncher;   // short tap: flip direction on release
        }
        lastTriangle = triangle;

        // inputs
        boolean outtake = gamepad2.left_bumper;                                       // L1
        boolean intaking = gamepad2.right_bumper && !outtake;                         // R1
        boolean circleLaunch = jitterLaunch && !outtake;                              // Circle hold
        boolean launching = (gamepad2.right_trigger > robotConstants.TRIGGER_THRESHOLD
                || circleLaunch) && !outtake;                                         // R2 or Circle hold
        boolean manualIndex = gamepad2.left_trigger > robotConstants.TRIGGER_THRESHOLD; // L2

        // launcher flywheel
        launcher.update(launching);

        // intake: full power in/out; also run in while balls are being fed to the launcher
        double intakePower = 0;
        if (outtake) intakePower = -1.0;
        else if (intaking) intakePower = 1.0;
        if (launching && launcher.isFeeding()) intakePower = 1.0;
        intake.setPower(intakePower);

        // index servo: +1 toward launcher, -1 away, 0 stop
        double indexDirection = 0;
        if (manualIndex) {
            indexDirection = indexTowardLauncher ? 1 : -1;    // manual override, any mode
        } else if (circleLaunch) {
            indexDirection = launcher.isFeeding() ? 1 : 0;    // wait for the flywheel first
        } else if (autoIndex) {
            if (outtake) {
                indexDirection = -1;                          // clockwise, away from launcher
            } else if (launching) {
                indexDirection = launcher.isFeeding() ? 1 : 0; // wait for the flywheel first
            } else if (intaking) {
                indexDirection = 1;                           // counter-clockwise, toward launcher
            }
        }
        index.spin(indexDirection);
    }

    @Override
    public void stop() {
        drivetrain.stop();
        intake.stop();
        launcher.stop();
        index.stop();
    }
    //isFinished -> returns true when a command is done if it met a ocndition

}