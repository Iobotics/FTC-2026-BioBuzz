package org.firstinspires.ftc.teamcode;




import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
//import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;


@Autonomous(name="8898 Park Only Auto", group="Robot")
public class ParkOnlyAuto8898 extends LinearOpMode {


    // Declare motors and servo
    private DcMotor leftFront  = null;
    private DcMotor leftBack = null;
    private DcMotor rightFront   = null;
    private DcMotor rightBack  = null;
    private DcMotor intake  = null;
    private DcMotorEx outake = null;
    private DcMotorEx outake2 = null;
    private DcMotorEx feeder = null;
    private ServoImplEx intakeBar;


    private ServoImplEx flowerLeft;
    private ServoImplEx flowerRight;






    public double outakeSetRPM = 0.0;
    public double outake2SetRPM = 0.0;




    private ElapsedTime runtime = new ElapsedTime();




    final double P = 65.0;
    final double I = 1.5;
    final double D = 1.5;
    final double F = 8.0;




    // --- Constants (tune for your robot) ---
    static final double COUNTS_PER_MOTOR_REV = 384.5;
    static final double DRIVE_GEAR_REDUCTION = 1.0;   // No External Gearing
    static final double WHEEL_DIAMETER_INCHES = 3.78;
    static final double COUNTS_PER_INCH = (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) /
            (WHEEL_DIAMETER_INCHES * 3.1415);
    static final double DRIVE_SPEED = 0.8;
    static final double TURN_SPEED  = 0.6;








    @Override
    public void runOpMode() {


        // Name strings must match up with the config on the Robot Controller
        // app.
        leftFront   = hardwareMap.get(DcMotor.class, "leftFront");
        leftBack  = hardwareMap.get(DcMotor.class, "leftBack");
        rightFront    = hardwareMap.get(DcMotor.class, "rightFront");
        rightBack   = hardwareMap.get(DcMotor.class, "rightBack");


        intake  = hardwareMap.get(DcMotor.class, "intake");
        feeder = hardwareMap.get(DcMotorEx.class, "feeder");
        outake  = hardwareMap.get(DcMotorEx.class, "outake");
        outake2  = hardwareMap.get(DcMotorEx.class, "outake2");


        intakeBar   = hardwareMap.get(ServoImplEx.class, "intakeBar");


        flowerLeft = hardwareMap.get(ServoImplEx.class, "flower left");
        flowerRight = hardwareMap.get(ServoImplEx.class, "flower right");




        // --- Motor Directions ---
        leftFront.setDirection(DcMotor.Direction.FORWARD);
        leftBack.setDirection(DcMotor.Direction.FORWARD);
        rightFront.setDirection(DcMotor.Direction.REVERSE);
        rightBack.setDirection(DcMotor.Direction.REVERSE);


        intake.setDirection(DcMotor.Direction.REVERSE);


        feeder.setDirection(DcMotor.Direction.FORWARD);


        flowerLeft.setDirection(Servo.Direction.REVERSE);
        flowerRight.setDirection(Servo.Direction.FORWARD);


        outake.setDirection(DcMotorEx.Direction.REVERSE);
        outake.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        outake.setVelocityPIDFCoefficients(P,I,D,F);


        outake2.setDirection(DcMotorEx.Direction.FORWARD);
        outake2.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        outake2.setVelocityPIDFCoefficients(P,I,D,F);


        // --- Encoder Reset ---
        leftFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);


        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        outake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        telemetry.addLine("Encoders Reset. Ready to start.");
        telemetry.update();


        leftFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);




        waitForStart();


        flowerLeft.setPwmEnable();
        flowerRight.setPwmEnable();
        flowerLeft.setPosition(0.34);
        flowerRight.setPosition(0.34);


        // --- Step 1: Drive forward slightly ---
        encoderDrive(DRIVE_SPEED, 7, 7, 7, 7, 3.0);  //front of the robot is facing the field wall


        // --- Step 2: Strafe Right 64 inches ---
        encoderDrive(DRIVE_SPEED, 64, -64, -64, 64, 3.0);  //front of the robot is facing the field wall


        // --- Step 3: Drive forward slightly ---
        encoderDrive(DRIVE_SPEED, 13, 13, 13, 13, 3.0);  //front of the robot is facing the field wall


        telemetry.addData("Path", "Complete");
        telemetry.update();
        sleep(1000);
    }


    // --- Helper Method for Encoder Drive ---
    public void encoderDrive(double speed,
                             double flInches, double frInches,
                             double blInches, double brInches,
                             double timeoutS) {


        int newFLTarget, newFRTarget, newBLTarget, newBRTarget;


        // Calculate new target positions
        newFLTarget = leftFront.getCurrentPosition() + (int)(flInches * COUNTS_PER_INCH);
        newFRTarget = rightFront.getCurrentPosition() + (int)(frInches * COUNTS_PER_INCH);
        newBLTarget = leftBack.getCurrentPosition() + (int)(blInches * COUNTS_PER_INCH);
        newBRTarget = rightBack.getCurrentPosition() + (int)(brInches * COUNTS_PER_INCH);


        // Set new target positions
        leftFront.setTargetPosition(newFLTarget);
        rightFront.setTargetPosition(newFRTarget);
        leftBack.setTargetPosition(newBLTarget);
        rightBack.setTargetPosition(newBRTarget);


        // Switch to RUN_TO_POSITION mode
        leftFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        leftBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);


        // Start moving
        runtime.reset();
        leftFront.setPower(Math.abs(speed));
        rightFront.setPower(Math.abs(speed));
        leftBack.setPower(Math.abs(speed));
        rightBack.setPower(Math.abs(speed));


        while (opModeIsActive() &&
                (runtime.seconds() < timeoutS) &&
                (leftFront.isBusy() || rightFront.isBusy() ||
                        leftBack.isBusy() || rightBack.isBusy())) {


            telemetry.addData("Running to", "%7d :%7d :%7d :%7d",
                    newFLTarget, newFRTarget, newBLTarget, newBRTarget);
            telemetry.addData("Currently at", "%7d :%7d :%7d :%7d",
                    leftFront.getCurrentPosition(),
                    rightFront.getCurrentPosition(),
                    leftBack.getCurrentPosition(),
                    rightBack.getCurrentPosition());
            telemetry.update();
        }


        // Stop motors
        stopDrive();


        // Return to normal encoder mode
        leftFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);


        sleep(250);
    }


    private void stopDrive() {
        leftFront.setPower(0);
        rightFront.setPower(0);
        leftBack.setPower(0);
        rightBack.setPower(0);
    }
}



