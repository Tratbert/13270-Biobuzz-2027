package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp
public class practiceMain extends OpMode {

    nectarPID nectars = new nectarPID();
    pollenPID pollens = new pollenPID();

    boolean manualControl = false;

    Pose startPose = new Pose(72, 72 , Math.toRadians(90));
    Servo shooterGate;
    int shooterCounter = 0;
    double minNectarAngle = 10;
    double maxNectarAngle = 350;
    double minPollenAngle = 10;
    double maxPollenAngle = 350;
    double nectarkP = 0.0022;
    double nectarkI = 0.000;
    double nectarkD = 0.0038;
    double nectarkFriction = 0.065;
    double pollenkP = 0.0022;
    double pollenkI = 0.000;
    double pollenkD = 0.0017;
    double pollenkFriction = 0.055;
    Servo nectarTurret;
    AnalogInput nectarEncoder;
    Servo pollenTurret;
    AnalogInput pollenEncoder;

    Servo flowerSlope;
    int flowerSlopeIndicator = 0;
    double nectarOrPollen = 0.6;

    double x = 72;
    double y = 72;
    double heading = Math.toRadians(90);



    double pollenX = x + 7.81205*Math.cos(heading + Math.toRadians(140.194429));
    double pollenY = y + 7.81205*Math.sin(heading + Math.toRadians(140.194429));
    double nectarX = x + 6.800735*Math.cos(heading + Math.toRadians(216.0273734));
    double nectarY = y + 6.800735*Math.sin(heading + Math.toRadians(216.0273734));

    double targetX = 57.5;
    double targetY = 52.5;
    double distanceToGoalNectar = 0;
    double distanceToGoalPollen = 0;
    double nectarTargetVel = 0;
    double pollenTargetVel = 0;
    DcMotorEx nectarShooter;
    DcMotorEx pollenShooter;

    DcMotor sorter;
    DcMotor intake;
    double nectarIntegralSum = 0;
    double nectarLastError = 0;
    double nectarLastAngle = 0;
    double nectarMaxIntegralSum = 250;
    double nectarA = 1;
    double nectarPreviousEstimate = 0;
    double nectarCurrentEstimate = 0;
    double pollenIntegralSum = 0;
    double pollenLastError = 0;
    double pollenLastAngle = 0;
    double pollenMaxIntegralSum = 250;
    double pollenA = 1;
    double pollenPreviousEstimate = 0;
    double pollenCurrentEstimate = 0;

    private Follower follower;
    ElapsedTime timer = new ElapsedTime();
    ElapsedTime shooterTimer = new ElapsedTime();

    enum ShootGateState{
        IDLE,
        OPEN,
        CLOSE,
        DONE
    }
    ShootGateState shootGateState = ShootGateState.IDLE;
    public void startShootGateState(){
        shooterTimer.reset();
        shootGateState = ShootGateState.OPEN;
    }
    public void updateShootGate(){
        switch(shootGateState){
            case OPEN:
                shooterGate.setPosition(1);
                if(shooterTimer.milliseconds() > 2500){
                    shooterTimer.reset();
                    shootGateState= ShootGateState.CLOSE;
                }
                break;
            case CLOSE:
                shooterGate.setPosition(0);
                shootGateState = ShootGateState.DONE;
                break;
            case DONE:
                shootGateState = ShootGateState.IDLE;
                break;
        }
    }


    @Override
    public void init() {

        pollenShooter = hardwareMap.get(DcMotorEx.class, "pollenShooter");
        pollenTurret = hardwareMap.get(Servo.class, "turretPollen");
        pollenEncoder = hardwareMap.get(AnalogInput.class, "pollenEncoder");
        nectarShooter = hardwareMap.get(DcMotorEx.class, "nectarShooter");
        nectarTurret = hardwareMap.get(Servo.class, "turretNectar");
        nectarEncoder = hardwareMap.get(AnalogInput.class, "nectarEncoder");
        sorter = hardwareMap.get(DcMotor.class, "sorter");
        intake = hardwareMap.get(DcMotor.class, "intake");
        shooterGate = hardwareMap.get(Servo.class, "shooterGate");
        flowerSlope = hardwareMap.get(Servo.class, "flowerSlope");
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();
    }

    @Override
    public void loop() {
        follower.update();
        Pose robotPose = follower.pose();
        x = robotPose.x();
        y = robotPose.y();
        if(y > 72){
            targetY = 144-46;
            targetX = 63;
        }
        if(y <= 72){
            targetY = 52.5;
            targetX= 57.5;
        }
        heading = robotPose.heading();
        telemetry.addData("X: ", x);
        telemetry.addData("Y: ", y);
        telemetry.addData("Heading: ", heading);
        double pollenX = x + 7.81205*Math.cos(heading + Math.toRadians(140.194429));
        double pollenY = y + 7.81205*Math.sin(heading + Math.toRadians(140.194429));
        double nectarX = x + 6.5*Math.cos(heading + Math.toRadians(222));
        double nectarY = y + 6.5 * Math.sin(heading + Math.toRadians(222));
        double nectarXDiff = targetX-nectarX;
        double nectarYDiff = targetY-nectarY;
        double targetNectarAngle = 176;
        if(!manualControl) {
            double nectarToGoalRad = (Math.atan2(nectarYDiff, nectarXDiff) - heading);
            nectarToGoalRad = (nectarToGoalRad % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI);
            telemetry.addData("Nectar angle: ", Math.toDegrees(nectarToGoalRad));
            targetNectarAngle = (Math.toDegrees(nectarToGoalRad)) * -1 + 360;
            if (targetNectarAngle < 0) {
                targetNectarAngle += 360;
            }
            if (targetNectarAngle > 180) {
                targetNectarAngle -= 180;
            } else if (targetNectarAngle <= 180) {
                targetNectarAngle += 180;
            }
            if (targetNectarAngle <= minNectarAngle || targetNectarAngle >= maxNectarAngle) {
                targetNectarAngle = 180;
            }
        }
        double nectarVoltage = nectarEncoder.getVoltage();
        double nectarAngle = (nectarVoltage/3.300538)*360.0;
        double nectarError = targetNectarAngle-nectarAngle;
        telemetry.addData("Nectar error: ", nectarError);
        double nectarErrorChange = nectarError-nectarLastError;
        nectarCurrentEstimate = (nectarA*nectarPreviousEstimate) + (1-nectarA) * nectarErrorChange;
        nectarPreviousEstimate = nectarCurrentEstimate;
        double nectarDerivitive = (nectarCurrentEstimate)/ timer.seconds();
        nectarIntegralSum = nectarIntegralSum+(nectarError* timer.seconds());
        if(nectarIntegralSum > nectarMaxIntegralSum){
            nectarIntegralSum = nectarMaxIntegralSum;
        }
        if(nectarIntegralSum < -nectarMaxIntegralSum){
            nectarIntegralSum = -nectarMaxIntegralSum;
        }

        double nectarOut = (nectarkP*nectarError) + (nectarkI*nectarIntegralSum) + (nectarkD* nectarDerivitive);
        telemetry.addData("Nectar Out" , nectarOut);
        if(Math.abs(nectarError) < 2){
            nectarkFriction = 0;
        } else {
            nectarkFriction = 0.065;
        }


        if(nectarOut < 0){
            nectarOut -= nectarkFriction;
        }
        if(nectarOut >= 0){
            nectarOut += nectarkFriction;
        }

        if(nectarOut < -0.5){
            nectarOut = -0.5;
        }
        if(nectarOut > 0.5){
            nectarOut = 0.5;
        }

        nectarTurret.setPosition(nectarOut +0.5);

        nectarLastError = nectarError;
        nectarLastAngle = nectarAngle;
        distanceToGoalPollen = Math.sqrt(Math.pow((57.5-pollenX), 2) + Math.pow((targetY-pollenY), 2));
        distanceToGoalNectar = Math.sqrt(Math.pow((57.5-nectarX), 2) + Math.pow((targetY-nectarY), 2));

        telemetry.addData("Distance to Goal", Math.sqrt(Math.pow((57.5-x), 2) + Math.pow((52.5-y), 2)));
        if(!manualControl) {
            pollenTargetVel = 0.0553452 * distanceToGoalPollen * distanceToGoalPollen + 3.06417 * distanceToGoalPollen + 1298.16673;
            nectarTargetVel = 0.121927 * distanceToGoalNectar * distanceToGoalNectar - 26.48003 * distanceToGoalNectar - 753.82619;
        }
        if(manualControl){
            pollenTargetVel = -1400;
            nectarTargetVel = 1450;

        }
        double pollenXDiff = targetX-pollenX;
        double pollenYDiff = targetY-pollenY;
        double pollenToGoalRad = Math.atan2(pollenYDiff, pollenXDiff) - heading;
        pollenToGoalRad = (pollenToGoalRad % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI);
        double targetPollenAngle = (Math.toDegrees(pollenToGoalRad))*-1 + 360;
        if(targetPollenAngle < 0){
            targetPollenAngle +=360;
        }
        if(targetPollenAngle > 180){
            targetPollenAngle-=180;
        } else if (targetPollenAngle <= 180) {
            targetPollenAngle+=180;
        }
        if(targetPollenAngle<=minPollenAngle || targetPollenAngle >= maxPollenAngle){
            targetPollenAngle = 180;
        }
        telemetry.addData("Target Pollen Angle: ", targetPollenAngle);
        double pollenVoltage = pollenEncoder.getVoltage();
        double pollenAngle = (pollenVoltage /3.300538)*360.0;
        double pollenError = targetPollenAngle -pollenAngle;
        telemetry.addData("Pollen error: ", pollenError);
        double pollenErrorChange = pollenError-pollenLastError;
        pollenCurrentEstimate = (pollenA*pollenPreviousEstimate) + (1-pollenA) * pollenErrorChange;
        pollenPreviousEstimate = pollenCurrentEstimate;
        double pollenDerivitive = (pollenCurrentEstimate)/ timer.seconds();
        pollenIntegralSum = pollenIntegralSum+(pollenError* timer.seconds());
        if(pollenIntegralSum > pollenMaxIntegralSum){
            pollenIntegralSum = pollenMaxIntegralSum;
        }
        if(pollenIntegralSum < -pollenMaxIntegralSum){
            pollenIntegralSum = -pollenMaxIntegralSum;
        }

        double pollenOut = (pollenkP*pollenError) + (pollenkI*pollenIntegralSum) + (pollenkD* pollenDerivitive);
        telemetry.addData("pollenOut" , pollenOut);
        if(Math.abs(pollenError) < 2){
            pollenkFriction = 0;
        } else {
            pollenkFriction = 0.055;
        }


        if(pollenOut < 0){
            pollenOut -= pollenkFriction;
        }
        if(pollenOut >= 0){
            pollenOut += pollenkFriction;
        }

        if(pollenOut < -0.5){
            pollenOut = -0.5;
        }
        if(pollenOut > 0.5){
            pollenOut = 0.5;
        }

        pollenTurret.setPosition(pollenOut +0.5);

        pollenLastError = pollenError;
        pollenLastAngle = pollenAngle;
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                follower.pose().heading()
        );
        follower.manual(powers);
        follower.update();

        if(gamepad1.aWasPressed()){
            startShootGateState();
        }
        telemetry.addData("shooter gate pose: ", shooterGate.getPosition());

        if(gamepad2.left_trigger > 0){
            sorter.setPower(1);
            intake.setPower(1);
        }
        if(gamepad2.right_trigger > 0){
            sorter.setPower(-1);
            intake.setPower(-1);
        }
        if(gamepad2.right_trigger == 0 && gamepad2.left_trigger == 0){
            sorter.setPower(0);
            intake.setPower(0);
        }
        if(gamepad2.bWasPressed()){
            flowerSlope.setPosition(flowerSlopeIndicator%2);
            flowerSlopeIndicator++;

        }
        telemetry.addData("flower slope pose: ", flowerSlope.getPosition());

        if(gamepad1.rightBumperWasPressed()){
            follower.setPose(new Pose(8.25, 137, Math.toRadians(0)));
            follower.update();
        }


        telemetry.addData("nectar target vel: ", nectarTargetVel);
        telemetry.addData("pollen target vel: ", pollenTargetVel);
        telemetry.addData("nectar vel: ", nectarShooter.getVelocity());
        telemetry.addData("pollen vel: ", pollenShooter.getVelocity());
        nectarShooter.setPower(nectars.nectarOut(-nectarTargetVel, nectarShooter.getVelocity()));
        pollenShooter.setPower(pollens.pollenOut(-pollenTargetVel, pollenShooter.getVelocity()));
        updateShootGate();
        timer.reset();

    }

}
