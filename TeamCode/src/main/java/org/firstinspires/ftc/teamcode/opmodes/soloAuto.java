package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

@Autonomous
public class soloAuto extends OpMode {
    //turret and shooter stuff
    nectarPID nectars = new nectarPID();
    pollenPID pollens = new pollenPID();

    Servo shooterGate;
    ElapsedTime timer = new ElapsedTime();
    double pollenTargetVel = -1445;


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


    private final PoseFactory p = PoseFactory.degrees();

    private final Pose startPose = p.of(57,9, 90);

    private final Pose scorePreloadPose = p.of(60.5, 33, 90);
    private final Pose readyFlower4 = p.of(23, 49.5, 180);
    private final Pose intakeFlower4 = p.of(20,49.5, 180 );
    private final Pose readyShootFlower4 = p.of(24, 144-20, 270);

    private final Pose shootFlower4 = p.of(60.5, 144-20, 270);
    private final Pose readyFlower1 = p.of(47.75, 125, 90);
    private final Pose intakeFlower1 = p.of(47.75, 128.25, 90);
    private final Pose readyShootFlower1 = p.of(48, 125.5, 90);
    private final Pose shootFlower1 = p.of(60.5, 144-20, 270);

    private final Pose park = p.of(20, 100, 180);



    @Override
    public void init() {
        Scheduler.reset();
        flowerSlope = hardwareMap.get(Servo.class, "flowerSlope");
        shooterGate = hardwareMap.get(Servo.class, "shooterGate");
        sorter = hardwareMap.get(DcMotor.class, "sorter");
        intake = hardwareMap.get(DcMotor.class, "intake");
        pollenShooter = hardwareMap.get(DcMotorEx.class, "pollenShooter");
        pollenTurret = hardwareMap.get(Servo.class, "turretPollen");
        pollenEncoder = hardwareMap.get(AnalogInput.class, "pollenEncoder");
        nectarShooter = hardwareMap.get(DcMotorEx.class, "nectarShooter");
        nectarTurret = hardwareMap.get(Servo.class, "turretNectar");
        nectarEncoder = hardwareMap.get(AnalogInput.class, "nectarEncoder");
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();
        flowerSlope.setPosition(1);
    }
    Command lowerFlowerSlope = instant(()-> flowerSlope.setPosition(0));
    Command raiseFlowerSlope = instant(()-> flowerSlope.setPosition(1));

    Command openShooterGate = instant(()-> shooterGate.setPosition(1));
    Command closeShooterGate = instant(()-> shooterGate.setPosition(0.5));
    Command sorterIn = instant(()-> sorter.setPower(-1));
    Command sorterStop = instant(()-> sorter.setPower(0));
    Command sorterSlightOut =instant(()-> sorter.setPower(0.1));
    Command intakeIn = instant(()-> intake.setPower(-1));
    Command intakeStop = instant(()-> intake.setPower(0));

    Command setPollenTargetVel = instant(()-> pollenTargetVel = -1450);

    Command pauseForShooter = waitMs(3000);
    Command waityBity = waitMs(500);
    Command waitForShooter = waitUntil(()-> pollenShooter.getVelocity() > 0.95 * pollenTargetVel);
    Command pauseForIntake = waitMs(2500);

    private Path scoringPreloads(){
        return line(startPose, scorePreloadPose).linear(startPose,scorePreloadPose);
    }

    private Path toFlower4(){
        return line(scorePreloadPose, readyFlower4).linear(scorePreloadPose, readyFlower4);
    }


    private Path intakingFlower4(){
        return line(readyFlower4, intakeFlower4).linear(readyFlower4, intakeFlower4);
    }
    private Path readytoShootFlower4(){
        return line(intakeFlower4, readyShootFlower4).linear(intakeFlower4, readyShootFlower4);
    }
    private Path toShootFlower4(){
        return line(readyShootFlower4, shootFlower4).linear(readyShootFlower4, shootFlower4);
    }
    private Path toFlower1(){
        return line(shootFlower4, readyFlower1).linear(shootFlower4, readyFlower1);
    }

    private Path intakingFlower1(){
        return line(readyFlower1, intakeFlower1).linear(readyFlower1, intakeFlower1);
    }
    private Path readyToShootFlower1(){
        return line(intakeFlower1, readyShootFlower1).linear(intakeFlower1, readyShootFlower1);
    }
    private Path shootingFlower1(){
        return line(readyShootFlower1, shootFlower1).linear(readyShootFlower1, shootFlower1);
    }
    private Path parking(){
        return line(shootFlower1, park).linear(shootFlower1, park);
    }


    Command shootInitial = sequential(
            closeShooterGate,
            intakeIn,
            sorterIn,
//            waitForShooter,
            openShooterGate,
            pauseForShooter,
            closeShooterGate

    );


    Command shootFlower4Complete = sequential(
//            waitForShooter,
            openShooterGate,
            pauseForShooter,
            closeShooterGate
    );



    Command shootFlower1Complete = sequential(
//            waitForShooter,
            openShooterGate,
            pauseForShooter,
            closeShooterGate
    );





    private Command autoRoutine(){
        return sequential(
                waityBity,
                follow(follower, scoringPreloads()),
                shootInitial,
                lowerFlowerSlope,
                follow(follower, toFlower4()),
                sorterIn,
                intakeIn,
                follow(follower, intakingFlower4()),
                pauseForIntake,
                follow(follower, readytoShootFlower4()),
                setPollenTargetVel,
                follow(follower, toShootFlower4()),
                shootFlower4Complete,
                follow(follower, toFlower1()),
                follow(follower, intakingFlower1()),
                pauseForIntake,
                follow(follower, readyToShootFlower1()),
                follow(follower, shootingFlower1()),
                shootFlower1Complete,
                raiseFlowerSlope,
                follow(follower, parking())

        );
    }

    @Override
    public void start(){
        timer.reset();
        schedule(autoRoutine());
    }




    @Override
    public void loop() {
        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);
        for(LynxModule hub : allHubs){
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        double nectarVel = nectarShooter.getVelocity();
        double pollenVel = pollenShooter.getVelocity();
        follower.update();
        Scheduler.execute();
        double targetNectarAngle = 180;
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
        telemetry.addData("pollen distance to goal: ", distanceToGoalPollen);
        telemetry.addData("Distance to Goal", Math.sqrt(Math.pow((57.5-x), 2) + Math.pow((52.5-y), 2)));
        double targetPollenAngle = 184.3376;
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
        telemetry.addData("nectar target vel: ", nectarTargetVel);
        telemetry.addData("pollen target vel: ", pollenTargetVel);
        telemetry.addData("nectar vel: ", nectarVel);
        telemetry.addData("pollen vel: ", pollenVel);
        nectarTargetVel = 0;
        nectarShooter.setPower(nectars.nectarOut(nectarTargetVel, nectarVel));
        pollenShooter.setPower(pollens.pollenOut(pollenTargetVel, pollenVel));
        timer.reset();
    }
    @Override
    public void stop(){
        storage.autonomousEndPose = follower.pose();
    }
}
