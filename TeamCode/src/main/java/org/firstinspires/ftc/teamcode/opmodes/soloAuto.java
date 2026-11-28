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
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous
public class soloAuto extends OpMode {
    //turret and shooter stuff
    nectarPID nectars = new nectarPID();
    pollenPID pollens = new pollenPID();
    double nectarkP = 0.0071;
    double nectarkI = 0.0002;
    double nectarkD = 0;
    double nectarkFriction = 0.0570;
    double pollenkP = 0.003;
    double pollenkI = 0.000;
    double pollenkD = 0;
    double pollenkFriction = 0.0450;
    Servo nectarTurret;
    AnalogInput nectarEncoder;
    Servo pollenTurret;
    AnalogInput pollenEncoder;
    double targetX = 57.5;
    double targetY = 52.5;
    double distanceToGoalNectar = 0;
    double distanceToGoalPollen = 0;
    double nectarTargetVel = 0;
    double pollenTargetVel = 0;
    DcMotorEx nectarShooter;
    DcMotorEx pollenShooter;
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
    ElapsedTime timer = new ElapsedTime();
    double x = 72;
    double y = 72;
    double heading = Math.toRadians(90);

    //routing and everything else

    private Follower follower;

    Servo flowerSlope;
    Servo shooterGate;
    DcMotor intake;
    DcMotor sorter;

    private final PoseFactory p = PoseFactory.degrees();

    private final Pose startPose = p.of(57,8.5, 180);
    private final Pose readyFlower4 = p.of(17, 46, 180);
    private final Pose intakeFlower4 = p.of(13.5,46, 180 );
    private final Pose readyFlower1 = p.of(43, 118, 90);
    private final Pose intakeFlower1 = p.of(43, 122.5, 90);
    private final Pose intakeNectar = p.of(12, 106.5,180);
    private final Pose intakeNectarControl = new Pose(45.67, 107.4);

    private final Pose readyToShootNectar = p.of(56.5, 18, 270);
    private final Pose readyToShootNectarControl = new Pose (85.41, 149.71);

    private final  Pose readyToIntakeGarden = p.of(46.5, 16, 180);
    private final Pose intakeGarden = p.of(12, 9, 180);
    private final Pose park = p.of(12, 93.5, 180);
    private final Pose parkControl = new Pose(46.15, 45.51);

    Command lowerFlowerSlope = instant(()-> flowerSlope.setPosition(1));
    Command raiseFlowerSlope = instant(()-> flowerSlope.setPosition(0));

    Command openShooterGate = instant(()-> shooterGate.setPosition(1));
    Command closeShooterGate = instant(()-> shooterGate.setPosition(0));
    Command sorterIn = instant(()-> sorter.setPower(1));
    Command sorterStop = instant(()-> sorter.setPower(0));
    Command intakeIn = instant(()-> intake.setPower(1));
    Command intakeStop = instant(()-> intake.setPower(0));

    Command pauseForShooter = waitMs(1000);
    Command waitForShooter = waitUntil(()-> pollenShooter.getVelocity() > 0.8 * pollenTargetVel);
    Command pauseForIntake = waitMs(1500);


    private Path toFlower4(){
        return line(startPose, readyFlower4).linear(startPose, readyFlower4);
    }


    private Path intakingFlower4(){
        return line(readyFlower4, intakeFlower4).linear(readyFlower4, intakeFlower4);
    }

    private Path toFlower1(){
        return line(intakeFlower4, readyFlower1).linear(intakeFlower4, readyFlower1);
    }

    private Path intakingFlower1(){
        return line(readyFlower1, intakeFlower1).linear(readyFlower1, intakeFlower1);
    }

    private Path intakingNectar(){
        return curve(intakeFlower1, intakeNectarControl, intakeNectar).linear(intakeFlower1, intakeNectar);
    }

    private Path shootingNectar(){
        return curve(intakeNectar, readyToShootNectarControl,readyToShootNectar).linear(intakeNectar,readyToShootNectar);
    }
    private Path readyIntakeGarden(){
        return line(readyToShootNectar, readyToIntakeGarden).linear(readyToShootNectar, readyToIntakeGarden);
    }
    private Path intakingGarden(){
        return line(readyToIntakeGarden, intakeGarden).linear(readyToIntakeGarden, intakeGarden);
    }
    private Path parking(){
        return curve(intakeGarden, parkControl, park).linear(intakeGarden, park);
    }

    Command shootInitial = sequential(
            intakeIn,
            sorterIn,
            waitForShooter,
            openShooterGate,
            pauseForShooter,
            closeShooterGate
    );
    Command toFlower4Complete = parallel(
            follow(follower, toFlower4()),
            lowerFlowerSlope
    );

    Command toFlower1Complete = sequential(
            pauseForIntake,
            follow(follower, toFlower1()),
            waitForShooter,
            openShooterGate,
            waitForShooter,
            closeShooterGate
    );

    Command toNectarPath = parallel(
            follow(follower, intakingNectar()),
            raiseFlowerSlope
    );
    Command nectarPathComplete = sequential(
            pauseForIntake,
            openShooterGate,
            waitForShooter,
            closeShooterGate,
            toNectarPath
    );

    private Command autoRoutine(){
        return sequential(
                shootInitial,
                toFlower4Complete,
                follow(follower, intakingFlower4()),
                toFlower1Complete,
                follow(follower, intakingFlower1()),
                nectarPathComplete
        );
    }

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
    }

    @Override
    public void start(){
        timer.reset();
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
        Pose robotPose = follower.pose();
        x = robotPose.x();
        y = robotPose.y();
        if(y > 72){
            targetY = 144-52.5;
        }
        if(y <= 72){
            targetY = 52.5;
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
        double nectarToGoalRad = (Math.atan2(nectarYDiff,nectarXDiff)-heading);
        nectarToGoalRad = (nectarToGoalRad % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI);
        double targetNectarAngle = (Math.toDegrees(nectarToGoalRad))*-1 + 360;
        if(targetNectarAngle < 0){
            targetNectarAngle +=360;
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
        if(Math.abs(nectarError) < 3){
            nectarkFriction = 0;
        } else {
            nectarkFriction = 0.057;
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
        pollenTargetVel= 0.181509 * distanceToGoalPollen * distanceToGoalPollen - 13.53937 * distanceToGoalPollen + 1750.40352;
        nectarTargetVel = -0.13977 * distanceToGoalNectar * distanceToGoalNectar + 17.31034 * distanceToGoalNectar + 1028.93977;
        double pollenXDiff = targetX-pollenX;
        double pollenYDiff = targetY-pollenY;
        double pollenToGoalRad = Math.atan2(pollenYDiff, pollenXDiff) - heading;
        pollenToGoalRad = (pollenToGoalRad % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI);
        double targetPollenAngle = (Math.toDegrees(pollenToGoalRad))*-1 + 360;
        if(targetPollenAngle < 0){
            targetPollenAngle +=360;
        }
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
        if(Math.abs(pollenError) < 3){
            pollenkFriction = 0;
        } else {
            pollenkFriction = 0.0450;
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
        nectarShooter.setPower(nectars.nectarOut(nectarTargetVel, nectarShooter.getVelocity()));
        pollenShooter.setPower(pollens.pollenOut(pollenTargetVel, pollenShooter.getVelocity()));
        timer.reset();
    }
}
