package org.firstinspires.ftc.teamcode.tests;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DigitalChannel;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

@TeleOp
public class logiTechTesting extends OpMode {

    AprilTagProcessor myAprilTagProcessor;

    VisionPortal myVisionPortal;

//    private DigitalChannel greenLED;
//    private DigitalChannel redLED;

    int aprilTagId;

    boolean hiveFaceUp = false;

    @Override
    public void init() {

//        greenLED = hardwareMap.get(DigitalChannel.class, "greenLED");
//        redLED = hardwareMap.get(DigitalChannel.class, "redLED");
//        greenLED.setMode(DigitalChannel.Mode.OUTPUT);
//        redLED.setMode(DigitalChannel.Mode.OUTPUT);
//        redLED.setState(true);
//        greenLED.setState(false);



        myAprilTagProcessor = new AprilTagProcessor.Builder()
                .setDrawTagID(true)
                .setDrawTagOutline(true)
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .build();

        myVisionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "logi"))
                .addProcessor(myAprilTagProcessor)
                .setCameraResolution(new Size(640, 480))
                .setStreamFormat(VisionPortal.StreamFormat.YUY2)
                .enableLiveView(true)
                .setAutoStopLiveView(true)
                .build();

    }
    int photonumber = 0;

    @Override
    public void loop() {

        List<AprilTagDetection> currentDetections = myAprilTagProcessor.getDetections();
        telemetry.addData("# of April Tag Detections", currentDetections.size());
        for (AprilTagDetection detection : currentDetections){
            if(detection instanceof AprilTagClusterDetection){
                AprilTagClusterDetection clusterDetection = (AprilTagClusterDetection) detection;
                if(clusterDetection.metadata != null){
                    telemetry.addData("Name: ", clusterDetection.metadata.name);
                    String name = clusterDetection.metadata.name;
                    hiveFaceUp = name.equals("RED AUDIENCE");

                } else{
                    hiveFaceUp = false;
                }
            } else{
                hiveFaceUp = false;
            }
        }
        if(currentDetections.isEmpty()){
            hiveFaceUp = false;
        }
        if(gamepad1.aWasPressed()){
            String fileName = String.format("/sdcard/FIRST/selfie_%03d.png", photonumber);
            myVisionPortal.saveNextFrameRaw(fileName);
            telemetry.addData("Selfie taken: ", fileName);
            photonumber++;
        }


        telemetry.addData("April Tag ID: ", aprilTagId);
        telemetry.addData("photo number: ", photonumber);
//
//        greenLED.setState(hiveFaceUp);
//        redLED.setState(!hiveFaceUp);
//
        telemetry.addData("Hive Up: ", hiveFaceUp);

    }
}
