package org.firstinspires.ftc.teamcode.tests;

import android.annotation.SuppressLint;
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
import java.util.Locale;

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


//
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
                .build();
        telemetry.addLine("Camera initializing...");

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
        VisionPortal.CameraState cameraState = myVisionPortal.getCameraState();
        telemetry.addData("Camera State: ", cameraState);

        if(gamepad1.aWasPressed()){
            if(cameraState == VisionPortal.CameraState.STREAMING){
                @SuppressLint("SdCardPath") String fileName = String.format(
                        Locale.US,
                        "/sdcard/FIRST/robot_capture_%03d.png",
                        photonumber
                );

                myVisionPortal.saveNextFrameRaw(fileName);
                telemetry.addData("Capture requested", fileName);
                photonumber++;
                telemetry.addLine("Flicked lol");
            } else {
                telemetry.addLine("Camera is not streaming");
            }
        }
        telemetry.addData("Photo Number: ", photonumber);
//
//
        telemetry.addData("April Tag ID: ", aprilTagId);
//        telemetry.addData("photo number: ", photonumber);
////
////        greenLED.setState(hiveFaceUp);
////        redLED.setState(!hiveFaceUp);
////
        telemetry.addData("Hive Up: ", hiveFaceUp);
        telemetry.update();
    }
}
