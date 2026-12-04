package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.drivetrain.DrivePowers;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.ServoImplEx;

@TeleOp(name = "BioBuzz TeleOp", group = "Drive")
public class BioWillBuzzTeleOp extends OpMode {

    private Mecanum drivetrain;
    private DcMotor intake;
    private ServoImplEx AxonRight;
    private DcMotor intake2;
    private DcMotor outtake;


    @Override
    public void init() {

        drivetrain = new Mecanum(hardwareMap, Constants.drivetrainConfig);
        intake = hardwareMap.get(DcMotor.class, "intake");
        outtake = hardwareMap.get(DcMotorEx.class,"outtake");
        intake2 = hardwareMap.get(DcMotorEx.class,"intake2");


    }

    @Override
    public void loop() {
        drivetrain.drive(
                new DrivePowers(
                        -gamepad1.left_stick_y, // Forward/backward
                        -gamepad1.left_stick_x,  // Strafe left/right
                        -gamepad1.right_stick_x  // Turn left/right
                ),
                true // manual drive mode
        );

        if (gamepad1.square) {
            outtake.setPower(1.0);
        } else if (gamepad1.circle) {
            outtake.setPower(-1.0);
        } else {
            outtake.setPower(0.0);
        }

        if (gamepad1.square) {
            intake.setPower(-1.0);
            intake2.setPower(-1.0);
        } else if (gamepad1.circle) {
            intake.setPower(1.0);
            intake2.setPower(1.0);
        } else {
            intake.setPower(0.0);
            intake2.setPower(0.0);
        }







    }
}


