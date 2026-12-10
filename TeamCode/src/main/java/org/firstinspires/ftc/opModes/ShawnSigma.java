/*
Copyright 2026 FIRST Tech Challenge Team 10022

Permission is hereby granted, free of charge, to any person obtaining a copy of this software and
associated documentation files (the "Software"), to deal in the Software without restriction,
including without limitation the rights to use, copy, modify, merge, publish, distribute,
sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all copies or substantial
portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT
NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM,
DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
*/
package org.firstinspires.ftc.opModes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * This file contains a minimal example of an iterative (Non-Linear) "OpMode". An OpMode is a
 * 'program' that runs in either the autonomous or the TeleOp period of an FTC match. The names
 * of OpModes appear on the menu of the FTC Driver Station. When an selection is made from the
 * menu, the corresponding OpMode class is instantiated on the Robot Controller and executed.
 *
 * Remove the @Disabled annotation on the next line or two (if present) to add this OpMode to the
 * Driver Station OpMode list, or add a @Disabled annotation to prevent this OpMode from being
 * added to the Driver Station.
 */
@TeleOp

public class ShawnSigma extends OpMode {
    
    /* Declare OpMode members. */
    
    private DcMotorEx FLMotor = null;
    private DcMotorEx BLMotor = null;
    private DcMotorEx FRMotor = null;
    private DcMotorEx BRMotor = null;
    private DcMotor intake = null;
    private DcMotor transfer = null;
    private DcMotorEx shoot = null;
    private Servo servo = null;
    private Servo kickerOne = null;
    
    @Override
    public void init() {
        FLMotor = hardwareMap.get(DcMotorEx.class, "fl");
        FLMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        BLMotor = hardwareMap.get(DcMotorEx.class, "bl");
        BLMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        FRMotor = hardwareMap.get(DcMotorEx.class, "fr");
        FRMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        BRMotor = hardwareMap.get(DcMotorEx.class, "br");
        BRMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        intake = hardwareMap.dcMotor.get("intake");
        transfer = hardwareMap.dcMotor.get("transfer");
        //fortnite
        shoot = hardwareMap.get(DcMotorEx.class, "shoot");
        shoot.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        servo = hardwareMap.get(Servo.class, "servo");
        kickerOne = hardwareMap.get(Servo.class, "kickerOne");
        
        BLMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        FLMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        //BRMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        //FRMotor.setDirection(DcMotorSimple.Direction.REVERSE);
    }
    /*
     * Code to run REPEATEDLY after the driver hits INIT, but before they hit PLAY
     */
    @Override
    public void init_loop() {
    }

    /*
     * Code to run ONCE when the driver hits PLAY
     */
    @Override
    public void start() {
    }

    /*
     * Code to run REPEATEDLY after the driver hits PLAY but before they hit STOP
     */
    @Override
    public void loop() {
        double FLMotorPower = 0;
        double FRMotorPower = 0;
        double BLMotorPower = 0;
        double BRMotorPower = 0;
        
        double clampedInput = Math.max(-0.4, Math.min(5.0, gamepad1.right_stick_x));
        double speedmult = 0.5 + clampedInput;


        
        double drive  = 0;
        double strafe = 0;
        double turn   = 0;

        int targetDriveRPM = 312;
        int targetDriveVelocity = (targetDriveRPM/60)*28; //in ticks per second
        //the last number is the ticks per revolution of whatever specific motor is being used.
        
        if (gamepad1.a) drive += targetDriveVelocity;          // Forward
        if (gamepad1.b) drive -= targetDriveVelocity;          // Backward
        
        if (gamepad1.x) strafe += targetDriveVelocity;         // Strafe Right
        if (gamepad1.y) strafe -= targetDriveVelocity;         // Strafe Left
        
        if (gamepad1.dpad_up)   turn -= targetDriveVelocity;   // Turn Right (Clockwise)
        if (gamepad1.dpad_down) turn += targetDriveVelocity;   // Turn Left (Counter-Clockwise)
        
        double fl = drive + strafe + turn;
        double fr = drive - strafe - turn;
        double bl = drive - strafe + turn;
        double br = drive + strafe - turn;
        
        double max = Math.max(Math.abs(fl), Math.max(Math.abs(fr), Math.max(Math.abs(bl), Math.abs(br))));

        if (max > 1.0) {
            fl /= max;
            fr /= max;
            bl /= max;
            br /= max;
        }
        
        FLMotorPower = fl * speedmult;
        FRMotorPower = fr * speedmult;
        BLMotorPower = bl * speedmult;
        BRMotorPower = br * speedmult;
        
        FLMotor.setVelocity(FLMotorPower);
        FRMotor.setVelocity(FRMotorPower);
        BLMotor.setVelocity(BLMotorPower);
        BRMotor.setVelocity(BRMotorPower);

        int targetRPM = 3500;
        int targetVelocity = (targetRPM/60)*28; //in ticks per second
        //the last number is the ticks per revolution of whatever specific motor is being used.
        if(gamepad2.a){
            intake.setPower(1);
        }
        else{
            intake.setPower(0);
        }

        if(gamepad2.b){
            transfer.setPower(-0.5);
        }
        else{
            transfer.setPower(0);
        }

        if(gamepad2.y){
            shoot.setVelocity(-targetVelocity);
        }
        else{
            shoot.setVelocity(0);
        }
        if(gamepad2.dpad_down || gamepad2.dpad_up){
            kickerOne.setPosition(0.8);
        }
        else{
            kickerOne.setPosition(0.45);
        }

        double rpm = (shoot.getVelocity()/28)*60;
        telemetry.addData("shoot rpm", rpm);
        telemetry.addData("kickerOne Position", kickerOne.getPosition());

        telemetry.addData("clamped input", clampedInput);
        telemetry.addData("rstick", gamepad1.right_stick_x);
        telemetry.addData("speedmult", speedmult);

        telemetry.update(); //cheese
    }
}
