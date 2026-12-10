package org.firstinspires.ftc.opModes;

import androidx.annotation.NonNull;
import androidx.core.math.MathUtils;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import robotUtil.*;

@TeleOp(name = "Guitar Op")

public class GuitarSigma extends OpMode {

    private DcMotor Intake;
    private DcMotor Transfer;
    private DcMotorEx Shoot;
    private Servo servo;
    private GoBildaPinpointDriver pinpoint;
    //private float frcHeading;
    private float speedMult = 0.8f;
    private RobotUtil calc;
    int defaultRPM = 3500;
    private float targetVelocity;
    //doin bit flag stuff
    byte servoData = 0;
    @Override
    public void init() {
        Robot robot = Robot.startTeleOp(this);
        calc = robot.getCalc();
        pinpoint = robot.getPinpoint();
        //frcHeading = (float)pinpoint.getHeading(Constants.unit.AU);
        Intake = robot.getUtilMotors().get(0);
        Transfer = robot.getUtilMotors().get(1);
        if(!(robot.getUtilMotors().get(2) instanceof DcMotorEx))throw new MonkeyBusiness("Problem with Shoot Motor");
        Shoot = (DcMotorEx) robot.getUtilMotors().get(2);
        servo = robot.getServo();
        //frcHeading =(float)pinpoint.getHeading(Constants.unit.AU);
    }
    @Override
    public void start(){
        speedMult = 0.5f + MathUtils.clamp(gamepad1.right_stick_x, -0.4f, 5f);
        targetVelocity = getTargetVelocity();
        try{
            Thread.sleep(250);
        }catch (InterruptedException ignored){}
        servoData=0x01;
        servo.setPosition(0);
    }

    @Override
    public void loop() {
        //float temp = (float)pinpoint.getHeading(Constants.unit.AU.getUnnormalized());
        pinpoint.update();
        //frcHeading += gamepad1.back?-frcHeading:
        // AngleUnit.normalizeDegrees((float) pinpoint.getHeading(Constants.unit.AU.getUnnormalized())-temp);
        targetVelocity = getTargetVelocity();
        Intake.setPower(gamepad2.a?1:gamepad2.x?-1:0);
        Transfer.setPower(gamepad2.b?1:gamepad2.y?-1:0);
        Shoot.setVelocity(targetVelocity*(gamepad2.dpad_down?1:gamepad2.dpad_up?-1:0));
        if(gamepad1.left_bumper&&((servoData&0x01)==0)){
            servoData|=0x01;
            servoData^=0x10;
            servo.setPosition(1-((float)(servoData&0x10)/0x10));
        }else if(!gamepad1.left_bumper&&(servoData&0x01)!=0)servoData &= ~0x01;

        speedMult = 0.5f + MathUtils.clamp(gamepad1.right_stick_x, -0.4f, 5f);
        //float roboYaw = AngleUnit.RADIANS.fromUnit(Constants.unit.AU, frcHeading);
        double[] speeds = getSpeeds();
        for(int i = 0; i < speeds.length; i++)speeds[i]*=2*Math.PI;
        for(int i = 0; i < speeds.length; i++)speeds[i]*=60;
        calc.setVelocity(speeds);
        telemetry.addData("Position: ", calc.getPosition());
        telemetry.addData("Servo Position: ", servo.getPosition());
    }

    @NonNull
    private double[] getSpeeds() {
        float y =  (gamepad1.a?(gamepad1.b?0:1):gamepad1.b?-1:0);
        float x = - 1.1f * (gamepad1.x?(gamepad1.y?0:-1):gamepad1.y?1:0);
        float rx = - (gamepad1.dpad_down?(gamepad1.dpad_up?0:-1):gamepad1.dpad_up?1:0);
        //float x =(float) (lx * Math.cos(roboYaw) + ly * Math.sin(roboYaw));
        //float y =(float) (ly * Math.cos(roboYaw) - lx * Math.sin(roboYaw));

        double FL = (y + x + rx) * speedMult;
        double BL = (y - x + rx) * speedMult;
        double FR = (y - x - rx) * speedMult;
        double BR = (y + x - rx) * speedMult;
        if(y==0&&x==0&&rx==0){
            return new double[]{
                    -1/120.0,
                    1/120.0,
                    -1/120.0,
                    1/120.0
            };
        }
        return new double[]{
                FL, BL, FR, BR
        };
    }

    private float getTargetVelocity(){
        float targetRPM = (defaultRPM + (gamepad2.right_stick_x*100));

        return (targetRPM /60)*28;
    }
}
