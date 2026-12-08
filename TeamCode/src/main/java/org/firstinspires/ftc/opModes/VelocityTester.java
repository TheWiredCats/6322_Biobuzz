package org.firstinspires.ftc.opModes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import robotUtil.*;

import java.util.*;

@TeleOp
public class VelocityTester extends OpMode {
    Robot robot;
    RobotUtil calc;
    double[] speeds = new double[4];
    @Override
    public void init() {
        robot = Robot.startTeleOp(this);
        calc = robot.getCalc();
    }

    @Override
    public void loop() {
        // FL BL FR BR
        speeds[0]=speeds[2]=-0.01;
        speeds[1]=speeds[3]=0.01;
        if(gamepad1.y){
            speeds[0]=speeds[1]=speeds[2]=speeds[3]=1;
        } else if(gamepad1.x) {
            speeds[0]=speeds[2]=-1;
            speeds[1]=speeds[3]=1;
        } else if(gamepad1.b) {
            speeds[0]=speeds[2]=1;
            speeds[1]=speeds[3]=-1;
        } else if(gamepad1.a) {
            speeds[0]=speeds[1]=speeds[2]=speeds[3]=-1;
        }
        adjust();
        calc.setVelocity(AngleUnit.RADIANS, speeds);
    }
    private void adjust(){
        for(int i = 0; i<4; i++) {
            speeds[i]*=(2*Math.PI);
        }
    }
}
