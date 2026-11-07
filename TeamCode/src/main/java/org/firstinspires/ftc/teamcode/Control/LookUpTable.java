package org.firstinspires.ftc.teamcode.Control;
import com.arcrobotics.ftclib.util.InterpLUT;

public class LookUpTable {
    InterpLUT rpm = new InterpLUT();
    InterpLUT hood = new InterpLUT();
    InterpLUT time = new InterpLUT();
    InterpLUT transferPower = new InterpLUT();
    public LookUpTable(){

        // Clamping floor
        rpm.add(-1000, 1000);
        hood.add(-1000, 0.9);
        time.add(-1000, 0.46);
        transferPower.add(-1000, 1.0);
        // New values from firm table


        rpm.add(37, 1170);//!!!!!!!!
        hood.add(37 , 0.83);


        rpm.add(44, 1232);
        hood.add(44 , 0.79);


        rpm.add(52, 1240);
        hood.add(52, 0.75);


        rpm.add(62.5, 1290);
        hood.add(62.5, 0.72);


        rpm.add(72, 1355);
        hood.add(72 , 0.770);///////


        rpm.add(80, 1365);
        hood.add(80, 0.750);///////


        rpm.add(96, 1400);
        hood.add(96, 0.73);///////


        // Clamping ceiling
        rpm.add(1000, 3000);
        hood.add(1000, 0.6);
        time.add(1000, 0.97);
        transferPower.add(1000, 0.5);


        rpm.createLUT();
        hood.createLUT();
        time.createLUT();
        transferPower.createLUT();

    }

    public double getRPM(double distance){
        return rpm.get(distance);
    }

    public double getHood(double distance){
        return hood.get(distance);
    }

    public double getTime(double distance){
        return time.get(distance);
    }

    public double getTransferPower(double distance){
        return transferPower.get(distance);
    }


}
