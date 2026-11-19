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


        rpm.add(36, 1990);//!!!!!!!!
        hood.add(36 , 0.83);


        rpm.add(41, 2050);
        hood.add(41 , 0.79);


        rpm.add(50, 2100);
        hood.add(50, 0.75);


        rpm.add(59, 2140);
        hood.add(62.5, 0.72);


        rpm.add(72, 2180);
        hood.add(72 , 0.770);///////


        rpm.add(80, 2200);
        hood.add(80, 0.750);///////


        // Clamping ceiling
        rpm.add(1000, 2300);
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
