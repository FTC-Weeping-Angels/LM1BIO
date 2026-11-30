package org.firstinspires.ftc.teamcode.Control;
import com.arcrobotics.ftclib.util.InterpLUT;

public class LookUpTable {
    InterpLUT rpm = new InterpLUT();
    InterpLUT hood = new InterpLUT();
    InterpLUT time = new InterpLUT();
    InterpLUT transferPower = new InterpLUT();
    public LookUpTable(){

        // Clamping floor
        rpm.add(-1000, 1910);
        hood.add(-1000, 0.9);
        time.add(-1000, 0.46);
        transferPower.add(-1000, 1.0);
        // New values from firm table


        rpm.add(27, 1920);//!!!!!!!!
        hood.add(27 , 0.83);
        time.add(27, 0.5);

        rpm.add(31, 2060);//!!!!!!!!
        hood.add(31 , 0.83);
        time.add(31,.68);

        rpm.add(44, 2090);
        hood.add(44 , 0.79);
        time.add(44,.78);

        rpm.add(50, 2155);
        hood.add(50, 0.75);
        time.add(50,.84);

        rpm.add(55, 2200);
        hood.add(55, 0.72);
        time.add(55,.87);

        rpm.add(65, 2300);
        hood.add(65 , 0.770);///////
        time.add(65,.93);

        rpm.add(75, 2405);
        hood.add(75, 0.750);///////
        time.add(75,.93);

        rpm.add(88, 2520);
        hood.add(88, 0.750);/////
        time.add(88,.93);
        // Clamping ceiling
        rpm.add(1000, 2520);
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
