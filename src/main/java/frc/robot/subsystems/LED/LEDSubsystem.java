package frc.robot.subsystems.LED;

import com.ctre.phoenix6.hardware.CANdle;
import frc.robot.RobotProfile;
import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.controls.SolidColor;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.RobotController;
import org.wpilib.command2.SubsystemBase;
import com.ctre.phoenix6.signals.RGBWColor;

import java.util.function.DoubleSupplier;
//IMPORTANT!!! candle.setControl(new SolidColor(startIndex, endIndex).withColor(new RGBWColor(r, g, b, 0)));
public class LEDSubsystem extends SubsystemBase {
    private CANdle candle;
    private static final int frontStrip = RobotProfile.current().red() ? 19 : 45;
    private static final int backStart = 8 + frontStrip;
    private static final int leftStart = backStart + 19;
    private static final int rightStart = leftStart + 19;
    private static final int totalLEDs = rightStart + 19;

    private final int leftStrip = 19;
    private final int backStrip = 19;
    private final int rightStrip = 19;
    private final double maxVoltage = 12.8;
    private final double minVoltage = 10;

    private int frontEndIndex;
    private int leftEndIndex;
    private int backEndIndex;
    private int rightEndIndex;



    public LEDSubsystem(int canID, DoubleSupplier speedSupplier) {
        candle = new CANdle(canID, new com.ctre.phoenix6.CANBus());

        CANdleConfiguration config = new CANdleConfiguration();
        config.LED.BrightnessScalar = 0.7; 
        candle.getConfigurator().apply(config);
    }


    public void setSolidColor(int r, int g, int b, int startIndex, int endIndex) {
        candle.setControl(
            new SolidColor(startIndex,endIndex)                
            .withColor(new RGBWColor(r, g, b, 0))
        );
    }

    public void clearLEDs() {
        setSolidColor(0, 0, 0, 0, totalLEDs-1);
    }
    
    @Override
    public void periodic() {
        double batteryVoltage = RobotController.getBatteryVoltage();

        double fraction = Math.max(0.0, Math.min(1.0, (batteryVoltage - minVoltage) / (maxVoltage - minVoltage))); //Clamp the voltage
        //so you can't get negative numbers, or numbers bigger than 12.8/max

        frontEndIndex = (int) (frontStrip * fraction);
        leftEndIndex = (int) (leftStrip * fraction);
        backEndIndex = (int) (backStrip * fraction);
        rightEndIndex = (int) (rightStrip * fraction);

        if (RobotState.isDisabled()) {
            runDisabledLEDs();
        } else if (RobotState.isAutonomous()) {
            runAutoLEDs();
        } else {
            runTeleopLEDs();
        }
    }

    //Disabled functions
    private void runDisabledLEDs() {
        clearLEDs();

        if (frontEndIndex > 0) {
            setSolidColor(0, 0, 255, 8, 8 + frontEndIndex - 1);
        }

        if (backEndIndex > 0) {
            setSolidColor(0, 0, 255, backStart, backStart + backEndIndex - 1);
        }
        if (leftEndIndex > 0) {
            setSolidColor(0, 0, 255, leftStart, leftStart + leftEndIndex - 1);
        }
        if (rightEndIndex > 0) {
            setSolidColor(0, 0, 255, rightStart, rightStart + rightEndIndex - 1);
        }
    }

    //Autonomous functions
    private void runAutoLEDs() {   
        clearLEDs();     
    }

    //Teleop functions
    private void runTeleopLEDs() {
        clearLEDs();
    }

}