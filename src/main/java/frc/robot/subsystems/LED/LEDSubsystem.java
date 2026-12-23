package frc.robot.subsystems.LED;

import com.ctre.phoenix6.hardware.CANdle;
import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.controls.SolidColor;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import com.ctre.phoenix6.signals.RGBWColor;
import edu.wpi.first.math.MathUtil;
import frc.robot.subsystems.Vision.Vision;

public class LEDSubsystem extends SubsystemBase {
    private static final int FIRST_LED = 8; // External strips follow the onboard LEDs.
    private static final String SERIAL = RobotController.getSerialNumber();
    private static final boolean IS_RED = "030a827b".equalsIgnoreCase(SERIAL);
    private static final int CANDLE_ID = "032243c9".equalsIgnoreCase(SERIAL) ? 0 : 15;
    private static final int[] STRIP_LENGTHS = {IS_RED ? 19 : 45, 19, 19, 19};
    private static final int LEFT_CAMERA = 0; // frontleftcam
    private static final int RIGHT_CAMERA = 1; // frontrightcam
    // Assume the first two strips are on the left and the remaining strips are on the right.
    private static final int LEFT_STRIP_COUNT = 2;
    private static final int LEFT_LED_COUNT = java.util.Arrays.stream(STRIP_LENGTHS, 0, LEFT_STRIP_COUNT).sum();
    private static final int LED_COUNT = java.util.Arrays.stream(STRIP_LENGTHS).sum();

    private final CANdle candle;
    private final Vision vision;
    private boolean connected;
    private double nextCheck;

    public LEDSubsystem(Vision vision) {
        this.vision = vision;
        candle = new CANdle(CANDLE_ID);

        CANdleConfiguration config = new CANdleConfiguration();
        config.LED.BrightnessScalar = 0.7;
        var status = candle.getConfigurator().apply(config);
        if (!status.isOK()) {
            DriverStation.reportWarning("CANdle " + CANDLE_ID + " configuration failed on "
                + candle.getNetwork() + ": " + status, false);
        }
    }

    private void setColor(int start, int count, int red, int green, int blue) {
        if (count > 0) {
            var status = candle.setControl(new SolidColor(start, start + count - 1)
                .withColor(new RGBWColor(red, green, blue, 0)));
            if (!status.isOK() && connected) {
                connected = false;
                DriverStation.reportWarning("CANdle LED command failed: " + status, false);
            }
        }
    }

    @Override
    public void periodic() {
        double now = RobotController.getFPGATime() / 1e6;
        if (now >= nextCheck) {
            nextCheck = now + 1.0;
            boolean online = candle.isConnected();
            if (!online && connected) {
                DriverStation.reportWarning("Lost CANdle " + candle.getDeviceID()
                    + " on " + candle.getNetwork(), false);
            }
            connected = online;
            edu.wpi.first.wpilibj.smartdashboard.SmartDashboard.putBoolean("CANdle/Connected", online);
            setColor(0, FIRST_LED, 0, 0, 100);
        }
        if (DriverStation.isDisabled()) {
            showBatteryLevel();
        } else {
            showCameraStatus();
        }
    }

    private void showBatteryLevel() {
        double fraction = MathUtil.clamp((RobotController.getBatteryVoltage() - 10.0) / 2.8, 0.0, 1.0);
        int start = FIRST_LED;
        for (int length : STRIP_LENGTHS) {
            int lit = (int) (length * fraction);
            setColor(start, lit, 0, 0, 255);
            setColor(start + lit, length - lit, 0, 0, 0);
            start += length;
        }
    }

    private void showCameraStatus() {
        setCameraColor(FIRST_LED, LEFT_LED_COUNT, vision.hasTarget(LEFT_CAMERA));
        setCameraColor(FIRST_LED + LEFT_LED_COUNT, LED_COUNT - LEFT_LED_COUNT, vision.hasTarget(RIGHT_CAMERA));
    }

    private void setCameraColor(int start, int count, boolean hasTarget) {
        if (hasTarget) {
            setColor(start, count, 0, 255, 0);
        } else {
            setColor(start, count, 255, 0, 0);
        }
    }
}
