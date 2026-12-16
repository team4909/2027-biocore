package frc.robot.subsystems.LED;

import com.ctre.phoenix6.hardware.CANdle;
import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.controls.SolidColor;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import com.ctre.phoenix6.signals.RGBWColor;
import edu.wpi.first.math.MathUtil;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Vision.Vision;

public class LEDSubsystem extends SubsystemBase {
    private static final int FIRST_LED = 8; // Skip the CANdle's built-in LEDs.
    private static final boolean IS_RED = "030a827b".equalsIgnoreCase(RobotController.getSerialNumber());
    private static final int[] STRIP_LENGTHS = {IS_RED ? 19 : 45, 19, 19, 19};
    private static final int LED_COUNT = java.util.Arrays.stream(STRIP_LENGTHS).sum();

    private final CANdle candle;
    private final CommandSwerveDrivetrain drivetrain;
    private final Vision vision;

    public LEDSubsystem(int canID, CommandSwerveDrivetrain drivetrain, Vision vision) {
        this.drivetrain = drivetrain;
        this.vision = vision;
        candle = new CANdle(canID);

        CANdleConfiguration config = new CANdleConfiguration();
        config.LED.BrightnessScalar = 0.7;
        candle.getConfigurator().apply(config);
    }

    private void setColor(int start, int count, int red, int green, int blue) {
        if (count > 0) {
            candle.setControl(new SolidColor(start, start + count - 1)
                .withColor(new RGBWColor(red, green, blue, 0)));
        }
    }

    @Override
    public void periodic() {
        if (DriverStation.isDisabled()) {
            showBatteryLevel();
        } else {
            showSpeedAndVision();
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

    private void showSpeedAndVision() {
        int half = LED_COUNT / 2;
        var speeds = drivetrain.getState().Speeds;
        double speed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
        int green = (int) Math.round(MathUtil.interpolate(50, 255, speed / 5.0));
        setColor(FIRST_LED, half, 0, green, 0);

        boolean left = vision.hasTarget(0);
        boolean right = vision.hasTarget(1);
        int purple = 30;
        if (left && right) {
            purple = 232;
        } else if (left || right) {
            purple = 128;
        }
        setColor(FIRST_LED + half, LED_COUNT - half, purple, 0, purple);
    }
}
