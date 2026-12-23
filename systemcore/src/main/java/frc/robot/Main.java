package frc.robot;

import org.wpilib.framework.RobotBase;
import org.wpilib.framework.TimedRobot;
import org.wpilib.system.RobotController;

/** Controller identification only. No motor, LED or CAN devices are created. */
public final class Main {
    private Main() {}

    public static void main(String... args) {
        RobotBase.startRobot(IdentificationRobot::new);
    }

    private static final class IdentificationRobot extends TimedRobot {
        private final java.util.Properties config = ChassisIdentity.config();
        private final String serial = ChassisIdentity.resolveSerial(RobotController.getSerialNumber());
        private final java.util.Set<String> addresses = ChassisIdentity.localAddresses();
        private final boolean red = ChassisIdentity.isRed(serial, addresses, config);
        private int cycles;

        @Override
        public void robotPeriodic() {
            // Repeat so a Driver Station connected after startup sees the result.
            if (cycles++ % 250 == 0) {
                System.out.println(serial.isBlank()
                        ? "SystemCore serial unavailable."
                        : "SystemCore serial: " + serial);
                System.out.println("Detected chassis: " + (red ? "RED" : "BLUE")
                        + " | Local MACs: " + addresses);
            }
        }
    }
}
