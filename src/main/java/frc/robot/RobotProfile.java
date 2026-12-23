package frc.robot;

import org.wpilib.framework.RobotBase;
import org.wpilib.system.RobotController;
import java.util.Set;
import java.util.Properties;

/** Physical chassis identity, independent of Driver Station alliance. */
public record RobotProfile(boolean red, String drivetrainBus) {
    private static class Holder {
        static final RobotProfile CURRENT = load();
    }

    public static RobotProfile current() {
        return Holder.CURRENT;
    }

    private static RobotProfile load() {
        var config = ChassisIdentity.config();
        String chassis = config.getProperty("chassis", "auto");
        if (RobotBase.isSimulation()) {
            return new RobotProfile(chassis.equals("red"), "");
        }
        return chassis.equals("auto")
                ? select(ChassisIdentity.resolveSerial(RobotController.getSerialNumber()),
                        ChassisIdentity.localAddresses(), config)
                : select("", Set.of(), config);
    }

    static RobotProfile select(String serial, Set<String> addresses, Properties config) {
        String chassis = config.getProperty("chassis", "auto");
        boolean red = switch (chassis) {
            case "auto" -> ChassisIdentity.isRed(serial, addresses, config);
            case "red" -> true;
            case "blue" -> false;
            default -> throw new IllegalStateException("Invalid chassis " + chassis);
        };
        String key = red ? "red.bus" : "blue.bus";
        String bus = config.getProperty(key);
        if (bus == null) {
            throw new IllegalStateException("Missing " + key + " in systemcore.properties");
        }
        return new RobotProfile(red, bus.strip());
    }
}
