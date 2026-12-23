package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import java.util.Properties;
import java.util.Set;
import org.junit.jupiter.api.Test;

class RobotProfileTest {
    private final Properties config = new Properties();

    RobotProfileTest() {
        config.setProperty("red.serial", "ABC");
        config.setProperty("blue.serial", "DEF");
        config.setProperty("red.bus", "CANivore2");
        config.setProperty("blue.bus", "");
    }

    @Test
    void selectsPhysicalChassisAndBus() {
        assertEquals(new RobotProfile(true, "CANivore2"), RobotProfile.select(" abc ", Set.of(), config));
        assertEquals(new RobotProfile(false, ""), RobotProfile.select("DEF", Set.of(), config));
    }

    @Test
    void defaultsToBlueAndRejectsDuplicateSerials() {
        assertFalse(RobotProfile.select("", Set.of(), config).red());
        assertFalse(RobotProfile.select("unknown", Set.of(), config).red());
        config.setProperty("blue.serial", "abc");
        assertThrows(IllegalStateException.class, () -> RobotProfile.select("ABC", Set.of(), config));
    }

    @Test
    void matchesRedByMacWhenSerialUnavailable() {
        config.setProperty("red.mac", "aa:bb:cc:dd:ee:ff");
        var red = Set.of("AA:BB:CC:DD:EE:FF");
        assertTrue(RobotProfile.select(null, red, config).red());
        assertFalse(RobotProfile.select("DEF", red, config).red());
        config.setProperty("red.serial", "");
        config.setProperty("blue.serial", "");
        assertTrue(RobotProfile.select("", red, config).red());
        assertFalse(RobotProfile.select("", Set.of(), config).red());
        assertFalse(RobotProfile.select("unknown", Set.of(), config).red());
    }

    @Test
    void explicitSelectionOverridesDetection() {
        config.setProperty("chassis", "red");
        assertEquals(new RobotProfile(true, "CANivore2"), RobotProfile.select("", Set.of(), config));
        config.setProperty("chassis", "blue");
        assertEquals(new RobotProfile(false, ""), RobotProfile.select("", Set.of(), config));
        config.setProperty("chassis", "invalid");
        assertThrows(IllegalStateException.class, () -> RobotProfile.select("", Set.of(), config));
    }

    @Test
    void dashboardSerialSelectsRedWithoutMac() {
        var settings = ChassisIdentity.config();
        settings.setProperty("chassis", "auto");
        String serial = ChassisIdentity.parseSerial("{\"serial\" : \"8671f631411e0262\"}");
        assertEquals("8671f631411e0262", serial);
        assertTrue(RobotProfile.select(serial, Set.of(), settings).red());
        assertEquals("d50977809b98d11c", settings.getProperty("blue.serial"));
        assertEquals(new RobotProfile(false, ""), RobotProfile.select("D50977809B98D11C", Set.of(), settings));
        assertFalse(RobotProfile.select("1234567890abcdef",
                Set.of(settings.getProperty("red.mac")), settings).red());
        assertEquals("", ChassisIdentity.parseSerial("{\"serial\":null}"));
        assertEquals("", ChassisIdentity.parseSerial("{\"serial\":\"unknown\"}"));
        assertEquals("ABC", ChassisIdentity.resolveSerial(" ABC "));
    }
}
