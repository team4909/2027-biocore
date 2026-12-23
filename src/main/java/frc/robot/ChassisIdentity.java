package frc.robot;

import java.io.IOException;
import java.net.HttpURLConnection;
import java.net.NetworkInterface;
import java.net.URI;
import java.nio.charset.StandardCharsets;
import java.net.SocketException;
import java.util.HexFormat;
import java.util.Properties;
import java.util.Set;
import java.util.TreeSet;
import java.util.regex.Pattern;

/** Shared by the robot and the standalone SystemCore reader. */
public final class ChassisIdentity {
    private static final URI OS_INFO = URI.create("http://127.0.0.1:4800/api/oshash");
    private static final Pattern SERIAL = Pattern.compile("\"serial\"\\s*:\\s*\"([0-9a-fA-F]{16})\"");

    private ChassisIdentity() {}

    /** Read once at startup. Alpha 8 may return a blank WPILib serial on beta17. */
    public static String resolveSerial(String wpilibSerial) {
        if (wpilibSerial != null && !wpilibSerial.isBlank()) {
            return wpilibSerial.strip();
        }
        try {
            return readDashboardSerial(OS_INFO);
        } catch (IOException error) {
            System.err.println("Local SystemCore serial unavailable: " + error.getMessage());
            return "";
        }
    }

    static String readDashboardSerial(URI endpoint) throws IOException {
        var connection = (HttpURLConnection) endpoint.toURL().openConnection();
        connection.setConnectTimeout(300);
        connection.setReadTimeout(500);
        connection.setInstanceFollowRedirects(false);
        try {
            if (connection.getResponseCode() != 200) {
                throw new IOException("HTTP " + connection.getResponseCode());
            }
            try (var input = connection.getInputStream()) {
                return parseSerial(new String(input.readNBytes(8192), StandardCharsets.UTF_8));
            }
        } finally {
            connection.disconnect();
        }
    }

    static String parseSerial(String json) {
        var match = SERIAL.matcher(json);
        return match.find() ? match.group(1) : "";
    }

    public static Properties config() {
        var config = new Properties();
        try (var input = ChassisIdentity.class.getResourceAsStream("/systemcore.properties")) {
            if (input == null) {
                throw new IllegalStateException("Missing systemcore.properties");
            }
            config.load(input);
            return config;
        } catch (IOException error) {
            throw new IllegalStateException("Cannot read systemcore.properties", error);
        }
    }

    public static Set<String> localAddresses() {
        var addresses = new TreeSet<String>();
        try {
            for (var interfaces = NetworkInterface.getNetworkInterfaces(); interfaces.hasMoreElements();) {
                var address = interfaces.nextElement().getHardwareAddress();
                if (address != null && address.length == 6) {
                    addresses.add(HexFormat.ofDelimiter(":").formatHex(address));
                }
            }
        } catch (SocketException error) {
            throw new IllegalStateException("Cannot read controller network interfaces", error);
        }
        return addresses;
    }

    public static boolean isRed(String serial, Set<String> addresses, Properties config) {
        String id = serial == null ? "" : serial.strip();
        String red = config.getProperty("red.serial", "").strip();
        String blue = config.getProperty("blue.serial", "").strip();
        if (!red.isEmpty() && red.equalsIgnoreCase(blue)) {
            throw new IllegalStateException("Red and blue cannot share a serial number");
        }
        if (!id.isEmpty() && id.equalsIgnoreCase(blue)) {
            return false;
        }
        if (!red.isEmpty() && !id.isEmpty()) {
            return id.equalsIgnoreCase(red);
        }
        String mac = config.getProperty("red.mac", "").strip();
        return !mac.isEmpty() && addresses.stream().anyMatch(mac::equalsIgnoreCase);
    }
}
