// WiFi for the PATIENT tag only (the anchors and the robot tag don't use WiFi).
// Use the SAME home WiFi as the robot and the dispenser (2.4 GHz).
#define WIFI_SSID     "YOUR_WIFI_NAME"
#define WIFI_PASSWORD "YOUR_WIFI_PASSWORD"

// If the home WiFi can't be joined, try the dispenser's own network
// (same as AP_SSID / AP_PASSWORD in the dispenser's config.py).
#define AP_SSID       "CareBot"
#define AP_PASSWORD   "carebot123"

// The patient tag sends its distances to every device on the WiFi
// ("broadcast") on this port. The robot listens on the same port.
#define UDP_PORT      4210

// Some routers block broadcasts. If the robot never hears the patient tag,
// put the robot's address here (it prints it at start-up: "WiFi OK, my address ...").
#define ROBOT_IP      ""
