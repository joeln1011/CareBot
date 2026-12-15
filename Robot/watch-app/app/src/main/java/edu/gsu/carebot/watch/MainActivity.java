package edu.gsu.carebot.watch;

import android.Manifest;
import android.app.Activity;
import android.content.pm.PackageManager;
import android.graphics.Color;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
import android.net.ConnectivityManager;
import android.net.Network;
import android.net.NetworkCapabilities;
import android.net.NetworkRequest;
import android.net.wifi.WifiNetworkSpecifier;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.Looper;
import android.os.VibrationEffect;
import android.os.Vibrator;
import android.util.TypedValue;
import android.view.Gravity;
import android.view.View;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.TextView;

import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.nio.charset.StandardCharsets;

/**
 * CareBot watch app: the patient taps CALL, the robot comes to them, and the
 * watch vibrates when it arrives.  Talks to the robot over the robot's own
 * Wi-Fi ("GoPiGo", robot at 10.10.10.10) and reports the signal strength so
 * the dashboard can show roughly how near the patient is.
 */
public class MainActivity extends Activity {
    private static final String ROBOT = "http://10.10.10.10:8000";
    private static final String ROBOT_SSID = "GoPiGo";
    private static final int POLL_MS = 1500;
    private static final int PERMISSION_REQUEST = 1;

    private ConnectivityManager cm;
    private ConnectivityManager.NetworkCallback wifiCallback;
    private volatile Network wifi;            // Wi-Fi network (traffic must not go via the phone)
    private volatile int rssi = 0;            // dBm of the robot's Wi-Fi, 0 = unknown

    private final Handler ui = new Handler(Looper.getMainLooper());
    private Handler net;
    private HandlerThread netThread;
    private boolean polling;
    private String lastState = "";

    private TextView status, detail;
    private Button call;

    @Override
    protected void onCreate(Bundle saved) {
        super.onCreate(saved);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        cm = getSystemService(ConnectivityManager.class);
        netThread = new HandlerThread("carebot-net");
        netThread.start();
        net = new Handler(netThread.getLooper());
        setContentView(buildUi());
    }

    @Override
    protected void onResume() {
        super.onResume();
        if (Build.VERSION.SDK_INT >= 33
                && checkSelfPermission(Manifest.permission.NEARBY_WIFI_DEVICES) != PackageManager.PERMISSION_GRANTED) {
            show("Allow \"Nearby devices\"", "needed to join the robot's Wi-Fi");
            requestPermissions(new String[]{Manifest.permission.NEARBY_WIFI_DEVICES}, PERMISSION_REQUEST);
        } else {
            requestWifi();
        }
        polling = true;
        net.post(poller);
    }

    @Override
    public void onRequestPermissionsResult(int code, String[] perms, int[] results) {
        if (code == PERMISSION_REQUEST && results.length > 0 && results[0] == PackageManager.PERMISSION_GRANTED) {
            requestWifi();
        } else {
            show("Permission needed", "Allow Nearby devices for CareBot");
        }
    }

    @Override
    protected void onPause() {
        super.onPause();
        polling = false;
        net.removeCallbacks(poller);
        // keep the Wi-Fi request: the system's "Connect to device" prompt is an
        // activity on top of ours, so releasing here would cancel that prompt
    }

    @Override
    protected void onDestroy() {
        super.onDestroy();
        if (wifiCallback != null) {
            try {
                cm.unregisterNetworkCallback(wifiCallback);
            } catch (IllegalArgumentException ignored) {
                // already released (request timed out)
            }
            wifiCallback = null;
        }
        netThread.quitSafely();
    }

    // ------------------------------------------------------------------ UI
    private View buildUi() {
        LinearLayout col = new LinearLayout(this);
        col.setOrientation(LinearLayout.VERTICAL);
        col.setGravity(Gravity.CENTER);
        col.setBackgroundColor(Color.BLACK);
        int pad = dp(20);
        col.setPadding(pad, pad, pad, pad);

        TextView title = label("CareBot", 15, Color.rgb(53, 208, 224));
        title.setTypeface(Typeface.DEFAULT_BOLD);
        status = label("Connecting...", 13, Color.WHITE);
        status.setOnClickListener(v -> {               // tap the status text = reconnect now
            wifi = null;
            ui.post(reconnect);
        });
        detail = label("", 11, Color.rgb(139, 149, 163));

        call = new Button(this);
        call.setText("CALL");
        call.setTextSize(TypedValue.COMPLEX_UNIT_SP, 20);
        call.setTypeface(Typeface.DEFAULT_BOLD);
        call.setTextColor(Color.WHITE);
        call.setBackground(shape(Color.rgb(46, 160, 90), GradientDrawable.OVAL));
        LinearLayout.LayoutParams big = new LinearLayout.LayoutParams(dp(96), dp(96));
        big.setMargins(0, dp(6), 0, dp(6));
        call.setLayoutParams(big);
        call.setOnClickListener(v -> send("/api/call", "{}"));

        Button cancel = new Button(this);
        cancel.setText("Cancel");
        cancel.setAllCaps(false);
        cancel.setTextSize(TypedValue.COMPLEX_UNIT_SP, 12);
        cancel.setTextColor(Color.WHITE);
        cancel.setBackground(shape(Color.rgb(120, 40, 36), GradientDrawable.RECTANGLE));
        cancel.setLayoutParams(new LinearLayout.LayoutParams(dp(90), dp(34)));
        cancel.setOnClickListener(v -> send("/api/control", "{\"action\":\"stop\"}"));

        col.addView(title);
        col.addView(status);
        col.addView(call);
        col.addView(cancel);
        col.addView(detail);
        return col;
    }

    private TextView label(String s, int sp, int color) {
        TextView t = new TextView(this);
        t.setText(s);
        t.setTextSize(TypedValue.COMPLEX_UNIT_SP, sp);
        t.setTextColor(color);
        t.setGravity(Gravity.CENTER);
        return t;
    }

    private GradientDrawable shape(int color, int kind) {
        GradientDrawable d = new GradientDrawable();
        d.setShape(kind);
        d.setColor(color);
        if (kind == GradientDrawable.RECTANGLE) d.setCornerRadius(dp(17));
        return d;
    }

    private int dp(int v) {
        return Math.round(v * getResources().getDisplayMetrics().density);
    }

    private void show(String main, String small) {
        ui.post(() -> {
            status.setText(main);
            detail.setText(small);
        });
    }

    // ------------------------------------------------------------------ network
    /**
     * Ask Android for a direct, local-only connection to the robot's hotspot.
     * DexterOS redirects all web traffic on "GoPiGo" to its own page, so the
     * watch's normal Wi-Fi settings treat it as a sign-in network and refuse
     * it; a network requested by the app with a WifiNetworkSpecifier is
     * app-scoped and skips that check (the user approves it once).
     */
    private void requestWifi() {
        if (wifiCallback != null) return;
        NetworkRequest req = new NetworkRequest.Builder()
                .addTransportType(NetworkCapabilities.TRANSPORT_WIFI)
                .removeCapability(NetworkCapabilities.NET_CAPABILITY_INTERNET)  // the robot has no internet
                .setNetworkSpecifier(new WifiNetworkSpecifier.Builder().setSsid(ROBOT_SSID).build())
                .build();
        show("Connecting to CareBot...", "approve \"" + ROBOT_SSID + "\" if asked");
        wifiCallback = new ConnectivityManager.NetworkCallback() {
            @Override
            public void onAvailable(Network n) {
                wifi = n;
            }

            @Override
            public void onUnavailable() {
                wifiCallback = null;
                show("Robot Wi-Fi not found", "retrying - is CareBot switched on?");
                ui.postDelayed(reconnect, 5000);
            }

            @Override
            public void onLost(Network n) {
                // the robot restarted (its Wi-Fi went away): ask again in a few seconds
                if (n.equals(wifi)) wifi = null;
                show("Robot Wi-Fi lost", "reconnecting...");
                ui.postDelayed(reconnect, 3000);
            }

            @Override
            public void onCapabilitiesChanged(Network n, NetworkCapabilities caps) {
                int s = caps.getSignalStrength();
                if (s != NetworkCapabilities.SIGNAL_STRENGTH_UNSPECIFIED) rssi = s;
            }
        };
        cm.requestNetwork(req, wifiCallback, 60000);
    }

    /** Drop the old Wi-Fi request and make a new one (robot restarted, or the user tapped). */
    private final Runnable reconnect = new Runnable() {
        @Override
        public void run() {
            if (!polling || wifi != null) return;          // app in background, or already back
            if (wifiCallback != null) {
                try {
                    cm.unregisterNetworkCallback(wifiCallback);
                } catch (IllegalArgumentException ignored) {
                    // already released
                }
                wifiCallback = null;
            }
            requestWifi();
        }
    };

    private JSONObject http(String method, String path, String body) throws Exception {
        Network n = wifi;
        if (n == null) throw new IllegalStateException("no Wi-Fi");
        URL url = new URL(ROBOT + path + (body == null ? "?rssi=" + rssi : ""));
        HttpURLConnection c = (HttpURLConnection) n.openConnection(url);
        try {
            c.setConnectTimeout(2500);
            c.setReadTimeout(4000);
            c.setRequestMethod(method);
            if (body != null) {
                JSONObject b = new JSONObject(body);
                b.put("rssi", rssi);
                b.put("source", "watch");
                c.setDoOutput(true);
                c.setRequestProperty("Content-Type", "application/json");
                try (OutputStream o = c.getOutputStream()) {
                    o.write(b.toString().getBytes(StandardCharsets.UTF_8));
                }
            }
            try (InputStream in = c.getInputStream()) {
                ByteArrayOutputStream buf = new ByteArrayOutputStream();
                byte[] chunk = new byte[2048];
                int k;
                while ((k = in.read(chunk)) > 0) buf.write(chunk, 0, k);
                return new JSONObject(buf.toString("UTF-8"));
            }
        } finally {
            c.disconnect();
        }
    }

    private final Runnable poller = new Runnable() {
        @Override
        public void run() {
            if (!polling) return;
            try {
                JSONObject s = http("GET", "/api/watch", null);
                String state = s.optString("state");
                String msg = s.optString("message");
                String small = (rssi != 0 ? "signal " + rssi + " dBm" : "");
                if (!s.isNull("dist_mm")) small = String.format("%.1f m away · ", s.optInt("dist_mm") / 1000.0) + small;
                if (!s.optBoolean("armed")) small = "robot not armed · " + small;
                if (state.equals("ARRIVED") && !lastState.equals("ARRIVED")) buzz();
                lastState = state;
                show(msg, small);
                ui.post(() -> call.setEnabled(!s.optBoolean("running")));
            } catch (Exception e) {
                if (wifi != null) show("Can't reach CareBot", "connected to Wi-Fi, robot app not answering");
            }
            net.postDelayed(this, POLL_MS);
        }
    };

    private void send(String path, String body) {
        show("Sending...", "");
        net.post(() -> {
            try {
                JSONObject r = http("POST", path, body);
                String fallback = path.equals("/api/control") ? "CareBot stopped." : "OK";
                show(r.optString("message", r.optBoolean("ok") ? fallback : "Not accepted"), "");
            } catch (Exception e) {
                show("Can't reach CareBot", wifi == null ? "not connected to the robot's Wi-Fi yet" : "robot app not answering");
            }
        });
    }

    private void buzz() {
        Vibrator v = getSystemService(Vibrator.class);
        if (v != null) v.vibrate(VibrationEffect.createWaveform(new long[]{0, 400, 200, 400, 200, 700}, -1));
    }
}
