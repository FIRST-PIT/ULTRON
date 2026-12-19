package org.firstinspires.ftc.teamcode;

import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.net.HttpURLConnection;
import java.net.URI;
import java.net.URL;

/**
 * Standalone Java program to read a Limelight 3A camera plugged into
 * this computer via USB.
 *
 * The Limelight creates a virtual ethernet-over-USB interface.
 *   REST API:   http://limelight.local:5807/results
 *   Dashboard:  http://limelight.local:5801  (open in a browser)
 *
 * Compile:  javac LimelightReader.java
 * Run:      java LimelightReader
 *           java LimelightReader 10.0.0.1          (custom IP)
 *           java LimelightReader limelight.local 2  (pipeline 2)
 */
public class LimelightReader {

    private final String host;
    private final int port = 5807;

    public LimelightReader(String host) {
        this.host = host;
    }

    private String getBaseUrl() {
        return "http://" + host + ":" + port;
    }

    private String httpGet(String urlStr) {
        try {
            URL url = new URI(urlStr).toURL();
            HttpURLConnection conn = (HttpURLConnection) url.openConnection();
            conn.setConnectTimeout(2000);
            conn.setReadTimeout(2000);
            conn.setRequestMethod("GET");

            int code = conn.getResponseCode();
            if (code != 200) return null;

            BufferedReader reader = new BufferedReader(
                    new InputStreamReader(conn.getInputStream()));
            StringBuilder sb = new StringBuilder();
            String line;
            while ((line = reader.readLine()) != null) {
                sb.append(line);
            }
            reader.close();
            return sb.toString();
        } catch (Exception e) {
            return null;
        }
    }

    private void switchPipeline(int index) {
        try {
            URL url = new URI(getBaseUrl() + "/api/pipeline?index=" + index).toURL();
            HttpURLConnection conn = (HttpURLConnection) url.openConnection();
            conn.setConnectTimeout(2000);
            conn.setReadTimeout(2000);
            conn.setRequestMethod("POST");
            conn.getResponseCode();
            conn.disconnect();
        } catch (Exception e) {
            // ignore
        }
    }

    /**
     * Minimal JSON value extractor — no external libraries needed.
     * Finds "key":value or "key":"value" and returns the value as a string.
     */
    private static String jsonValue(String json, String key) {
        String search = "\"" + key + "\":";
        int idx = json.indexOf(search);
        if (idx < 0) return null;
        int start = idx + search.length();
        while (start < json.length() && json.charAt(start) == ' ') start++;
        if (start >= json.length()) return null;

        char ch = json.charAt(start);
        if (ch == '"') {
            int end = json.indexOf('"', start + 1);
            return (end > start) ? json.substring(start + 1, end) : null;
        } else if (ch == '[') {
            int depth = 0;
            int end = start;
            while (end < json.length()) {
                if (json.charAt(end) == '[') depth++;
                else if (json.charAt(end) == ']') { depth--; if (depth == 0) break; }
                end++;
            }
            return json.substring(start, end + 1);
        } else {
            int end = start;
            while (end < json.length() && json.charAt(end) != ',' && json.charAt(end) != '}') end++;
            return json.substring(start, end).trim();
        }
    }

    private static double parseDouble(String s) {
        if (s == null) return 0;
        try { return Double.parseDouble(s); } catch (NumberFormatException e) { return 0; }
    }

    private static int parseInt(String s) {
        if (s == null) return 0;
        try { return Integer.parseInt(s); } catch (NumberFormatException e) { return 0; }
    }

    /**
     * Split a JSON array of objects into individual object strings.
     * e.g. [{"a":1},{"b":2}] -> ["{"a":1}", "{"b":2}"]
     */
    private static String[] splitJsonArray(String arr) {
        if (arr == null || arr.equals("[]")) return new String[0];
        // Remove outer brackets
        String inner = arr.substring(1, arr.length() - 1).trim();
        if (inner.isEmpty()) return new String[0];

        java.util.List<String> items = new java.util.ArrayList<>();
        int depth = 0;
        int start = 0;
        for (int i = 0; i < inner.length(); i++) {
            char c = inner.charAt(i);
            if (c == '{' || c == '[') depth++;
            else if (c == '}' || c == ']') depth--;
            else if (c == ',' && depth == 0) {
                items.add(inner.substring(start, i).trim());
                start = i + 1;
            }
        }
        items.add(inner.substring(start).trim());
        return items.toArray(new String[0]);
    }

    private void printResults(String json) {
        // The API wraps results in a "Results" key
        String resultsStr = jsonValue(json, "Results");

        // If we got nested results, work with those; otherwise use the raw json
        // But Results is an object, not a simple value. Let's just work with the whole json
        // since our simple parser will find keys anywhere in the structure.

        String tv = jsonValue(json, "tv");
        String tx = jsonValue(json, "tx");
        String ty = jsonValue(json, "ty");
        String ta = jsonValue(json, "ta");
        String pipeIdx = jsonValue(json, "pipelineIndex");
        String pipeType = jsonValue(json, "pipelineType");
        String cl = jsonValue(json, "cl");
        String tl = jsonValue(json, "tl");

        // Clear screen
        System.out.print("\033[2J\033[H");
        System.out.println("============================================================");
        System.out.println("  LIMELIGHT 3A READER  (Ctrl-C to quit)");
        System.out.println("  Host: " + host + "  Dashboard: http://" + host + ":5801");
        System.out.println("============================================================");

        if (pipeIdx != null) {
            System.out.printf("Pipeline:      %s  (%s)%n", pipeIdx, pipeType != null ? pipeType : "?");
        }

        boolean hasTarget = "1".equals(tv) || "1.0".equals(tv);
        System.out.printf("Target valid:  %s%n", hasTarget ? "YES" : "NO");

        if (tx != null) {
            System.out.printf("tx / ty:       %+.1f deg / %+.1f deg%n",
                    parseDouble(tx), parseDouble(ty));
        }
        if (ta != null) {
            System.out.printf("Target area:   %.2f%%%n", parseDouble(ta));
        }

        double capLat = parseDouble(cl);
        double targLat = parseDouble(tl);
        if (capLat > 0 || targLat > 0) {
            System.out.printf("Latency:       %.0f ms capture + %.0f ms targeting = %.0f ms%n",
                    capLat, targLat, capLat + targLat);
        }

        // Bot pose
        String botpose = jsonValue(json, "botpose");
        if (botpose != null && !botpose.equals("[0,0,0,0,0,0]") && !botpose.equals("[0.0,0.0,0.0,0.0,0.0,0.0]")) {
            System.out.printf("BotPose:       %s%n", botpose);
        }

        // Fiducials (AprilTags)
        String fiducials = jsonValue(json, "Fiducial");
        if (fiducials != null) {
            String[] tags = splitJsonArray(fiducials);
            if (tags.length > 0) {
                System.out.printf("%n  AprilTags (%d):%n", tags.length);
                for (String tag : tags) {
                    String fid = jsonValue(tag, "fID");
                    String fam = jsonValue(tag, "fam");
                    String ftx = jsonValue(tag, "tx");
                    String fty = jsonValue(tag, "ty");
                    String fta = jsonValue(tag, "ta");
                    System.out.printf("    ID %-3s  family=%-10s  tx=%+6.1f  ty=%+6.1f  area=%.2f%%%n",
                            fid != null ? fid : "?",
                            fam != null ? fam : "?",
                            parseDouble(ftx), parseDouble(fty), parseDouble(fta));
                }
            }
        }

        // Detector (neural net)
        String detectors = jsonValue(json, "Detector");
        if (detectors != null) {
            String[] dets = splitJsonArray(detectors);
            if (dets.length > 0) {
                System.out.printf("%n  Neural Net Detections (%d):%n", dets.length);
                for (String d : dets) {
                    String cls = jsonValue(d, "class");
                    String conf = jsonValue(d, "conf");
                    String dtx = jsonValue(d, "tx");
                    String dty = jsonValue(d, "ty");
                    System.out.printf("    %-15s  conf=%.0f%%  tx=%+.1f  ty=%+.1f%n",
                            cls != null ? cls : "?",
                            parseDouble(conf), parseDouble(dtx), parseDouble(dty));
                }
            }
        }

        // Classifier
        String classifiers = jsonValue(json, "Classifier");
        if (classifiers != null) {
            String[] cls = splitJsonArray(classifiers);
            if (cls.length > 0) {
                System.out.printf("%n  Classifier Results (%d):%n", cls.length);
                for (String c : cls) {
                    String name = jsonValue(c, "class");
                    String conf = jsonValue(c, "conf");
                    System.out.printf("    %-15s  confidence=%.0f%%%n",
                            name != null ? name : "?", parseDouble(conf));
                }
            }
        }

        // Barcode
        String barcodes = jsonValue(json, "Barcode");
        if (barcodes != null) {
            String[] bars = splitJsonArray(barcodes);
            if (bars.length > 0) {
                System.out.printf("%n  Barcodes (%d):%n", bars.length);
                for (String b : bars) {
                    String data = jsonValue(b, "data");
                    System.out.printf("    %s%n", data != null ? data : "?");
                }
            }
        }

        // Color / Retro
        String retro = jsonValue(json, "Retro");
        if (retro != null) {
            String[] targets = splitJsonArray(retro);
            if (targets.length > 0) {
                System.out.printf("%n  Color/Retro Targets (%d):%n", targets.length);
                for (String t : targets) {
                    String rtx = jsonValue(t, "tx");
                    String rty = jsonValue(t, "ty");
                    String rta = jsonValue(t, "ta");
                    System.out.printf("    tx=%+.1f  ty=%+.1f  area=%.2f%%%n",
                            parseDouble(rtx), parseDouble(rty), parseDouble(rta));
                }
            }
        }

        // Python output
        String pyout = jsonValue(json, "llpython");
        if (pyout != null && !pyout.equals("[]") && !pyout.equals("[0,0,0,0,0,0,0,0]")) {
            System.out.printf("%n  Python output: %s%n", pyout);
        }

        System.out.println("\n------------------------------------------------------------");
    }

    public void run() {
        String url = getBaseUrl() + "/results";

        System.out.println("Connecting to Limelight at " + getBaseUrl() + " ...");
        System.out.println("Dashboard (open in browser): http://" + host + ":5801");
        System.out.println();

        int failures = 0;
        while (true) {
            String json = httpGet(url);

            if (json == null) {
                failures++;
                if (failures == 1) {
                    System.out.println("Waiting for Limelight at " + getBaseUrl() + " ...");
                    System.out.println("Make sure:");
                    System.out.println("  1. Limelight is plugged in via USB (blue LED on)");
                    System.out.println("  2. The USB ethernet interface is up");
                    System.out.println("     (System Preferences > Network — look for a new interface)");
                    System.out.println("  3. You can reach http://" + host + ":5801 in a browser");
                } else if (failures % 10 == 0) {
                    System.out.println("  still waiting... (" + failures + " attempts)");
                }
                sleep(1000);
                continue;
            }

            if (failures > 0) {
                System.out.println("Connected!");
                failures = 0;
            }

            printResults(json);
            sleep(100);
        }
    }

    private static void sleep(long ms) {
        try { Thread.sleep(ms); } catch (InterruptedException e) { /* ignore */ }
    }

    public static void main(String[] args) {
        String host = "limelight.local";
        Integer pipeline = null;

        if (args.length >= 1) host = args[0];
        if (args.length >= 2) {
            try { pipeline = Integer.parseInt(args[1]); } catch (NumberFormatException e) { /* ignore */ }
        }

        LimelightReader reader = new LimelightReader(host);

        if (pipeline != null) {
            System.out.println("Switching to pipeline " + pipeline + "...");
            reader.switchPipeline(pipeline);
        }

        try {
            reader.run();
        } catch (Exception e) {
            System.out.println("\nDone.");
        }
    }
}
