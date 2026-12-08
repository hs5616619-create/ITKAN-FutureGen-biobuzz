package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.io.PrintWriter;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/*
 * Writes one CSV row per loop to /sdcard/FIRST/logs/<name>_<MMdd_HHmmss>.csv on the Control Hub.
 * Get the files off the hub:  adb pull /sdcard/FIRST/logs
 * First column is ms since the OpMode started. Open in Excel / Google Sheets / send it to Claude.
 */
public class CsvLog {
    private final PrintWriter out;
    private final ElapsedTime timer = new ElapsedTime();
    public final String status;   // file path, or why it failed. Show it on telemetry at INIT.

    public CsvLog(String name, String header) {
        PrintWriter w = null;
        String st;
        try {
            File dir = new File(AppUtil.ROOT_FOLDER, "logs");
            dir.mkdirs();
            String stamp = new SimpleDateFormat("MMdd_HHmmss", Locale.US).format(new Date());
            File f = new File(dir, name + "_" + stamp + ".csv");
            w = new PrintWriter(new FileWriter(f));
            w.println("ms," + header);
            st = f.getAbsolutePath();
        } catch (IOException e) {
            RobotLog.ee("CsvLog", e, "couldn't open log file");   // robot keeps running, just no log
            st = "FAILED: " + e.getMessage();
        }
        out = w;
        status = st;
    }

    public void row(Object... values) {
        if (out == null) return;
        StringBuilder sb = new StringBuilder().append(Math.round(timer.milliseconds()));
        for (Object v : values) {
            sb.append(',');
            if (v instanceof Double) sb.append(String.format(Locale.US, "%.2f", (Double) v));
            else if (v instanceof Boolean) sb.append((Boolean) v ? 1 : 0);
            else sb.append(v);
        }
        out.println(sb);
    }

    // call from stop(): flushes the rows to the file
    public void close() {
        if (out != null) out.close();
    }
}
