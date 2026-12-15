package org.mecanum.routepad;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/** 每次测线只保存一份路段 CSV；已发布路段逐条落盘。 */
final class RunFiles {
    private BufferedWriter legs;
    private boolean failed;

    void start(File directory) throws IOException {
        close();
        failed = false;
        String id = new SimpleDateFormat("yyyyMMdd-HHmmss-SSS", Locale.US).format(new Date());
        File file = new File(directory, id + "-legs.csv");
        if (!file.createNewFile()) throw new IOException("duplicate log name");
        BufferedWriter writer = new BufferedWriter(
                new OutputStreamWriter(new FileOutputStream(file), StandardCharsets.UTF_8));
        try {
            writer.write(Protocol.LEG + "\n");
            writer.flush();
        } catch (IOException error) {
            writer.close();
            throw error;
        }
        legs = writer;
    }

    void segment(Protocol.Leg leg) {
        if (legs == null) return;
        try {
            legs.write(leg.values + "\n");
            legs.flush();
        } catch (IOException error) {
            failed = true;
        }
    }

    boolean failed() { return failed; }

    void close() {
        if (legs == null) return;
        try {
            legs.close();
        } catch (IOException error) {
            failed = true;
        }
        legs = null;
    }
}
