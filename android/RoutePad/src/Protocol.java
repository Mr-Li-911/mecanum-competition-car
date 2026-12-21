package org.mecanum.routepad;

import java.util.Locale;

/** RoutePad 与主控之间的 ASCII 协议；这里不依赖 Android API。 */
final class Protocol {
    static final String LEG = "leg,axis,held_ms,sample_ms,forward_dmm,left_dmm,yaw_cdeg,"
            + "raw_forward_dmm,raw_left_dmm,brake_forward_dmm,brake_left_dmm,brake_yaw_cdeg,recheck";

    static String frame(int session, int sequence, char direction, int gear) {
        if (session <= 0 || session > 65535 || gear < 1 || gear > 3
                || "SFBLRQE".indexOf(direction) < 0) {
            throw new IllegalArgumentException();
        }
        String text = String.format(Locale.US, "~V%04X%04X%c%d", session, sequence & 65535, direction, gear);
        int crc = 0;
        for (int i = 0; i < text.length(); i++) {
            crc ^= text.charAt(i);
            for (int bit = 0; bit < 8; bit++) {
                crc = ((crc << 1) ^ ((crc & 128) != 0 ? 7 : 0)) & 255;
            }
        }
        return text + String.format(Locale.US, "%02X", crc);
    }

    /** 主控的 #T 遥测帧。 */
    static final class State {
        final String mode, result, wheels;
        final int session, sequence, legs, x, y, h, rate, vx, vy;
        final boolean ready;

        boolean recording() { return mode.equals("REC") || mode.equals("MOVE") || mode.equals("WAIT"); }

        State(String line) {
            int start = line.indexOf("#T,");
            if (start < 0) throw new IllegalArgumentException();
            String[] fields = line.substring(start + 3).trim().split(",", -1);
            if (fields.length != 25 || !fields[24].matches("[A-Z_]+")
                    || !fields[4].matches("[SFBLRQE]")
                    || !fields[0].matches("OFF|REC|MOVE|WAIT|END")) {
                throw new IllegalArgumentException();
            }
            Long.parseLong(fields[1]);
            for (int i = 2; i < 24; i++) {
                if (i != 4) Integer.parseInt(fields[i]);
            }
            mode = fields[0];
            result = fields[24];
            session = Integer.parseInt(fields[2]);
            sequence = Integer.parseInt(fields[3]);
            if (session < 0 || session > 65535 || sequence < 0 || sequence > 65535
                    || (recording() && session == 0)) {
                throw new IllegalArgumentException();
            }
            legs = Integer.parseInt(fields[6]);
            x = Integer.parseInt(fields[8]);
            y = Integer.parseInt(fields[9]);
            h = Integer.parseInt(fields[10]);
            vx = Integer.parseInt(fields[11]);
            vy = Integer.parseInt(fields[12]);
            rate = Integer.parseInt(fields[15]);
            ready = fields[20].equals("1");
            wheels = fields[16] + " / " + fields[17] + " / " + fields[18] + " / " + fields[19];
        }
    }

    /** 一次停稳后的路段记录，同时是导出 CSV 的一行。 */
    static final class Leg {
        final int session, n, x, y, h, tailX, tailY, tailH;
        final boolean check;
        final String code, values;

        Leg(String line) {
            String[] fields = line.split(",", -1);
            if (fields.length != 15 || !fields[3].matches("[FBLRQE]")) {
                throw new IllegalArgumentException();
            }
            for (int i = 1; i < fields.length; i++) {
                if (i != 3) Integer.parseInt(fields[i]);
            }
            session = Integer.parseInt(fields[1]);
            n = Integer.parseInt(fields[2]);
            code = fields[3];
            x = Integer.parseInt(fields[6]);
            y = Integer.parseInt(fields[7]);
            h = Integer.parseInt(fields[8]);
            tailX = Integer.parseInt(fields[11]);
            tailY = Integer.parseInt(fields[12]);
            tailH = Integer.parseInt(fields[13]);
            check = !fields[14].equals("0");
            values = line.substring(line.indexOf(',', 3) + 1);
        }

        String display() {
            String name = new String[]{"前进", "后退", "左移", "右移", "左转", "右转"}["FBLRQE".indexOf(code)];
            boolean turn = "QE".contains(code);
            boolean lateral = "LR".contains(code);
            String detail = turn
                    ? String.format(Locale.US, "%.2f°  ·  制动 %+.2f°", h * .01, tailH * .01)
                    : String.format(Locale.US, "%.1f mm  ·  制动 %+.1f mm",
                    (lateral ? y : x) * .1, (lateral ? tailY : tailX) * .1);
            return n + "   " + name + "   " + detail + (check ? "   复测" : "");
        }
    }

    /** 把可能被 BLE 分片、夹着提示符或坏行的字节流恢复成完整记录。 */
    static final class Lines {
        private final StringBuilder buffer = new StringBuilder();
        private boolean discard;

        interface Sink {
            void received(State state);
            void leg(Leg leg);
        }

        void feed(byte[] piece, Sink sink) {
            for (byte value : piece) {
                if (value == '\n') {
                    if (!discard) {
                        String line = buffer.toString();
                        try {
                            if (line.contains("#T,")) sink.received(new State(line));
                            else if (line.contains("#L,")) sink.leg(new Leg(line.substring(line.indexOf("#L,"))));
                        } catch (IllegalArgumentException ignored) {
                        }
                    }
                    buffer.setLength(0);
                    discard = false;
                } else if (value != '\r') {
                    if (buffer.length() >= 256) discard = true;
                    else if (!discard) buffer.append((char) (value & 255));
                }
            }
        }
    }
}
