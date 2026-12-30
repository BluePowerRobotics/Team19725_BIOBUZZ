package org.firstinspires.ftc.teamcode.Auto.Studio.server;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

/**
 * Stores Auto Studio program JSON documents as files in the RC app's private
 * settings directory (the same location used by {@link
 * org.firstinspires.ftc.teamcode.utility.RobotStateStore}). Names are
 * restricted to a safe charset so a WS client can never escape the directory.
 */
public final class ProgramStore {
    public static final String MAIN = "main";
    private static final String DIR_NAME = "auto-studio-programs";
    private static final String SUFFIX = ".json";

    private ProgramStore() {
    }

    /** Validate a program name; returns the canonical name. */
    public static String validateName(String name) {
        if (name == null || name.isEmpty()) {
            throw new IllegalArgumentException("program name required");
        }
        if (name.length() > 64) {
            throw new IllegalArgumentException("program name too long");
        }
        for (int i = 0; i < name.length(); i++) {
            char c = name.charAt(i);
            boolean ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z')
                    || (c >= '0' && c <= '9') || c == '_' || c == '-' || c == '.';
            if (!ok) {
                throw new IllegalArgumentException("invalid character in program name: " + c);
            }
        }
        if (name.startsWith(".") || name.contains("..")) {
            throw new IllegalArgumentException("invalid program name");
        }
        return name;
    }

    /** List available program names (sorted). */
    public static List<String> list() {
        File dir = directory();
        File[] files = dir.listFiles();
        List<String> names = new ArrayList<>();
        if (files != null) {
            for (File f : files) {
                if (f.isFile() && f.getName().endsWith(SUFFIX)) {
                    names.add(f.getName().substring(0, f.getName().length() - SUFFIX.length()));
                }
            }
        }
        Collections.sort(names);
        return names;
    }

    /** Save a raw program JSON document. Writes through a temp file then renames. */
    public static void save(String name, String rawJson) {
        String canonical = validateName(name);
        if (rawJson == null || rawJson.trim().isEmpty()) {
            throw new IllegalArgumentException("program JSON required");
        }
        File dir = directory();
        File target = new File(dir, canonical + SUFFIX);
        File temp = new File(dir, canonical + ".tmp");
        FileOutputStream out = null;
        try {
            out = new FileOutputStream(temp, false);
            out.write(rawJson.getBytes(StandardCharsets.UTF_8));
            out.flush();
            out.close();
            out = null;
            if (target.exists() && !target.delete()) {
                throw new IOException("cannot replace " + target.getName());
            }
            if (!temp.renameTo(target)) {
                throw new IOException("cannot rename temp file to " + target.getName());
            }
        } catch (IOException e) {
            throw new IllegalStateException("save failed: " + e.getMessage(), e);
        } finally {
            if (out != null) {
                try {
                    out.close();
                } catch (IOException ignored) {
                }
            }
            if (temp.exists() && !target.exists()) {
                //noinspection ResultOfMethodCallIgnored
                temp.delete();
            }
        }
    }

    /** Load a program's raw JSON; returns null if it does not exist. */
    public static String load(String name) {
        String canonical = validateName(name);
        File target = new File(directory(), canonical + SUFFIX);
        if (!target.isFile()) {
            return null;
        }
        try {
            return read(target);
        } catch (IOException e) {
            throw new IllegalStateException("load failed: " + e.getMessage(), e);
        }
    }

    /** Delete a program. Returns true when a file was removed. */
    public static boolean delete(String name) {
        String canonical = validateName(name);
        File target = new File(directory(), canonical + SUFFIX);
        if (!target.isFile()) {
            return false;
        }
        if (!target.delete()) {
            throw new IllegalStateException("cannot delete " + canonical);
        }
        return true;
    }

    private static File directory() {
        File settingsFile = AppUtil.getInstance().getSettingsFile("auto-studio-programs.json");
        File parent = settingsFile.getParentFile();
        File dir = new File(parent, DIR_NAME);
        if (!dir.isDirectory() && !dir.mkdirs() && !dir.isDirectory()) {
            throw new IllegalStateException("cannot create program directory");
        }
        return dir;
    }

    private static String read(File file) throws IOException {
        InputStream in = new FileInputStream(file);
        try {
            ByteArrayOutputStream buffer = new ByteArrayOutputStream();
            byte[] chunk = new byte[4096];
            int n;
            while ((n = in.read(chunk)) >= 0) {
                buffer.write(chunk, 0, n);
            }
            return new String(buffer.toByteArray(), StandardCharsets.UTF_8);
        } finally {
            in.close();
        }
    }
}
