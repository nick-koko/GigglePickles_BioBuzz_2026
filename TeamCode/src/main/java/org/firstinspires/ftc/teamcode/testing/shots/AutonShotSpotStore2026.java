package org.firstinspires.ftc.teamcode.testing.shots;

import com.google.gson.Gson;
import com.google.gson.GsonBuilder;
import java.io.*;
import java.nio.charset.StandardCharsets;

/** Explicit practice Save only; a malformed saved file is reported at Init. */
public final class AutonShotSpotStore2026 {
    private static final Gson JSON=new GsonBuilder().setPrettyPrinting().create();
    private AutonShotSpotStore2026() { }
    public static AutonShotSpot2026.Book load(File file,AutonShotSpot2026.Book defaults) {
        File source=file.exists()?file:new File(file.getPath()+".bak");
        if(!source.exists())return defaults;
        try(Reader in=new InputStreamReader(new FileInputStream(source),StandardCharsets.UTF_8)) {
            AutonShotSpot2026.Book b=JSON.fromJson(in,AutonShotSpot2026.Book.class);
            if(b==null)throw new IllegalArgumentException("Empty saved profile");
            b.validate();return b;
        } catch(IOException|RuntimeException e) {
            throw new IllegalArgumentException("Cannot load shot-spot settings "+file+": "+e.getMessage(),e);
        }
    }
    public static void save(File file,AutonShotSpot2026.Book b) {
        b.validate();File temp=new File(file.getPath()+".new"),backup=new File(file.getPath()+".bak");
        try {
            File folder=file.getParentFile();
            if(!folder.isDirectory()&&!folder.mkdirs())throw new IOException("Cannot create "+folder);
            try(Writer out=new OutputStreamWriter(new FileOutputStream(temp),StandardCharsets.UTF_8)) {JSON.toJson(b,out);}
            boolean previous=file.exists();
            if(previous&&backup.exists()&&!backup.delete())throw new IOException("Cannot replace previous backup");
            if(previous&&!file.renameTo(backup))throw new IOException("Cannot back up existing settings");
            if(!temp.renameTo(file)) {
                if(previous&&!backup.renameTo(file))throw new IOException("Cannot install settings; original remains in "+backup);
                throw new IOException("Cannot install new settings");
            }
        } catch(IOException e) {throw new IllegalStateException("Shot settings save failed: "+file,e);}
    }
    public static String describe(AutonShotSpot2026.Book b) {return JSON.toJson(b);}
}
