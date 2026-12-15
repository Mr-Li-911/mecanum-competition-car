package org.mecanum.routepad;

import java.io.*;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/** Both logs survive a lost link. The high-rate file is buffered between legs. */
final class RunFiles {
    private BufferedWriter samples,legs;
    private boolean failed;
    private static BufferedWriter open(File dir,String name,String header)throws IOException{
        File f=new File(dir,name);
        if(!f.createNewFile()) throw new IOException("duplicate");
        BufferedWriter w=new BufferedWriter(new OutputStreamWriter(new FileOutputStream(f),StandardCharsets.UTF_8));
        try {w.write(header+"\n");w.flush();return w;}
        catch(IOException ex){w.close();throw ex;}
    }
    void start(File dir)throws IOException {
        close();
        failed=false;
        String id=new SimpleDateFormat("yyyyMMdd-HHmmss-SSS",Locale.US).format(new Date());
        try{
            samples=open(dir,id+"-live.csv",Protocol.CSV);
            legs=open(dir,id+"-legs.csv",Protocol.LEG);
        }catch(IOException ex){close();throw ex;}
    }
    void sample(Protocol.State state,long now) {
        if(samples==null) return;
        try {samples.write(now+","+state.values+"\n");if(!state.mode.equals("MOVE")) samples.flush();}
        catch(IOException e){failed=true;}
    }
    void segment(Protocol.Leg leg) {
        if(legs==null) return;
        try {legs.write(leg.values+"\n");legs.flush();samples.flush();}
        catch(IOException e){failed=true;}
    }
    boolean failed(){return failed;}
    void close(){
        for(BufferedWriter w:new BufferedWriter[]{samples,legs})
            if(w!=null) try{w.close();}catch(IOException e){failed=true;}
        samples=legs=null;
    }
}
