package org.mecanum.routepad;

import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.io.File;
import java.util.*;

public final class SurveyTest implements Survey.Port,Protocol.Lines.Sink {
    final Survey s=new Survey(this);
    final ArrayList<String> sent=new ArrayList<>();
    boolean busy;
    int segments,stops,samples,raw;
    long now;
    Protocol.Leg last;
    public boolean send(String msg){if(busy)return false; sent.add(msg);return true;}
    public void log(Protocol.Leg v){segments++;last=v;}
    public void log(Protocol.State v){samples++;}
    public void ended(String why){stops++;}
    public void received(Protocol.State v){s.accept(v,now);}
    public void sample(String v){raw++;}
    public void leg(Protocol.Leg v){s.accept(v,now);}
    String tx(){return sent.get(sent.size()-1);}
    String state(String mode,int session,int seq,int n){
        return "#T,"+mode+",4294967290,"+session+","+seq+",S,0,"+n+
            ",500,501,-10,43,25,-7,130,-14,55,1,0,0,-1,1,0,1000,0,OK\r\n";
    }
    final Protocol.Lines lines=new Protocol.Lines();
    void feed(String text){
        for(byte v:text.getBytes(StandardCharsets.US_ASCII))lines.feed(new byte[]{v},this);
    }
    void begin(){
        feed(state("OFF",0,0,0));
        assert s.canStart(now);
        assert s.issue("~A",now);
        assert !s.press('F',now);
        feed(state("REC",4660,0,0));
        assert s.neutral();
    }
    void test()throws Exception{
        assert !s.press('L',now);
        feed("> ~?\n#I,104,0,8192,0,0,0,0\r\n#T,nonsense\n#L,1\n");
        assert raw==1 && s.state==null;
        begin();
        assert s.press('F',now);
        assert tx().equals("~V12340001F19A");
        busy=true;now=12;s.release(now);
        assert !s.press('R',now);
        busy=false;s.pump(now);
        assert tx().equals("~V12340002S131");
        feed(state("MOVE",4660,1,0));
        feed(state("WAIT",4660,2,0));
        assert !s.neutral() && !s.issue("~E",now);
        String report="#L,4660,1,F,1500,1780,5000,-100,38,5025,-110,14,0,1,0\r\n";
        feed(report+report+state("REC",4660,2,1));
        assert segments==1 && last.x==5000 && last.tailX==14 && last.display().contains("500.0");
        assert last.values.split(",").length==Protocol.LEG.split(",").length;
        assert s.state.values.split(",").length+1==Protocol.CSV.split(",").length;
        assert s.state.tick==4294967290L && s.state.rate==55 && s.state.vy==-7;
        RunFiles files=new RunFiles();
        File dir=Files.createTempDirectory("logs").toFile();
        files.start(dir);files.sample(s.state,1);files.segment(last);files.close();
        assert !files.failed() && dir.listFiles().length==2;
        for(File f:dir.listFiles()){
            List<String> rows=Files.readAllLines(f.toPath());
            assert rows.size()==2 && rows.get(0).split(",").length==rows.get(1).split(",").length;
            if(f.getName().endsWith("-legs.csv")) assert rows.get(1).equals(last.values);
            Files.delete(f.toPath());
        }
        Files.delete(dir.toPath());
        assert s.issue("~E",now);
        feed(state("END",4660,2,1).replace("OK","DONE"));
        assert !s.running() && stops==1 && !s.press('F',now);
        begin();busy=true;assert !s.press('R',now);busy=false;
        assert s.press('E',now);
        now+=250;s.pump(now);assert sent.get(sent.size()-2).equals("~A");
        now+=100;s.pump(now);
        assert tx().equals("~X") && stops==2 && !s.running();
        begin();assert s.press('B',now);
        s.halt(now,"stop",true);assert tx().equals("S") && !s.running();
        begin();s.disconnected("disconnect");assert !s.running() && !s.press('F',now);
        begin();feed(report.replace(",1,F,",",2,F,"));
        assert !s.running() && tx().equals("~X");
        System.out.println("PASS: BLE fragments, CRC, release priority, no queued direction, dedup, CSV, timeout, disconnect and missing leg");
    }
    public static void main(String[] args)throws Exception{new SurveyTest().test();}
}
