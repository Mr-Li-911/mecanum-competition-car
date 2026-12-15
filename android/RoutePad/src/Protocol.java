package org.mecanum.routepad;

import java.util.Locale;

final class Protocol {
    static final String CSV="phone_ms,mode,stm_ms,session,sequence,command,rpm,legs,quiet_ms,x_mm,y_mm,yaw_d10,vx_world_mm_s,vy_world_mm_s,ax_body_mm_s2,ay_body_mm_s2,yaw_rate_d10_s,fl_rpm,fr_rpm,rr_rpm,rl_rpm,imu,up_x_1000,up_y_1000,up_z_1000,result";
    static String frame(int session,int sequence,char direction,int gear){
        if(session<=0||session>65535||gear<1||gear>3||"SFBLRQE".indexOf(direction)<0)
            throw new IllegalArgumentException();
        String s=String.format(Locale.US,"~V%04X%04X%c%d",session,sequence&65535,direction,gear);
        int crc=0;
        for(int j=0;j<s.length();j++){
            crc^=s.charAt(j);
            for(int i=0;i<8;i++) crc=((crc<<1)^((crc&128)!=0?7:0))&255;
        }
        return s+String.format(Locale.US,"%02X",crc);
    }
    static final class State {
        final String mode,result,command,values;
        final long tick;
        final int session,sequence,legs,quietMs,x,y,h,rate,ax,ay,vx,vy;
        final String wheels,gravity;
        final boolean ready;
        boolean recording(){return mode.equals("REC")||mode.equals("MOVE")||mode.equals("WAIT");}
        State(String line){
            int start=line.indexOf("#T,");
            if(start<0) throw new IllegalArgumentException();
            values=line.substring(start+3).trim();
            String[] f=values.split(",",-1);
            if(f.length!=25 || !f[24].matches("[A-Z_]+") || !f[4].matches("[SFBLRQE]") ||
               !f[0].matches("OFF|REC|MOVE|WAIT|END")) throw new IllegalArgumentException();
            for(int i=2;i<24;i++) if(i!=4) Integer.parseInt(f[i]);
            tick=Long.parseLong(f[1]);mode=f[0];result=f[24];command=f[4];
            session=Integer.parseInt(f[2]);sequence=Integer.parseInt(f[3]);
            if(session<0||session>65535||sequence<0||sequence>65535||(recording()&&session==0))
                throw new IllegalArgumentException();
            legs=Integer.parseInt(f[6]);quietMs=Integer.parseInt(f[7]);
            x=Integer.parseInt(f[8]);y=Integer.parseInt(f[9]);h=Integer.parseInt(f[10]);
            vx=Integer.parseInt(f[11]);vy=Integer.parseInt(f[12]);ax=Integer.parseInt(f[13]);ay=Integer.parseInt(f[14]);
            rate=Integer.parseInt(f[15]);ready=f[20].equals("1");
            wheels=f[16]+" / "+f[17]+" / "+f[18]+" / "+f[19];
            gravity=f[21]+" / "+f[22]+" / "+f[23];
        }
    }
    static final String LEG="leg,axis,held_ms,sample_ms,forward_dmm,left_dmm,yaw_cdeg,raw_forward_dmm,raw_left_dmm,brake_forward_dmm,brake_left_dmm,brake_yaw_cdeg,recheck";
    static final class Leg {
        final int session,n,x,y,h,rawX,rawY,tailX,tailY,tailH;
        final boolean check;
        final String code,values;
        Leg(String line) {
            String[] f=line.split(",",-1);
            if(f.length!=15||!f[3].matches("[FBLRQE]"))throw new IllegalArgumentException();
            for(int i=1;i<f.length;i++) if(i!=3)Integer.parseInt(f[i]);
            session=Integer.parseInt(f[1]);n=Integer.parseInt(f[2]);code=f[3];
            x=Integer.parseInt(f[6]);y=Integer.parseInt(f[7]);h=Integer.parseInt(f[8]);
            rawX=Integer.parseInt(f[9]);rawY=Integer.parseInt(f[10]);
            tailX=Integer.parseInt(f[11]);tailY=Integer.parseInt(f[12]);tailH=Integer.parseInt(f[13]);
            check=!f[14].equals("0");
            values=line.substring(line.indexOf(',',3)+1);
        }
        String display(){
            String name=new String[]{"前进","后退","左移","右移","左转","右转"}["FBLRQE".indexOf(code)];
            boolean turn="QE".contains(code), lat="LR".contains(code);
            String detail=turn?String.format(Locale.US,"%.2f°  ·  制动 %+.2f°",h*.01,tailH*.01):
                String.format(Locale.US,"%.1f mm  ·  制动 %+.1f mm",(lat?y:x)*.1,(lat?tailY:tailX)*.1);
            return n+"   "+name+"   "+detail+(check?"   复测":"");
        }
    }
    static final class Lines {
        private final StringBuilder buf=new StringBuilder();
        private boolean discard;
        interface Sink { void received(State s); void leg(Leg l); void sample(String raw); }
        void feed(byte[] piece,Sink sink){
            for(byte b:piece) {
                if(b=='\n'){
                    if(!discard) {
                        String line=buf.toString();
                        try{
                            if(line.contains("#T,")) sink.received(new State(line));
                            else if(line.contains("#L,")) sink.leg(new Leg(line.substring(line.indexOf("#L,"))));
                            else if(line.contains("#I,")) sink.sample(line.substring(line.indexOf("#I,")));
                        }catch(IllegalArgumentException ignored){}
                    }
                    buf.setLength(0);discard=false;
                } else if(b!='\r'){
                    if(buf.length()>=256) discard=true;
                    else if(!discard) buf.append((char)(b&255));
                }
            }
        }
    }
}
