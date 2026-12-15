package org.mecanum.routepad;

/** Single-threaded control state machine. Times are from the monotonic phone clock. */
final class Survey {
    interface Port {
        boolean send(String command);
        void log(Protocol.Leg leg);
        void ended(String reason);
    }
    private final Port port;
    private long seen,written,deadline;
    private int key,seq,legs;
    private char held='S';
    private boolean releasePending,waiting,zeroRequested;
    private String stop,request;
    Protocol.State state;
    int gear=1;

    Survey(Port port){this.port=port;}
    boolean running(){return key!=0;}
    boolean holding(){return held!='S';}
    boolean busy(){return request!=null||stop!=null||running()||zeroRequested;}
    boolean fresh(long now){return state!=null && now-seen<(running()?330:1400);}
    boolean neutral(){return running() && !holding() && !releasePending && !waiting &&
        request==null && state.mode.equals("REC") && state.legs==legs;}
    boolean canStart(long now){
        return !busy() && fresh(now) && !state.recording();
    }
    private void reset(){
        state=null;
        held='S';
        key=seq=legs=0;
        waiting=releasePending=false;
        zeroRequested=false;
        request=null;
        written=-1000;
    }
    void disconnected(String reason) {
        boolean active=running()||"~A".equals(request);
        reset();
        stop=null;
        if(active) port.ended(reason);
    }
    void halt(long now,String reason,boolean global) {
        boolean active=running()||"~A".equals(request);
        reset();
        if(global||stop==null) stop=global?"S":"~X";
        pump(now);
        if(active) port.ended(reason);
    }
    boolean issue(String cmd,long now) {
        if("~E".equals(cmd)) {
            if(!neutral()||!fresh(now)) return false;
        } else if(busy()||!fresh(now)||state.recording()||("~A".equals(cmd)&&!canStart(now))) return false;
        if(!port.send(cmd)) return false;
        request=cmd;
        deadline=now+(cmd.matches("~[012]")?4500:900);
        written=now;
        return true;
    }
    boolean requestZero(long now) {
        if(busy()||!fresh(now)||state==null||state.recording()) return false;
        zeroRequested=true;
        return true;
    }
    boolean press(char dir,long now){
        if(!neutral()||!fresh(now)||"FBLRQE".indexOf(dir)<0) return false;
        /* A late GATT callback must never start a previously rejected press. */
        if(!velocity(dir,now)) return false;
        held=dir;
        return true;
    }
    void release(long now){
        if(!holding()) return;
        held='S';
        waiting=releasePending=true;
        pump(now);
    }
    private boolean velocity(char dir,long now) {
        int next=(seq+1)&65535;
        if(!port.send(Protocol.frame(key,next,dir,gear))) return false;
        seq=next;
        written=now;
        return true;
    }
    void pump(long now){
        if(stop!=null) {
            if(port.send(stop)) {stop=null;written=now-440;}
            return;
        }
        if(request!=null) {
            if(now>deadline) halt(now,"等待主控超时",false);
            return;
        }
        if(zeroRequested) {
            if(port.send("zero")) {zeroRequested=false;written=now;}
            return;
        }
        if(!running()){
            if(now-written>=550 && port.send("~?")) written=now;
            return;
        }
        if(!fresh(now)||now-written>=350) {halt(now,"通信超时",false);return;}
        if(releasePending) {
            if(velocity('S',now)) releasePending=false;
        } else if(now-written>=120 && (held=='S'||state.sequence==seq)){
            velocity(held,now);
        }
    }
    void accept(Protocol.Leg leg,long now) {
        if(!running() || leg.session!=key || leg.n<=legs) return;
        if(leg.n!=legs+1){halt(now,"缺少路段记录",false);return;}
        legs=leg.n;
        port.log(leg);
    }
    void accept(Protocol.State s,long now) {
        if(stop!=null) return;
        if("~A".equals(request)) {
            if(s.mode.equals("REC") && s.sequence==0 && s.legs==0) {
                key=s.session;
                seq=legs=0;
                written=now-120;
                request=null;
            } else if(s.result.equals("DENIED")||s.result.equals("BUSY")){
                request=null;port.ended("启动被拒绝");
            } else return;
        } else if(request!=null && request.matches("~[012]")){
            if(s.result.matches("LEVEL|TILT|READY|BUSY|CAL_ERR")) request=null;
        }
        state=s;
        seen=now;
        if(!running()) return;
        if(s.session!=key || !s.recording()){
            boolean done="~E".equals(request)&&s.mode.equals("END")&&s.session==key&&s.legs==legs;
            reset();
            port.ended(done?"记录完成":"已中止 · "+s.result);
            return;
        }
        if(!releasePending && waiting && s.mode.equals("REC") && s.sequence==seq && s.legs==legs) waiting=false;
    }
}
