package org.mecanum.routepad;

import android.Manifest;
import android.app.*;
import android.bluetooth.*;
import android.bluetooth.le.*;
import android.content.*;
import android.content.pm.PackageManager;
import android.graphics.*;
import android.graphics.drawable.GradientDrawable;
import android.os.*;
import android.view.*;
import android.widget.*;
import java.io.*;
import java.util.*;

public final class MainActivity extends Activity implements BleLink.Listener,Survey.Port {
    private static final int BG=0xff0b1621,CARD=0xff142735,KEY=0xff203947,TEAL=0xff57e5be,
        WHITE=0xfff1f7fa,DIM=0xffa0b9c6,AMBER=0xffffc16c,RED=0xfffa6967;
    private final Handler ui=new Handler(Looper.getMainLooper());
    private final BleLink link=new BleLink(this);
    private final Survey survey=new Survey(this);
    private final RunFiles files=new RunFiles();
    private final TextView[] gears=new TextView[3];
    private final HoldKey[] keys=new HoldKey[6];
    private TextView connect,cal,save,record,zeroButton,status,feedback,x,y,h,vector,imu,live,leg;
    private boolean resumed;
    private long start,rendered;
    private int segments;
    private String exporting,reason="等待连接";
    private ScanCallback scanner;
    private BluetoothLeScanner radio;
    private AlertDialog results;
    private static long now(){return SystemClock.elapsedRealtime();}
    private int dp(int v){return Math.round(v*getResources().getDisplayMetrics().density);}
    private void note(String s){Toast.makeText(this,s,Toast.LENGTH_SHORT).show();}
    private GradientDrawable box(int color){
        GradientDrawable b=new GradientDrawable();b.setColor(color);b.setCornerRadius(dp(12));return b;
    }
    private TextView label(String text,int sp,int color,boolean bold){
        TextView t=new TextView(this);
        t.setGravity(Gravity.CENTER);t.setTextColor(color);t.setTextSize(sp);t.setText(text);
        t.setIncludeFontPadding(false);
        t.setTextIsSelectable(false);t.setLongClickable(false);t.setCursorVisible(false);
        t.setHapticFeedbackEnabled(false);
        if(bold)t.setTypeface(Typeface.DEFAULT_BOLD);
        return t;
    }
    private TextView button(String text,int color,int bg,View.OnClickListener listener){
        TextView b=label(text,15,color,true);
        b.setBackground(box(bg));b.setOnClickListener(listener);
        b.setFocusable(true);
        return b;
    }
    private LinearLayout group(boolean row){
        LinearLayout v=new LinearLayout(this);
        v.setOrientation(row?LinearLayout.HORIZONTAL:LinearLayout.VERTICAL);
        v.setGravity(Gravity.CENTER);v.setMotionEventSplittingEnabled(false);
        return v;
    }
    private void cell(LinearLayout parent,View child,float weight){
        LinearLayout.LayoutParams p=new LinearLayout.LayoutParams(0,-1,weight);
        p.setMargins(dp(3),dp(3),dp(3),dp(3));parent.addView(child,p);
    }
    private void row(LinearLayout parent,View child,int height){
        LinearLayout.LayoutParams p=new LinearLayout.LayoutParams(-1,height==0?0:dp(height),height==0?1:0);
        parent.addView(child,p);
    }
    private TextView metric(LinearLayout parent,String title) {
        LinearLayout l=group(false);l.setBackground(box(CARD));
        TextView t=label("—",22,WHITE,true);
        l.addView(label(title,11,DIM,false));l.addView(t);cell(parent,l,1);
        return t;
    }
    @Override public void onCreate(Bundle saved){
        super.onCreate(saved);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_SECURE);
        getWindow().setStatusBarColor(BG);getWindow().setNavigationBarColor(BG);
        LinearLayout root=group(false);root.setBackgroundColor(BG);root.setPadding(dp(10),dp(5),dp(10),dp(7));
        LinearLayout top=group(true);
        cell(top,label("麦轮测线",19,WHITE,true),1.25f);
        cell(top,save=button("导出",DIM,CARD,v->export()),.78f);
        cell(top,cal=button("标定",DIM,CARD,v->calibrate()),.78f);
        cell(top,connect=button("连车",TEAL,KEY,v->toggle()),1);
        row(root,top,47);
        row(root,status=label("等待连接",13,AMBER,false),28);
        LinearLayout metrics=group(true);
        x=metric(metrics,"X  ·  前进 mm"); y=metric(metrics,"Y  ·  左移 mm"); h=metric(metrics,"航向  ·  °");
        row(root,metrics,64);
        ScrollView scroll=new ScrollView(this);scroll.setFillViewport(true);
        LinearLayout body=group(false);
        row(body,live=label("速度  —     角速度  —",13,WHITE,false),26);
        row(body,vector=label("四轮 RPM  —",12,DIM,false),22);
        row(body,imu=label("连接后检查侧装 IMU",12,AMBER,false),22);
        scroll.addView(body,new ScrollView.LayoutParams(-1,-2));row(root,scroll,0);
        row(root,leg=label("每次松手后停稳，记录一个路段",13,DIM,false),29);
        LinearLayout rec=group(true);
        feedback=label("尚未记录",14,DIM,true);
        cell(rec,feedback,1);
        zeroButton=button("清零",WHITE,CARD,v->zeroPose());
        zeroButton.setTextSize(13);cell(rec,zeroButton,.62f);
        record=button("开始测线",BG,TEAL,v->record());cell(rec,record,1);
        row(root,rec,48);
        LinearLayout speed=group(true);
        for(int k=0;k<3;k++){
            final int gear=k+1;
            gears[k]=button(new String[]{"精调  32","中速  64","高速  96"}[k],DIM,CARD,v->{
                if(!survey.holding()){survey.gear=gear;paintGear();}
            });
            gears[k].setTextSize(13);cell(speed,gears[k],1);
        }
        row(root,speed,41);paintGear();
        int pad=getResources().getDisplayMetrics().heightPixels/dp(1)<660 ? 51 : 62;
        String[] labels={"↶  左转","↑  前进","右转  ↷","←  左移","松手制动","右移  →","","↓  后退",""};
        int index=0;
        for(int r=0;r<3;r++){
            LinearLayout l=group(true);
            for(int col=0;col<3;col++){
                int i=r*3+col;
                final char d="QFEL R B ".charAt(i);
                if(d==' '){cell(l,label(labels[i],12,DIM,false),1);continue;}
                HoldKey b=keys[index++]=new HoldKey(this);
                b.setLabel(labels[i]);
                b.setTextColor(WHITE);
                b.setBackground(box(KEY));
                b.setOnLongClickListener(view->true);
                b.setOnTouchListener((view,e)->{
                    int a=e.getActionMasked();
                    if(a==MotionEvent.ACTION_DOWN) {
                        if(!resumed||!hasWindowFocus()||!link.online()||!survey.press(d,now())) return true;
                        b.setTextColor(BG);b.setBackground(box(TEAL));
                    } else if(a!=MotionEvent.ACTION_MOVE || e.getX()<0 || e.getX()>=view.getWidth() ||
                        e.getY()<0 || e.getY()>=view.getHeight()) release();
                    return true;
                });
                cell(l,b,1);
            }
            row(root,l,pad);
        }
        TextView brake=label("急停  ·  结束控制",18,BG,true);brake.setBackground(box(RED));
        brake.setOnTouchListener((v,e)->{
            if(e.getActionMasked()==MotionEvent.ACTION_DOWN) {
                if(link.online()) halt("已请求急停",true);
                else note("未连接，请现场断电");
            }
            return true;
        });
        LinearLayout base=group(true);cell(base,brake,1);row(root,base,55);
        setContentView(root);render();
        if(saved!=null) exporting=saved.getString("export");
    }
    private void paintGear(){
        for(int i=0;i<3;i++) {
            gears[i].setTextColor(survey.gear==i+1?TEAL:DIM);
            gears[i].setBackground(box(survey.gear==i+1?0xff17463f:CARD));
        }
    }
    private void clearKeys(){
        for(HoldKey key:keys) {key.setTextColor(WHITE);key.setBackground(box(KEY));}
    }
    private void release(){
        if(survey.holding()){survey.release(now());clearKeys();}
    }
    private void halt(String why,boolean global){
        survey.halt(now(),why,global);clearKeys();reason=why;render();
    }
    private void record(){
        long t=now();
        if(!link.online()) return;
        if(survey.running()){
            release();
            if(!survey.issue("~E",t)) note("请等制动完成、数据已返回后再结束");
            return;
        }
        if(!survey.canStart(t)) {note("请先完成三步标定并保持静止");return;}
        try{files.start(getFilesDir());}catch(IOException e){note("无法创建日志");return;}
        if(!survey.issue("~A",t)){files.close();note("串口正忙，稍后重试");return;}
        start=t;segments=0;
        leg.setText("按住一个方向，松手即制动");leg.setTextColor(DIM);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        render();
    }
    private void calibrate(){
        if(survey.busy()||!link.online())return;
        new AlertDialog.Builder(this).setTitle("侧装 IMU  ·  依次完成三步")
            .setItems(new String[]{"1    车身放平并静止","2    只垫高车头 10°～15°，放稳","3    撤掉垫块，放平并静止"},(d,k)->{
                if(survey.issue("~"+k,now())){reason="采样中，请保持静止";status.setText(reason);}
                else note("主控未就绪，请稍后再试");
            }).setNegativeButton("取消",null).show();
    }
    private void zeroPose(){
        if(survey.requestZero(now())) note("位姿清零中，请等状态刷新");
        else note("请先结束测线，并等实时数据恢复");
    }
    private static String message(Protocol.State v){
        String code=v.result;
        if(v.ready && (code.equals("READY")||code.equals("IDLE")))
            return "标定已就绪，点击【开始测线】后方向键可用";
        if(code.equals("OFF"))
            return "手动模式已就绪，点击【开始测线】后方向键可用";
        if(!v.ready && (code.equals("READY")||code.equals("IDLE")))
            return "IMU 姿态未恢复，请将车放平停稳";
        switch(code){
            case "LEVEL":return "水平已采集，下一步只垫高车头";
            case "TILT":return "方向已识别，下一步放平复测";
            case "CAL_ERR":return "标定失败，请检查静止状态和姿态";
            case "LINK":case "STALE":return "通信超时，已制动";
            case "IMU":return "IMU 异常，重新标定";
            case "IDLE":return "请依次标定水平、抬头、放平";
            case "DONE":return "测线完成，点击导出保存 CSV";
            case "STOP":return "主控已收到停止指令";
            case "OFF_LINE":return "偏离过大，请复核";
            default:return code;
        }
    }
    private void render(){
        long t=now();rendered=t;
        Protocol.State v=survey.state;
        boolean online=link.online(),fresh=online && survey.fresh(t);
        boolean busy=survey.busy(),rec=survey.running(),neutral=survey.neutral();
        connect.setText(link.active()?"断开":"连车");
        connect.setEnabled(!busy);save.setEnabled(!busy);cal.setEnabled(!busy && fresh);
        connect.setAlpha(busy?.5f:1); save.setAlpha(busy?.5f:1);cal.setAlpha(cal.isEnabled()?1:.5f);
        record.setText(rec?"结束测线":"开始测线");
        record.setEnabled(neutral || (online && survey.canStart(t)));
        record.setAlpha(record.isEnabled()?1:.48f);
        record.setBackground(box(rec?AMBER:TEAL));
        zeroButton.setEnabled(online && fresh && !busy && !rec);
        zeroButton.setAlpha(zeroButton.isEnabled()?1:.42f);
        for(HoldKey b:keys)b.setAlpha((neutral||survey.holding())&&fresh?1:.38f);
        String desc=reason;
        if(rec) desc=survey.holding()?"测量中  ·  松手即制动":neutral?"已停稳  ·  按住方向键行驶":"制动中  ·  等待停稳和分段数据";
        else if(online && !fresh && !busy) desc="等待 STM32 数据，请检查连接和固件";
        else if(fresh && !busy) desc=v.recording()?"存在其他会话，请先急停":message(v);
        status.setText(desc);status.setTextColor(fresh && v.ready?TEAL:AMBER);
        long sec=(t-start)/1000;
        feedback.setText(rec?String.format(Locale.US,"%02d:%02d   ·   %d 段",sec/60,sec%60,segments):
            segments==0?"尚未记录":segments+" 段已记录");
        if(!fresh){
            x.setText("—");y.setText("—");h.setText("—");vector.setText("四轮 RPM  —");
            live.setText("速度  —     角速度  —");imu.setText("IMU  ·  无实时数据");
            return;
        }
        x.setText(String.valueOf(v.x));y.setText(String.valueOf(v.y));h.setText(String.format(Locale.US,"%.1f",v.h*.1));
        live.setText(String.format(Locale.US,"速度  %d / %d mm/s     角速度  %.1f°/s",v.vx,v.vy,v.rate*.1));
        vector.setText("左前 / 右前 / 右后 / 左后    "+v.wheels+" RPM");
        imu.setTextColor(v.ready?TEAL:AMBER);
        imu.setText(v.ready?"IMU 已就绪  ·  仅 IMU 估算位姿":"IMU 姿态未恢复，请将车放平停稳");
    }
    private final Runnable tick=new Runnable(){
        @Override public void run(){
            if(!resumed)return;
            if(link.online()) {
                if(files.failed() && survey.running()) halt("写入日志失败",false);
                survey.pump(now());
            }
            if(now()-rendered>190)render();
            ui.postDelayed(this,30);
        }
    };
    @Override public boolean send(String command){return link.send(command);}
    @Override public void opened(){reason="正在读取主控";survey.pump(now());render();}
    @Override public void writable(){if(resumed||survey.busy())survey.pump(now());}
    @Override public void closed(String why){
        survey.disconnected(why);reason=why;clearKeys();render();
    }
    @Override public void received(Protocol.State value){
        survey.accept(value,now());render();
    }
    @Override public void leg(Protocol.Leg l){survey.accept(l,now());}
    @Override public void log(Protocol.Leg l){
        files.segment(l);
        segments++;leg.setText(l.display());leg.setTextColor(l.check?AMBER:TEAL);
    }
    @Override public void ended(String why){
        files.close();clearKeys();getWindow().clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        reason=files.failed()?"存储失败，请检查剩余空间":why;
        if(resumed)note(reason);
        if(!why.equals("记录完成")){leg.setText(reason);leg.setTextColor(AMBER);}
        render();
    }

    private void toggle(){
        if(survey.busy()) return;
        if(link.active()){link.close("已断开连接");return;}
        String[] permissions=Build.VERSION.SDK_INT>=31?
            new String[]{Manifest.permission.BLUETOOTH_SCAN,Manifest.permission.BLUETOOTH_CONNECT}:
            new String[]{Manifest.permission.ACCESS_FINE_LOCATION};
        for(String p:permissions) if(checkSelfPermission(p)!=PackageManager.PERMISSION_GRANTED){
            requestPermissions(permissions,11);return;
        }
        scan();
    }
    @Override public void onRequestPermissionsResult(int code,String[] names,int[] grants){
        super.onRequestPermissionsResult(code,names,grants);
        if(code!=11||grants.length==0)return;
        for(int k:grants) if(k!=PackageManager.PERMISSION_GRANTED){note("扫描需要附近设备或定位权限");return;}
        scan();
    }
    private void stopScan(){
        if(scanner!=null && radio!=null)try{radio.stopScan(scanner);}catch(RuntimeException ignored){}
        scanner=null;
    }
    private void scan(){
        stopScan();
        try{
            BluetoothAdapter adapter=getSystemService(BluetoothManager.class).getAdapter();
            if(adapter==null||!adapter.isEnabled()){note("请打开手机蓝牙");return;}
            radio=adapter.getBluetoothLeScanner();
            if(radio==null){note("扫描服务不可用");return;}
            ArrayList<BluetoothDevice> devices=new ArrayList<>();
            ArrayAdapter<String> list=new ArrayAdapter<>(this,android.R.layout.simple_list_item_1);
            results=new AlertDialog.Builder(this).setTitle("寻找 STM32-JOG …")
                .setAdapter(list,(dlg,i)->{
                    stopScan();reason="正在连接…";link.connect(this,devices.get(i));render();
                }).setNegativeButton("取消",null).create();
            results.setOnDismissListener(d->stopScan());
            results.show();
            scanner=new ScanCallback(){
                @Override public void onScanResult(int type,ScanResult r){
                    if(scanner!=this||r.getScanRecord()==null||devices.contains(r.getDevice()))return;
                    String name=r.getScanRecord().getDeviceName();
                    if(!"STM32-JOG".equals(name))return;
                    devices.add(r.getDevice());
                    list.add(name+"    "+r.getDevice().getAddress());
                    results.setTitle("请选择本车蓝牙");
                }
                @Override public void onScanFailed(int code){
                    if(scanner==this){stopScan();results.setTitle("扫描失败  "+code);}
                }
            };
            ScanCallback current=scanner;
            radio.startScan(scanner);
            ui.postDelayed(()->{
                if(current==scanner){
                    stopScan();
                    if(devices.isEmpty())results.setTitle("未找到，请检查供电和蓝牙占用");
                }
            },9000);
        }catch(RuntimeException e){stopScan();note("无法扫描，请检查蓝牙和权限");}
    }
    private void export(){
        if(survey.busy())return;
        String[] names=getFilesDir().list((dir,name)->name.endsWith(".csv"));
        if(names==null||names.length==0){note("还没有记录");return;}
        Arrays.sort(names,Collections.reverseOrder());
        String[] titles=new String[names.length];
        for(int i=0;i<names.length;i++){
            titles[i]=(names[i].endsWith("legs.csv")?"路段  ·  ":"实时  ·  ")+names[i].substring(0,19);
        }
        new AlertDialog.Builder(this).setTitle("选择要导出的 CSV")
            .setItems(titles,(d,i)->{
                exporting=names[i];
                Intent intent=new Intent(Intent.ACTION_CREATE_DOCUMENT).addCategory(Intent.CATEGORY_OPENABLE)
                    .setType("text/csv").putExtra(Intent.EXTRA_TITLE,exporting);
                try{startActivityForResult(intent,22);}
                catch(ActivityNotFoundException e){note("未找到系统文件管理器");}
            }).setNegativeButton("取消",null).show();
    }
    @Override protected void onSaveInstanceState(Bundle b){
        b.putString("export",exporting);super.onSaveInstanceState(b);
    }
    @Override protected void onActivityResult(int request,int result,Intent data){
        super.onActivityResult(request,result,data);
        if(request!=22 || result!=RESULT_OK || data==null || data.getData()==null || exporting==null)return;
        try(InputStream in=openFileInput(exporting);OutputStream out=getContentResolver().openOutputStream(data.getData())){
            if(out==null)throw new IOException();
            byte[] b=new byte[8192];int n;
            while((n=in.read(b))!=-1)out.write(b,0,n);
            out.flush();
        }catch(IOException|SecurityException e){note("导出失败，原件仍在手机中");return;}
        note("已导出 "+exporting);
    }
    @Override protected void onResume(){super.onResume();resumed=true;ui.post(tick);}
    @Override protected void onPause(){
        resumed=false;ui.removeCallbacks(tick);stopScan();
        if(results!=null && results.isShowing())results.dismiss();
        if(survey.busy())halt("应用已离开前台",false);
        super.onPause();
    }
    @Override public void onWindowFocusChanged(boolean focused){
        super.onWindowFocusChanged(focused);
        if(!focused&&survey.busy())halt("应用失去焦点",false);
    }
    @Override protected void onDestroy(){
        ui.removeCallbacksAndMessages(null);
        if(link.active())link.close("已断开连接");
        files.close();super.onDestroy();
    }
}
