package org.mecanum.routepad;

import android.app.Activity;
import android.bluetooth.*;
import android.os.Handler;
import android.os.Looper;
import java.nio.charset.StandardCharsets;
import java.util.UUID;

/** One GATT write at a time. Never queue a direction for later delivery. */
@SuppressWarnings("deprecation")
final class BleLink extends BluetoothGattCallback {
    interface Listener extends Protocol.Lines.Sink {
        void opened();
        void closed(String reason);
        void writable();
    }
    private static UUID nus(int n) {
        return UUID.fromString("6e40000"+n+"-b5a3-f393-e0a9-e50e24dcca9e");
    }
    private static final UUID CCCD=UUID.fromString("00002902-0000-1000-8000-00805f9b34fb");
    private final Listener listener;
    private final Handler ui=new Handler(Looper.getMainLooper());
    private BluetoothGatt gatt;
    private BluetoothGattCharacteristic rx;
    private Protocol.Lines lines;
    private boolean writing,ready;

    BleLink(Listener listener) {this.listener=listener;}
    boolean online() {return ready;}
    boolean active() {return gatt!=null;}
    boolean free() {return ready && !writing;}
    void connect(Activity owner,BluetoothDevice device) {
        if(active()) return;
        lines=new Protocol.Lines();
        try {
            gatt=device.connectGatt(owner,false,this,BluetoothDevice.TRANSPORT_LE);
            if(gatt==null) {close("连接失败");return;}
            BluetoothGatt attempt=gatt;
            ui.postDelayed(()->{if(gatt==attempt && !ready) close("连接超时");},12000);
        } catch(RuntimeException e){close("请检查蓝牙权限");}
    }
    void close(String reason) {
        BluetoothGatt last=gatt;
        gatt=null;
        ready=writing=false;
        rx=null;
        if(last!=null) {
            try {last.disconnect();} catch(RuntimeException ignored){}
            try {last.close();} catch(RuntimeException ignored){}
        }
        listener.closed(reason);
    }
    boolean send(String text) {
        if(!free()) return false;
        try {
            byte[] value=(text+"\n").getBytes(StandardCharsets.US_ASCII);
            if(value.length>20) throw new IllegalArgumentException();
            rx.setWriteType(BluetoothGattCharacteristic.WRITE_TYPE_DEFAULT);
            rx.setValue(value);
            writing=gatt.writeCharacteristic(rx);
            if(writing) return true;
        } catch(RuntimeException ignored){}
        close("写入失败，检查连接");
        return false;
    }
    private void event(BluetoothGatt device,Runnable callback) {
        ui.post(()->{
            if(device!=gatt) return;
            try {callback.run();} catch(SecurityException e){close("蓝牙权限已取消");}
        });
    }
    @Override public void onConnectionStateChange(BluetoothGatt g,int status,int state) {
        event(g,()->{
            if(status!=0 || state!=BluetoothProfile.STATE_CONNECTED) {close("蓝牙已断开");return;}
            g.requestConnectionPriority(BluetoothGatt.CONNECTION_PRIORITY_HIGH);
            if(!g.discoverServices()) close("无法读取服务");
        });
    }
    @Override public void onServicesDiscovered(BluetoothGatt g,int status) {
        event(g,()->{
            BluetoothGattService service=g.getService(nus(1));
            if(status!=0 || service==null) {close("缺少串口服务");return;}
            rx=service.getCharacteristic(nus(2));
            BluetoothGattCharacteristic tx=service.getCharacteristic(nus(3));
            if(rx==null||tx==null||!g.setCharacteristicNotification(tx,true)){
                close("串口服务不完整");return;
            }
            BluetoothGattDescriptor c=tx.getDescriptor(CCCD);
            if(c==null||!c.setValue(BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE)||!g.writeDescriptor(c))
                close("订阅失败");
        });
    }
    @Override public void onDescriptorWrite(BluetoothGatt g,BluetoothGattDescriptor d,int status) {
        event(g,()->{
            if(status!=0||!CCCD.equals(d.getUuid())) {close("订阅失败");return;}
            ready=true;
            listener.opened();
        });
    }
    @Override public void onCharacteristicWrite(BluetoothGatt g,BluetoothGattCharacteristic c,int status) {
        event(g,()->{
            if(status!=0) {close("写入未确认");return;}
            writing=false;
            listener.writable();
        });
    }
    @Override public void onCharacteristicChanged(BluetoothGatt g,BluetoothGattCharacteristic c) {
        byte[] value=c.getValue();
        if(value!=null) onCharacteristicChanged(g,c,value.clone());
    }
    @Override public void onCharacteristicChanged(BluetoothGatt g,BluetoothGattCharacteristic c,byte[] value) {
        if(nus(3).equals(c.getUuid())) event(g,()->lines.feed(value,listener));
    }
}
