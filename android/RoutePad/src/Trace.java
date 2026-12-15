package org.mecanum.routepad;

import android.content.Context;
import android.graphics.*;
import android.view.View;
import java.util.ArrayList;

/** World X is up. World Y points left. */
final class Trace extends View {
    private final ArrayList<Point> points=new ArrayList<>();
    private final Paint ink=new Paint(Paint.ANTI_ALIAS_FLAG);
    private int extent=300;
    private float yaw;
    Trace(Context c){super(c);clear();}
    void clear(){points.clear();extent=300;yaw=0;points.add(new Point());invalidate();}
    void add(Protocol.State s) {
        Point p=points.get(points.size()-1);
        if(Math.abs(p.x-s.x)+Math.abs(p.y-s.y)>2){
            if(points.size()>2000)for(int i=1999;i>0;i-=2)points.remove(i);
            points.add(new Point(s.x,s.y));
        }
        extent=Math.max(extent,Math.max(Math.abs(s.x),Math.abs(s.y)));
        yaw=s.h*.1f;
        invalidate();
    }
    @Override protected void onDraw(Canvas c) {
        float w=getWidth(),h=getHeight(),d=getResources().getDisplayMetrics().density;
        float scale=.42f*Math.min(w,h)/extent;
        float x=w*.5f,y=h*.5f;
        ink.setStrokeWidth(d);
        ink.setColor(0xff244050);
        for(int i=-8;i<=8;i++) {
            float step=h/6;
            c.drawLine(x+step*i,0,x+step*i,h,ink);
            c.drawLine(0,y+step*i,w,y+step*i,ink);
        }
        ink.setColor(0xff91aebb);
        ink.setTextSize(11*d);
        c.drawText("X ↑     Y ←",8*d,17*d,ink);
        c.drawText("± "+extent+" mm",8*d,h-8*d,ink);
        c.drawCircle(x,y,4*d,ink);
        ink.setColor(0xff48e7be);
        ink.setStrokeWidth(2*d);
        for(Point p:points){
            float nx=w*.5f-p.y*scale,ny=h*.5f-p.x*scale;
            c.drawLine(x,y,nx,ny,ink);
            x=nx;y=ny;
        }
        c.save();c.translate(x,y);c.rotate(-yaw);
        Path arrow=new Path();
        arrow.moveTo(0,-8*d);arrow.lineTo(-6*d,7*d);arrow.lineTo(0,4*d);
        arrow.lineTo(6*d,7*d);arrow.close();
        c.drawPath(arrow,ink);c.restore();
    }
}
