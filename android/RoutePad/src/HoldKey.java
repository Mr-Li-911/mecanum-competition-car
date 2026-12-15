package org.mecanum.routepad;

import android.content.Context;
import android.graphics.*;
import android.view.View;

/** Touch-only key drawn on a Canvas, with no selectable text node for system OCR. */
final class HoldKey extends View {
    private final Paint paint=new Paint(Paint.ANTI_ALIAS_FLAG);
    private String label="";
    private int color;

    HoldKey(Context context){
        super(context);
        paint.setTextAlign(Paint.Align.CENTER);
        paint.setTypeface(Typeface.DEFAULT_BOLD);
        paint.setTextSize(16f*context.getResources().getDisplayMetrics().scaledDensity);
        setFocusable(true);
        setClickable(true);
        setLongClickable(false);
        setHapticFeedbackEnabled(false);
    }

    void setLabel(String value){label=value;invalidate();}
    void setTextColor(int value){color=value;invalidate();}

    @Override protected void onDraw(Canvas canvas){
        super.onDraw(canvas);
        if(label.isEmpty())return;
        paint.setColor(color);
        Paint.FontMetrics fm=paint.getFontMetrics();
        float baseline=getHeight()*.5f-(fm.ascent+fm.descent)*.5f;
        canvas.drawText(label,getWidth()*.5f,baseline,paint);
    }
}
