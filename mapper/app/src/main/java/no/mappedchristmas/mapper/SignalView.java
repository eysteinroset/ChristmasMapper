package no.mappedchristmas.mapper;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Paint;
import android.graphics.RectF;
import android.util.AttributeSet;
import android.view.View;

/** Four signal bars for a WiFi RSSI, coloured like the quality label (good / ok / weak). */
public class SignalView extends View {
    private final Paint on = new Paint(Paint.ANTI_ALIAS_FLAG), off = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final RectF r = new RectF();
    private int bars;

    public SignalView(Context c, AttributeSet a) {
        super(c, a);
        off.setColor(c.getColor(R.color.outline));
        setRssi(-100);
    }

    /** ≥ −65 good, −65…−75 ok, below weak (the same limits as the text on the WiFi step). */
    static int quality(int rssi) {
        return rssi >= -65 ? 2 : rssi >= -75 ? 1 : 0;
    }

    static int qualityColour(int rssi) {
        int q = quality(rssi);
        return q == 2 ? R.color.green_bright : q == 1 ? R.color.amber : R.color.red_text;
    }

    public void setRssi(int rssi) {
        bars = rssi >= -60 ? 4 : rssi >= -67 ? 3 : rssi >= -75 ? 2 : rssi >= -85 ? 1 : 0;
        on.setColor(getContext().getColor(qualityColour(rssi)));
        setContentDescription(rssi + " dBm");
        invalidate();
    }

    @Override
    protected void onDraw(Canvas c) {
        float w = getWidth(), h = getHeight(), gap = w * 0.08f, bw = (w - 3 * gap) / 4f, rad = bw * 0.3f;
        for (int i = 0; i < 4; i++) {
            float bh = h * (0.35f + 0.65f * (i + 1) / 4f);
            float x = i * (bw + gap);
            r.set(x, h - bh, x + bw, h);
            c.drawRoundRect(r, rad, rad, i < bars ? on : off);
        }
    }
}
