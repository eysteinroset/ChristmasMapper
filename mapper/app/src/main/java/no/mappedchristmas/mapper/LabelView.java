package no.mappedchristmas.mapper;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.util.AttributeSet;
import android.view.View;

/** Draws LED numbers next to identified tracks, on top of the GL view. */
public class LabelView extends View {
    private final Paint text = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint shadow = new Paint(Paint.ANTI_ALIAS_FLAG);
    private volatile float[] labels = new float[0];  // x, y, id triples
    private volatile int count;

    public LabelView(Context c, AttributeSet a) {
        super(c, a);
        text.setColor(Color.rgb(80, 255, 100));
        text.setTextSize(34f);
        text.setFakeBoldText(true);
        shadow.setColor(Color.BLACK);
        shadow.setTextSize(34f);
        shadow.setFakeBoldText(true);
    }

    /** Called from the GL thread. */
    public void setLabels(float[] xyId, int n) {
        labels = xyId;
        count = n;
        postInvalidate();
    }

    @Override
    protected void onDraw(Canvas canvas) {
        float[] l = labels;
        for (int i = 0; i < count; i++) {
            String s = String.valueOf((int) l[i * 3 + 2]);
            float x = l[i * 3] + 22f, y = l[i * 3 + 1] - 14f;
            canvas.drawText(s, x + 2, y + 2, shadow);
            canvas.drawText(s, x, y, text);
        }
    }
}
