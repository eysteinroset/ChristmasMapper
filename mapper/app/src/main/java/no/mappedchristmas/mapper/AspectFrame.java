package no.mappedchristmas.mapper;

import android.content.Context;
import android.util.AttributeSet;
import android.widget.FrameLayout;

/**
 * A frame with a fixed shape. Default: the camera image in portrait (3:4), sized from the height
 * it is given, so the camera and the map panel under it get exactly the same rectangle and the
 * whole image fills it (nothing cropped, no bars). With android:tag="square": a square sized
 * from its width.
 */
public class AspectFrame extends FrameLayout {
    private final boolean square;

    public AspectFrame(Context c, AttributeSet a) {
        super(c, a);
        square = "square".equals(getTag());
    }

    @Override
    protected void onMeasure(int wSpec, int hSpec) {
        int w = MeasureSpec.getSize(wSpec), h = MeasureSpec.getSize(hSpec);
        if (square) {
            h = w;
        } else {
            int fromH = Math.round(h * Cam2.HEIGHT / (float) Cam2.WIDTH);   // portrait: HEIGHT wide, WIDTH tall
            if (MeasureSpec.getMode(wSpec) != MeasureSpec.UNSPECIFIED && fromH > w) h = Math.round(w * Cam2.WIDTH / (float) Cam2.HEIGHT);
            else w = fromH;
        }
        super.onMeasure(MeasureSpec.makeMeasureSpec(w, MeasureSpec.EXACTLY), MeasureSpec.makeMeasureSpec(h, MeasureSpec.EXACTLY));
    }
}
