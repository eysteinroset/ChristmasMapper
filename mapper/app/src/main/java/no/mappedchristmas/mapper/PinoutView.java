package no.mappedchristmas.mapper;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.RectF;
import android.graphics.Typeface;
import android.util.AttributeSet;
import android.util.TypedValue;
import android.view.View;

import java.util.ArrayList;
import java.util.List;

/**
 * The 30-pin ESP32 DevKit seen from above (antenna up, USB-C down) with every chain's data pin
 * marked "Chain N", both GND pins marked for the common ground, and VIN/3V3 marked as not for
 * the LEDs. Not to scale: the pin pitch is stretched so the labels are readable.
 */
public class PinoutView extends View {
    /** Silkscreen names, top to bottom. */
    static final String[] LEFT = {"EN", "VP", "VN", "D34", "D35", "D32", "D33", "D25", "D26", "D27", "D14", "D12", "D13", "GND", "VIN"};
    static final String[] RIGHT = {"D23", "D22", "TX0", "RX0", "D21", "D19", "D18", "D5", "D17", "D16", "D4", "D2", "D15", "GND", "3V3"};

    private static final int ROWS = 15;

    private final float dp;
    private final Paint board = new Paint(Paint.ANTI_ALIAS_FLAG), boardEdge = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint module = new Paint(Paint.ANTI_ALIAS_FLAG), moduleEdge = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint antenna = new Paint(Paint.ANTI_ALIAS_FLAG), metal = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint pad = new Paint(Paint.ANTI_ALIAS_FLAG), padRing = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint glow = new Paint(Paint.ANTI_ALIAS_FLAG), line = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint name = new Paint(Paint.ANTI_ALIAS_FLAG), label = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint small = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final int cText, cMuted, cDim, cAccent, cGreen, cRed, cSurface;
    private final RectF r = new RectF();
    private final Path path = new Path();

    private int[] chainPins = new int[0];

    public PinoutView(Context c, AttributeSet a) {
        super(c, a);
        dp = c.getResources().getDisplayMetrics().density;
        cText = c.getColor(R.color.text);
        cMuted = c.getColor(R.color.text_muted);
        cDim = c.getColor(R.color.text_dim);
        cAccent = c.getColor(R.color.accent);
        cGreen = c.getColor(R.color.green_bright);
        cRed = c.getColor(R.color.red_text);
        cSurface = c.getColor(R.color.surface);
        board.setColor(0xFF0F2440);
        boardEdge.setStyle(Paint.Style.STROKE);
        boardEdge.setStrokeWidth(1.2f * dp);
        boardEdge.setColor(0xFF2B4570);
        module.setColor(0xFF1B2638);
        moduleEdge.setStyle(Paint.Style.STROKE);
        moduleEdge.setStrokeWidth(1f * dp);
        moduleEdge.setColor(0xFF3A4C6C);
        antenna.setStyle(Paint.Style.STROKE);
        antenna.setStrokeWidth(1.6f * dp);
        antenna.setColor(cDim);
        metal.setColor(0xFF8D9AAE);
        padRing.setStyle(Paint.Style.STROKE);
        padRing.setStrokeWidth(1.5f * dp);
        line.setStrokeWidth(1.2f * dp);
        name.setTextSize(sp(c, 10.5f));
        label.setTextSize(sp(c, 12.5f));
        label.setTypeface(Typeface.create("sans-serif-medium", Typeface.NORMAL));
        small.setTextSize(sp(c, 9.5f));
        small.setTextAlign(Paint.Align.CENTER);
        small.setColor(cDim);
        setChains(new int[0]);
    }

    private static float sp(Context c, float v) {
        return TypedValue.applyDimension(TypedValue.COMPLEX_UNIT_SP, v, c.getResources().getDisplayMetrics());
    }

    /** The GPIO number of each chain's data wire (chain 1 first). */
    public void setChains(int[] pins) {
        chainPins = pins.clone();
        List<String> parts = new ArrayList<>();
        for (int i = 0; i < pins.length; i++)
            parts.add(getContext().getString(R.string.pin_chain, i + 1) + " → D" + pins[i]);
        setContentDescription(getContext().getString(R.string.pinout_description, String.join(", ", parts)));
        invalidate();
    }

    /** GPIO number behind a silkscreen name, -1 for power/EN. */
    static int gpio(String pin) {
        switch (pin) {
            case "VP": return 36;
            case "VN": return 39;
            case "TX0": return 1;
            case "RX0": return 3;
            default:
                return pin.startsWith("D") ? Integer.parseInt(pin.substring(1)) : -1;
        }
    }

    /** "Chain 1" (or "Chain 1, 3" if two chains share the pin), null if no chain uses it. */
    private String chainLabel(String pin) {
        int g = gpio(pin);
        StringBuilder sb = null;
        for (int i = 0; i < chainPins.length; i++) {
            if (chainPins[i] != g || g < 0) continue;
            if (sb == null) sb = new StringBuilder(getContext().getString(R.string.pin_chain, i + 1));
            else sb.append(", ").append(i + 1);
        }
        return sb != null ? sb.toString() : null;
    }

    // ---- layout (dp): pitch between pins, where the rows start, the board's height

    private float pitch() {
        return 20 * dp;
    }

    private float rowsTop() {
        return 44 * dp;
    }

    private float boardBottom() {
        return rowsTop() + (ROWS - 1) * pitch() + 58 * dp;
    }

    @Override
    protected void onMeasure(int wSpec, int hSpec) {
        int w = MeasureSpec.getSize(wSpec);
        int h = (int) Math.ceil(boardBottom() + 10 * dp);
        setMeasuredDimension(w, resolveSize(h, hSpec));
    }

    @Override
    protected void onDraw(Canvas c) {
        float w = getWidth();
        float bw = Math.min(132 * dp, w * 0.46f), x0 = (w - bw) / 2, x1 = x0 + bw;
        float top = 4 * dp, bottom = boardBottom();
        float rowsTop = rowsTop(), pitch = pitch();

        // Board.
        r.set(x0, top, x1, bottom);
        c.drawRoundRect(r, 8 * dp, 8 * dp, board);
        c.drawRoundRect(r, 8 * dp, 8 * dp, boardEdge);

        // The WROOM module between the pin columns, its antenna sticking up at the top.
        float mx0 = x0 + 42 * dp, mx1 = x1 - 42 * dp, my0 = top + 8 * dp, my1 = rowsTop + 7.4f * pitch;
        r.set(mx0, my0, mx1, my1);
        c.drawRoundRect(r, 3 * dp, 3 * dp, module);
        c.drawRoundRect(r, 3 * dp, 3 * dp, moduleEdge);
        path.reset();
        float ay = my0 + 7 * dp, step = (mx1 - mx0 - 10 * dp) / 6f;
        path.moveTo(mx0 + 5 * dp, ay + 10 * dp);
        for (int i = 0; i <= 6; i++) {
            float x = mx0 + 5 * dp + i * step;
            path.lineTo(x, i % 2 == 0 ? ay : ay + 10 * dp);
        }
        c.drawPath(path, antenna);
        r.set(mx0 + 6 * dp, ay + 20 * dp, mx1 - 6 * dp, my1 - 8 * dp);
        c.drawRoundRect(r, 2 * dp, 2 * dp, metal);
        small.setColor(0xFF3B4659);
        c.drawText("ESP32", (mx0 + mx1) / 2, (r.top + r.bottom) / 2 + 3 * dp, small);
        small.setColor(cDim);

        // USB-C at the bottom edge, EN and BOOT buttons on either side.
        float ux = (x0 + x1) / 2, uw = 30 * dp, uh = 13 * dp;
        r.set(ux - uw / 2, bottom - uh + 5 * dp, ux + uw / 2, bottom + 5 * dp);
        c.drawRoundRect(r, 5 * dp, 5 * dp, metal);
        float by = bottom - 22 * dp, bs = 10 * dp;
        for (int s = -1; s <= 1; s += 2) {
            float bx = ux + s * 36 * dp;
            r.set(bx - bs / 2, by - bs / 2, bx + bs / 2, by + bs / 2);
            c.drawRoundRect(r, 2 * dp, 2 * dp, module);
            c.drawRoundRect(r, 2 * dp, 2 * dp, moduleEdge);
            c.drawText(s < 0 ? "EN" : "BOOT", bx, by + bs / 2 + 11 * dp, small);
        }
        small.setColor(cDim);
        c.drawText("USB-C", ux, bottom - uh - 1 * dp, small);

        // Pins.
        for (int side = 0; side < 2; side++) {
            String[] pins = side == 0 ? LEFT : RIGHT;
            float px = side == 0 ? x0 + 10 * dp : x1 - 10 * dp;
            for (int i = 0; i < ROWS; i++) {
                float y = rowsTop + i * pitch;
                String pin = pins[i];
                String chain = chainLabel(pin);
                boolean gnd = pin.equals("GND"), power = pin.equals("VIN") || pin.equals("3V3");
                int colour = chain != null ? cAccent : gnd ? cGreen : power ? cRed : cDim;

                // Pad.
                if (chain != null) {
                    glow.setColor((colour & 0x00FFFFFF) | 0x40000000);
                    c.drawCircle(px, y, 9 * dp, glow);
                }
                pad.setColor(chain != null || gnd ? colour : cSurface);
                c.drawCircle(px, y, 5 * dp, pad);
                padRing.setColor(colour);
                c.drawCircle(px, y, 5 * dp, padRing);

                // Silkscreen name inside the board.
                name.setColor(chain != null ? cText : gnd ? cGreen : power ? cRed : cMuted);
                name.setFakeBoldText(chain != null);
                name.setTextAlign(side == 0 ? Paint.Align.LEFT : Paint.Align.RIGHT);
                float nx = side == 0 ? px + 9 * dp : px - 9 * dp;
                c.drawText(pin, nx, y + name.getTextSize() * 0.36f, name);

                // Label outside the board, with a leader line.
                String text = chain != null ? chain : gnd ? getContext().getString(R.string.pin_gnd)
                        : power ? getContext().getString(R.string.pin_no_power) : null;
                if (text == null) continue;
                float lx = side == 0 ? x0 - 12 * dp : x1 + 12 * dp;
                line.setColor(colour);
                c.drawLine(side == 0 ? px - 6 * dp : px + 6 * dp, y, side == 0 ? lx + 2 * dp : lx - 2 * dp, y, line);
                label.setColor(colour);
                label.setTextAlign(side == 0 ? Paint.Align.RIGHT : Paint.Align.LEFT);
                float room = (side == 0 ? lx : w - lx) - 2 * dp;
                float size = label.getTextSize();
                float base = power || gnd ? size * 0.85f : size;
                label.setTextSize(base);
                float tw = label.measureText(text);
                if (tw > room && room > 0) label.setTextSize(base * room / tw);   // shrink to fit narrow screens
                c.drawText(text, lx, y + label.getTextSize() * 0.36f, label);
                label.setTextSize(size);
            }
        }
    }
}
