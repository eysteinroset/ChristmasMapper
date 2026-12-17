package no.mappedchristmas.mapper;

import android.app.Activity;
import android.content.Context;
import android.graphics.Insets;
import android.os.Build;
import android.text.Editable;
import android.text.TextWatcher;
import android.view.View;
import android.widget.Button;
import android.widget.TextView;
import android.view.Window;
import android.view.WindowInsets;

/** Small UI helpers shared by the activities: edge-to-edge drawing and insets. */
final class Ui {
    private Ui() {}

    /** Draws behind the status and navigation bars; each screen pads itself with {@link #insets}. */
    @SuppressWarnings("deprecation")
    static void edgeToEdge(Activity a) {
        Window w = a.getWindow();
        if (Build.VERSION.SDK_INT >= 30) {
            w.setDecorFitsSystemWindows(false);
        } else {
            w.getDecorView().setSystemUiVisibility(View.SYSTEM_UI_FLAG_LAYOUT_STABLE
                    | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN);
        }
    }

    /** System bars + display cutout as {left, top, right, bottom, keyboard height}. */
    @SuppressWarnings("deprecation")
    static int[] insets(WindowInsets in) {
        if (Build.VERSION.SDK_INT >= 30) {
            Insets b = in.getInsets(WindowInsets.Type.systemBars() | WindowInsets.Type.displayCutout());
            Insets ime = in.getInsets(WindowInsets.Type.ime());
            return new int[]{b.left, b.top, b.right, b.bottom, ime.bottom};
        }
        return new int[]{in.getSystemWindowInsetLeft(), in.getSystemWindowInsetTop(),
                in.getSystemWindowInsetRight(), in.getSystemWindowInsetBottom(), 0};
    }

    static int dp(Context c, float dp) {
        return Math.round(dp * c.getResources().getDisplayMetrics().density);
    }

    /** Runs changed after every edit of the text. */
    static void onTextChanged(TextView v, Runnable changed) {
        v.addTextChangedListener(new TextWatcher() {
            @Override public void beforeTextChanged(CharSequence c, int a, int b, int d) {}

            @Override public void onTextChanged(CharSequence c, int a, int b, int d) {}

            @Override public void afterTextChanged(Editable e) {
                changed.run();
            }
        });
    }

    /** Switches a button between the big cyan main action and the quieter secondary look. */
    static void primary(Button b, boolean primary) {
        Context c = b.getContext();
        b.setBackgroundResource(primary ? R.drawable.btn_primary : R.drawable.btn_secondary);
        b.setTextColor(c.getColorStateList(primary ? R.color.btn_primary_text : R.color.btn_light_text));
    }
}
