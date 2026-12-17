package no.mappedchristmas.mapper;

import android.app.Activity;
import android.view.LayoutInflater;
import android.view.Menu;
import android.view.View;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.PopupMenu;
import android.widget.TextView;

import java.util.ArrayList;
import java.util.List;

/**
 * The LED chain list (layout view_chains): which pin each chain hangs on, picked from the pins the
 * firmware can drive, and how many LEDs it has. One implementation for the setup screen and the
 * controller guide. Every change is saved right away.
 */
final class ChainEditor {
    /** CANDIDATE_PINS in firmware/livemap: the pins a chain may hang on, in the order they are offered.
     *  Used until the controller has told us its own list ("pins" in st/cfg; see setUsablePins). */
    static final int[] PINS = {16, 17, 18, 19, 21, 22, 23, 25, 26, 27, 32, 33, 13, 14};
    private int[] pins = PINS;
    /** MAX_CHAINS in the firmware. */
    static final int MAX_CHAINS = 8;

    interface Listener {
        /** The chains changed (already saved). */
        void changed();
    }

    private final Activity a;
    private final CodePlan plan;
    private final LinearLayout rows;
    private final View add;
    private final TextView total, warning;
    private Listener listener;
    private Settings s;
    private boolean building;

    /** root = the included view_chains layout; plan may be null. The listener is not called from here. */
    ChainEditor(Activity a, View root, CodePlan plan, Settings s, Listener listener) {
        this.a = a;
        this.plan = plan;
        this.s = s;
        rows = root.findViewById(R.id.chains);
        add = root.findViewById(R.id.addChain);
        total = root.findViewById(R.id.total);
        warning = root.findViewById(R.id.totalWarning);
        add.setOnClickListener(v -> addChain());
        rebuild();
        this.listener = listener;
    }

    /** After the settings were reloaded (another screen changed them). */
    void setSettings(Settings settings) {
        s = settings;
        rebuild();
    }

    /** As printed on the board: "D16" on a DevKit, "IO16" on the DOMRAEM. */
    static String pinName(int gpio, String board) {
        return ("domraem".equals(board) ? "IO" : "D") + gpio;
    }

    private String pinName(int gpio) {
        return pinName(gpio, s.board);
    }

    /** The pins the connected controller reported (another board may have other pins); null/empty = the default list. */
    void setUsablePins(int[] fromBoard) {
        int[] next = fromBoard != null && fromBoard.length > 0 ? fromBoard.clone() : PINS;
        if (java.util.Arrays.equals(next, pins)) return;
        pins = next;
        rebuild();
    }

    boolean isCandidate(int gpio) {
        for (int p : pins) if (p == gpio) return true;
        return false;
    }

    void rebuild() {
        building = true;
        rows.removeAllViews();
        LayoutInflater inflater = a.getLayoutInflater();
        for (int i = 0; i < s.pins.length; i++) {
            View row = inflater.inflate(R.layout.item_chain, rows, false);
            ((TextView) row.findViewById(R.id.label)).setText(a.getString(R.string.chain_label, i + 1));
            TextView pin = row.findViewById(R.id.chainGpio);
            EditText count = row.findViewById(R.id.chainCount);
            pin.setText(pinName(s.pins[i]));
            count.setText(String.valueOf(s.counts[i]));
            final int idx = i;
            pin.setOnClickListener(v -> pickPin(pin, idx));
            Ui.onTextChanged(count, () -> {
                if (idx < s.counts.length) s.counts[idx] = parseInt(count.getText().toString(), 0);
                changed();
            });
            View delete = row.findViewById(R.id.delete);
            boolean canDelete = s.pins.length > 1;
            delete.setEnabled(canDelete);
            delete.setAlpha(canDelete ? 1f : 0.3f);
            delete.setOnClickListener(v -> removeChain(idx));
            rows.addView(row);
        }
        add.setVisibility(s.pins.length < MAX_CHAINS ? View.VISIBLE : View.GONE);
        building = false;
        changed();
    }

    private void pickPin(TextView anchor, int idx) {
        PopupMenu menu = new PopupMenu(a, anchor);
        Menu m = menu.getMenu();
        for (int k = 0; k < pins.length; k++) {
            int p = pins[k], user = -1;
            for (int j = 0; j < s.pins.length; j++) if (j != idx && s.pins[j] == p) user = j;
            String title = user >= 0 ? a.getString(R.string.pin_pick_used, pinName(p), user + 1) : pinName(p);
            m.add(Menu.NONE, p, k, title).setEnabled(user < 0);
        }
        menu.setOnMenuItemClickListener(item -> {
            if (idx >= s.pins.length) return true;
            s.pins[idx] = item.getItemId();
            anchor.setText(pinName(s.pins[idx]));
            changed();
            return true;
        });
        menu.show();
    }

    private void addChain() {
        int n = s.pins.length;
        if (n >= MAX_CHAINS) return;
        int[] pins = new int[n + 1], counts = new int[n + 1];
        System.arraycopy(s.pins, 0, pins, 0, n);
        System.arraycopy(s.counts, 0, counts, 0, n);
        pins[n] = firstFreePin();
        counts[n] = n > 0 ? s.counts[n - 1] : 400;
        s.pins = pins;
        s.counts = counts;
        rebuild();
    }

    private int firstFreePin() {
        for (int p : pins) {
            boolean used = false;
            for (int q : s.pins) used |= q == p;
            if (!used) return p;
        }
        return pins[0];
    }

    private void removeChain(int idx) {
        int n = s.pins.length;
        if (n <= 1 || idx >= n) return;
        int[] pins = new int[n - 1], counts = new int[n - 1];
        for (int i = 0, k = 0; i < n; i++) {
            if (i == idx) continue;
            pins[k] = s.pins[i];
            counts[k++] = s.counts[i];
        }
        s.pins = pins;
        s.counts = counts;
        rebuild();
    }

    private void changed() {
        if (building) return;
        s.save(a);
        int t = s.total();
        total.setText(a.getString(R.string.total, t));
        List<String> lines = problems();
        if (plan != null && t != plan.nLeds) {
            lines.add(t > plan.nLeds ? a.getString(R.string.total_too_many, plan.nLeds)
                    : a.getString(R.string.total_mismatch, plan.nLeds));
        }
        warning.setText(String.join("\n", lines));
        warning.setVisibility(lines.isEmpty() ? View.GONE : View.VISIBLE);
        if (listener != null) listener.changed();
    }

    /** What would make the controller drop a chain: pins it cannot drive, a pin used twice, no LEDs. */
    List<String> problems() {
        List<String> out = new ArrayList<>();
        for (int i = 0; i < s.pins.length; i++) {
            if (!isCandidate(s.pins[i])) out.add(a.getString(R.string.chain_pin_invalid, pinName(s.pins[i])));
            for (int j = 0; j < i; j++)
                if (s.pins[j] == s.pins[i]) out.add(a.getString(R.string.chain_pin_twice, pinName(s.pins[i])));
            if (s.counts[i] <= 0) out.add(a.getString(R.string.chain_empty, i + 1));
        }
        return out;
    }

    boolean valid() {
        return problems().isEmpty();
    }

    private static int parseInt(String t, int fallback) {
        try {
            return Integer.parseInt(t.trim());
        } catch (NumberFormatException e) {
            return fallback;
        }
    }
}
