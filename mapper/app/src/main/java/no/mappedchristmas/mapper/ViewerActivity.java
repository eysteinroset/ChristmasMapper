package no.mappedchristmas.mapper;

import android.app.Activity;
import android.os.Bundle;
import android.view.View;
import android.widget.TextView;

import java.util.Locale;

/** Shows the saved 3D map (LedMap.file) to walk around in. */
public class ViewerActivity extends Activity {
    private MapView view;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        Ui.edgeToEdge(this);
        setContentView(R.layout.activity_viewer);
        view = findViewById(R.id.map);
        TextView title = findViewById(R.id.title), subtitle = findViewById(R.id.subtitle),
                selection = findViewById(R.id.selection);
        View top = findViewById(R.id.top), bottom = findViewById(R.id.bottom);
        int pad = Ui.dp(this, 18);
        findViewById(R.id.root).setOnApplyWindowInsetsListener((v, insets) -> {
            int[] in = Ui.insets(insets);
            top.setPadding(in[0] + pad, in[1] + Ui.dp(this, 12), in[2] + pad, top.getPaddingBottom());
            bottom.setPadding(in[0] + pad, bottom.getPaddingTop(), in[2] + pad, in[3] + Ui.dp(this, 14));
            return insets;
        });
        findViewById(R.id.back).setOnClickListener(v -> finish());

        LedMap map;
        try {
            map = LedMap.load(LedMap.file(this));
        } catch (Exception e) {
            title.setText(R.string.viewer_no_map);
            subtitle.setText(String.valueOf(e.getMessage()));
            return;
        }
        title.setText(getString(R.string.viewer_title, map.ids.length, Math.max(map.total, map.ids.length)));
        String sub;
        if (map.hasStatus) {
            sub = getString(R.string.viewer_breakdown, map.mapped, map.approx, map.interp);
        } else {
            sub = String.format(Locale.US, "median error %.1f px · %d recordings",
                    map.medianErrorPx, map.files.size());
        }
        if (map.missing.length > 0 && map.missing.length <= 40)
            sub += "\nmissing: " + LedMap.join(map.missing).replace(",", ", ");
        subtitle.setText(sub);
        float zMin = Float.MAX_VALUE, zMax = -Float.MAX_VALUE;
        for (int i = 0; i < map.ids.length; i++) {
            zMin = Math.min(zMin, map.xyz[3 * i + 2]);
            zMax = Math.max(zMax, map.xyz[3 * i + 2]);
        }
        float z0 = zMin, height = Math.max(1e-3f, zMax - zMin);
        view.setMap(map, i -> runOnUiThread(() -> {
            if (i < 0) {
                selection.setVisibility(View.GONE);
                return;
            }
            int id = map.ids[i];
            int st = map.status[i];
            String what = getString(st == LiveNative.LED_APPROX ? R.string.status_approx
                    : st == LiveNative.LED_GLIMPSE ? R.string.status_glimpse
                    : st == LiveNative.LED_INTERP ? R.string.status_interp
                    : st == LiveNative.LED_SEEN ? R.string.status_seen : R.string.status_mapped);
            float z = map.xyz[3 * i + 2];
            String where = map.metric
                    ? getString(R.string.viewer_height_m, z)
                    : getString(R.string.viewer_height_pct, 100 * (z - z0) / height);
            String sigma = map.sigma[i] > 0 && map.metric
                    ? String.format(Locale.US, " (±%.0f cm)", map.sigma[i] * 100) : "";
            String seen = map.views[i] > 0 ? " · " + getString(R.string.viewer_seen_in, map.views[i]) : "";
            selection.setText(getString(R.string.viewer_light, id, (id - 1) / 20 + 1, (id - 1) % 20 + 1)
                    + "\n" + what + sigma + " · " + where + seen);
            selection.setVisibility(View.VISIBLE);
        }));
    }

    @Override
    protected void onResume() {
        super.onResume();
        view.onResume();
    }

    @Override
    protected void onPause() {
        super.onPause();
        view.onPause();
    }
}
