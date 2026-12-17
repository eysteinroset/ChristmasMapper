// export_json(): the batch solver's map3d.json format (see map3d/map3d.cpp) + "status", "sigma", "scale_m".
#include "engine_impl.hpp"

namespace live {

std::string Engine::Impl::export_json() const {
    std::vector<int> ids, missing;
    std::vector<Vec3> P;
    for (int id = 1; id <= N; id++) {
        const Landmark &l = lms[id - 1];
        bool placed = l.has_pos && (l.status == LedStatus::Mapped || l.status == LedStatus::Approx ||
                                    l.status == LedStatus::Interp || l.status == LedStatus::Glimpse);
        if (placed && tf.valid) {
            ids.push_back(id);
            P.push_back(tf.to_tree(l.X));
        } else {
            missing.push_back(id);
        }
    }
    std::vector<double> errs;
    for (int id : ids) errs.push_back(lms[id - 1].err);
    std::string j;
    j.reserve(64 * ids.size() + 1024);
    j += tf.scale_known ? "{\n \"units\": \"metres, z up, trunk at x = y = 0\",\n \"leds\": {"
                        : "{\n \"units\": \"height of the lowest-to-highest LED = 1, z up, trunk at x = y = 0\",\n \"leds\": {";
    char buf[160];
    for (size_t k = 0; k < ids.size(); k++) {
        snprintf(buf, sizeof buf, "%s\n  \"%d\": [%.4f, %.4f, %.4f]", k ? "," : "", ids[k], P[k].x(), P[k].y(), P[k].z());
        j += buf;
    }
    j += "\n },\n \"views\": {";
    for (size_t k = 0; k < ids.size(); k++) {
        snprintf(buf, sizeof buf, "%s\"%d\": %zu", k ? ", " : "", ids[k], lms[ids[k] - 1].views.size());
        j += buf;
    }
    j += "},\n \"status\": {";
    for (size_t k = 0; k < ids.size(); k++) {
        LedStatus s = lms[ids[k] - 1].status;
        snprintf(buf, sizeof buf, "%s\"%d\": \"%s\"", k ? ", " : "", ids[k],
                 s == LedStatus::Mapped ? "mapped" : s == LedStatus::Approx ? "approx" : s == LedStatus::Glimpse ? "glimpse" : "interp");
        j += buf;
    }
    // Quality tier per LED: mapped / approx / glimpse / estimated ("status" keeps "interp" for estimated).
    j += "},\n \"tier\": {";
    for (size_t k = 0; k < ids.size(); k++) {
        LedStatus s = lms[ids[k] - 1].status;
        snprintf(buf, sizeof buf, "%s\"%d\": \"%s\"", k ? ", " : "", ids[k],
                 s == LedStatus::Mapped ? "mapped" : s == LedStatus::Approx ? "approx" : s == LedStatus::Glimpse ? "glimpse" : "estimated");
        j += buf;
    }
    j += "},\n \"sigma\": {";
    for (size_t k = 0; k < ids.size(); k++) {
        snprintf(buf, sizeof buf, "%s\"%d\": %.4f", k ? ", " : "", ids[k], lms[ids[k] - 1].sigma * tf.s);
        j += buf;
    }
    j += "},\n \"missing\": [";
    for (size_t k = 0; k < missing.size(); k++) j += (k ? ", " : "") + std::to_string(missing[k]);
    snprintf(buf, sizeof buf,
             "],\n \"total\": %d,\n \"scale_m\": %.6f,\n \"median_error_px\": %.4f,\n \"focal_px\": %.3f,\n \"k1\": %.5f\n}\n",
             N, tf.scale_known ? 1.0 : 0.0, median_of(errs), K.f, K.k1);
    j += buf;
    return j;
}

}  // namespace live
