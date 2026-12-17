#include "planner.hpp"

namespace live {

void Planner::configure(int n_leds, int max_lit, const std::vector<int> &code_index, uint64_t seed) {
    n_ = n_leds;
    max_lit_ = std::max(8, max_lit);
    code_.resize(n_);
    for (int i = 0; i < n_; i++) code_[i] = (int(code_index.size()) == n_) ? code_index[i] : i;
    rng_ = Rng(seed);
    order_.resize(n_);
    for (int i = 0; i < n_; i++) order_[i] = i + 1;
    for (int i = n_ - 1; i > 0; i--) std::swap(order_[i], order_[rng_.below(i + 1)]);
    rank_.assign(n_, 0);
    for (int k = 0; k < n_; k++) rank_[order_[k] - 1] = k;
    lit.assign(n_, 0);
    hunt.assign(n_, 0);
    last_lit_.assign(n_, -1e9);
    last_hunt_.assign(n_, -1e9);
    phase = Phase::Idle;
}

void Planner::set_words(const std::vector<std::array<uint8_t, CODE_DATA>> &words, int max_hunt) {
    words_ = words;
    max_hunt_ = std::max(0, max_hunt);
}

bool Planner::hunt_compatible(int a, int b) const {
    if (words_.empty()) return code_[a - 1] != code_[b - 1];
    const auto &wa = words_[size_t(a - 1)], &wb = words_[size_t(b - 1)];
    for (int p = 0; p < CODE_DATA; p++) {
        int d = 0;
        for (int k = 0; k < HUNT_WINDOW; k++) {
            const int j = (p + k) % CODE_DATA;
            d += wa[size_t(j)] != wb[size_t(j)];
        }
        if (d < HUNT_MIN_DIFF) return false;
    }
    return true;
}

std::vector<int> Planner::choose_hunt(const PlannerIn &in, double now) {
    // The engine's order (target region first, then nearest the image centre), but LEDs hunted
    // recently go to the back so that more candidates than fit get their turn.
    std::vector<std::pair<long long, int>> order;
    for (size_t k = 0; k < in.hunt_cands.size(); k++) {
        const int id = in.hunt_cands[k];
        if (id < 1 || id > n_ || in.leds[size_t(id - 1)].state == 2) continue;
        long long bucket = last_hunt_[size_t(id - 1)] < -1e8 ? -1 : (long long)std::floor(last_hunt_[size_t(id - 1)] / HUNT_S);
        order.push_back({bucket * 100000 + (long long)k, id});
    }
    std::sort(order.begin(), order.end());
    std::vector<int> out;
    for (const auto &o : order) {
        if (int(out.size()) >= max_hunt_) break;
        bool ok = true;
        for (int h : out)
            if (!hunt_compatible(h, o.second)) {
                ok = false;
                break;
            }
        if (ok) out.push_back(o.second);
    }
    for (int id : out) last_hunt_[size_t(id - 1)] = now;
    return out;
}

std::vector<int> Planner::view_anchors(const PlannerIn &in, const std::vector<int> &avoid_codes) const {
    std::vector<int> cand;
    for (int i = 0; i < n_ && i < int(in.in_view.size()); i++)
        if (in.in_view[size_t(i)] && in.leds[size_t(i)].state == 2 && in.leds[size_t(i)].anchor_loose) cand.push_back(i + 1);
    std::vector<int> out;
    if (cand.empty()) return out;
    int maxc = 0;
    for (int c : code_) maxc = std::max(maxc, c);
    std::vector<char> used(size_t(maxc) + 1, 0);
    for (int c : avoid_codes) used[size_t(c)] = 1;
    // Farthest-point order in 3D, from the first candidate.
    std::vector<double> dist(cand.size(), INF);
    std::vector<char> taken(cand.size(), 0);
    size_t pick = 0;
    const int cap = in.close ? 2 * VIEW_ANCHORS : VIEW_ANCHORS;
    while (int(out.size()) < cap) {
        taken[pick] = 1;
        const int id = cand[pick];
        if (!used[size_t(code_[size_t(id - 1)])]) {
            used[size_t(code_[size_t(id - 1)])] = 1;
            out.push_back(id);
            for (size_t k = 0; k < cand.size(); k++)
                dist[k] = std::min(dist[k], (in.leds[size_t(cand[k] - 1)].X - in.leds[size_t(id - 1)].X).norm());
        }
        double best = -1;
        bool any = false;
        for (size_t k = 0; k < cand.size(); k++)
            if (!taken[k] && dist[k] > best) {
                best = dist[k];
                pick = k;
                any = true;
            }
        if (!any) break;
    }
    return out;
}

void Planner::compose(const PlannerIn &in, double now, bool new_page, const std::vector<int> &page_pool) {
    std::vector<int> hids = choose_hunt(in, now);
    std::vector<char> is_h(size_t(n_), 0);
    for (int id : hids) is_h[size_t(id - 1)] = 1;
    // The page (normal code) of unmapped LEDs not in the hunt set; none when close.
    if (in.close) {
        page_ids_.clear();
    } else if (new_page || page_ids_.empty()) {
        std::vector<int> pool;
        for (int id : page_pool)
            if (!is_h[size_t(id - 1)]) pool.push_back(id);
        std::vector<int> ids = next_page(pool, now);   // page + global anchors
        page_ids_.clear();
        std::vector<char> is_a(size_t(n_), 0);
        for (int a : anchors) is_a[size_t(a - 1)] = 1;
        for (int id : ids)
            if (!is_a[size_t(id - 1)]) page_ids_.push_back(id);
    } else {
        std::vector<int> keep;
        for (int id : page_ids_)
            if (in.leds[size_t(id - 1)].state != 2 && !is_h[size_t(id - 1)]) keep.push_back(id);
        page_ids_.swap(keep);
    }
    // Anchors: the ones in view first, then the global pool; no code twice among the normal LEDs.
    std::vector<int> used_codes;
    for (int id : page_ids_) used_codes.push_back(code_[size_t(id - 1)]);
    std::vector<int> an = view_anchors(in, used_codes);
    {
        int maxc = 0;
        for (int c : code_) maxc = std::max(maxc, c);
        std::vector<char> used(size_t(maxc) + 1, 0);
        for (int c : used_codes) used[size_t(c)] = 1;
        for (int a : an) used[size_t(code_[size_t(a - 1)])] = 1;
        const int cap = in.close ? MAX_ANCHORS / 2 : MAX_ANCHORS;
        for (int a : pool_) {
            if (int(an.size()) >= cap || int(page_ids_.size() + an.size()) >= max_lit_) break;
            if (used[size_t(code_[size_t(a - 1)])] || in.leds[size_t(a - 1)].state != 2) continue;
            if (std::find(an.begin(), an.end(), a) != an.end()) continue;
            used[size_t(code_[size_t(a - 1)])] = 1;
            an.push_back(a);
        }
    }
    std::sort(an.begin(), an.end());
    anchors = an;
    std::vector<int> ids = page_ids_;
    ids.insert(ids.end(), an.begin(), an.end());
    set_lit(ids, hids);
}

void Planner::start(double now) {
    std::fill(last_lit_.begin(), last_lit_.end(), -1e9);
    phase = Phase::Bootstrap;
    t_start_ = now;
    t_page_ = -1e9;
    t_anchor_ = -1e9;
    need_pages_ = true;
    anchors.clear();
    want_finish = false;
    why = "start";
}

void Planner::set_lit(const std::vector<int> &ids, const std::vector<int> &hids) {
    std::vector<char> nl(n_, 0), nh(n_, 0);
    for (int id : ids) nl[id - 1] = 1;
    for (int id : hids) {
        nl[id - 1] = 1;
        nh[id - 1] = 1;
    }
    hunt_ids = hids;
    if (nl != lit || nh != hunt) {
        lit.swap(nl);
        hunt.swap(nh);
        version++;
    }
}

void Planner::choose_anchors(const PlannerIn &in) {
    std::vector<int> good, loose;
    for (int i = 0; i < n_; i++) {
        const PlannerLed &l = in.leds[i];
        if (l.state != 2) continue;
        if (l.anchor_ok) good.push_back(i + 1);
        else if (l.anchor_loose) loose.push_back(i + 1);
    }
    std::vector<int> cand = good;
    if (int(good.size()) < 40) cand.insert(cand.end(), loose.begin(), loose.end());
    anchors.clear();
    pool_.clear();
    if (cand.empty()) return;
    // Codes still needed by unmapped LEDs: an anchor with such a code blocks them, so those
    // anchors come last (distance penalty).
    int maxc = 0;
    for (int c : code_) maxc = std::max(maxc, c);
    std::vector<char> needed(maxc + 1, 0);
    for (int i = 0; i < n_; i++)
        if (in.leds[i].state != 2) needed[code_[i]] = 1;
    const int cap = std::min(200, max_lit_ / 2);
    Vec3 centre = Vec3::Zero();
    for (int id : cand) centre += in.leds[id - 1].X;
    centre /= double(cand.size());
    std::vector<double> dist(cand.size(), INF);
    std::vector<char> used(maxc + 1, 0), taken(cand.size(), 0);
    size_t first = 0;
    for (size_t k = 0; k < cand.size(); k++)
        if ((in.leds[cand[k] - 1].X - centre).norm() < (in.leds[cand[first] - 1].X - centre).norm()) first = k;
    size_t pick = first;
    while (int(pool_.size()) < cap) {
        int id = cand[pick];
        taken[pick] = 1;
        if (!used[code_[id - 1]]) {
            used[code_[id - 1]] = 1;
            pool_.push_back(id);
            for (size_t k = 0; k < cand.size(); k++)
                dist[k] = std::min(dist[k], (in.leds[cand[k] - 1].X - in.leds[id - 1].X).norm());
        }
        double best = -1;
        bool any = false;
        for (size_t k = 0; k < cand.size(); k++) {
            if (taken[k]) continue;
            double d = dist[k] * (needed[code_[cand[k] - 1]] ? 0.3 : 1.0);
            if (d > best) {
                best = d;
                pick = k;
                any = true;
            }
        }
        if (!any) break;
    }
    // Until a page is lit, the first ones are the anchors.
    anchors.assign(pool_.begin(), pool_.begin() + std::min<size_t>(pool_.size(), MAX_ANCHORS));
    std::sort(anchors.begin(), anchors.end());
}

std::vector<int> Planner::reloc_set(const PlannerIn &in) const {
    std::vector<int> cand, loose;
    for (int i = 0; i < n_; i++) {
        const PlannerLed &l = in.leds[i];
        if (l.state != 2) continue;
        if (l.anchor_ok) cand.push_back(i + 1);
        else if (l.anchor_loose) loose.push_back(i + 1);
    }
    cand.insert(cand.end(), loose.begin(), loose.end());   // the well-conditioned ones first
    std::vector<int> out;
    if (cand.empty()) {
        for (int i = 0; i < n_; i++) if (lit[i]) out.push_back(i + 1);   // nothing better: keep what is lit
        return out;
    }
    int maxc = 0;
    for (int c : code_) maxc = std::max(maxc, c);
    std::vector<char> used(maxc + 1, 0), taken(cand.size(), 0);
    std::vector<double> dist(cand.size(), INF);
    size_t pick = 0;
    while (int(out.size()) < max_lit_) {
        int id = cand[pick];
        taken[pick] = 1;
        if (!used[code_[id - 1]]) {
            used[code_[id - 1]] = 1;
            out.push_back(id);
            for (size_t k = 0; k < cand.size(); k++)
                dist[k] = std::min(dist[k], (in.leds[cand[k] - 1].X - in.leds[id - 1].X).norm());
        }
        double best = -1;
        bool any = false;
        for (size_t k = 0; k < cand.size(); k++)
            if (!taken[k] && dist[k] > best) {
                best = dist[k];
                pick = k;
                any = true;
            }
        if (!any) break;
    }
    std::sort(out.begin(), out.end());
    return out;
}

std::vector<int> Planner::next_page(const std::vector<int> &pool, double now) {
    int maxc = 0;
    for (int c : code_) maxc = std::max(maxc, c);
    std::vector<char> used(maxc + 1, 0);
    std::vector<int> order(pool);
    std::sort(order.begin(), order.end(), [&](int a, int b) {
        double la = last_lit_[a - 1], lb = last_lit_[b - 1];
        return la != lb ? la < lb : rank_[a - 1] < rank_[b - 1];
    });
    const int na = std::min<int>(MAX_ANCHORS, int(pool_.size()));
    const int cap = std::max(1, max_lit_ - na);
    std::vector<int> ids;
    for (int id : order) {
        if (int(ids.size()) >= cap) break;
        if (used[code_[id - 1]]) continue;
        used[code_[id - 1]] = 1;
        ids.push_back(id);
    }
    // Pages per rotation, for the status: code duplicates or capacity, whichever needs more.
    std::vector<int> mult(maxc + 1, 0);
    int mmax = pool.empty() ? 0 : 1;
    for (int id : pool) mmax = std::max(mmax, ++mult[code_[id - 1]]);
    pages = std::max(mmax, (int(pool.size()) + cap - 1) / cap);
    page = (page + 1) % std::max(1, pages);
    // Anchors from the pool, skipping the codes the page uses.
    anchors.clear();
    for (int a : pool_) {
        if (int(anchors.size()) >= MAX_ANCHORS || int(ids.size() + anchors.size()) >= max_lit_) break;
        if (used[code_[a - 1]]) continue;
        used[code_[a - 1]] = 1;
        anchors.push_back(a);
    }
    std::sort(anchors.begin(), anchors.end());
    for (int id : ids) last_lit_[id - 1] = now;
    ids.insert(ids.end(), anchors.begin(), anchors.end());
    return ids;
}

void Planner::tick(const PlannerIn &in) {
    if (phase == Phase::Idle || phase == Phase::Finished) return;
    const double now = in.now;
    std::vector<int> rem;
    int done = 0;
    for (int i = 0; i < n_; i++) {
        if (in.leds[i].state == 2) done++;
        else rem.push_back(i + 1);
    }
    remaining = int(rem.size());
    if (rem.empty()) {
        want_finish = true;
        why = "all mapped";
        return;
    }
    if (phase == Phase::Bootstrap && in.map_ready) {
        phase = Phase::Mapping;
        t_anchor_ = -1e9;
        t_page_ = -1e9;   // switch to anchors + next page now
        why = "map ready";
    }
    const bool laps_done = in.after_laps && in.yield_20s <= std::max(2, int(rem.size()) / 100);
    if (phase == Phase::Mapping && in.walk_complete && now - t_start_ >= 40 &&
        (rem.size() < 0.08 * n_ || (in.yield_20s == 0 && now - t_start_ > 60) || laps_done)) {
        phase = Phase::Stubborn;
        t_pass_ = now;
        pass_start_done_ = done;
        passes_without_ = 0;
        half_ = 0;
        t_page_ = -1e9;
        why = rem.size() < 0.15 * n_ ? "few left" : "no yield";
    }
    if (in.lost && phase != Phase::Bootstrap) {
        // Lost: light the relocalisation set (refreshed now and then, more LEDs may qualify); the
        // pages wait until the pose is back. Lost close to the tree: the mapped LEDs that were in
        // view (the user is still there), and the hunt set stays.
        int nv = 0;
        for (char c : in.in_view) nv += c;
        if (nv >= 10) {
            if (!reloc_ || now - t_reloc_ >= HUNT_S) {
                reloc_ = true;
                t_reloc_ = now;
                std::vector<int> ids;
                int maxc = 0;
                for (int c : code_) maxc = std::max(maxc, c);
                std::vector<char> used(size_t(maxc) + 1, 0);
                for (int i = 0; i < n_ && int(ids.size()) < max_lit_ - int(hunt_ids.size()); i++) {
                    if (!in.in_view[size_t(i)] || in.leds[size_t(i)].state != 2) continue;
                    if (used[size_t(code_[size_t(i)])]) continue;
                    used[size_t(code_[size_t(i)])] = 1;
                    ids.push_back(i + 1);
                }
                std::vector<int> keep_h = in.hunt ? hunt_ids : std::vector<int>();
                set_lit(ids, keep_h);
                why = "pose lost: the mapped LEDs in view";
            }
            return;
        }
        if (!reloc_ || now - t_reloc_ >= ANCHOR_S) {
            reloc_ = true;
            t_reloc_ = now;
            set_lit(reloc_set(in));
            why = "pose lost: relocalisation set";
        }
        return;
    }
    if (reloc_) {
        reloc_ = false;
        t_anchor_ = -1e9;   // straight back to anchors + a page
        t_page_ = -1e9;
        why = "pose back";
    }
    if (phase != Phase::Bootstrap && now - t_anchor_ >= ANCHOR_S) {
        choose_anchors(in);
        t_anchor_ = now;
    }
    if (phase == Phase::Bootstrap) {
        // One page from the start; it stays lit while the map is being started (rotate only if
        // the start takes very long).
        if (need_pages_ || now - t_page_ >= 20.0) {
            need_pages_ = false;
            t_page_ = now;
            set_lit(next_page(rem, now));
        }
        return;
    }
    if (in.hunt) {
        // Close to the tree or hunting: re-chosen every HUNT_S (the view changes), a new page every
        // PAGE_S when not close.
        if (!hunting_ || now - t_hunt_ >= HUNT_S) {
            const bool new_page = now - t_page_ >= PAGE_S;
            compose(in, now, new_page, rem);
            if (new_page) t_page_ = now;
            t_hunt_ = now;
            hunting_ = true;
        }
        if (rem.empty()) want_finish = true;
        return;
    }
    if (hunting_) {
        hunting_ = false;
        t_page_ = -1e9;   // back to plain pages now
    }
    if (phase == Phase::Mapping) {
        if (now - t_page_ >= PAGE_S) {
            set_lit(next_page(rem, now));
            t_page_ = now;
        }
        return;
    }
    // Stubborn: anchors + the remaining ones; random halves when many remain (merged pairs get
    // separated), each half for 4 s.
    if (now - t_pass_ >= STUBBORN_PASS_S) {
        if (done > pass_start_done_) passes_without_ = 0;
        else passes_without_++;
        pass_start_done_ = done;
        t_pass_ = now;
        if (passes_without_ >= 2 && max_hunt_ == 0) {   // without a hunt set: stop when nothing comes any more
            want_finish = true;
            why = "no progress";
        }
    }
    if (now - t_page_ >= PAGE_S) {
        std::vector<int> pool;
        if (rem.size() > 30) {
            if (half_ % 2 == 0) {
                // New random halves every second switch.
                halves_[0].clear();
                halves_[1].clear();
                for (int id : rem) halves_[rng_.below(2)].push_back(id);
            }
            pool = halves_[half_ % 2];
            half_++;
        } else {
            pool = rem;
        }
        set_lit(next_page(pool, now));
        t_page_ = now;
    }
}

}  // namespace live
